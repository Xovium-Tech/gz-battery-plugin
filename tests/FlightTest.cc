// SPDX-License-Identifier: BSD-3-Clause
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iterator>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

#include <unistd.h>

#include <gz/msgs/actuators.pb.h>
#include <gz/msgs/battery_state.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/convert/StdTypes.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/Server.hh>
#include <gz/sim/ServerConfig.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/Actuators.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/Pose.hh>
#include <gz/transport/Node.hh>

namespace
{
namespace sim = gz::sim;
namespace components = sim::components;
using namespace std::chrono_literals;

void Check(bool ok, const std::string &message)
{
  if (!ok)
    throw std::runtime_error(message);
}

void Replace(std::string &text, const std::string &before, const std::string &after)
{
  auto pos = text.find(before);
  Check(pos != std::string::npos, "Flight example missing " + before);
  text.replace(pos, before.size(), after);
}

std::string World(const char *path, bool hover = false)
{
  std::ifstream input(path);
  Check(input.good(), "Cannot read flight example");
  std::string world(std::istreambuf_iterator<char>{input}, {});
  Replace(world, "<real_time_factor>1", "<real_time_factor>0");
  if (hover)
  {
    Replace(world, "<max_step_size>0.001", "<max_step_size>0.004");
    Replace(world, "<initial_soc>0.005", "<initial_soc>1");
    Replace(world, "<resistance_ohm>0.012", "<resistance_ohm>0.020");
    Replace(world, "<avionics_w>0", "<avionics_w>5");
    Replace(world, "<pose>0 0 0.06", "<pose>0 0 3");
  }
  const auto start = world.find("<model name=\"quad\">");
  Check(start != std::string::npos, "Missing demo quad");
  const auto end = world.find("</model>", start) + 8;
  auto second = world.substr(start, end - start);
  Replace(second, "name=\"quad\"", "name=\"large\"");
  Replace(second, "<pose>0 0 ", "<pose>3 0 ");
  if (!hover)
    Replace(second, "<capacity_mah>5000", "<capacity_mah>10000");
  world.insert(end, second);
  if (hover)
    Replace(world, "<capacity_mah>5000", "<capacity_mah>2200");
  return world;
}

struct Flight
{
  std::array<sim::Entity, 4> joints{};
  sim::Entity model{sim::kNullEntity};
  double altitude{0};
  bool spunUp{false};
  double fastest{0};
  double slowest{0};
  double stoppedAt{0};
  double stoppedHeight{0};
};

// Observe measured joint velocities and world poses independently of telemetry.
// Implement reset so Gazebo keeps the in-memory observer across ResetAll().
class Observer final : public sim::System, public sim::ISystemPostUpdate,
    public sim::ISystemReset
{
  public: explicit Observer(bool exportTrace = false)
  {
    if (!exportTrace)
      return;
    if (const auto *path = std::getenv("BATTERY_TEST_CSV"))
    {
      trace.open(path);
      Check(trace.good(), "Cannot write flight data");
      trace << "time_s,height_5ah_m,height_10ah_m,speed_5ah_rad_s,speed_10ah_rad_s\n";
    }
  }

  public: void Reset(const sim::UpdateInfo &, sim::EntityComponentManager &) override
  {
    if (trace.is_open())
      trace.close();
    flights = {};
    time = 0;
  }

  public: void PostUpdate(const sim::UpdateInfo &info,
      const sim::EntityComponentManager &ecm) override
  {
    time = std::chrono::duration<double>(info.simTime).count();
    for (std::size_t i = 0; i < flights.size(); ++i)
    {
      auto &f = flights[i];
      if (!f.model)
      {
        f.model = ecm.EntityByComponents(components::Model{},
            components::Name(i == 0 ? "quad" : "large"));
        for (std::size_t j = 0; j < f.joints.size(); ++j)
          f.joints[j] = sim::Model(f.model).JointByName(ecm,
              "rotor_" + std::to_string(j) + "_joint");
      }
      const auto *pose = ecm.Component<components::Pose>(f.model);
      if (!pose)
        continue;
      f.altitude = pose->Data().Pos().Z();
      f.fastest = 0;
      f.slowest = 1e6;
      for (auto joint : f.joints)
      {
        const auto *velocity = ecm.Component<components::JointVelocity>(joint);
        const double speed = (!velocity || velocity->Data().empty()) ? 0 :
            std::abs(velocity->Data().front()) * 10;
        f.fastest = std::max(f.fastest, speed);
        f.slowest = std::min(f.slowest, speed);
      }
      f.spunUp = f.spunUp || f.slowest > 700;
      if (f.spunUp && !f.stoppedAt && f.fastest < 1 && f.altitude > 0.5)
      {
        f.stoppedAt = time;
        f.stoppedHeight = f.altitude;
      }
    }
    if (trace.is_open() && !info.paused && info.iterations % 10 == 0)
      trace << time << ',' << flights[0].altitude << ',' << flights[1].altitude
            << ',' << flights[0].fastest << ',' << flights[1].fastest << '\n';
  }

  public: double time{0};
  public: std::array<Flight, 2> flights{};
  private: std::ofstream trace;
};

std::string CutoffReason(const gz::msgs::BatteryState &state)
{
  for (const auto &field : state.header().data())
  {
    if (field.key() == "cutoff" && field.value_size() > 0)
      return field.value(0);
  }
  throw std::runtime_error("Missing cutoff reason in battery state");
}

class Monitor
{
  public: void Listen(gz::transport::Node &node, const std::string &model)
  {
    const auto base = "/model/" + model + "/battery/main/";
    Check(node.Subscribe(base + "state", &Monitor::State, this), "State subscription failed");
    Check(node.Subscribe(base + "cutoff", &Monitor::Cutoff, this), "Cutoff subscription failed");
  }

  public: gz::msgs::BatteryState Read(double after, bool expectedCut)
  {
    std::unique_lock lock(mutex);
    Check(ready.wait_for(lock, 3s, [&]
    {
      using Seconds = std::chrono::duration<double>;
      return Seconds(gz::msgs::Convert(state.header().stamp())).count() >= after &&
          Seconds(gz::msgs::Convert(flag.header().stamp())).count() >= after &&
          flag.data() == expectedCut;
    }), "Missing or unexpected battery telemetry at " + std::to_string(after) + " s");
    return state;
  }

  private: void State(const gz::msgs::BatteryState &msg)
  {
    std::lock_guard lock(mutex);
    state = msg;
    ready.notify_all();
  }

  private: void Cutoff(const gz::msgs::Boolean &msg)
  {
    std::lock_guard lock(mutex);
    flag = msg;
    ready.notify_all();
  }

  private: std::mutex mutex;
  private: std::condition_variable ready;
  private: gz::msgs::BatteryState state;
  private: gz::msgs::Boolean flag;
};

void RunFlight(const char *path, const std::string &mode)
{
  sim::ServerConfig config;
  auto world = World(path);
  const bool calibrated = mode == "--calibrated";
  if (mode == "--limits")
    Replace(world, "<cells>4</cells>", "<cells>4</cells>"
        "<motor_reference_voltage_v>20</motor_reference_voltage_v>"
        "<cutoff_cell_v>3.30</cutoff_cell_v><cutoff_delay_s>0.5</cutoff_delay_s>");
  if (calibrated)
  {
    Replace(world, "<max_step_size>0.001", "<max_step_size>0.008");
    Replace(world, "<initial_soc>0.005", "<initial_soc>0.5");
    Replace(world, "<resistance_ohm>0.012</resistance_ohm>",
        "<resistance_ohm>0</resistance_ohm>"
        "<ocv_curve><point>0 3.20</point><point>0.25 3.55</point>"
        "<point>0.75 3.85</point><point>1 4.10</point></ocv_curve>"
        "<max_current_a>15</max_current_a><overcurrent_delay_s>0.23</overcurrent_delay_s>");
  }
  Check(config.SetSdfString(world), "Failed to configure Gazebo world");
  sim::Server server(config);
  auto observer = std::make_shared<Observer>(mode.empty());
  Check(server.AddSystem(observer).value_or(false), "Cannot observe physics");
  const auto run = [&](unsigned int steps)
  {
    Check(server.Run(true, steps, false), "Gazebo run failed");
  };
  Monitor small, large;
  gz::transport::Node node;
  small.Listen(node, "quad");
  large.Listen(node, "large");
  auto motors = node.Advertise<gz::msgs::Actuators>("/quad/command/motor_speed");
  run(calibrated ? 251 : 150);
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!motors.HasConnections() && std::chrono::steady_clock::now() < deadline)
    std::this_thread::sleep_for(10ms);
  Check(motors.HasConnections(), "No motor subscribers");
  const auto drive = [&](double speed)
  {
    gz::msgs::Actuators msg;
    for (int i = 0; i < 4; ++i)
      msg.add_velocity(speed);
    Check(motors.Publish(msg), "Motor command failed");
    std::this_thread::sleep_for(20ms);
  };

  const auto &a = observer->flights[0];
  const auto &b = observer->flights[1];
  const auto start = observer->time;
  if (calibrated)
  {
    // At 8 ms per step, always waiting another 100 ms would drift to 104 ms.
    // The sample due 2 s after the first must land on this exact iteration.
    const auto idle = small.Read(start - 0.001, false);
    Check(std::abs(idle.voltage() - 14.8) < 1e-6 && idle.charge() == 2.5,
          "Custom curve did not interpolate the resting voltage at half charge");
    drive(770);
    run(16);
    const auto loaded = small.Read(start + 0.1, false);
    Check(a.slowest > 760 && -loaded.current() > 20, "Expected sustained overcurrent");
    // The trip falls between periodic reports. Check before the next 100 ms tick.
    run(21);
    const auto trip = small.Read(start + 0.23, true);
    Check(a.fastest < 1 && b.slowest > 760 && trip.voltage() == 0 &&
          trip.current() == 0 && trip.charge() > 2.49 && trip.charge() < 2.5 &&
          CutoffReason(trip) == "overcurrent",
          "Expected an immediate overcurrent report and shutdown on the rated pack only");
    std::cout << "PASS: calibrated curve, 10 Hz cadence and sustained overcurrent cutoff\n";
    return;
  }
  drive(770);
  if (mode == "--limits")
  {
    run(300);
    auto state = small.Read(observer->time - 0.11, false);
    const double limit = 1000 * state.voltage() / 20;
    Check(limit < 665 && std::abs(a.fastest - limit) < 1 &&
          std::abs(a.slowest - limit) < 1 && b.slowest > 760,
          "Voltage-dependent speed ceiling failed");
    run(400);
    state = small.Read(observer->time - 0.11, true);
    Check(a.fastest < 1 && b.slowest > 760 && state.charge() > 0.02 &&
          CutoffReason(state) == "undervoltage",
          "Expected sustained sag to disconnect only the first quad with charge left");
    std::cout << "PASS: voltage-dependent motor limit and undervoltage cutoff\n";
    return;
  }
  run(1000);
  Check(a.slowest > 760 && b.slowest > 760, "All eight motors must spin");
  const auto loaded = small.Read(observer->time - 0.11, false);
  Check(loaded.capacity() == 5 && loaded.charge() < 0.025 && loaded.charge() > 0.016,
        "Expected a partially discharged 5 Ah battery");
  Check(std::abs(loaded.percentage() - loaded.charge() / 5) < 1e-10,
        "State of charge is inconsistent");
  Check(loaded.voltage() > 12.8 && loaded.voltage() < 13.3 &&
        std::abs(-loaded.voltage() * loaded.current() - 312.2) < 2,
        "Measured four-rotor power or voltage sag is wrong");
  const auto pausedAt = observer->time;
  for (int i = 0; i < 250; ++i)
    Check(server.RunOnce(true), "Could not pause");
  Check(observer->time == pausedAt, "Sim clock advanced while paused");
  run(3100);
  Check(a.stoppedHeight > 1 && a.fastest < 1 && b.slowest > 760,
        "Only the smaller pack should have stopped its motors in flight");
  const auto empty = small.Read(observer->time - 0.11, true);
  Check(empty.voltage() == 0 && empty.current() == 0 && empty.charge() == 0 &&
        CutoffReason(empty) == "empty",
        "Missing empty-pack telemetry");
  const auto remaining = large.Read(observer->time - 0.11, false);
  Check(remaining.capacity() == 10 && remaining.charge() > 0.02,
        "Large pack was affected by small pack");
  drive(770);
  run(1500);
  Check(a.fastest < 1 && a.altitude < 0.15 && b.altitude > 2,
        "Reissued commands bypassed cutoff or quad did not fall");
  run(2400);
  Check(b.stoppedHeight > 2 && b.fastest < 1, "Large pack never cut off");
  const double t1 = a.stoppedAt - start;
  const double t2 = b.stoppedAt - start;
  std::cout << "5 Ah stopped at " << t1 << " s, " << a.stoppedHeight
            << " m. 10 Ah stopped at " << t2 << " s, " << b.stoppedHeight << " m.\n";
  Check(t1 > 3.6 && t1 < 3.9 && std::abs(t2 - 2 * t1) < 0.06,
        "Unexpected timing under identical rotor loads");
  large.Read(observer->time - 0.11, true);
  run(1800);
  Check(b.altitude < 0.15, "Large quad did not descend after cutoff");

  server.ResetAll();
  run(150);
  drive(770);
  run(500);
  Check(observer->time < 1 && a.slowest > 760 && b.slowest > 760,
        "World reset did not restore propulsion");
  const auto reset = small.Read(observer->time - 0.11, false);
  Check(reset.charge() > 0.020 && reset.charge() <= 0.025,
        "World reset did not restore initial charge");
  std::cout << "PASS: load, pause, independent cutoff, descent, latch and reset\n";
}
// Also exercise controllers that write the Actuators component directly.
// Both controllers keep trying to hold 3 m after their battery trips.
class HoverController final : public sim::System, public sim::ISystemPreUpdate
{
  public: void PreUpdate(const sim::UpdateInfo &info, sim::EntityComponentManager &ecm) override
  {
    const double dt = std::chrono::duration<double>(info.dt).count();
    if (info.paused || dt <= 0)
      return;
    for (std::size_t i = 0; i < models.size(); ++i)
    {
      auto &id = models[i];
      if (!id)
        id = ecm.EntityByComponents(components::Model{},
            components::Name(i == 0 ? "quad" : "large"));
      auto *pose = ecm.Component<components::Pose>(id);
      if (!pose)
        continue;
      const auto z = pose->Data().Pos().Z();
      const double verticalSpeed = (z - height[i]) / dt;
      height[i] = z;
      const double accel = std::clamp(2 * (3 - z) - 2.5 * verticalSpeed, -4.0, 4.0);
      // F = m(g + a) = 4 k omega^2 for this 2 kg test quad.
      const double omega = std::sqrt(2 * (9.81 + accel) / (4 * 8.54858e-6));
      gz::msgs::Actuators cmd;
      for (int motor = 0; motor < 4; ++motor)
        cmd.add_velocity(omega);
      auto *actuators = ecm.Component<components::Actuators>(id);
      if (actuators)
        actuators->Data() = cmd;
      else
        ecm.CreateComponent(id, components::Actuators(cmd));
    }
  }

  private: std::array<double, 2> height{3, 3};
  private: std::array<sim::Entity, 2> models{};
};

void RunHover(const char *path)
{
  sim::ServerConfig config;
  Check(config.SetSdfString(World(path, true)), "Cannot create hover world");
  sim::Server server(config);
  auto observer = std::make_shared<Observer>();
  Check(server.AddSystem(std::make_shared<HoverController>()).value_or(false),
        "Cannot add hover controller");
  Check(server.AddSystem(observer).value_or(false), "Cannot observe physics");
  Monitor small, large;
  gz::transport::Node node;
  small.Listen(node, "quad");
  large.Listen(node, "large");
  const auto &a = observer->flights[0];
  const auto &b = observer->flights[1];
  for (int i = 0; i < 18; ++i)
  {
    Check(server.Run(true, 12500, false), "Hover run failed");
    const auto one = small.Read(observer->time - 0.15, a.stoppedAt > 0);
    const auto two = large.Read(observer->time - 0.15, b.stoppedAt > 0);
    if (!b.stoppedAt)
      Check(std::abs(b.altitude - 3) < 0.02 &&
            std::abs(-two.voltage() * two.current() - 302) < 2,
            "Large quad did not hold hover power and altitude");
    if (!a.stoppedAt)
      Check(std::abs(a.altitude - 3) < 0.02 && one.percentage() < two.percentage(),
            "Smaller pack did not discharge faster in hover");
  }
  std::cout << "Full 4S packs, 2.2 Ah cutoff at " << a.stoppedAt
            << " s, 5 Ah cutoff at " << b.stoppedAt << " s.\n";
  Check(std::abs(a.stoppedAt - 392.6) < 2 && std::abs(b.stoppedAt - 891.6) < 2 &&
        a.stoppedHeight > 2.9 && b.stoppedHeight > 2.9 &&
        a.altitude < 0.15 && b.altitude < 0.15, "Full-pack hover or cutoff failed");
}
}  // namespace

int main(int argc, char **argv)
{
  try
  {
    const std::string mode = argc == 3 ? argv[2] : "";
    Check(argc == 2 || mode == "--limits" || mode == "--calibrated" || mode == "--hover",
          "Expected a path to flight.sdf and optional --limits, --calibrated or --hover");
    const auto partition = "battery-flight-" + std::to_string(getpid());
    Check(setenv("GZ_PARTITION", partition.c_str(), 1) == 0, "Partition setup failed");
    if (mode == "--hover")
      RunHover(argv[1]);
    else
      RunFlight(argv[1], mode);
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "Flight test failed: " << error.what() << '\n';
    return 1;
  }
}
