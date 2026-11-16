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

std::string World(const char *path)
{
  std::ifstream input(path);
  Check(input.good(), "Cannot read flight example");
  std::string world(std::istreambuf_iterator<char>{input}, {});
  Replace(world, "<real_time_factor>1", "<real_time_factor>0");
  const auto start = world.find("<model name=\"quad\">");
  Check(start != std::string::npos, "Missing demo quad");
  const auto end = world.find("</model>", start) + 8;
  auto second = world.substr(start, end - start);
  Replace(second, "name=\"quad\"", "name=\"large\"");
  Replace(second, "<pose>0 0 0.06", "<pose>3 0 0.06");
  Replace(second, "<capacity_mah>5000", "<capacity_mah>10000");
  // Both receive exactly the same speeds via the shared robotNamespace.
  world.insert(end, second);
  return world;
}

struct Flight
{
  std::array<sim::Entity, 4> joints{};
  sim::Entity model{sim::kNullEntity};
  double altitude{0};
  double peak{0};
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
  public: Observer()
  {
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
      f.peak = std::max(f.peak, f.altitude);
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
      if (!f.stoppedAt && f.fastest < 1 && f.altitude > 0.5)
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

void RunFlight(const char *path, bool limits)
{
  sim::ServerConfig config;
  auto world = World(path);
  if (limits)
    Replace(world, "<cells>4</cells>", "<cells>4</cells>"
        "<motor_reference_voltage_v>20</motor_reference_voltage_v>"
        "<cutoff_cell_v>3.30</cutoff_cell_v><cutoff_delay_s>0.5</cutoff_delay_s>");
  Check(config.SetSdfString(world), "Failed to configure Gazebo world");
  sim::Server server(config);
  auto observer = std::make_shared<Observer>();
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
  run(150);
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
  drive(770);
  if (limits)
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
          state.header().data_size() > 0 && state.header().data(0).value(0) == "undervoltage",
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
        empty.header().data_size() == 3 && empty.header().data(0).value(0) == "empty",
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
}  // namespace

int main(int argc, char **argv)
{
  try
  {
    Check(argc == 2 || (argc == 3 && std::string(argv[2]) == "--limits"),
          "Expected a path to flight.sdf and optional --limits");
    const auto partition = "battery-flight-" + std::to_string(getpid());
    Check(setenv("GZ_PARTITION", partition.c_str(), 1) == 0, "Partition setup failed");
    RunFlight(argv[1], argc == 3);
    return 0;
  }
  catch (const std::exception &error)
  {
    std::cerr << "Flight test failed: " << error.what() << '\n';
    return 1;
  }
}
