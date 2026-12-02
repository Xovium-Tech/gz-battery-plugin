// SPDX-License-Identifier: BSD-3-Clause
#include "xovium/Battery.hh"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <locale>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/msgs/battery_state.pb.h>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/convert/StdTypes.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/transport/Node.hh>
#include <gz/transport/TopicUtils.hh>
#include <sdf/Plugin.hh>

namespace xovium
{
namespace
{
namespace sim = gz::sim;
namespace components = gz::sim::components;
using Duration = std::chrono::steady_clock::duration;

double Number(const sdf::Element &xml, const std::string &key, double fallback)
{
  const auto tag = xml.FindElement(key);
  if (!tag)
    return fallback;
  std::istringstream input(tag->Get<std::string>());
  input.imbue(std::locale::classic());
  double value;
  char extra;
  if (!(input >> value) || (input >> extra) || !std::isfinite(value))
    throw std::invalid_argument("Invalid number in <" + key + ">");
  return value;
}

struct Settings
{
  Pack pack;
  double avionicsW;
  double efficiency;
  double referenceV;
};

Settings ReadSettings(const sdf::Element &xml)
{
  const std::set<std::string> known{
    "chemistry", "cells", "capacity_mah", "initial_soc", "resistance_ohm",
    "cutoff_cell_v", "cutoff_delay_s", "max_current_a", "overcurrent_delay_s",
    "ocv_curve", "avionics_w", "motor_efficiency",
    "motor_reference_voltage_v", "gz:system_priority"};
  std::set<std::string> seen;
  for (auto tag = xml.GetFirstElement(); tag; tag = tag->GetNextElement())
  {
    const auto &key = tag->GetName();
    if (!known.count(key) || !seen.insert(key).second)
      throw std::invalid_argument("Unknown or duplicate <" + key + ">");
  }

  Settings settings{};
  auto &pack = settings.pack;
  const auto chemistry = xml.Get<std::string>("chemistry", "lipo").first;
  if (chemistry == "li_ion")
  {
    pack.chemistry = Chemistry::LiIon;
    pack.cutoffCellV = 2.8;
  }
  else if (chemistry != "lipo")
    throw std::invalid_argument("chemistry must be lipo or li_ion");
  const auto cells = Number(xml, "cells", pack.cells);
  if (cells < 1 || cells > 255 || std::floor(cells) != cells)
    throw std::invalid_argument("cells must be an integer in [1, 255]");
  pack.cells = static_cast<unsigned int>(cells);
  pack.capacityMah = Number(xml, "capacity_mah", pack.capacityMah);
  pack.initialSoc = Number(xml, "initial_soc", pack.initialSoc);
  pack.resistanceOhm = Number(xml, "resistance_ohm", pack.resistanceOhm);
  pack.cutoffCellV = Number(xml, "cutoff_cell_v", pack.cutoffCellV);
  pack.cutoffDelayS = Number(xml, "cutoff_delay_s", pack.cutoffDelayS);
  pack.maxCurrentA = Number(xml, "max_current_a", pack.maxCurrentA);
  pack.overcurrentDelayS = Number(xml, "overcurrent_delay_s", pack.overcurrentDelayS);
  if (const auto curve = xml.FindElement("ocv_curve"))
  {
    for (auto point = curve->GetFirstElement(); point; point = point->GetNextElement())
    {
      std::istringstream input(point->Get<std::string>());
      input.imbue(std::locale::classic());
      OcvPoint sample;
      char extra;
      if (point->GetName() != "point" || !(input >> sample.soc >> sample.cellV) ||
          (input >> extra))
        throw std::invalid_argument("Expected <point>soc cell_voltage_v</point> in <ocv_curve>");
      pack.ocvCurve.push_back(sample);
    }
    if (pack.ocvCurve.empty())
      throw std::invalid_argument("Empty <ocv_curve>");
  }
  settings.avionicsW = Number(xml, "avionics_w", 5);
  settings.efficiency = Number(xml, "motor_efficiency", 0.80);
  settings.referenceV = Number(xml, "motor_reference_voltage_v", 0);
  if (settings.avionicsW < 0 || settings.referenceV < 0)
    throw std::invalid_argument("avionics_w and motor_reference_voltage_v must be nonnegative");
  if (settings.efficiency <= 0 || settings.efficiency > 1)
    throw std::invalid_argument("motor_efficiency must be in (0, 1]");
  return settings;
}

struct Rotor
{
  sim::Entity joint;
  double slowdown;
  double torqueCoefficient;
  double maxVelocity;
};

std::vector<Rotor> FindRotors(sim::Entity entity, const sim::EntityComponentManager &ecm)
{
  const auto *model = ecm.Component<components::ModelSdf>(entity);
  if (!model)
    throw std::invalid_argument("Attach the battery to the model containing the motor plugins");

  std::vector<Rotor> rotors;
  std::set<sim::Entity> joints;
  for (const auto &plugin : model->Data().Plugins())
  {
    if (plugin.Name() != "gz::sim::systems::MulticopterMotorModel")
      continue;
    const auto xml = plugin.ToElement();
    if (xml->Get<std::string>("motorType", "velocity").first != "velocity")
      throw std::invalid_argument("Only velocity-controlled rotors are supported");
    const auto name = xml->Get<std::string>("jointName", "").first;
    const auto joint = sim::Model(entity).JointByName(ecm, name);
    if (joint == sim::kNullEntity || !joints.insert(joint).second)
      throw std::invalid_argument("Missing or duplicate motor joint [" + name + "]");

    // Use the same defaults as Gazebo's MulticopterMotorModel.
    const double slowdown = Number(*xml, "rotorVelocitySlowdownSim", 10);
    const double thrust = Number(*xml, "motorConstant", 8.54858e-6);
    const double moment = Number(*xml, "momentConstant", 0.016);
    const double maximum = Number(*xml, "maxRotVelocity", 838);
    if (slowdown <= 0 || thrust <= 0 || moment <= 0 || maximum <= 0)
      throw std::invalid_argument("Expected positive motor constants for [" + name + "]");
    rotors.push_back({joint, slowdown, thrust * moment, maximum});
  }
  if (rotors.empty())
    throw std::invalid_argument("No MulticopterMotorModel plugins found on this model");
  return rotors;
}

const char *Reason(Cutoff cutoff)
{
  switch (cutoff)
  {
    case Cutoff::Empty: return "empty";
    case Cutoff::Undervoltage: return "undervoltage";
    case Cutoff::Overload: return "overload";
    case Cutoff::Overcurrent: return "overcurrent";
    default: return "none";
  }
}
}  // namespace

class DroneBatterySystem final : public sim::System,
    public sim::ISystemConfigure, public sim::ISystemConfigurePriority,
    public sim::ISystemPreUpdate, public sim::ISystemReset
{
  // Constrain the stock motors' completed commands before the physics update.
  public: PriorityType ConfigurePriority() override { return kDefaultPriority + 1; }

  public: void Configure(const sim::Entity &entity,
      const std::shared_ptr<const sdf::Element> &xml,
      sim::EntityComponentManager &ecm, sim::EventManager &) override
  {
    try
    {
      settings = ReadSettings(*xml);
      Battery pack(settings.pack);
      rotors = FindRotors(entity, ecm);
      // topicFromScopedName handles the model prefix differently across
      // releases. Keep the same scoped battery topic on both simulators.
      std::string scope;
      for (auto id = entity; ecm.Component<components::Model>(id);
           id = ecm.ParentEntity(id))
        scope = "/model/" + sim::Model(id).Name(ecm) + scope;
      scope = gz::transport::TopicUtils::AsValidTopic(scope);
      if (scope.empty())
        throw std::invalid_argument("No valid model topic");
      topic = scope + "/battery/main";
      statePub = node.Advertise<gz::msgs::BatteryState>(topic + "/state");
      cutoffPub = node.Advertise<gz::msgs::Boolean>(topic + "/cutoff");
      if (!statePub || !cutoffPub)
        throw std::runtime_error("Cannot advertise " + topic);
      battery = pack;
      gzmsg << "[DroneBatterySystem] " << topic << " with " << rotors.size()
            << " motors, " << settings.pack.cells << "S "
            << settings.pack.capacityMah << " mAh\n";
    }
    catch (const std::exception &error)
    {
      gzerr << "[DroneBatterySystem] Disabled on entity " << entity
            << " (" << error.what() << ")\n";
    }
  }

  public: void Reset(const sim::UpdateInfo &, sim::EntityComponentManager &) override
  {
    if (battery)
      battery->Reset();
    nextPublish.reset();
  }

  public: void PreUpdate(const sim::UpdateInfo &info,
      sim::EntityComponentManager &ecm) override
  {
    if (!battery)
      return;
    if (info.dt < Duration::zero())
      Reset(info, ecm);
    if (info.paused || info.dt <= Duration::zero())
      return;

    double power = settings.avionicsW;
    for (const auto &rotor : rotors)
    {
      const auto *velocity = ecm.Component<components::JointVelocity>(rotor.joint);
      if (!velocity || velocity->Data().empty())
        continue;  // Motor state is populated after the first physics step.
      const double omega = std::abs(velocity->Data().front()) * rotor.slowdown;
      power += rotor.torqueCoefficient * omega * omega * omega / settings.efficiency;
    }
    const auto previous = battery->State().cutoff;
    battery->Step(power, std::chrono::duration<double>(info.dt).count());
    const auto &reading = battery->State();
    const bool cut = reading.cutoff != Cutoff::None;
    if (cut || settings.referenceV > 0)
    {
      const double scale = cut ? 0 : std::min(1.0, reading.voltageV / settings.referenceV);
      for (const auto &rotor : rotors)
      {
        auto *cmd = ecm.Component<components::JointVelocityCmd>(rotor.joint);
        if (!cmd || cmd->Data().empty())
          continue;
        const double limit = rotor.maxVelocity * scale / rotor.slowdown;
        auto &target = cmd->Data().front();
        target = cut ? 0.0 : std::clamp(target, -limit, limit);
      }
    }

    if (previous != reading.cutoff)
      gzmsg << "[DroneBatterySystem] " << topic << " disconnected ("
            << Reason(reading.cutoff) << ") at "
            << std::chrono::duration<double>(info.simTime).count() << " s\n";
    // Keep the 10 Hz schedule anchored to the first sample, even when the
    // step size does not divide 100 ms. Skip missed ticks on long steps.
    constexpr auto period = std::chrono::milliseconds(100);
    if (!nextPublish)
      nextPublish = info.simTime;
    if (info.simTime >= *nextPublish)
    {
      const auto late = info.simTime - *nextPublish;
      nextPublish = info.simTime + period - late % period;
      Publish(info.simTime);
    }
    else if (previous != reading.cutoff)
      Publish(info.simTime);
  }

  private: void Publish(Duration time)
  {
    const auto &reading = battery->State();
    gz::msgs::BatteryState msg;
    gz::msgs::Set(msg.mutable_header()->mutable_stamp(), time);
    const auto metadata = [&](const char *key, const std::string &value)
    {
      auto *field = msg.mutable_header()->add_data();
      field->set_key(key);
      field->add_value(value);
    };
    metadata("cutoff", Reason(reading.cutoff));
    metadata("cells", std::to_string(settings.pack.cells));
    metadata("chemistry", settings.pack.chemistry == Chemistry::LiPo ? "lipo" : "li_ion");
    msg.set_voltage(reading.voltageV);
    msg.set_current(-reading.currentA);
    msg.set_charge(reading.chargeAh);
    msg.set_capacity(battery->CapacityAh());
    msg.set_percentage(battery->Soc());
    msg.set_power_supply_status(reading.currentA > 0 ?
        gz::msgs::BatteryState::DISCHARGING : gz::msgs::BatteryState::NOT_CHARGING);
    statePub.Publish(msg);
    gz::msgs::Boolean flag;
    gz::msgs::Set(flag.mutable_header()->mutable_stamp(), time);
    flag.set_data(reading.cutoff != Cutoff::None);
    cutoffPub.Publish(flag);
  }

  private: Settings settings{};
  private: std::optional<Battery> battery;
  private: std::vector<Rotor> rotors;
  private: std::optional<Duration> nextPublish;
  private: std::string topic;
  private: gz::transport::Node node;
  private: gz::transport::Node::Publisher statePub;
  private: gz::transport::Node::Publisher cutoffPub;
};
}  // namespace xovium

GZ_ADD_PLUGIN(xovium::DroneBatterySystem, gz::sim::System,
    gz::sim::ISystemConfigure, gz::sim::ISystemConfigurePriority,
    gz::sim::ISystemPreUpdate, gz::sim::ISystemReset)
