// TableThruster - gz-sim system for an ROV thruster driven by an ESC pulse,
// from the manufacturer's measured thrust/RPM/current table (CubeMars W30:
// config/w30_performance.yaml; Blue Robotics T200: config/t200_performance.yaml).
//
// Replaces gz::sim::systems::Thruster for this vehicle. That plugin turns a
// thrust command straight into force, so with ArduPilot's linear PWM mapping
// the simulated thruster was linear, symmetric, instant and dead-band free -
// none of which a real thruster is. This one:
//
//  * looks thrust, RPM and current up in the measured bollard-pull table,
//    interpolated in PWM and supply voltage: asymmetric forward/reverse,
//    the dead band (where the table has one), the real curve;
//  * lags the response with a first-order motor/ESC time constant;
//  * loses thrust as the water comes in faster (advance ratio J = Va / nD),
//    since the table is measured at zero inflow;
//  * applies the force at the thruster's position on the parent link, plus
//    the propeller's reaction torque about the thruster axis;
//  * spins the propeller joint at the table RPM (joint_states, visuals);
//  * publishes the thrust it applied and the current it draws.
//
// SDF parameters (all inside <plugin>):
//   <joint_name>      thruster joint; its child link gives position and axis
//   <topic>           gz.msgs.Double command, ESC pulse relative to <cmd_offset>
//   <cmd_offset>      added to the command to get the pulse in us (default 1500)
//   <voltage>         supply voltage, V (default 16)
//   <voltage_topic>   optional gz.msgs.Double to change the voltage at run time
//   <pwm>             space separated pulse widths of the table, us
//   <curve voltage="V"><thrust>..</thrust><rpm>..</rpm><current>..</current></curve>
//                     one per measured voltage; thrust in N along +joint axis
//   <time_constant>   s (default 0.1)
//   <propeller_diameter>          m (default 0.076)
//   <zero_thrust_advance_ratio>   J at which thrust is lost (default 0.9)
//   <torque_per_thrust>           N m per N (default 0.011)
//   <spin_direction>  +1 or -1: propeller handedness (default 1)
//   <state_topic_prefix>  publishes <prefix>/thrust and <prefix>/current

#include <gz/msgs/double.pb.h>

#include <algorithm>
#include <cmath>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <gz/common/Console.hh>
#include <gz/math/Vector3.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/ChildLinkName.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/ParentLinkName.hh>
#include <gz/transport/Node.hh>

namespace nautronics
{
namespace
{
std::vector<double> ParseList(const std::string &_text)
{
  std::vector<double> out;
  std::istringstream in(_text);
  double v;
  while (in >> v)
    out.push_back(v);
  return out;
}

// Linear interpolation in a sorted table, clamped at the ends.
double Interp(const std::vector<double> &_x, const std::vector<double> &_y, double _q)
{
  if (_q <= _x.front())
    return _y.front();
  if (_q >= _x.back())
    return _y.back();
  auto it = std::upper_bound(_x.begin(), _x.end(), _q);
  const size_t i = static_cast<size_t>(it - _x.begin());
  const double t = (_q - _x[i - 1]) / (_x[i] - _x[i - 1]);
  return _y[i - 1] + t * (_y[i] - _y[i - 1]);
}

struct Curve
{
  double voltage{0};
  std::vector<double> thrust, rpm, current;
};
}  // namespace

class TableThruster : public gz::sim::System,
                     public gz::sim::ISystemConfigure,
                     public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const gz::sim::Entity &_entity,
                 const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &_ecm,
                 gz::sim::EventManager &) override
  {
    gz::sim::Model model(_entity);
    const auto jointName = _sdf->Get<std::string>("joint_name", "").first;
    this->joint = model.JointByName(_ecm, jointName);
    if (this->joint == gz::sim::kNullEntity)
    {
      gzerr << "[TableThruster] joint [" << jointName << "] not found\n";
      return;
    }
    gz::sim::Joint joint(this->joint);
    this->child = model.LinkByName(_ecm, joint.ChildLinkName(_ecm).value_or(""));
    this->parent = model.LinkByName(_ecm, joint.ParentLinkName(_ecm).value_or(""));
    if (this->parent == gz::sim::kNullEntity)
      this->parent = model.CanonicalLink(_ecm);
    const auto *axisComp = _ecm.Component<gz::sim::components::JointAxis>(this->joint);
    if (axisComp)
      this->axis = axisComp->Data().Xyz().Normalized();

    this->cmdOffset = _sdf->Get<double>("cmd_offset", 1500.0).first;
    this->voltage = _sdf->Get<double>("voltage", 16.0).first;
    this->tau = std::max(1e-3, _sdf->Get<double>("time_constant", 0.1).first);
    this->diameter = _sdf->Get<double>("propeller_diameter", 0.076).first;
    this->j0 = _sdf->Get<double>("zero_thrust_advance_ratio", 0.9).first;
    this->torquePerThrust = _sdf->Get<double>("torque_per_thrust", 0.011).first;
    this->spinDir = _sdf->Get<double>("spin_direction", 1.0).first >= 0 ? 1.0 : -1.0;

    if (_sdf->HasElement("pwm"))
      this->pwm = ParseList(_sdf->FindElement("pwm")->Get<std::string>());
    for (auto e = _sdf->FindElement("curve"); e; e = e->GetNextElement("curve"))
    {
      Curve c;
      c.voltage = e->Get<double>("voltage");
      c.thrust = ParseList(e->FindElement("thrust")->Get<std::string>());
      c.rpm = ParseList(e->FindElement("rpm")->Get<std::string>());
      c.current = ParseList(e->FindElement("current")->Get<std::string>());
      if (c.thrust.size() != this->pwm.size() || c.rpm.size() != this->pwm.size() ||
          c.current.size() != this->pwm.size())
      {
        gzerr << "[TableThruster] curve at " << c.voltage << " V does not match <pwm>\n";
        return;
      }
      this->curves.push_back(c);
    }
    std::sort(this->curves.begin(), this->curves.end(),
              [](const Curve &a, const Curve &b) { return a.voltage < b.voltage; });
    if (this->pwm.size() < 2 || this->curves.empty())
    {
      gzerr << "[TableThruster] needs <pwm> and at least one <curve>\n";
      return;
    }

    const auto topic = _sdf->Get<std::string>("topic", "").first;
    this->node.Subscribe(topic, &TableThruster::OnCmd, this);
    if (_sdf->HasElement("voltage_topic"))
      this->node.Subscribe(_sdf->Get<std::string>("voltage_topic"), &TableThruster::OnVoltage,
                           this);
    const auto prefix = _sdf->Get<std::string>("state_topic_prefix", "").first;
    if (!prefix.empty())
    {
      this->thrustPub = this->node.Advertise<gz::msgs::Double>(prefix + "/thrust");
      this->currentPub = this->node.Advertise<gz::msgs::Double>(prefix + "/current");
    }
    gz::sim::Link(this->parent).EnableVelocityChecks(_ecm, true);
    this->ready = true;
    gzmsg << "[TableThruster] " << jointName << " listening on " << topic << " ("
          << this->curves.size() << " voltage curves, " << this->voltage << " V)\n";
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info,
                 gz::sim::EntityComponentManager &_ecm) override
  {
    if (!this->ready || _info.paused)
      return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    double pulse, volts;
    {
      std::lock_guard<std::mutex> lock(this->mutex);
      pulse = this->cmdOffset + this->cmd;
      volts = this->voltage;
    }

    // Table lookup, interpolated between the two nearest measured voltages.
    double thrust0, rpm0, amps0;
    this->Lookup(pulse, volts, thrust0, rpm0, amps0);

    // First-order motor/ESC response.
    const double a = 1.0 - std::exp(-dt / this->tau);
    this->thrust += a * (thrust0 - this->thrust);
    this->rpm += a * (rpm0 - this->rpm);

    // Geometry: thruster position and axis in the world.
    const auto childPose = gz::sim::worldPose(this->child, _ecm);
    const auto parentPose = gz::sim::worldPose(this->parent, _ecm);
    const gz::math::Vector3d axisW = childPose.Rot().RotateVector(this->axis);
    const gz::math::Vector3d offset =
        parentPose.Rot().RotateVectorReverse(childPose.Pos() - parentPose.Pos());

    // Inflow: advance speed along the direction the thruster pushes.
    double factor = 1.0;
    gz::sim::Link parentLink(this->parent);
    const auto vel = parentLink.WorldLinearVelocity(_ecm, offset);
    const double n = this->rpm / 60.0;
    if (vel && n > 1.0 && std::abs(this->thrust) > 1e-6)
    {
      const double sign = this->thrust > 0 ? 1.0 : -1.0;
      const double va = vel->Dot(axisW) * sign;
      const double j = va / (n * this->diameter);
      factor = std::clamp(1.0 - j / this->j0, 0.0, 1.5);
    }
    const double applied = this->thrust * factor;

    const gz::math::Vector3d force = axisW * applied;
    const gz::math::Vector3d torque =
        axisW * (-this->spinDir * this->torquePerThrust * applied);
    parentLink.AddWorldWrench(_ecm, force, torque, offset);

    // Spin the propeller joint for joint_states / visuals.
    const double omega = this->spinDir * (this->thrust >= 0 ? 1.0 : -1.0) * this->rpm *
                         2.0 * GZ_PI / 60.0;
    auto *velCmd = _ecm.Component<gz::sim::components::JointVelocityCmd>(this->joint);
    if (velCmd)
      velCmd->Data() = {omega};
    else
      _ecm.CreateComponent(this->joint, gz::sim::components::JointVelocityCmd({omega}));

    if (this->thrustPub)
    {
      gz::msgs::Double m;
      m.set_data(applied);
      this->thrustPub.Publish(m);
      m.set_data(amps0);
      this->currentPub.Publish(m);
    }
  }

private:
  void OnCmd(const gz::msgs::Double &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->cmd = _msg.data();
  }

  void OnVoltage(const gz::msgs::Double &_msg)
  {
    std::lock_guard<std::mutex> lock(this->mutex);
    this->voltage = _msg.data();
  }

  void Lookup(double _pulse, double _volts, double &_thrust, double &_rpm, double &_amps) const
  {
    const Curve *lo = &this->curves.front();
    const Curve *hi = &this->curves.back();
    for (size_t i = 0; i + 1 < this->curves.size(); ++i)
    {
      if (_volts >= this->curves[i].voltage && _volts <= this->curves[i + 1].voltage)
      {
        lo = &this->curves[i];
        hi = &this->curves[i + 1];
        break;
      }
    }
    double t = 0.0;
    if (hi->voltage > lo->voltage)
      t = std::clamp((_volts - lo->voltage) / (hi->voltage - lo->voltage), 0.0, 1.0);
    auto mix = [&](const std::vector<double> &a, const std::vector<double> &b) {
      return (1 - t) * Interp(this->pwm, a, _pulse) + t * Interp(this->pwm, b, _pulse);
    };
    _thrust = mix(lo->thrust, hi->thrust);
    _rpm = mix(lo->rpm, hi->rpm);
    _amps = mix(lo->current, hi->current);
  }

  bool ready{false};
  gz::sim::Entity joint{gz::sim::kNullEntity};
  gz::sim::Entity child{gz::sim::kNullEntity};
  gz::sim::Entity parent{gz::sim::kNullEntity};
  gz::math::Vector3d axis{0, 0, 1};
  std::vector<double> pwm;
  std::vector<Curve> curves;
  double cmdOffset{1500}, voltage{16}, tau{0.1}, diameter{0.076}, j0{0.9};
  double torquePerThrust{0.011}, spinDir{1};
  double cmd{0}, thrust{0}, rpm{0};
  std::mutex mutex;
  gz::transport::Node node;
  gz::transport::Node::Publisher thrustPub, currentPub;
};
}  // namespace nautronics

GZ_ADD_PLUGIN(nautronics::TableThruster, gz::sim::System,
              nautronics::TableThruster::ISystemConfigure,
              nautronics::TableThruster::ISystemPreUpdate)
