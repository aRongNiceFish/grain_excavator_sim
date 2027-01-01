#include "cycle.hpp"
#include "manual.hpp"
#include "fluid.hpp"
#include "dtt_hydraulics.hpp"
#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <gazebo_ros2_control/gazebo_system_interface.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <std_msgs/msg/bool.hpp>
#include <atomic>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace grain {
using Result = hardware_interface::return_type;

// Gazebo calls read at the controller rate and write on every physics step.
// Keep the ODE motor's torque cap and the last-stage watchdog inside the driver.
class ExcavatorSystem final : public gazebo_ros2_control::GazeboSystemInterface {
  std::array<gazebo::physics::JointPtr, 4> axes;
  Angles position{}, velocity{}, command{}, hold{}, initial{};
  Levers levers;
  bool manual = false;
  std::atomic<bool> halted{false};
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr input;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop;
  using Commands = std_msgs::msg::Float64MultiArray;
  using Clock = std::chrono::steady_clock;
  std::atomic<Clock::time_point> forwarded{Clock::time_point{}};
  rclcpp::Subscription<Commands>::SharedPtr heartbeat;
  using Telemetry = control_msgs::msg::DynamicJointState;
  rclcpp::Publisher<Telemetry>::SharedPtr telemetry;
  Hydraulics fluid;
  DttHydraulics dtt;
  bool dtt_mode = false;
  Angles lower{}, upper{};
  double last = -1., published = -1.;

  void report(const rclcpp::Time &stamp) {
    Telemetry msg;
    msg.header.stamp = stamp;
    for (int j=0; j<4; ++j) {
      const auto &c = dtt_mode ? dtt.circuit[j] : fluid.circuit[j];
      msg.joint_names.push_back(joints[j]);
      auto &row = msg.interface_values.emplace_back();
      row.interface_names = {"pressure_a_pa", "pressure_b_pa", "supply_m3_s", "spool",
                             j ? "pin_span_m" : "angle_rad", j ? "piston_m_s" : "speed_rad_s",
                             "torque_nm", "total_pump_m3_s"};
      row.values = {c.pa, c.pb, c.supply, c.spool, c.length, c.speed, c.torque,
                    dtt_mode ? dtt.pump : fluid.pump};
      if (dtt_mode) {
        const auto &s = dtt.servo[j];
        row.interface_names.insert(row.interface_names.end(),
          {"reference_rad_s", "actual_rad_s", "actuator_nm", "min_torque_nm", "max_torque_nm",
           "spool_target", "supply_target_m3_s", "metered_rad_s", "reference_rad"});
        row.values.insert(row.values.end(),
          {s.velocity, axes[j]->GetVelocity(0), s.actuator, s.low, s.high,
           s.spool_target, s.supply_target, s.metered_velocity, s.reference_position});
      }
    }
    telemetry->publish(msg);
  }

 public:
  bool initSim(rclcpp::Node::SharedPtr &node, gazebo::physics::ModelPtr model,
               const hardware_interface::HardwareInfo &info, sdf::ElementPtr) override {
    nh_ = node;
    dtt_mode = info.hardware_parameters.at("drive") == "dtt_hydraulic";
    if (dtt_mode) {
      dtt.relief = std::stod(info.hardware_parameters.at("dtt_relief"));
      if (!(dtt.relief > 0. && dtt.relief <= 1.)) return false;
    }
    if (info.hardware_parameters.at("drive") == "hydraulic" || dtt_mode)
      telemetry = node->create_publisher<Telemetry>("/grain/hydraulics", 5);
    manual = info.hardware_parameters.at("manual") == "1";
    std::istringstream offsets(info.hardware_parameters.at("initial"));
    for (int j=0; j<4; ++j) {
      axes[j] = model->GetJoint(joints[j]);
      if (!axes[j] || !(offsets >> initial[j])) return false;
      if (dtt_mode) {
        lower[j] = initial[j]+axes[j]->LowerLimit(0);
        upper[j] = initial[j]+axes[j]->UpperLimit(0);
      }
    }
    if (manual) {
      heartbeat = node->create_subscription<Commands>(
        "/manual_controller/commands", 1, [this](const Commands &msg) {
          if (msg.data.size() == 4) forwarded = Clock::now();
        });
      input = node->create_subscription<sensor_msgs::msg::Joy>(
        "/grain/levers", rclcpp::SensorDataQoS().keep_last(1),
        [this](const sensor_msgs::msg::Joy &msg) { levers.receive(msg); });
    }
    stop = node->create_subscription<std_msgs::msg::Bool>(
      "/grain/estop", 1, [this](const std_msgs::msg::Bool &msg) {
        if (msg.data) {
          if (manual) levers.stop();
          else halted = true;
        }
      });
    return true;
  }

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
    std::vector<hardware_interface::StateInterface> out;
    for (int j=0; j<4; ++j) {
      out.emplace_back(joints[j], "position", &position[j]);
      out.emplace_back(joints[j], "velocity", &velocity[j]);
    }
    return out;
  }
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
    std::vector<hardware_interface::CommandInterface> out;
    for (int j=0; j<4; ++j) out.emplace_back(joints[j], "velocity", &command[j]);
    return out;
  }

  Result perform_command_mode_switch(const std::vector<std::string>&,
                                     const std::vector<std::string>&) override {
    command.fill(0.);
    hold = position;
    dtt.reset();
    levers.reset();
    return Result::OK;
  }

  Result read(const rclcpp::Time &, const rclcpp::Duration &) override {
    for (int j=0; j<4; ++j) {
      position[j] = axes[j]->Position(0);
      velocity[j] = axes[j]->GetVelocity(0);
    }
    return Result::OK;
  }

  Result write(const rclcpp::Time &time, const rclcpp::Duration &) override {
    const double now = time.seconds();
    if (now < last) {
      command.fill(0.);
      hold.fill(0.);
      fluid = Hydraulics{};
      dtt.reset(true);
      published = -1.;
      levers.reset();
      if (!manual) halted = true;
    }
    const double dt = last < 0 ? 0. : std::max(0., now-last);
    last = now;
    bool blocked = false;
    const auto permit = levers.sample(dt, &blocked);
    blocked |= halted.load();
    if (manual && Clock::now()-forwarded.load() > std::chrono::milliseconds(250))
      blocked = true;
    Angles actual, speed, desired;
    for (int j=0; j<4; ++j) {
      double v = command[j];
      if (blocked || !std::isfinite(v) || (manual && v*permit[j+2] <= 0.)) v = 0.;
      const double q = axes[j]->Position(0);
      if (!telemetry && manual && v == 0.) v = std::clamp(12*(hold[j]-q), -.12, .12);
      else hold[j] = q;
      desired[j] = std::clamp(v, -2.5, 2.5);
      if (telemetry) {
        actual[j] = initial[j]+q;
        speed[j] = axes[j]->GetVelocity(0);
      } else {
        axes[j]->SetParam("fmax", 0, effort[j]);
        axes[j]->SetParam("vel", 0, desired[j]);
      }
    }
    if (telemetry) {
      if (dtt_mode) dtt.step(dt, actual, speed, desired, lower, upper, blocked);
      else fluid.step(dt, actual, speed, desired, blocked);
      const auto &circuits = dtt_mode ? dtt.circuit : fluid.circuit;
      for (int j=0; j<4; ++j) axes[j]->SetForce(0, circuits[j].torque);
      if (now-published >= .02) {
        if (telemetry->get_subscription_count()) report(time);
        published = now;
      }
    }
    return Result::OK;
  }
};
}  // namespace grain
PLUGINLIB_EXPORT_CLASS(grain::ExcavatorSystem, gazebo_ros2_control::GazeboSystemInterface)
