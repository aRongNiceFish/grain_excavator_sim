#include "cycle.hpp"
#include "bucket.hpp"
#include "manual.hpp"
#include <gazebo/transport/transport.hh>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <gazebo/common/Plugin.hh>
#include <gazebo/common/Events.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_ros/node.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/bool.hpp>
#include <atomic>
#include <std_msgs/msg/int32_multi_array.hpp>
#include <std_msgs/msg/int32.hpp>

namespace gazebo {
class GrainCycle : public ModelPlugin {
  using State = sensor_msgs::msg::JointState;
  using Text = std_msgs::msg::String;
  using Counts = std_msgs::msg::Int32MultiArray;
  physics::WorldPtr world;
  std::array<physics::JointPtr, 4> axes;
  std::vector<physics::ModelPtr> kernels;
  std::unique_ptr<grain::Plan> plan;
  gazebo_ros::Node::SharedPtr node;
  rclcpp::Publisher<State>::SharedPtr states;
  rclcpp::Publisher<Text>::SharedPtr stage;
  rclcpp::Publisher<Counts>::SharedPtr counts;
  using BasePose = geometry_msgs::msg::PoseStamped;
  physics::LinkPtr chassis;
  physics::LinkPtr swing, bucket;
  grain::BucketProfile section;
  double grain_volume=0.;
  using Volume=std_msgs::msg::Float64;
  rclcpp::Publisher<Volume>::SharedPtr bucket_load, delivered;
  ignition::math::Pose3d optical;
  std::unique_ptr<tf2_ros::TransformBroadcaster> camera_tf;
  transport::NodePtr bus;
  transport::PublisherPtr drive;
  grain::Levers levers;
  grain::Angles hold{};
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr controls;
  rclcpp::Publisher<BasePose>::SharedPtr base_pose;
  using Velocities = std_msgs::msg::Float64MultiArray;
  bool controlled = false, continuum = false;
  std::atomic<int> autonomous_cycle{0};
  rclcpp::Subscription<std_msgs::msg::Int32>::SharedPtr cycle_sub;
  std::atomic<double> elapsed{-1.};
  rclcpp::Publisher<Velocities>::SharedPtr manual_commands;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr progress;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr halt;
  double tick = 0, last_drive = -1;
  double start = 0, last = -1;
  std::string previous;
  event::ConnectionPtr connection;

 public:
  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override {
    node = gazebo_ros::Node::Get(sdf);
    world = model->GetWorld();
    plan = std::make_unique<grain::Plan>(sdf);
    for (int j=0; j<4; ++j) {
      axes[j] = model->GetJoint(grain::joints[j]);
      if (!axes[j]) throw std::runtime_error("Missing excavator joint");
    }
    for (int i=0; i<plan->count; ++i) {
      auto kernel = world->ModelByName("grain_"+std::to_string(i));
      if (!kernel) throw std::runtime_error("Missing grain model");
      kernels.push_back(kernel);
    }
    controlled = sdf->Get<bool>("controlled", false).first;
    if (controlled) {
      camera_tf = std::make_unique<tf2_ros::TransformBroadcaster>(node);
      halt = node->create_subscription<std_msgs::msg::Bool>(
        "/grain/estop", 1, [this](const std_msgs::msg::Bool &msg) {
          if (msg.data) levers.stop();
        });
    } else {
      states = node->create_publisher<State>("/joint_states", 10);
    }
    continuum=sdf->Get<bool>("continuum",false).first;
    if (sdf->Get<bool>("autonomy", false).first) {
      bucket=model->GetLink("bucket");
      section.half_width=sdf->Get<double>("inner_half_width");
      std::istringstream coords(sdf->Get<std::string>("profile"));
      double x,z;
      while (coords>>x>>z) section.outline.emplace_back(x,z);
      grain_volume=4.*M_PI/3.*std::pow(sdf->Get<double>("grain_radius"),3);
      if (!bucket || section.outline.size()<3 || !(grain_volume>0.))
        throw std::runtime_error("invalid bucket measurement geometry");
      if (!continuum) {
        bucket_load=node->create_publisher<Volume>("/autonomy/bucket_load_m3",1);
        delivered=node->create_publisher<Volume>("/autonomy/delivered_m3",1);
      }
      cycle_sub = node->create_subscription<std_msgs::msg::Int32>(
        "/autonomy/cycle", 1, [this](const std_msgs::msg::Int32 &msg) {
          autonomous_cycle = msg.data;
        });
    } else {
      stage = node->create_publisher<Text>("/grain/phase", 10);
    }
    counts = node->create_publisher<Counts>("/grain/counts", 10);
    swing = model->GetLink("swing");
    auto link = swing->GetSDF();
    if (!controlled && link->HasElement("sensor")) {
      auto sensor = link->GetElement("sensor");
      if (sensor->Get<std::string>("name") == "cab_camera") {
        // Gazebo looks down +X. ROS optical coordinates use +Z forward, +Y down.
        optical = sensor->Get<ignition::math::Pose3d>("pose") *
          ignition::math::Pose3d(0, 0, 0, -M_PI_2, 0, -M_PI_2);
        camera_tf = std::make_unique<tf2_ros::TransformBroadcaster>(node);
      }
    }
    if (sdf->Get<bool>("manual", false).first) {
      if (controlled)
        manual_commands = node->create_publisher<Velocities>("/manual_controller/commands", 1);
      chassis = model->GetLink("chassis");
      if (!chassis) throw std::runtime_error("Manual mode requires a chassis");
      bus.reset(new transport::Node());
      bus->Init(world->Name());
      drive = bus->Advertise<msgs::Twist>("~/excavator/cmd_vel_twist", 1);
      base_pose = node->create_publisher<BasePose>("/grain/base_pose", 1);
      controls = node->create_subscription<sensor_msgs::msg::Joy>(
        "/grain/levers", rclcpp::SensorDataQoS().keep_last(1),
        [this](const sensor_msgs::msg::Joy &msg) { levers.receive(msg); });
    } else if (controlled && !cycle_sub) {
      progress = node->create_subscription<std_msgs::msg::Float64>(
        "/grain/trajectory_time", 1, [this](const std_msgs::msg::Float64 &msg) {
          elapsed = msg.data;
        });
    }
    Reset();
    connection = event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo& info) { update(info.simTime); });
  }

  void Reset() override {
    start = world->SimTime().Double();
    previous.clear();
    last = last_drive = -1;
    tick = 0;
    levers.reset();
    hold.fill(0.);
  }

  grain::Target manual(double t) {
    const auto input = levers.sample(t-tick);
    tick = t;
    if (t-last_drive >= .02) {
      // Gazebo Classic derives left = v + yaw * separation / (2 * efficiency).
      msgs::Twist twist;
      msgs::Set(twist.mutable_linear(), ignition::math::Vector3d::Zero);
      msgs::Set(twist.mutable_angular(), ignition::math::Vector3d::Zero);
      twist.mutable_linear()->set_x((input[0]+input[1])*.5);
      twist.mutable_angular()->set_z((input[0]-input[1])*.7/1.66);
      drive->Publish(twist);
      last_drive = t;
    }
    grain::Angles v{input[2]*.80, input[3]*.32, input[4]*.52, input[5]*.85};
    if (manual_commands && last_drive == t) {
      Velocities msg;
      msg.data.assign(v.begin(), v.end());
      manual_commands->publish(msg);
    }
    return {0, "manual", {}, v};
  }

  void update(const common::Time& stamp) {
    const double t = stamp.Double() - start;
    if (t < 0) { Reset(); return; }
    const double clock = controlled ? elapsed.load() : t;
    auto target = cycle_sub ? grain::Target{autonomous_cycle.load(), "autonomy", {}, {}} :
                  chassis ? manual(t) : plan->sample(std::max(0., clock));
    if (!cycle_sub && !chassis && clock < 0.) target.phase = clock == -1. ? "waiting" : "stopped";
    grain::Angles q;
    for (int j=0; j<4; ++j) {
      q[j] = axes[j]->Position(0);
      if (controlled) continue;
      axes[j]->SetParam("fmax", 0, grain::effort[j]);
      double velocity = target.velocity[j];
      if (!chassis) {
        velocity = grain::motor(target, j, q[j]);
      } else if (velocity != 0.) {
        hold[j] = q[j];
      } else {
        // Resist gravity without accumulating a position demand against a stop.
        velocity = std::clamp(12.*(hold[j]-q[j]), -.12, .12);
      }
      axes[j]->SetParam("vel", 0, velocity);
    }
    if (t-last < .05 && (cycle_sub || target.phase == previous)) return;
    last = t;
    State state;
    state.header.stamp.sec = stamp.sec;
    state.header.stamp.nanosec = stamp.nsec;
    for (int j=0; j<4; ++j) {
      state.name.push_back(grain::joints[j]);
      state.position.push_back(q[j]);
      state.velocity.push_back(axes[j]->GetVelocity(0));
    }
    if (states) states->publish(state);
    if (camera_tf) {
      const auto p = controlled ? (chassis ? chassis->WorldPose() : ignition::math::Pose3d::Zero)
                                : swing->WorldPose() * optical;
      geometry_msgs::msg::TransformStamped tf;
      tf.header = state.header;
      tf.header.frame_id = "world";
      tf.child_frame_id = controlled ? "base_link" : "cab_camera_optical_frame";
      tf.transform.translation.x = p.Pos().X();
      tf.transform.translation.y = p.Pos().Y();
      tf.transform.translation.z = p.Pos().Z();
      tf.transform.rotation.x = p.Rot().X();
      tf.transform.rotation.y = p.Rot().Y();
      tf.transform.rotation.z = p.Rot().Z();
      tf.transform.rotation.w = p.Rot().W();
      camera_tf->sendTransform(tf);
    }
    if (chassis) {
      BasePose pose;
      pose.header = state.header;
      pose.header.frame_id = "world";
      const auto p = chassis->WorldPose();
      pose.pose.position.x = p.Pos().X();
      pose.pose.position.y = p.Pos().Y();
      pose.pose.position.z = p.Pos().Z();
      pose.pose.orientation.x = p.Rot().X();
      pose.pose.orientation.y = p.Rot().Y();
      pose.pose.orientation.z = p.Rot().Z();
      pose.pose.orientation.w = p.Rot().W();
      base_pose->publish(pose);
    }
    if (continuum && cycle_sub) return; // BulkModel publishes volume feedback.
    int a=0, b=0, loaded=0, deposited=0;
    const auto inverse=bucket ? bucket->WorldPose().Inverse() : ignition::math::Pose3d::Zero;
    for (const auto& model : kernels) {
      const auto p = model->WorldPose().Pos();
      const bool in_b=plan->in_bin(p.X(),p.Y(),p.Z(),plan->yaw);
      if (bucket) {
        const auto local=inverse.Pos()+inverse.Rot().RotateVector(p);
        if (section.contains(local.X(),local.Y(),local.Z())) {
          ++loaded;
        } else if (in_b) ++deposited;
      }
      a += plan->in_bin(p.X(), p.Y(), p.Z(), 0);
      b += in_b;
    }
    Counts msg;
    msg.data = {target.cycle, a, b, plan->count-a-b};
    counts->publish(msg);
    if (cycle_sub) {
      Volume v;
      v.data=loaded*grain_volume;
      bucket_load->publish(v);
      v.data=deposited*grain_volume;
      delivered->publish(v);
      return;
    }
    Text phase;
    phase.data = target.phase;
    stage->publish(phase);
    if (target.phase != previous) {
      if (chassis) {
        RCLCPP_INFO(node->get_logger(), "Manual drive ready on /grain/levers");
      } else {
        RCLCPP_INFO(node->get_logger(), "cycle %d/%d  %-10s A=%d B=%d other=%d",
          target.cycle, plan->cycles, target.phase.c_str(), a, b, plan->count-a-b);
      }
      previous = target.phase;
    }
  }
};
GZ_REGISTER_MODEL_PLUGIN(GrainCycle)
}  // namespace gazebo
