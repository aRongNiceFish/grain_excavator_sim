#include "transfer.hpp"
#include "../cycle.hpp"
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/physics/ContactManager.hh>
#include <gazebo/transport/transport.hh>
#include <gazebo_ros/node.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <std_msgs/msg/float64.hpp>

namespace gazebo {
namespace b=grain::bulk;
class BulkModel final : public ModelPlugin {
  using Scalar=std_msgs::msg::Float64;
  using Publisher=rclcpp::Publisher<Scalar>::SharedPtr;
  gazebo_ros::Node::SharedPtr node;
  Publisher load,capacity,delivered,drag,remaining,air,held,escaped,error;
  Publisher cutting_force,cutting_moment,discharge,impact_energy;
  double released=0.,interval=0.;
  physics::LinkPtr link;
  std::unique_ptr<b::Transfer> sim;
  std::unique_ptr<grain::Plan> plan;
  std::vector<double> initial;
  double original=0.,last=-1.,report_at=-1.;
  transport::NodePtr bus;
  transport::PublisherPtr surface;
  using ContactPoint=geometry_msgs::msg::PointStamped;
  rclcpp::Publisher<ContactPoint>::SharedPtr floor_contact;
  physics::ContactManager *contacts=nullptr;
  std::array<physics::CollisionPtr,5> teeth;
  bool touching=false;
  event::ConnectionPtr connection,contact_connection;

  // Read ODE's contact pairs immediately after narrow-phase detection. A
  // single tick can be shorter than both the joint and load report periods.
  void detect_floor(const common::Time &time) {
    for (unsigned i=0;i<contacts->GetContactCount();++i) {
      const auto *pair=contacts->GetContact(i);
      if (!pair || pair->count<=0) continue;
      auto *a=pair->collision1, *b=pair->collision2;
      if (!a || !b) continue;
      auto tooth=[this](physics::Collision *c) {
        return std::any_of(teeth.begin(),teeth.end(),[c](const auto &t){return t.get()==c;});
      };
      if (!tooth(a)) std::swap(a,b);
      if (!tooth(a) || b->GetScopedName()!="yard::base::floor_collision") continue;
      if (!touching) {
        ContactPoint msg;
        msg.header.frame_id="world";
        msg.header.stamp.sec=time.sec;
        msg.header.stamp.nanosec=time.nsec;
        const auto &p=pair->positions[0];
        msg.point.x=p.X(); msg.point.y=p.Y(); msg.point.z=p.Z();
        floor_contact->publish(msg);
      }
      touching=true;
      return;
    }
    touching=false;
  }

  static ignition::math::Vector3d vector(const b::Vec &v) { return {v.x(),v.y(),v.z()}; }
  static void publish(const Publisher &pub,double value) {
    Scalar msg;
    msg.data=value;
    pub->publish(msg);
  }
  void report(const b::Pose &pin) {
    auto &bed=sim->bed;
    double in_b=0.;
    msgs::PointCloud cloud;
    // Sparse height samples (i,j,h). Header carries grid size and spacing.
    auto point=[&](double x,double y,double z) {
      auto p=cloud.add_points();
      p->set_x(x); p->set_y(y); p->set_z(z);
    };
    point(bed.n,bed.dx,0.);
    for (int k=0;k<bed.n*bed.n;++k) {
      if (bed.h[k]<=0. && initial[k]<=0.) continue;
      if (plan->in_bin(bed.x(k),bed.y(k),.01,plan->yaw))
        in_b+=(bed.h[k]-initial[k])*bed.dx*bed.dx;
      if (bed.h[k]>.0001) point(k%bed.n,k/bed.n,bed.h[k]);
    }
    cloud.mutable_points(0)->set_z(cloud.points_size());
    // Remaining samples are occupied cavity cells and airborne flux packets.
    sim->bucket.occupied([&](b::Vec pos,b::Vec) {
      const b::Vec p=pin*pos;
      point(p.x(),p.y(),p.z());
    });
    for (const auto &parcel:sim->falling) {
      const auto &p=parcel.position;
      point(p.x(),p.y(),p.z());
    }
    surface->Publish(cloud);
    const double rho=bed.material.density;
    publish(load,sim->bucket.volume());
    publish(capacity,sim->bucket.capacity());
    publish(delivered,std::max(0.,in_b));
    publish(drag,sim->drag);
    publish(cutting_force,sim->contact_force.norm());
    publish(cutting_moment,sim->contact_torque.norm());
    publish(discharge,interval>0. ? rho*released/interval : 0.);
    publish(impact_energy,sim->deposited_energy);
    interval=released=0.;
    publish(remaining,bed.volume()*rho);
    publish(air,sim->airborne()*rho);
    publish(held,sim->bucket.volume()*rho);
    publish(escaped,sim->escaped*rho);
    publish(error,(sim->total()-original)*rho);
  }

  void update(double now) {
    if (now<last) Reset();
    if (last<0) last=now;
    if (now-last>=.01-1.e-9) {
      const auto p=link->WorldPose();
      const auto &q=p.Rot();
      b::Pose pose=b::Pose::Identity();
      pose.translation()=b::Vec(p.Pos().X(),p.Pos().Y(),p.Pos().Z());
      pose.linear()=Eigen::Quaterniond(q.W(),q.X(),q.Y(),q.Z()).toRotationMatrix();
      const double dt=std::min(.05,now-last);
      sim->step(pose,dt);
      released+=sim->released;
      interval+=dt;
      last=now;
      if (now>=report_at) { report(pose); report_at=now+.05-1.e-9; }
    }
    // ODE clears external forces each physics tick. Convert pin moment to COM.
    const auto f=vector(sim->force);
    link->AddForce(f);
    link->AddTorque(vector(sim->torque)+(link->WorldPose().Pos()-link->WorldCoGPose().Pos()).Cross(f));
  }
 public:
  void Load(physics::ModelPtr model,sdf::ElementPtr cfg) override {
    node=gazebo_ros::Node::Get(cfg);
    link=model->GetLink("bucket");
    auto parent=model->GetSDF()->GetElement("plugin");
    while (parent && parent->Get<std::string>("name")!="grain_cycle")
      parent=parent->GetNextElement("plugin");
    if (!parent || !link) gzthrow("Missing grain cycle or bucket");
    plan=std::make_unique<grain::Plan>(parent);
    grain::BucketProfile geometry;
    geometry.half_width=parent->Get<double>("inner_half_width");
    std::istringstream coords(parent->Get<std::string>("profile"));
    double x,z;
    while (coords>>x>>z) geometry.outline.emplace_back(x,z);
    b::Material m{cfg->Get<double>("density"),cfg->Get<double>("solid"),
                  cfg->Get<double>("diameter"),cfg->Get<double>("mu_static"),
                  cfg->Get<double>("mu_fast"),cfg->Get<double>("i0"),
                  cfg->Get<double>("bed_damping",0.).first};
    sim=std::make_unique<b::Transfer>(cfg->Get<int>("cells"),cfg->Get<double>("spacing"),m,geometry);
    auto &bed=sim->bed;
    for (auto heap=cfg->GetElement("heap");heap;heap=heap->GetNextElement("heap")) {
      std::istringstream in(heap->Get<std::string>());
      double cx,cy,r,h;
      if (!(in>>cx>>cy>>r>>h) || !(r>0 && h>0)) gzthrow("Invalid bulk heap");
      for (int k=0;k<bed.n*bed.n;++k)
        bed.h[k]=std::max(bed.h[k],std::min(h,m.mu_static*(r-std::hypot(bed.x(k)-cx,bed.y(k)-cy))));
    }
    initial=bed.h;
    original=bed.volume();
    auto topic=[&](const char *name){ return node->create_publisher<Scalar>(name,1); };
    load=topic("/autonomy/bucket_load_m3");
    capacity=topic("/autonomy/bucket_capacity_m3");
    delivered=topic("/autonomy/delivered_m3");
    drag=topic("/bulk/drag_n");
    cutting_force=topic("/bulk/contact_force_n");
    cutting_moment=topic("/bulk/contact_moment_nm");
    discharge=topic("/bulk/discharge_kg_s");
    impact_energy=topic("/bulk/deposited_kinetic_j");
    remaining=topic("/bulk/bed_kg");
    air=topic("/bulk/airborne_kg");
    held=topic("/bulk/held_kg");
    escaped=topic("/bulk/escaped_kg");
    error=topic("/bulk/balance_error_kg");
    floor_contact=node->create_publisher<ContactPoint>("/bulk/tooth_floor_contact",5);
    for (size_t i=0;i<teeth.size();++i) {
      teeth[i]=link->GetCollision("tooth"+std::to_string(i)+"_collision");
      if (!teeth[i]) gzthrow("Missing bucket tooth collision");
    }
    contacts=model->GetWorld()->Physics()->GetContactManager();
    contacts->SetNeverDropContacts(true);
    contact_connection=event::Events::ConnectBeforePhysicsUpdate(
      [this](const common::UpdateInfo &info){ detect_floor(info.simTime); });
    bus.reset(new transport::Node());
    bus->Init(model->GetWorld()->Name());
    surface=bus->Advertise<msgs::PointCloud>("~/bulk/surface",1);
    connection=event::Events::ConnectWorldUpdateBegin(
      [this](const common::UpdateInfo &info){ update(info.simTime.Double()); });
    RCLCPP_INFO(node->get_logger(),"Bulk grid %d x %d, %.3f kg, repose %.2f deg, damping %.2f /s",
                bed.n,bed.n,original*m.density,m.repose_angle_deg(),m.bed_damping);
  }
  void Reset() override {
    touching=false;
    sim->reset(initial);
    interval=released=0.;
    last=report_at=-1.;
  }
};
GZ_REGISTER_MODEL_PLUGIN(BulkModel)
} // namespace gazebo
