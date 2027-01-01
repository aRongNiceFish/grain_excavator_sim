#include "lidar_scene.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <deque>

namespace grain::lidar {
using State=sensor_msgs::msg::JointState;
using Publisher=rclcpp::Publisher<Cloud>::SharedPtr;
using Stamp=builtin_interfaces::msg::Time;

class Fusion : public rclcpp::Node {
  const Robot robot{declare_parameter<std::string>("robot_description")};
  struct Sample { double t; Angles q; };
  std::deque<Sample> history;
  std::array<Cloud::ConstSharedPtr,4> pending{};
  rclcpp::Subscription<State>::SharedPtr joints;
  std::array<rclcpp::Subscription<Cloud>::SharedPtr,4> sources;
  Publisher merged, filtered, occupied, free_space;
  Publisher ground, objects, above_voxels;
  std::array<Publisher,4> side_clouds, side_objects;
  static double seconds(const Stamp &stamp) { return rclcpp::Time(stamp).seconds(); }

  void joint_state(const State &m) {
    Sample sample{seconds(m.header.stamp),{}};
    for (int j=0;j<4;++j) {
      const auto name=std::string(links[j+1])+"_joint";
      const size_t i=std::find(m.name.begin(),m.name.end(),name)-m.name.begin();
      if (i>=m.name.size() || i>=m.position.size() || !std::isfinite(m.position[i])) return;
      sample.q[j]=m.position[i];
    }
    if (!history.empty() && sample.t<=history.back().t) {
      if (sample.t==history.back().t) return;
      history.clear();
      pending={};
    }
    history.push_back(sample);
    while (history.front().t<sample.t-1.) history.pop_front();
    fuse();
  }

  bool interpolate(double t, Angles &q) const {
    auto b=std::lower_bound(history.begin(),history.end(),t,
                            [](const Sample &s,double time){return s.t<time;});
    if (b==history.end()) return false;
    if (b->t==t) { q=b->q; return true; }
    if (b==history.begin()) return false;
    auto a=std::prev(b);
    if (b->t-a->t>.08) return false;
    double u=(t-a->t)/(b->t-a->t);
    for (int j=0;j<4;++j) q[j]=a->q[j]+u*(b->q[j]-a->q[j]);
    return true;
  }

  // Visualization only. Never remove the yard plane from the planner's
  // observations or from the free-space rays used by OctoMap.
  void display_layers(const std::array<Scan,4> &scans, const Points &clean,
                      const Points &cells, const Stamp &stamp) {
    Points layer;
    auto publish=[&](const Publisher &pub,const Points &points,auto keep) {
      if (!pub->get_subscription_count()) return;
      layer.clear();
      std::copy_if(points.begin(),points.end(),std::back_inserter(layer),keep);
      pub->publish(pack(layer,stamp));
    };
    const auto above=[](const Vec &p){return !on_floor(p);};
    publish(ground,clean,on_floor);
    publish(objects,clean,above);
    for (int i=0;i<4;++i) publish(side_objects[i],scans[i].hits,above);
    // Floor voxel centers are at -resolution/2, not z=0.
    publish(above_voxels,cells,[](const Vec &p){return p.z()>0.;});
  }

  void fuse() {
    if (history.size()<2) return;
    double t0=std::numeric_limits<double>::infinity(), t1=-1.;
    Stamp stamp;
    for (auto &m:pending) {
      if (!m) return;
      const double t=seconds(m->header.stamp);
      t0=std::min(t,t0);
      if (t>t1) { t1=t; stamp=m->header.stamp; }
    }
    if (t1-t0>.04 || history.back().t<t1) return;
    auto batch=pending;
    pending={};
    std::array<Scan,4> scans;
    std::array<size_t,5> offsets{};
    Points raw, environment, points;
    std::vector<float> intensities;
    for (int i=0;i<4;++i) {
      Angles q;
      const auto &m=*batch[i];
      if (!interpolate(seconds(m.header.stamp),q) || !unpack(m,points,&intensities)) return;
      const auto body=robot.at(q);
      const Transform sensor=body.frames[1]*robot.sensors[i];
      scans[i].origin=sensor.translation();
      for (size_t j=0;j<points.size();++j) {
        const auto &local=points[j];
        if (local.squaredNorm()<.01 || local.squaredNorm()>=11.99*11.99) continue;
        Vec p=sensor*local;
        raw.push_back(p);
        // world.py reserves this simulated intensity for the machine's
        // visible meshes, including cylinders outside the collision boxes.
        if (intensities[j]==65535.f || body.contains(p,.055)) continue;
        // The simulator labels carried grain and airborne discharge
        // separately. Preserve their raw returns and physical occlusion,
        // but do not turn the moving stream into a stationary obstacle.
        if (std::abs(intensities[j]-1001.f)<.5f) continue;
        // Half a depth texel at 120 degrees / 2048 px is about 0.85 mrad.
        // Suppress far-plane quantization on this known level yard only.
        if (std::abs(p.z())<.001*local.norm()) p.z()=0.;
        environment.push_back(p);
        scans[i].hits.push_back(p);
        if (std::abs(intensities[j]-1000.f)<.5f) scans[i].material_hits.push_back(p);
      }
      if (scans[i].hits.empty()) return;
      offsets[i+1]=raw.size();
    }
    auto map=build_map(scans,free_space->get_subscription_count()>0);
    if (merged->get_subscription_count()) merged->publish(pack(raw,stamp));
    for (int i=0;i<4;++i) if (side_clouds[i]->get_subscription_count())
      side_clouds[i]->publish(pack(Points(raw.begin()+offsets[i],raw.begin()+offsets[i+1]),stamp));
    occupied->publish(pack_map(map,stamp));
    auto clean=downsample(environment,.05);
    filtered->publish(pack(clean,stamp));
    display_layers(scans,clean,map.occupied,stamp);
    if (!map.free.empty()) free_space->publish(pack(map.free,stamp));
    RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),3000,
        "4 lidars, %zu hits, %zu self, %zu fused, %zu occupied (%zu material) / %zu free cells",
        raw.size(),raw.size()-environment.size(),clean.size(),map.occupied.size(),map.material.size(),map.free_cells);
  }

 public:
  Fusion():Node("lidar_fusion") {
    auto qos=rclcpp::SensorDataQoS().keep_last(2);
    joints=create_subscription<State>("/joint_states",rclcpp::SensorDataQoS().keep_last(100),
      [this](const State &m){joint_state(m);});
    for (int i=0;i<4;++i) {
      sources[i]=create_subscription<Cloud>(std::string("/grain/lidar/")+sides[i],qos,
        [this,i](Cloud::ConstSharedPtr m){
          if (m->header.frame_id!=std::string("lidar_")+sides[i]+"_link") return;
          pending[i]=std::move(m);
          fuse();
        });
    }
    merged=create_publisher<Cloud>("/autonomy/fused_raw",qos);
    filtered=create_publisher<Cloud>("/grain/site_points",qos);
    free_space=create_publisher<Cloud>("/autonomy/free_voxels",qos);
    ground=create_publisher<Cloud>("/autonomy/ground_points",qos);
    objects=create_publisher<Cloud>("/autonomy/non_ground_points",qos);
    above_voxels=create_publisher<Cloud>("/autonomy/above_ground_voxels",qos);
    for (int i=0;i<4;++i) {
      side_clouds[i]=create_publisher<Cloud>(std::string("/autonomy/lidar_points/")+sides[i],qos);
      side_objects[i]=create_publisher<Cloud>(std::string("/autonomy/non_ground_points/")+sides[i],qos);
    }
    occupied=create_publisher<Cloud>("/autonomy/occupied_voxels",rclcpp::QoS(1).transient_local());
  }
};
}  // namespace grain::lidar

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<grain::lidar::Fusion>());
  rclcpp::shutdown();
}
