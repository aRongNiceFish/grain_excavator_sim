#pragma once

#include <array>
#include <string>
#include <vector>
#include <fcl/math/bv/OBB.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

namespace grain::lidar {
using Angles = std::array<double,4>;
using Vec = Eigen::Vector3d;
using Transform = Eigen::Isometry3d;
using Cloud = sensor_msgs::msg::PointCloud2;
using Points = std::vector<Vec>;
constexpr double resolution = .10;
// The simulated yard is level at world z=0. Match the tolerance used when
// placing floor hits below the OctoMap voxel boundary.
inline bool on_floor(const Vec &p) { return std::abs(p.z())<.005; }
constexpr std::array<const char*,4> sides{"front","left","rear","right"};
constexpr std::array<const char*,5> links{"base_link","swing","boom","arm","bucket"};

struct Box {
  int link;
  fcl::OBBd bounds;
};
using Boxes = std::vector<Box>;
struct Assembly {
  std::array<Transform,5> frames;
  Boxes boxes;
  bool contains(const Vec &point, double padding) const;
};

// All inputs are relative ROS angles. The joint origins in the generated
// URDF already include the initial pin angles in the Gazebo model.
class Robot {
  std::array<Transform,4> joints;
  std::array<Vec,4> axes;
  Boxes local;
 public:
  std::array<Transform,4> sensors;
  explicit Robot(const std::string &urdf);
  Assembly at(const Angles &relative) const;
};

bool unpack(const Cloud &cloud, Points &points, std::vector<float> *intensities=nullptr);
Cloud pack(const Points &points, const builtin_interfaces::msg::Time &stamp);
struct Scan {
  Vec origin;
  Points hits;
  Points material_hits;
};
struct Map {
  Points occupied, free;
  Points material;
  size_t free_cells{};
};
Map build_map(const std::array<Scan,4> &scans, bool include_free=false);
Points downsample(const Points &points, double step);
Cloud pack_map(const Map &map, const builtin_interfaces::msg::Time &stamp);

// Check non-neighbouring links and occupied voxels along a trajectory.
// During contact work, only the bucket may intersect labeled material voxels.
std::string collision(const Assembly &body, const Points &obstacles, bool digging,
                      double margin=0., const Points &material={});
struct Waypoint {
  Angles q{}, v{};
  double time{};
};
std::string check_path(const Robot &robot, const Points &obstacles, bool digging,
                       const std::vector<Waypoint> &path, double from=0.,
                       const Points &material={});
}  // namespace grain::lidar
