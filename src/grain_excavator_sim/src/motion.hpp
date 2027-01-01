#pragma once
#include "excavation.hpp"
#include "lidar_scene.hpp"

namespace grain::dig {
// Public motion API uses absolute pin angles, like ik() and the hydraulics.
using Route=std::vector<Pose>;
using Profile=std::vector<lidar::Waypoint>;
inline Pose relative_to(Pose q,const Pose &zero) {
  for (int j=0;j<4;++j) q[j]-=zero[j];
  return q;
}
// The open bucket reaches beyond the entry point. Keep one voxel of
// clearance for changing views of the pile until contact is permitted.
inline std::string cut_collision(const Cut &cut,const lidar::Robot &robot,const Pose &zero,
                                 const lidar::Points &obstacles,const lidar::Points &materials) {
  const auto start=robot.at(relative_to(cut.start(1.70),zero));
  auto hit=lidar::collision(start,obstacles,false,cut.progressive ? lidar::resolution : 0.);
  if (!hit.empty()) return "pre_dig "+hit;
  const double z=cut.tooth_at(cut.depth_max);
  for (const auto &q:{cut.insert(z),cut.scrape(z),cut.curl(z)}) {
    hit=lidar::collision(robot.at(relative_to(q,zero)),obstacles,true,0.,materials);
    if (!hit.empty()) return "contact "+hit;
  }
  return {};
}
inline bool carry_pose(const Pose &q) {
  const double pitch=q[1]+q[2]+q[3];
  return pitch>=rad(37) && pitch<=rad(57) && pin(q)[1]>=1.10;
}
Route connect(const lidar::Robot &robot,const Pose &zero,const lidar::Points &cells,
              const Pose &start,const Pose &goal,bool loaded,double timeout);
Profile retime(const Route &route,double minimum,double swing_limit);
}  // namespace grain::dig
