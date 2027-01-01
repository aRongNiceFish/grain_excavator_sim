#include "lidar_scene.hpp"
#include <octomap/OcTree.h>
#include <urdf/model.h>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cstring>
#include <stdexcept>

namespace grain::lidar {
namespace {
Transform transform(const urdf::Pose &p) {
  Transform t=Transform::Identity();
  t.translation()=Vec(p.position.x,p.position.y,p.position.z);
  const auto &r=p.rotation;
  t.linear()=Eigen::Quaterniond(r.w,r.x,r.y,r.z).toRotationMatrix();
  return t;
}
octomap::point3d xyz(const Vec &p) { return {float(p.x()),float(p.y()),float(p.z())}; }
}  // namespace

Robot::Robot(const std::string &description) {
  urdf::Model model;
  if (!model.initString(description)) throw std::invalid_argument("invalid robot description");
  for (int i=0;i<5;++i) {
    auto link=model.getLink(links[i]);
    if (!link || link->collision_array.empty()) throw std::invalid_argument("missing link geometry");
    if (i) {
      const auto &j=link->parent_joint;
      if (!j || j->parent_link_name!=links[i-1]) throw std::invalid_argument("invalid joint chain");
      joints[i-1]=transform(j->parent_to_joint_origin_transform);
      axes[i-1]=Vec(j->axis.x,j->axis.y,j->axis.z).normalized();
    }
    for (const auto &c:link->collision_array) {
      auto box=std::dynamic_pointer_cast<urdf::Box>(c->geometry);
      if (!box) throw std::invalid_argument("expected collision box");
      const auto &d=box->dim;
      const auto t=transform(c->origin);
      local.push_back({i,{t.linear(),t.translation(),.5*Vec(d.x,d.y,d.z)}});
    }
  }
  for (int i=0;i<4;++i) {
    auto j=model.getJoint(std::string("lidar_")+sides[i]+"_link_joint");
    if (!j || j->parent_link_name!="swing") throw std::invalid_argument("missing lidar mount");
    sensors[i]=transform(j->parent_to_joint_origin_transform);
  }
}

Assembly Robot::at(const Angles &q) const {
  Assembly body;
  body.frames[0]=Transform::Identity();  // fixed chassis at world origin
  for (int i=0;i<4;++i)
    body.frames[i+1]=body.frames[i]*joints[i]*Eigen::AngleAxisd(q[i],axes[i]);
  body.boxes.reserve(local.size());
  for (const auto &[link,b]:local) {
    const auto &t=body.frames[link];
    body.boxes.push_back({link,{t.linear()*b.axis,t*b.To,b.extent}});
  }
  return body;
}

bool Assembly::contains(const Vec &p, double padding) const {
  // A load carried inside the shell moves with the bucket. Exclude its
  // interior too, without inflating the entire swept volume of the arm.
  const Vec bucket=frames[4].inverse()*p;
  if (std::abs(bucket.y())<.73 && bucket.x()>-1.00 && bucket.x()<.36 &&
      bucket.z()>-.56 && bucket.z()<.06) return true;
  for (const auto &[link,b]:boxes) {
    if (((b.axis.transpose()*(p-b.To)).cwiseAbs().array()<=b.extent.array()+padding).all())
      return true;
  }
  return false;
}

bool unpack(const Cloud &m, Points &points, std::vector<float> *intensities) {
  using Field=sensor_msgs::msg::PointField;
  if (m.is_bigendian || !m.height || m.point_step<12 ||
      size_t(m.width)*m.point_step>m.row_step || size_t(m.height)*m.row_step!=m.data.size())
    return false;
  const std::array<const char*,4> fields{"x","y","z","intensity"};
  std::array<size_t,4> offsets{};
  for (int i=0;i<(intensities ? 4 : 3);++i) {
    auto f=std::find_if(m.fields.begin(),m.fields.end(),[&](const auto &v){
      return v.name==fields[i];});
    if (f==m.fields.end() || f->datatype!=Field::FLOAT32 || f->count!=1 ||
        f->offset>m.point_step-4) return false;
    offsets[i]=f->offset;
  }
  points.clear();
  if (intensities) intensities->clear();
  points.reserve(size_t(m.height)*m.width);
  for (size_t r=0;r<m.height;++r) for (size_t col=0;col<m.width;++col) {
    const auto *data=m.data.data()+r*m.row_step+col*m.point_step;
    Vec p;
    for (int i=0;i<3;++i) {
      float v;
      std::memcpy(&v,data+offsets[i],sizeof(v));
      p[i]=v;
    }
    if (!p.allFinite()) continue;
    points.push_back(p);
    if (intensities) {
      float intensity;
      std::memcpy(&intensity,data+offsets[3],sizeof(intensity));
      intensities->push_back(intensity);
    }
  }
  return true;
}

Cloud pack(const Points &points, const builtin_interfaces::msg::Time &stamp) {
  Cloud m;
  m.header.frame_id="world";
  m.header.stamp=stamp;
  m.height=1;
  m.is_dense=true;
  sensor_msgs::PointCloud2Modifier out(m);
  out.setPointCloud2FieldsByString(1,"xyz");
  out.resize(points.size());
  if (!points.empty()) {
    sensor_msgs::PointCloud2Iterator<float> it(m,"x");
    for (const auto &p:points) {
      it[0]=p.x(); it[1]=p.y(); it[2]=p.z();
      ++it;
    }
  }
  return m;
}

Cloud pack_map(const Map &map, const builtin_interfaces::msg::Time &stamp) {
  Cloud m;
  m.header.frame_id="world";
  m.header.stamp=stamp;
  m.height=1;
  m.is_dense=true;
  sensor_msgs::PointCloud2Modifier out(m);
  out.setPointCloud2Fields(4,
    "x",1,sensor_msgs::msg::PointField::FLOAT32,
    "y",1,sensor_msgs::msg::PointField::FLOAT32,
    "z",1,sensor_msgs::msg::PointField::FLOAT32,
    "intensity",1,sensor_msgs::msg::PointField::FLOAT32);
  out.resize(map.occupied.size());
  octomap::OcTree index(resolution);
  octomap::KeySet material_keys;
  for (const auto &p:map.material) material_keys.insert(index.coordToKey(xyz(p)));
  if (!map.occupied.empty()) {
    sensor_msgs::PointCloud2Iterator<float> point(m,"x");
    for (const auto &p:map.occupied) {
      point[0]=p.x(); point[1]=p.y(); point[2]=p.z();
      point[3]=material_keys.count(index.coordToKey(xyz(p))) ? 1.f : 0.f;
      ++point;
    }
  }
  return m;
}

Points downsample(const Points &points, double step) {
  octomap::OcTree grid(step);
  octomap::KeySet seen;
  Points result;
  for (const auto &p:points)
    if (seen.insert(grid.coordToKey(xyz(p))).second) result.push_back(p);
  return result;
}

Map build_map(const std::array<Scan,4> &scans, bool include_free) {
  // A fresh local map per synchronized batch avoids leaving ghost obstacles
  // behind the moving bucket. Keep each scan's own origin for free-space rays.
  octomap::OcTree tree(resolution);
  octomap::KeySet misses,hits,material_hits;
  for (const auto &scan:scans) {
    octomap::Pointcloud cloud;
    for (auto p:scan.hits) {
      // Keep the plane at z=0 on the lower side of the voxel boundary.
      if (on_floor(p)) p.z()=-.001;
      cloud.push_back(xyz(p));
    }
    for (auto p:scan.material_hits) {
      if (on_floor(p)) p.z()=-.001;
      material_hits.insert(tree.coordToKey(xyz(p)));
    }
    tree.computeDiscreteUpdate(cloud,xyz(scan.origin),misses,hits,-1.);
  }
  for (const auto &key:misses) if (!hits.count(key)) tree.updateNode(key,false,true);
  for (const auto &key:hits) tree.updateNode(key,true,true);
  tree.updateInnerOccupancy();
  Map result;
  for (auto it=tree.begin_leafs();it!=tree.end_leafs();++it) {
    if (tree.isNodeOccupied(*it)) {
      const Vec center(it.getX(),it.getY(),it.getZ());
      result.occupied.push_back(center);
      if (material_hits.count(tree.coordToKey(xyz(center)))) result.material.push_back(center);
    }
    else {
      ++result.free_cells;
      if (include_free) result.free.emplace_back(it.getX(),it.getY(),it.getZ());
    }
  }
  return result;
}

std::string collision(const Assembly &body, const Points &obstacles, bool digging,
                      double margin, const Points &material) {
  for (const auto &[id,b]:body.boxes) {
    if (id==0) continue;
    for (const auto &[other,obj]:body.boxes)
      if (other+1<id && b.overlap(obj))
        return std::string(links[id])+" vs "+links[other];
    const Vec radius=b.axis.cwiseAbs()*b.extent;
    // The known floor is a plane. Voxelizing it would raise it by up to 10 cm.
    if (b.To.z()-radius.z() < -.005) return std::string(links[id])+" vs floor";
    const Vec half=Vec::Constant(.5*resolution+margin);
    for (const auto &p:obstacles) {
      if (((b.To-p).cwiseAbs().array()>(radius+half).array()).any()) continue;
      if (digging && id==4 && std::any_of(material.begin(),material.end(),[&](const Vec &grain) {
            return (grain-p).cwiseAbs().maxCoeff()<.01;
          })) continue;
      if (b.overlap(fcl::OBBd(Eigen::Matrix3d::Identity(),p,half)))
        return std::string(links[id])+" vs voxel "+std::to_string(p.x())+","+
               std::to_string(p.y())+","+std::to_string(p.z());
    }
  }
  return {};
}

std::string check_path(const Robot &robot, const Points &obstacles, bool digging,
                       const std::vector<Waypoint> &path, double from,
                       const Points &material) {
  for (size_t i=1;i<path.size();++i) {
    const auto &a=path[i-1], &b=path[i];
    if (b.time<from) continue;
    const double dt=b.time-a.time;
    if (!(dt>0.)) return "invalid segment time";
    // Bound angular change on the cubic Hermite interpolation used by JTC.
    double travel=0.;
    for (int j=0;j<4;++j)
      travel+=1.5*std::abs(b.q[j]-a.q[j])+dt*(std::abs(a.v[j])+std::abs(b.v[j]));
    const int steps=std::max(1,int(std::ceil(travel/.012)));
    for (int k=0;k<=steps;++k) {
      const double u=double(k)/steps;
      if (a.time+u*dt<from) continue;
      Angles q;
      for (int j=0;j<4;++j)
        q[j]=a.q[j]+u*u*(3.-2.*u)*(b.q[j]-a.q[j])+
             dt*u*(1.-u)*((1.-u)*a.v[j]-u*b.v[j]);
      auto hit=collision(robot.at(q),obstacles,digging,0.,material);
      if (!hit.empty()) return hit;
    }
  }
  return {};
}
}  // namespace grain::lidar
