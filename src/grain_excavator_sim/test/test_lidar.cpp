#include "lidar_scene.hpp"
#include "motion.hpp"
#include "bucket.hpp"
#include <gtest/gtest.h>
#include <fstream>
#include <cstring>
#include <sstream>

namespace grain::lidar {
static Robot model() {
  std::ifstream file(TEST_URDF);
  std::ostringstream s;
  s << file.rdbuf();
  return Robot(s.str());
}

TEST(Lidar, MovingSensorAndBucketMatchAssembly) {
  const Robot robot=model();
  const auto zero=robot.at({});
  const auto body=robot.at({M_PI_2,0.,0.,0.});
  const auto sensor=body.frames[1]*robot.sensors[0];
  EXPECT_TRUE(sensor.translation().isApprox(Vec(-.82,1.14,2.42),1e-6));
  EXPECT_TRUE(body.frames[4].translation().isApprox(Vec(0.,5.56,1.70),1e-6));
  const Vec tooth=body.frames[4]*Vec(-.88,0.,-.536);
  EXPECT_TRUE(body.contains(tooth,.055));
  EXPECT_FALSE(zero.contains(tooth,.055));
  EXPECT_TRUE(body.contains(body.frames[4]*Vec(-.35,0.,-.25),.055));
  EXPECT_FALSE(body.contains(body.frames[4]*Vec(-1.3,0.,-.25),.055));
  EXPECT_TRUE(body.contains(Vec(0.,.83,.34),.055));
  EXPECT_TRUE(body.contains(Vec(-.69,.48,1.73),.055));
}

TEST(Lidar, FourOriginsAndHitsOverrideFreeRays) {
  std::array<Scan,4> scans{};
  for (int i=0;i<4;++i) {
    scans[i].origin=Vec(.05,i+.05,.05);
    scans[i].hits.emplace_back(1.05,i+.05,.05);
  }
  scans[2].hits.emplace_back(.55,2.05,.05);
  scans[2].material_hits.emplace_back(.55,2.05,.05);
  auto map=build_map(scans,true);
  EXPECT_EQ(map.occupied.size(),5u);
  EXPECT_EQ(map.free.size(),map.free_cells);
  EXPECT_EQ(map.free.size(),39u);
  ASSERT_EQ(map.material.size(),1u);
  const auto encoded=pack_map(map,builtin_interfaces::msg::Time());
  Points decoded;
  std::vector<float> labels;
  ASSERT_TRUE(unpack(encoded,decoded,&labels));
  ASSERT_EQ(labels.size(),decoded.size());
  EXPECT_EQ(std::count(labels.begin(),labels.end(),1.f),1);
  for (const Vec &p:map.free) for (const Vec &v:map.occupied)
    EXPECT_GT((p-v).norm(),.09);
  scans[2].hits.pop_back();
  EXPECT_EQ(build_map(scans).occupied.size(),4u);
}

TEST(Lidar, CloudValidationAndVoxelFilter) {
  auto msg=pack({{.01,.02,.03},{.02,.01,.01},{-.01,.01,.02},{NAN,0.,0.}},builtin_interfaces::msg::Time());
  EXPECT_EQ(msg.header.frame_id,"world");
  Points points;
  ASSERT_TRUE(unpack(msg,points));
  ASSERT_EQ(points.size(),3u);
  EXPECT_EQ(downsample(points,.05).size(),2u);
  msg.fields[0].offset=msg.point_step;
  EXPECT_FALSE(unpack(msg,points));
  msg.fields[0].offset=0;
  msg.data.pop_back();
  EXPECT_FALSE(unpack(msg,points));
}

TEST(Lidar, YardPlaneAndLowObstaclesRemainDistinct) {
  const Vec floor(1.,0.,.004), low(2.,0.,.01);
  EXPECT_TRUE(on_floor(floor));
  EXPECT_TRUE(on_floor(Vec(1.,0.,-.004)));
  EXPECT_FALSE(on_floor(low));
  std::array<Scan,4> scans{};
  for (auto &scan:scans) scan.origin=Vec(0.,0.,2.);
  scans[0].hits={floor,low};
  const auto map=build_map(scans);
  ASSERT_EQ(map.occupied.size(),2u);
  for (const auto &p:map.occupied)
    EXPECT_NEAR(p.z(),p.x()<1.5 ? -.05 : .05,1e-6);
  // A scanner can see only the yard. The layer must clear on this frame.
  Points points{floor};
  ASSERT_TRUE(unpack(pack({},builtin_interfaces::msg::Time()),points));
  EXPECT_TRUE(points.empty());
}

TEST(Lidar, RenderedIntensityMatchesFiniteReturnsOnly) {
  auto msg=pack({{1,2,3},{NAN,0,1},{4,5,6}},builtin_interfaces::msg::Time());
  Points points;
  std::vector<float> intensity;
  EXPECT_FALSE(unpack(msg,points,&intensity));
  // pack() pads the XYZ layout to 16 bytes. Use the padding for intensity.
  ASSERT_EQ(msg.point_step,16u);
  auto field=msg.fields.front();
  field.name="intensity";
  field.offset=12;
  msg.fields.push_back(field);
  const float values[]={65535.f,17.f,0.f};
  for (size_t i=0;i<3;++i)
    std::memcpy(msg.data.data()+i*msg.point_step+field.offset,&values[i],sizeof(float));
  ASSERT_TRUE(unpack(msg,points,&intensity));
  EXPECT_EQ(intensity,(std::vector<float>{65535.f,0.f}));
  ASSERT_EQ(points.size(),2u);
  EXPECT_EQ(points.back(),Vec(4,5,6));
}

TEST(Lidar, CheckTrajectoryInteriorAndRemainingSegment) {
  const auto robot=model();
  const Angles start{-.5}, finish{.5};
  const Points obstacle{robot.at({}).frames[4]*Vec(-.1,0.,-.54)};
  EXPECT_TRUE(collision(robot.at(start),obstacle,false).empty());
  EXPECT_TRUE(collision(robot.at(finish),obstacle,false).empty());
  const std::vector<Waypoint> path{{start,{},0.},{finish,{},2.}};
  EXPECT_TRUE(check_path(robot,{},false,path).empty());
  EXPECT_FALSE(check_path(robot,obstacle,false,path).empty());
  EXPECT_TRUE(check_path(robot,obstacle,true,path,0.,obstacle).empty());
  EXPECT_FALSE(check_path(robot,obstacle,false,path,0.,obstacle).empty());
  EXPECT_TRUE(check_path(robot,obstacle,false,path,1.9).empty());
}

TEST(Lidar, BucketMaterialExceptionIsLocal) {
  Assembly body;
  // Material identity, rather than a fixed world-height cutoff, controls
  // whether the bucket can contact this elevated grain voxel.
  Vec pile(4.15,.05,.85);
  body.boxes.push_back({4,{Eigen::Matrix3d::Identity(),pile,Vec::Constant(.1)}});
  EXPECT_FALSE(collision(body,{pile},true).empty());
  EXPECT_TRUE(collision(body,{pile},true,0.,{pile}).empty());
  EXPECT_FALSE(collision(body,{pile},false).empty());
  body.boxes.front().link=3;
  EXPECT_FALSE(collision(body,{pile},true).empty());
  EXPECT_FALSE(collision(body,{pile},true,0.,{pile}).empty());
  body.boxes.push_back({1,body.boxes.front().bounds});
  EXPECT_EQ(collision(body,{},true),"arm vs swing");
  body.boxes.pop_back();
  body.boxes.front().bounds.To.z()=.05;
  EXPECT_EQ(collision(body,{},true),"arm vs floor");
}
}  // namespace grain::lidar

namespace grain::dig {
TEST(Decision, TouchdownMatchesOnlyFiveToothBoxesAtEndOfCut) {
  const auto robot=lidar::model();
  const auto zero=ik(5.56,1.70,-9.,0.);
  const double depth=.12-tooth_drop(rad(-9))+.0015;
  const Cut cut{0.,5.72,3.94,.12,.12-.9*depth,.005,depth,true,true};
  const auto body=robot.at(relative_to(cut.scrape(cut.tooth_at(depth)),zero));
  int touching=0;
  for (const auto &[id,box]:body.boxes) {
    if (id!=4) continue;
    const double gap=box.To.z()-(box.axis.cwiseAbs()*box.extent).z();
    if (gap<=0.) {
      EXPECT_NEAR(gap,-.0015,1e-5);
      ++touching;
    }
  }
  EXPECT_EQ(touching,5);
  EXPECT_TRUE(lidar::collision(body,{},true).empty());
  // Physical contact permission never disables deep floor or wall checks.
  const auto low=robot.at(relative_to(cut.scrape(.01),zero));
  EXPECT_EQ(lidar::collision(low,{},true),"bucket vs floor");
  const lidar::Points wall{body.frames[4]*lidar::Vec(-.8,0.,-.54)};
  EXPECT_FALSE(lidar::collision(body,wall,true).empty());
}

TEST(Decision, FloorPullClearsHeelAndRejectsObstaclesInsideTheStroke) {
  const auto robot=lidar::model();
  const auto zero=ik(5.56,1.70,-9.,0.);
  const Cut cut{0.,5.72,3.94,.12,.036,.005,.096,true,true};
  const auto contact=cut.sample(.6,.084,2.6,true).q;
  const auto trim=FloorMotion::plan(cut,contact,true);
  const auto pull=FloorMotion::plan(cut,trim.sample(1.,1.).q,false);
  Profile path;
  for (const auto &motion:{trim,pull}) {
    const double dt=motion.seconds(1.);
    const double start=path.empty() ? 0. : path.back().time;
    for(int i=path.empty() ? 0 : 1;i<=30;++i) {
      const double u=i/30.;
      auto s=motion.sample(u,dt);
      s.q=relative_to(s.q,zero);
      path.push_back({s.q,s.velocity,start+u*dt});
      const auto body=robot.at(s.q);
      for (const auto &[id,box]:body.boxes) {
        if (id!=4) continue;
        const double gap=box.To.z()-(box.axis.cwiseAbs()*box.extent).z();
        // Only the five tooth boxes may be within the floor tolerance.
        if (gap<.005) EXPECT_NEAR(box.extent.y(),.105/2.,1e-6);
      }
    }
  }
  ASSERT_TRUE(lidar::check_path(robot,{},true,path).empty());
  const auto mid=robot.at(path[45].q);
  const lidar::Points block{mid.frames[4]*lidar::Vec(-.865,0.,-.536)};
  EXPECT_FALSE(lidar::check_path(robot,block,true,path).empty());
}

TEST(Decision, BlockedOpenBucketFallsBackBeforeDispatch) {
  const auto robot=lidar::model();
  const auto zero=ik(5.56,1.70,-9.,0.);
  // First cut and occupancy return from the stalled ship_bulk run.
  const Cut far{0.,6.20,3.94,.401,.113,.02,.32,true};
  const lidar::Points cells{{5.95,.35,.75}};
  const auto open=robot.at(relative_to(far.start(1.70),zero));
  EXPECT_FALSE(lidar::collision(open,cells,false).empty());
  const double z=far.tooth_at(far.depth_max);
  for (const auto &q:{far.insert(z),far.scrape(z),far.curl(z)})
    ASSERT_TRUE(lidar::collision(robot.at(relative_to(q,zero)),cells,true).empty());
  EXPECT_TRUE(cut_collision(far,robot,zero,{},{}).empty());
  // Material contact is only legal after the free-space approach.
  EXPECT_EQ(cut_collision(far,robot,zero,cells,cells).find("pre_dig bucket"),0u);
  Terrain map;
  for (int i=0;i<Terrain::nx*Terrain::ny;++i)
    map.add(Terrain::x(i),Terrain::y(i),.401);
  LoadHistory loads;
  loads.capacity=.5844;
  const auto selected=map.select(.32,0,[&](const Cut &c) {
    return curl_clearance(c,.005) && cut_collision(c,robot,zero,cells,cells).empty();
  },loads,.9,true,true);
  ASSERT_TRUE(selected);
  EXPECT_LT(selected->entry_radius(),far.entry_radius());
  EXPECT_GT(selected->entry-selected->end,1.46);
  EXPECT_TRUE(cut_collision(*selected,robot,zero,cells,cells).empty());
}

TEST(Motion, ToppraFlowAccelerationAndCorners) {
  Route route{ik(4.25,2.15,47,0),ik(4.25,2.15,47,1.5),ik(4.82,1.32,47,1.5)};
  auto p=retime(route,.1,.42);
  ASSERT_GT(p.size(),3u);
  EXPECT_EQ(p.front().v,Pose{});
  EXPECT_EQ(p.back().v,Pose{});
  bool corner=false;
  for (size_t i=1;i<p.size();++i) {
    const auto &a=p[i-1],&b=p[i];
    const double dt=b.time-a.time;
    ASSERT_GT(dt,0.);
    EXPECT_TRUE(carry_pose(b.q));
    EXPECT_LE(flow_scale(b.q,b.v),.850001);
    EXPECT_LE(std::abs(b.v[0]),.85*.42+1e-6);
    if (std::abs(b.q[0]-1.5)<1e-8 && b.v==Pose{}) corner=true;
    const Pose limits{.85,1.,1.25,1.6};
    for (int j=0;j<4;++j) {
      EXPECT_NEAR(b.q[j]-a.q[j],dt*(a.v[j]+b.v[j])*.5,1e-7);
      EXPECT_LE(std::abs(b.v[j]-a.v[j])/dt,limits[j]+1e-5);
    }
  }
  EXPECT_TRUE(corner);
  auto hold=retime({route.front(),route.front()},2.,.42);
  EXPECT_DOUBLE_EQ(hold.back().time,2.);
  EXPECT_THROW(retime(route,1.,0.),std::domain_error);
}

TEST(Motion, LoadedDetourAndBlockedEndpoint) {
  const auto robot=lidar::model();
  auto zero=ik(5.56,1.70,-9.,0.);
  auto a=ik(4.25,2.15,47,-.52), b=ik(4.25,2.15,47,.52);
  auto mid=ik(4.25,2.15,47,0.);
  const auto point=[&](Pose q)->lidar::Vec {
    return robot.at(relative_to(q,zero)).frames[4]*lidar::Vec(-.1,0.,-.54);
  };
  const lidar::Points cells{point(mid)};
  const auto verify=[&](const Route &route) {
    auto p=retime(route,.1,.8);
    for (auto &w:p) {
      EXPECT_TRUE(carry_pose(w.q));
      w.q=relative_to(w.q,zero);
    }
    return lidar::check_path(robot,cells,false,p);
  };
  ASSERT_FALSE(verify({a,b}).empty());
  auto route=connect(robot,zero,cells,a,b,true,1.);
  ASSERT_GT(route.size(),2u);
  EXPECT_EQ(route.front(),a);
  EXPECT_EQ(route.back(),b);
  EXPECT_TRUE(verify(route).empty());
  EXPECT_TRUE(connect(robot,zero,{point(b)},a,b,true,.1).empty());
  EXPECT_TRUE(connect(robot,zero,{},a,zero,true,.1).empty());
}

TEST(Decision, LoadProfileAndCuttableVolume) {
  BucketProfile bucket{{{-.3,0},{.3,0},{.3,-.5},{-.7,-.5}},.68};
  EXPECT_TRUE(bucket.contains(0.,0.,-.35));
  EXPECT_FALSE(bucket.contains(-.6,0.,-.1));
  EXPECT_FALSE(bucket.contains(0.,.7,-.3));
  Terrain t;
  t.add(4.,0.,.31);
  t.add(4.1,.2,.19);
  t.add(4.,.8,.4);
  t.add(5.2,.2,.4);
  Cut c{0,5.3,4.,.31,.2};
  EXPECT_NEAR(t.available(c,.20),.0011,1e-9);
  EXPECT_DOUBLE_EQ(t.available(c,.4),0.);
  LoadHistory loads;
  EXPECT_DOUBLE_EQ(loads.estimate(1.),loads.capacity);
  const auto score=loads.merit(c,.2);
  loads.observe(c,.2,0.);
  EXPECT_LT(loads.merit(c,.2),score);
  Cut other=c;
  other.yaw=.04;
  EXPECT_GT(loads.merit(other,.2),loads.merit(c,.2));
  loads.observe(other,.2,.09);
  EXPECT_FALSE(loads.poor.has_value());
}
}  // namespace grain::dig
