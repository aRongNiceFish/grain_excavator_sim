#include "motion.hpp"
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRTConnect.h>

namespace grain::dig {
namespace ob=ompl::base;
namespace og=ompl::geometric;
namespace {
// Use absolute bucket pitch instead of wrist angle so interpolation also
// preserves the pitch corridor on loaded moves.
Pose decode(const ob::State *state) {
  const auto *p=state->as<ob::RealVectorStateSpace::StateType>()->values;
  return {p[0],p[1],p[2],p[3]-p[1]-p[2]};
}
}  // namespace

Route connect(const lidar::Robot &robot,const Pose &zero,const lidar::Points &cells,
              const Pose &start,const Pose &goal,bool loaded,double timeout) {
  // Only the sensor-facing side of a column may be observable. Reserve a
  // short shadow behind tall returns in the fixed chassis radial direction.
  // These conservative planning proxies do not change the measured OctoMap.
  lidar::Points padded=cells;
  for (const auto &p:cells) {
    const double r=std::hypot(p.x(),p.y());
    if (p.z()<=.8 || r<.1) continue;
    const lidar::Vec step(.20*p.x()/r,.20*p.y()/r,0.);
    for (int i=1;i<=3;++i) padded.push_back(p+i*step);
  }
  const auto scene=lidar::downsample(padded,.10);
  auto space=std::make_shared<ob::RealVectorStateSpace>(4);
  ob::RealVectorBounds bounds(4);
  bounds.low ={std::min(start[0],goal[0])-.40,-1.19,.48,loaded ? rad(37) : -1.95};
  bounds.high={std::max(start[0],goal[0])+.40, .12,2.44,loaded ? rad(57) : 1.35};
  space->setBounds(bounds);
  space->setLongestValidSegmentFraction(.004/space->getMaximumExtent());
  og::SimpleSetup setup(space);
  setup.setStateValidityChecker([&](const ob::State *state) {
    Pose q=decode(state);
    if (q[3]<-2.70 || q[3]>.25 || (loaded && !carry_pose(q))) return false;
    // Do not drag the bucket low through unobserved parts of a pile.
    if (pin(q)[1]<std::min({1.25,pin(start)[1],pin(goal)[1]})-1e-5) return false;
    auto body=robot.at(relative_to(q,zero));
    return lidar::collision(body,scene,false,.16).empty();
  });
  ob::ScopedState<> a(space),b(space);
  for (int j=0;j<4;++j) { a[j]=start[j]; b[j]=goal[j]; }
  a[3]+=start[1]+start[2];
  b[3]+=goal[1]+goal[2];
  setup.setStartAndGoalStates(a,b);
  auto info=setup.getSpaceInformation();
  auto planner=std::make_shared<og::RRTConnect>(info);
  planner->setRange(.28);
  setup.setPlanner(planner);
  setup.setup();
  if (!a.satisfiesBounds() || !b.satisfiesBounds() || !info->isValid(a.get()) ||
      !info->isValid(b.get())) return {};
  // Approximate goal states may place the bucket outside its assigned bin.
  if (setup.solve(timeout)!=ob::PlannerStatus::EXACT_SOLUTION) return {};
  const auto &path=setup.getSolutionPath();
  Route route{start};
  // Only shortcut between existing validated states. No spline smoothing
  // through a corner, since that would change the swept collision volume.
  for (unsigned i=0;i+1<path.getStateCount();) {
    unsigned j=path.getStateCount()-1;
    while (j>i+1 && !info->checkMotion(path.getState(i),path.getState(j))) --j;
    route.push_back(decode(path.getState(j)));
    i=j;
  }
  route.back()=goal;
  return route;
}
}  // namespace grain::dig
