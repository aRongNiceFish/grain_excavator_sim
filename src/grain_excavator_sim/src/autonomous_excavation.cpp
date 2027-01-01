#include "excavation.hpp"
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <control_msgs/msg/dynamic_joint_state.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_msgs/msg/string.hpp>
#include "motion.hpp"
#include <future>
#include <limits>
#include <deque>

namespace grain::dig {
using namespace std::chrono_literals;
using Action=control_msgs::action::FollowJointTrajectory;
using Handle=rclcpp_action::ClientGoalHandle<Action>;
using Cloud=sensor_msgs::msg::PointCloud2;
using State=sensor_msgs::msg::JointState;
using Oil=control_msgs::msg::DynamicJointState;
using Point=geometry_msgs::msg::PointStamped;
using Text=std_msgs::msg::String;
using Cycle=std_msgs::msg::Int32;
using Stop=std_msgs::msg::Bool;
const std::array<std::string,4> names{"swing_joint","boom_joint","arm_joint","bucket_joint"};

class Excavation : public rclcpp::Node {
  const int cycles=declare_parameter<int>("cycles",2);
  const int max_retries=declare_parameter<int>("max_retries",2);
  const int max_replans=declare_parameter<int>("max_replans",2);
  const double planning_seconds=declare_parameter("planning_seconds",1.0);
  const double scale=declare_parameter("time_scale",1.);
  const double dump_height=declare_parameter("dump_height",1.32);
  const double dump=declare_parameter("dump_yaw",M_PI_2);
  const double relief=declare_parameter("relief_pa",zx::P_RELIEF);
  const double swing_limit=DttHydraulics::swing_speed_limit(relief/zx::P_RELIEF);
  const double stall_seconds=declare_parameter("stall_seconds",.3);
  const bool deep=declare_parameter("deep_scoop",false);
  const double scoop_stop_seconds=declare_parameter("scoop_stop_seconds",.06);
  const double scoop_full_fraction=declare_parameter("scoop_full_fraction",1.);
  const double scoop_relief_fraction=declare_parameter("scoop_relief_fraction",1.);
  const double max_depth=declare_parameter("max_depth",.35);
  const double minimum_scan_coverage=declare_parameter("minimum_scan_coverage",.80);
  const bool adaptive=declare_parameter("pm_esc",true) && !deep;
  const bool progressive=declare_parameter("progressive_scoop",false);
  const bool floor_contact=declare_parameter("floor_contact",false) && deep && progressive;
  const double initial_fraction=declare_parameter("seek_initial_fraction",.90);
  SeekConfig seek_config() {
    SeekConfig c;
    c.lambda=declare_parameter("seek_lambda",c.lambda);
    c.kp=declare_parameter("seek_kp",c.kp);
    c.gain=declare_parameter("seek_gain",c.gain);
    c.step_max=declare_parameter("seek_step_max",c.step_max);
    c.dither=declare_parameter("seek_dither",c.dither);
    c.dither_period=declare_parameter("seek_dither_period",c.dither_period);
    return c;
  }
  const SeekConfig config=seek_config();
  PowerSeeker seeker{config};
  Cut cut{};
  using Volume=std_msgs::msg::Float64;
  LoadHistory loads;
  const double grain_radius=declare_parameter("grain_radius",.07);
  const double transfer_goal=declare_parameter("transfer_goal_m3",0.);
  double cavity_capacity=0.;
  double planned_volume=0.,held=0.,held_at=-1.,delivered=0.,delivered_at=-1.;
  rclcpp::Publisher<Volume>::SharedPtr available_volume,expected_load;
  rclcpp::Subscription<Volume>::SharedPtr load_sub,capacity_sub,delivered_sub;
  double last_plan=0.;
  size_t generation=0;
  bool pending=false;
  const lidar::Robot robot{declare_parameter<std::string>("robot_description")};
  lidar::Points obstacles;
  // Oblique views can hide the far side of the mound. Gather complementary
  // views as the house clears A, never reusing points from before a cut.
  std::deque<std::pair<double,Terrain>> survey;
  std::vector<lidar::Waypoint> path;
  double map_at=-1., path_start=-1.;
  Pose speed{};
  int replans=0;
  double blocked_at=-1.;
  bool replanning=false;
  std::future<Route> search;
  lidar::Points trigger_cells;
  rclcpp::Publisher<Text>::SharedPtr planner_status;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr trajectory;
  bool free_motion() const {
    return phase=="clear" || phase=="pre_dig" || phase=="swing" ||
           phase=="approach" || phase=="return" || phase=="raise";
  }
  bool loaded() const { return phase=="swing" || phase=="approach"; }
  void planning_status(const std::string &status) {
    Text msg;
    msg.data=phase+" "+status;
    planner_status->publish(msg);
    RCLCPP_INFO(get_logger(),"%s",msg.data.c_str());
  }
  rclcpp::Subscription<Cloud>::SharedPtr occupancy;
  rclcpp::Publisher<Text>::SharedPtr collision_status;
  Pose zero{}, current{};
  lidar::Points materials;
  double joints_at=-1., oil_at=-1., scan_after=-1., deadline=-1.;
  double move_started=-1., move_duration=0.;
  int completed=0, retries=0;
  bool terminal=false, contact=false, recovering=false;
  bool stopping_scoop=false;
  bool resume_floor=false;
  double touchdown_load=0.,touchdown_radius=0.;
  double cancelled_at=-1.;
  ScoopStop scoop_stop;
  std::string phase="waiting";
  std::array<Stall,4> stalls{};
  struct Move { std::string name; Pose target; double seconds; bool cutting=false; };
  std::vector<Move> moves;
  size_t next=0;
  rclcpp_action::Client<Action>::SharedPtr client;
  Handle::SharedPtr active;
  rclcpp::Subscription<State>::SharedPtr joints;
  rclcpp::Subscription<Oil>::SharedPtr oil;
  rclcpp::Subscription<Cloud>::SharedPtr points;
  rclcpp::Subscription<Stop>::SharedPtr stop;
  rclcpp::Subscription<Point>::SharedPtr floor_sub;
  rclcpp::Publisher<Text>::SharedPtr phases;
  rclcpp::Publisher<Cycle>::SharedPtr rounds;
  rclcpp::Publisher<Cloud>::SharedPtr maps;
  rclcpp::Publisher<Point>::SharedPtr targets;
  rclcpp::TimerBase::SharedPtr timer;

  int cycle_index() const {
    return phase=="done" ? std::max(1,completed) : std::min(cycles,completed+1);
  }
  void publish_state() {
    Text text; text.data=phase; phases->publish(text);
    Cycle n; n.data=cycle_index(); rounds->publish(n);
  }
  void set_phase(const std::string &value) {
    phase=value;
    publish_state();
    RCLCPP_INFO(get_logger(),"cycle %d/%d %s, completed=%d retry=%d",
                cycle_index(),cycles,phase.c_str(),completed,retries);
  }
  void cancel_active() {
    if (!active) return;
    try { client->async_cancel_goal(active); }
    catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // A replaced goal may already have reached a terminal state.
      active.reset();
      halt("cannot confirm active trajectory cancellation");
    }
  }
  void halt(const char *reason) {
    if (terminal) return;
    terminal=true;
    RCLCPP_ERROR(get_logger(),"stopped: %s",reason);
    set_phase("stopped");
    planning_status(reason);
    if (!recovering) cancel_active();
  }

  void joint_state(const State &m) {
    Pose pose;
    for (int j=0;j<4;++j) {
      size_t i=std::find(m.name.begin(),m.name.end(),names[j])-m.name.begin();
      if (i>=m.name.size() || i>=m.position.size() || !std::isfinite(m.position[i])) return;
      pose[j]=m.position[i]+zero[j];
      speed[j]=i<m.velocity.size() && std::isfinite(m.velocity[i]) ? m.velocity[i] : 0.;
    }
    current=pose;
    joints_at=rclcpp::Time(m.header.stamp).seconds();
  }

  bool floor_motion() const { return phase=="floor_trim" || phase=="floor_pull"; }
  bool digging() const { return deep && (phase=="insert" || phase=="scoop" || floor_motion()); }
  bool load_fresh() const {
    return cavity_capacity>0. && held_at>=0. && std::abs(now().seconds()-held_at)<.20;
  }
  void stop_cut(const std::string &reason,bool for_floor=false) {
    stopping_scoop=true;
    resume_floor=for_floor;
    cancelled_at=-1.;
    planning_status((for_floor ? "pause for floor trim: " : "stop cutting: ")+reason);
    RCLCPP_INFO(get_logger(),"cut stop held=%.4f capacity=%.4f m3",held,cavity_capacity);
    deadline=now().seconds()+8.;
    if (!pending) cancel_active();
  }

  void hydraulics(const Oil &m) {
    if (terminal || m.interface_values.size()!=m.joint_names.size()) return;
    const double stamp=rclcpp::Time(m.header.stamp).seconds();
    if (stamp<=oil_at || std::abs(now().seconds()-stamp)>.35) return;
    double arm_power=0.;
    bool blocked=false;
    Pose inlets{};
    for (int j=0;j<4;++j) {
      auto it=std::find(m.joint_names.begin(),m.joint_names.end(),names[j]);
      if (it==m.joint_names.end()) return;
      const auto &row=m.interface_values[it-m.joint_names.begin()];
      auto read=[&row](const char *field) {
        auto pos=std::find(row.interface_names.begin(),row.interface_names.end(),field);
        size_t k=pos-row.interface_names.begin();
        return pos!=row.interface_names.end() && k<row.values.size() ?
          row.values[k] : std::numeric_limits<double>::quiet_NaN();
      };
      const double a=read("pressure_a_pa"), b=read("pressure_b_pa");
      const double ref=read("reference_rad_s"), actual=read("actual_rad_s");
      const double torque=read("actuator_nm"), lo=read("min_torque_nm"), hi=read("max_torque_nm");
      if (!std::isfinite(a+b+ref+actual+torque+lo+hi)) return;
      if (j==2) arm_power=PowerSeeker::arm_power(torque,actual);
      if (digging() && j>0) {
        const double spool=read("spool"), target=read("spool_target");
        if (!std::isfinite(spool+target)) return;
        inlets[j]=ScoopStop::inlet(spool,target,a,b);
      }
      if (!active || recovering || replanning || stamp<move_started) continue;
      // Ignore planned braking. If a cut is still active after the endpoint,
      // require a fresh continuous stall during settling before cancelling.
      if (stamp>move_started+move_duration-.35) {
        if (!contact) continue;
        if (stamp<=move_started+move_duration) {
          stalls[j]={};
          continue;
        }
      }
      bool loaded=Stall::loaded(ref,actual,torque,lo,hi,std::max(a,b),relief);
      if (stalls[j].update(stamp,loaded,stall_seconds)) blocked=true;
    }
    oil_at=stamp;
    if (stopping_scoop) {
      // A full bucket or sustained relief during braking overrides touchdown.
      if (resume_floor && (ScoopStop::full(held,cavity_capacity,scoop_full_fraction) ||
          scoop_stop.relief_joint(stamp,inlets,relief*scoop_relief_fraction,scoop_stop_seconds))) {
        resume_floor=false;
        planning_status("stop cutting: load or pressure limit during touchdown");
      }
      return;
    }
    if (digging() && (active || pending) && !recovering && stamp>=move_started) {
      if (!load_fresh()) return halt("bucket volume feedback stale");
      if (ScoopStop::full(held,cavity_capacity,scoop_full_fraction))
        return stop_cut(scoop_full_fraction==1. ? "bucket full" : "fill target reached");
      const int j=scoop_stop.relief_joint(stamp,inlets,relief*scoop_relief_fraction,scoop_stop_seconds);
      if (j) return stop_cut(names[j]+" relief threshold "+std::to_string(inlets[j]/1.e6)+" MPa");
    }
    if (blocked) {
      if (!contact) return halt("stall outside digging segment");
      recovering=true;
      RCLCPP_WARN(get_logger(),"DTT stall in %s, cancelling before retreat",phase.c_str());
      if (adaptive) seeker.on_stall();
      if (!pending) cancel_active();
      deadline=now().seconds()+8.;
      return;
    }
    // Pair the actuator measurement with a recent measured pose. Never
    // regress against the goal: the DTT actuator can lag or stall.
    if (!adaptive || phase!="scoop" || !active || recovering || stamp<move_started ||
        std::abs(stamp-joints_at)>.05 || stamp>move_started+move_duration-.25) return;
    const double measured=cut.depth_of(current);
    if (!fresh()) return halt("joint or hydraulic data stale");
    const double depth=seeker.update(stamp,arm_power,measured);
    const double t=now().seconds();
    if (pending || t-last_plan<config.period-1e-9 || t>=move_started+move_duration-.25) return;
    try {
      send_drag(t,depth);
      if (terminal) return;
      RCLCPP_INFO(get_logger(),
        "PM-ESC power=%.1f W measured=%.4f nominal=%.4f command=%.4f gradient=%.3f updates=%d",
        arm_power,measured,seeker.depth(),depth,seeker.gradient(),seeker.updates());
    } catch (const std::exception &e) {
      halt(e.what());
    }
  }

  bool map_fresh() const {
    return map_at>=0. && now().seconds()-map_at<.9 && map_at<=now().seconds()+.2;
  }

  Pose relative() const {
    Pose q;
    for (int j=0;j<4;++j) q[j]=current[j]-zero[j];
    return q;
  }

  bool cutting_area() const {
    return contact || phase=="lift" || phase=="retreat";
  }

  bool report_collision(const std::string &hit) {
    Text msg;
    msg.data=hit.empty() ? "clear" : "blocked "+phase+" "+hit;
    collision_status->publish(msg);
    if (hit.empty()) return false;
    halt(msg.data.c_str());
    return true;
  }

  void update_map(const Cloud &m) {
    if (terminal || m.header.frame_id!="world") return;
    const double t=rclcpp::Time(m.header.stamp).seconds();
    if (t<=map_at || t>now().seconds()+.2 || now().seconds()-t>.9) return;
    lidar::Points cells;
    std::vector<float> labels;
    if (!lidar::unpack(m,cells,&labels) || cells.empty() || labels.size()!=cells.size()) return;
    obstacles.clear();
    materials.clear();
    // The floor is checked analytically. Keep all other observed surfaces.
    for (size_t i=0;i<cells.size();++i) {
      const auto &p=cells[i];
      if (p.z()>0. && p.squaredNorm()<100.) {
        obstacles.push_back(p);
        if (labels[i]>.5f) materials.push_back(p);
      }
    }
    map_at=t;
    if (!fresh()) return;
    auto hit=lidar::collision(robot.at(relative()),obstacles,cutting_area(),0.,materials);
    if (!hit.empty()) { report_collision(hit); return; }
    if (loaded() && !carry_pose(current)) { report_collision("carry pose lost"); return; }
    if (replanning) return;
    if (active || pending) {
      hit=lidar::check_path(robot,obstacles,cutting_area(),path,
                            now().seconds()-path_start,materials);
      if (!hit.empty()) { obstructed(hit); return; }
    }
    report_collision({});
    try { try_plan(); } catch (const std::exception &e) { halt(e.what()); }
  }

  // A local surface for selecting cuts, separate from the 3D obstacle map.
  void scan(const Cloud &m) {
    if (terminal || m.header.frame_id!="world" ||
        (phase!="clear" && phase!="return" && phase!="scan")) return;
    double stamp=rclcpp::Time(m.header.stamp).seconds();
    if (now().seconds()-stamp>.75 || stamp>now().seconds()+.2) return;
    Terrain terrain;
    lidar::Points cloud;
    if (!lidar::unpack(m,cloud)) return;
    for (const auto &p:cloud) terrain.add(p.x(),p.y(),p.z());
    survey.emplace_back(stamp,terrain);
    while (stamp-survey.front().first>3.5 || survey.size()>12) survey.pop_front();
    try { try_plan(); } catch (const std::exception &e) { halt(e.what()); }
  }

  // DDS can deliver the two topics in either order. A new target needs
  // terrain and occupancy from exactly the same set of four scans.
  void try_plan() {
    if (terminal || scan_after<0 || survey.empty() || !map_fresh() ||
        map_at<scan_after || survey.back().first!=map_at) return;
    Terrain terrain=survey.back().second;
    for (auto it=survey.rbegin();it!=survey.rend();++it)
      for (size_t i=0;i<terrain.bins.size();++i)
        if (!terrain.bins[i].samples) terrain.bins[i]=it->second.bins[i];
    if (terrain.observed()<terrain.bins.size()*minimum_scan_coverage) {
      RCLCPP_WARN(get_logger(),"insufficient scan coverage: %zu cells",terrain.observed());
      return;
    }
    scan_after=-1.;
    Cloud map;
    map.header.stamp=rclcpp::Time(int64_t(std::llround(map_at*1e9)));
    map.header.frame_id="world";
    sensor_msgs::PointCloud2Modifier out(map);
    out.setPointCloud2FieldsByString(1,"xyz");
    out.resize(terrain.observed());
    sensor_msgs::PointCloud2Iterator<float> point(map,"x");
    for (int i=0;i<Terrain::nx*Terrain::ny;++i) {
      if (!terrain.bins[i].samples) continue;
      point[0]=Terrain::x(i); point[1]=Terrain::y(i); point[2]=terrain.bins[i].height;
      ++point;
    }
    maps->publish(map);
    RCLCPP_INFO(get_logger(),"scan %zu cells, A surface integral %.3f m3",
                terrain.observed(),terrain.volume());
    const size_t occupied=std::count_if(terrain.bins.begin(),terrain.bins.end(),
      [](const Terrain::Bin &b){return b.height>.05;});
    RCLCPP_INFO(get_logger(),"height map contains %zu elevated cells",occupied);
    if (transfer_goal>0.) {
      if (delivered_at<0 || now().seconds()-delivered_at>.35) return halt("delivery feedback stale");
      if (delivered>=transfer_goal) return finish("transfer goal reached");
    }
    if (completed>=cycles) return finish("cycle limit");
    if (deep) {
      if (!load_fresh()) return halt("bucket volume feedback stale");
      loads.capacity=cavity_capacity*scoop_full_fraction;
    }
    std::string rejected;
    auto selected=terrain.select(max_depth,retries,[this,&rejected](const Cut &candidate){
      if (!curl_clearance(candidate,grain_radius)) return false;
      const auto hit=cut_collision(candidate,robot,zero,obstacles,materials);
      if (hit.empty()) return true;
      if (rejected.empty()) rejected=hit;
      return false;
    },loads,(deep || adaptive) ? initial_fraction : .5,progressive,deep,floor_contact);
    if (!selected) {
      if (!rejected.empty()) { report_collision("no collision-free cut: "+rejected); return; }
      if (retries) return halt("no shallower cut available");
      return finish("no supported cut in reach");
    }
    cut=*selected;
    if (deep) {
      cut.tooth_z=cut.tooth_at(cut.initial_depth(initial_fraction));
    } else if (adaptive) {
      if (retries) cut.depth_max=std::min(cut.depth_max,seeker.ceiling());
      cut.tooth_z=cut.tooth_at(std::max(cut.depth_min,initial_fraction*cut.depth_max));
      seeker.begin(cut);
      cut.tooth_z=cut.tooth_at(seeker.depth());
    }
    const auto &c=cut;
    planned_volume=terrain.swept(c,c.surface-c.tooth_z,deep);
    if (deep) RCLCPP_INFO(get_logger(),"deep cut %.3f to %.3f m, full target %.4f m3",
                          c.surface-c.tooth_z,c.depth_max,loads.capacity);
    Volume v;
    v.data=planned_volume;
    available_volume->publish(v);
    v.data=loads.estimate(planned_volume);
    expected_load->publish(v);
    RCLCPP_INFO(get_logger(),"cut %.2f m, available %.4f m3, expected %.4f m3",
                c.entry-c.end,planned_volume,v.data);
    Point goal; goal.header=map.header;
    const double radius=c.entry_radius();
    goal.point.x=radius*std::cos(c.yaw);
    goal.point.y=radius*std::sin(c.yaw);
    goal.point.z=c.tooth_z;
    targets->publish(goal);
    RCLCPP_INFO(get_logger(),"tooth target (%.3f, %.3f, %.3f), surface %.3f",
                goal.point.x,goal.point.y,goal.point.z,c.surface);
    const double slower=1.+.3*retries;
    moves={{"pre_dig",c.start(1.70),2.2},
           {"insert",c.insert(),2.0*slower,true},
           {"scoop",deep ? c.scrape(c.tooth_at(c.depth_max)) : c.scrape(),2.6*slower,true},
           {"curl",deep ? c.curl(c.tooth_at(c.depth_max)) : c.curl(),1.4*slower,true},
           {"lift",ik(4.25,2.15,47,c.yaw),1.8},
           {"swing",ik(4.25,2.15,47,dump),std::max(3.,2.5*std::abs(dump-c.yaw))},
           {"approach",ik(4.82,dump_height,47,dump),1.2},
           {"dump",ik(4.82,dump_height,-97,dump),3.1},
           {"settle",ik(4.82,dump_height,-97,dump),1.},
           {"raise",ik(4.25,2.15,-9,dump),2.},
           {"return",park(),std::max(2.,2.5*std::abs(dump-park()[0]))}};
    next=0;
    dispatch();
  }

  Pose park() const { return ik(4.25,2.15,-9,std::copysign(.68,dump)); }
  void finish(const char *reason) {
    terminal=true;
    RCLCPP_INFO(get_logger(),"task ended: %s",reason);
    set_phase("done");
    planning_status(reason);
  }
  bool fresh() {
    double t=now().seconds();
    return oil_at>=0 && joints_at>=0 && std::abs(t-joints_at)<.35 && std::abs(t-oil_at)<.35;
  }

  void obstructed(const std::string &hit) {
    if (terminal) return;
    if (!free_motion() || recovering || replans>=max_replans) {
      report_collision(hit);
      return;
    }
    ++replans;
    replanning=true;
    blocked_at=map_at;
    trigger_cells=obstacles;
    deadline=now().seconds()+planning_seconds+5.;
    planning_status("replan "+std::to_string(replans)+" because "+hit);
    Text msg;
    msg.data="blocked "+phase+" "+hit;
    collision_status->publish(msg);
    if (!pending) cancel_active();
  }

  // Never solve in a ROS subscription callback. Wait for confirmed cancellation
  // and near-zero joint speed before sampling from a fresh measured start.
  void resume_free_motion() {
    if (active || pending || map_at<=blocked_at) return;
    const auto &move=moves.at(next-1);
    if (!search.valid()) {
      for (double v:speed) if (std::abs(v)>.08) return;
      auto cells=std::move(trigger_cells);
      cells.insert(cells.end(),obstacles.begin(),obstacles.end());
      planning_status("RRTConnect searching");
      search=std::async(std::launch::async,connect,std::cref(robot),zero,
                        std::move(cells),current,move.target,loaded(),planning_seconds);
      return;
    }
    if (search.wait_for(0ms)!=std::future_status::ready) return;
    auto route=search.get();
    replanning=false;
    if (route.size()<2) { report_collision("RRTConnect no exact path"); return; }
    // Bind the first edge to the latest feedback and check the whole
    // time-parameterized route against the newest occupancy before sending.
    route.front()=current;
    planning_status("RRTConnect solution edges="+std::to_string(route.size()-1));
    execute_route(route,move.seconds*scale);
  }

  void continue_after_stop() {
    if (cancelled_at<0. || joints_at<=cancelled_at || oil_at<=cancelled_at) return;
    if (!load_fresh()) return halt("bucket volume feedback stale");
    for (double v:speed) if (!std::isfinite(v) || std::abs(v)>.08) return;
    // Replace the remainder, including a queued scoop on early touchdown
    // or a queued floor pull when a load limit interrupts the trim.
    while (next<moves.size() && (moves[next].name=="scoop" || moves[next].name=="floor_pull")) ++next;
    if (next>=moves.size() || moves[next].name!="curl")
      return halt("scoop stop has no following curl motion");
    stopping_scoop=false;
    if (resume_floor) {
      resume_floor=false;
      touchdown_load=held;
      touchdown_radius=tip(current)[0];
      const double remaining=touchdown_radius-cut.end_radius();
      if (remaining>FloorMotion::min_pull && !ScoopStop::full(held,cavity_capacity,scoop_full_fraction)) {
        RCLCPP_INFO(get_logger(),"touchdown pitch %.2f deg, remaining %.3f m, held %.4f m3",
                    pitch_deg(current),remaining,held);
        moves.insert(moves.begin()+next,{{"floor_trim",{},.8,true},
                                         {"floor_pull",{},std::max(.85,remaining*1.8),true}});
        return dispatch();
      }
      planning_status("stop cutting: full or no floor stroke remaining");
    }
    moves[next].target=cut.curl_from(current);
    RCLCPP_INFO(get_logger(),"closing bucket from measured scoop stop pose");
    dispatch();
  }

  void result(const Handle::WrappedResult &reply) {
    active.reset();
    path.clear();
    if (terminal) return;
    if (stopping_scoop) {
      if (reply.code!=rclcpp_action::ResultCode::CANCELED &&
          (reply.code!=rclcpp_action::ResultCode::SUCCEEDED || !reply.result ||
           reply.result->error_code!=Action::Result::SUCCESSFUL))
        return halt("scoop stop did not complete cleanly");
      // The action has stopped, but the loaded hydraulic joints can still
      // move. Do not give JTC a new trajectory starting at a stale pose.
      cancelled_at=now().seconds();
      return;
    }
    if (replanning) {
      if (reply.code!=rclcpp_action::ResultCode::CANCELED)
        return halt("unconfirmed replan cancellation");
      planning_status("action cancelled, waiting for fresh map and low joint speeds");
      return;
    }
    if (recovering) {
      recovering=false;
      if (reply.code!=rclcpp_action::ResultCode::CANCELED)
        return halt("unconfirmed stall cancellation");
      if (++retries>max_retries) return halt("retry limit reached");
      // First unload vertically at the current slew angle, then move clear.
      const double a=current[1]+current[2];
      const double r=pin(current)[0];
      moves={{"retreat",ik(r,1.75,(a+current[3])*180./M_PI,current[0]),2.5},
             {"clear",park(),2.5}};
      next=0;
      return dispatch();
    } else if (reply.code!=rclcpp_action::ResultCode::SUCCEEDED ||
               !reply.result || reply.result->error_code!=Action::Result::SUCCESSFUL) {
      return halt("trajectory rejected, cancelled or aborted");
    }
    if (deep && phase=="scoop")
      planning_status("stop cutting: stroke limit");
    if (floor_motion()) {
      RCLCPP_INFO(get_logger(),"%s measured pitch %.2f deg, pulled %.3f m, held %.4f m3 (gain %+.4f m3)",
                  phase.c_str(),pitch_deg(current),touchdown_radius-tip(current)[0],held,held-touchdown_load);
      if (phase=="floor_pull") {
        planning_status("stop cutting: floor stroke limit");
        moves.at(next).target=cut.curl_from(current);
      }
    }
    if (phase=="lift" && held_at>=move_started && now().seconds()-held_at<.35) {
      loads.observe(cut,planned_volume,held);
      RCLCPP_INFO(get_logger(),"lifted %.4f m3, recovery estimate %.3f",held,loads.recovery);
    }
    if (next==moves.size()) {
      if (phase=="return") { ++completed; retries=0; }
      set_phase("scan");
      scan_after=now().seconds()+.15;
      deadline=scan_after+4.;
    } else dispatch();
  }

  void dispatch() {
    if (terminal || !fresh()) return halt("joint or hydraulic data stale");
    const auto &move=moves.at(next++);
    replans=0;
    if (move.name=="clear" || move.name=="return") survey.clear();
    set_phase(move.name);
    contact=move.cutting;
    stalls={};
    if (digging()) {
      if (!load_fresh()) return halt("bucket volume feedback stale");
      if (phase=="insert") scoop_stop={};
    }
    if (free_motion()) return execute_route({current,move.target},move.seconds*scale);
    move_started=now().seconds();
    if (floor_motion()) {
      const auto motion=FloorMotion::plan(cut,current,phase=="floor_trim");
      const auto target=motion.sample(1.,1.).q;
      const double minimum=duration(current,target,move.seconds*scale,swing_limit);
      move_duration=motion.seconds(retime({current,target},minimum,swing_limit).back().time);
      deadline=move_started+move_duration+8.;
      planning_status("pitch_deg="+std::to_string(motion.pitch)+" seconds="+std::to_string(move_duration));
      Action::Goal goal;
      const int count=std::max(8,int(std::ceil(move_duration/.08)));
      for (int i=1;i<=count;++i) {
        const double u=double(i)/count;
        const auto p=motion.sample(u,move_duration);
        add_point(goal,p.q,p.velocity,u*move_duration);
      }
      return send(goal);
    }
    move_duration=duration(current,move.target,move.seconds*scale,swing_limit);
    // Contact trajectories keep their original geometric law and feedback
    // clock. TOPPRA supplies an additional time floor for the endpoint move.
    move_duration=retime({current,move.target},move_duration,swing_limit).back().time;
    const bool drag=(deep || adaptive || cut.progressive) && phase=="scoop";
    if (drag) move_duration=cut.drag_duration(move_duration,deep);
    deadline=move_started+move_duration+8.;
    planning_status(std::string(drag ? (deep ? "deep scoop" : adaptive ? "PM-ESC" : "fixed depth") : "joint trajectory")+
                    " seconds="+std::to_string(move_duration));
    if (drag) return send_drag(move_started,adaptive ? seeker.depth() : cut.surface-cut.tooth_z);
    Action::Goal goal;
    add_point(goal,move.target,{},move_duration);
    send(goal);
  }

  void execute_route(const Route &route,double minimum) {
    const auto profile=retime(route,minimum,swing_limit);
    Action::Goal goal;
    for (size_t i=1;i<profile.size();++i) {
      const auto &w=profile[i];
      if (loaded() && !carry_pose(w.q)) { report_collision("carry pose constraint"); return; }
      add_point(goal,w.q,w.v,w.time);
    }
    move_started=now().seconds();
    move_duration=profile.back().time;
    deadline=move_started+move_duration+8.;
    stalls={};
    planning_status("TOPPRA edges="+std::to_string(route.size()-1)+
                    " seconds="+std::to_string(move_duration));
    send(goal);
  }

  void add_point(Action::Goal &goal,const Pose &q,const Pose &v,double seconds) const {
    auto &p=goal.trajectory.points.emplace_back();
    for (int j=0;j<4;++j) p.positions.push_back(q[j]-zero[j]);
    p.velocities.assign(v.begin(),v.end());
    p.time_from_start=rclcpp::Duration::from_seconds(seconds);
  }

  // Replace only the remaining drag. Each goal can finish the stroke on
  // its own. A replacement never resets the deadline or stall timers.
  void send_drag(double t,double depth) {
    Action::Goal goal;
    const double elapsed=t-move_started, remaining=move_duration-elapsed;
    const int count=std::max(1,int(std::round(remaining/.18)));
    for (int i=1;i<=count;++i) {
      const double dt=remaining*i/count;
      const double u=i==count ? 1. : (elapsed+dt)/move_duration;
      const auto p=cut.sample(u,depth,move_duration,deep);
      add_point(goal,p.q,p.velocity,dt);
    }
    // The following curl starts from the adapted stroke end.
    if (!deep) moves.at(next).target=cut.curl(cut.tooth_at(depth));
    last_plan=t;
    send(goal);
  }

  void send(Action::Goal &goal) {
    if (!map_fresh()) { report_collision("3D map stale"); return; }
    path={{relative(),speed,0.}};
    for (const auto &p:goal.trajectory.points) {
      lidar::Waypoint w;
      for (int j=0;j<4;++j) {
        w.q[j]=p.positions[j];
        w.v[j]=p.velocities[j];
      }
      w.time=rclcpp::Duration(p.time_from_start).seconds();
      path.push_back(w);
    }
    const auto hit=lidar::check_path(robot,obstacles,cutting_area(),path,0.,materials);
    if (!hit.empty()) { obstructed(hit); return; }
    report_collision({});
    path_start=now().seconds();
    goal.trajectory.joint_names.assign(names.begin(),names.end());
    trajectory->publish(goal.trajectory);
    // JTC preempts the previous action. Its late CANCELED result is not
    // a stall acknowledgement and must never advance the state machine.
    const auto id=++generation;
    pending=true;
    rclcpp_action::Client<Action>::SendGoalOptions options;
    options.goal_response_callback=[this,id](Handle::SharedPtr handle) {
      if (id!=generation) return;
      pending=false;
      if (!handle) {
        cancel_active();
        active.reset();
        return halt("goal rejected");
      }
      active=handle;
      if (terminal || recovering || replanning || stopping_scoop) cancel_active();
    };
    options.result_callback=[this,id](const Handle::WrappedResult &reply) {
      if (id!=generation) return;
      try { result(reply); }
      catch (const std::exception &e) { halt(e.what()); }
    };
    client->async_send_goal(goal,options);
  }

  void tick() {
    publish_state();
    if (terminal) return;
    const double t=now().seconds();
    if (t<=0.) return;
    if (deadline<0.) deadline=t+10.;
    if (t>deadline) return halt(stopping_scoop ? "timed out stopping cut or settling joints" :
                                "timed out waiting for feedback or scan");
    if (phase=="waiting") {
      if (!map_fresh() || !fresh() || !client->action_server_is_ready()) return;
      moves={{"clear",park(),2.5}};
      dispatch();
    } else if (!fresh()) halt("joint or hydraulic feedback lost");
    else if (!map_fresh()) report_collision("3D map stale");
    else if (stopping_scoop) continue_after_stop();
    else if (replanning) resume_free_motion();
  }

 public:
  Excavation():Node("autonomous_excavation") {
    auto q=declare_parameter<std::vector<double>>("initial");
    loads.capacity=declare_parameter("bucket_capacity_m3",.22);
    if (!(dump_height>=1.32 && dump_height<=2.15 && grain_radius>0 && grain_radius<.3 && loads.capacity>0 && transfer_goal>=0 && std::isfinite(transfer_goal+loads.capacity)) ||
        max_replans<0 || max_replans>10 || !(planning_seconds>=.05 && planning_seconds<=5.) ||
        !(minimum_scan_coverage>=.25 && minimum_scan_coverage<=.95) ||
        q.size()!=4 || cycles<1 || cycles>100 || max_retries<0 ||
        max_retries>10 || !(initial_fraction>0 && initial_fraction<=1 && max_depth>0 && max_depth<=.75 && stall_seconds>0 &&
        (!deep || (scoop_stop_seconds>0 && scoop_stop_seconds<stall_seconds &&
                   scoop_full_fraction>0 && scoop_full_fraction<=1. &&
                   scoop_relief_fraction>0 && scoop_relief_fraction<=1.)) &&
        scale>=.5 && scale<=5. && relief>0 && relief<=zx::P_RELIEF))
      throw std::invalid_argument("invalid autonomy parameters");
    std::copy(q.begin(),q.end(),zero.begin());
    available_volume=create_publisher<Volume>("/autonomy/cuttable_volume_m3",rclcpp::QoS(1).transient_local());
    expected_load=create_publisher<Volume>("/autonomy/expected_load_m3",rclcpp::QoS(1).transient_local());
    load_sub=create_subscription<Volume>("/autonomy/bucket_load_m3",1,[this](const Volume &v) {
      if (v.data>=0 && std::isfinite(v.data)) { held=v.data; held_at=now().seconds(); }
    });
    if (deep) capacity_sub=create_subscription<Volume>("/autonomy/bucket_capacity_m3",1,[this](const Volume &v) {
      if (v.data>0. && std::isfinite(v.data)) cavity_capacity=v.data;
    });
    delivered_sub=create_subscription<Volume>("/autonomy/delivered_m3",1,[this](const Volume &v) {
      if (v.data>=0 && std::isfinite(v.data)) { delivered=v.data; delivered_at=now().seconds(); }
    });
    planner_status=create_publisher<Text>("/autonomy/planner_status",rclcpp::QoS(1).transient_local());
    trajectory=create_publisher<trajectory_msgs::msg::JointTrajectory>("/autonomy/planned_trajectory",1);
    collision_status=create_publisher<Text>("/autonomy/collision_status",rclcpp::QoS(1).transient_local());
    occupancy=create_subscription<Cloud>("/autonomy/occupied_voxels",rclcpp::QoS(1).transient_local(),
        [this](const Cloud &m){update_map(m);});
    client=rclcpp_action::create_client<Action>(this,"/upper_arm_controller/follow_joint_trajectory");
    phases=create_publisher<Text>("/grain/phase",1);
    rounds=create_publisher<Cycle>("/autonomy/cycle",1);
    maps=create_publisher<Cloud>("/autonomy/terrain_height",rclcpp::QoS(1).transient_local());
    targets=create_publisher<Point>("/autonomy/dig_target",rclcpp::QoS(1).transient_local());
    if (floor_contact) floor_sub=create_subscription<Point>("/bulk/tooth_floor_contact",5,
      [this](const Point &m) {
        const double stamp=rclcpp::Time(m.header.stamp).seconds();
        if (terminal || !digging() || floor_motion() || stopping_scoop || recovering || (!pending && !active) ||
            m.header.frame_id!="world" || stamp<move_started || std::abs(now().seconds()-stamp)>.2) return;
        RCLCPP_INFO(get_logger(),"tooth touched hold floor at (%.3f, %.3f, %.4f) m",
                    m.point.x,m.point.y,m.point.z);
        stop_cut("tooth floor contact",true);
      });
    auto qos=rclcpp::SensorDataQoS().keep_last(2);
    joints=create_subscription<State>("/joint_states",qos,[this](const State &m){joint_state(m);});
    oil=create_subscription<Oil>("/grain/hydraulics",qos,[this](const Oil &m){hydraulics(m);});
    points=create_subscription<Cloud>("/grain/site_points",qos,[this](const Cloud &m){scan(m);});
    stop=create_subscription<Stop>("/grain/estop",1,[this](const Stop &m){
      if (m.data) halt("emergency stop");
    });
    timer=create_wall_timer(100ms,[this]{
      try { tick(); } catch (const std::exception &e) { halt(e.what()); }
    });
  }
};
}  // namespace grain::dig

int main(int argc,char **argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<grain::dig::Excavation>());
  rclcpp::shutdown();
}
