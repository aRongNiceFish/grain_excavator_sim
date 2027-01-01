#pragma once

#include "dtt_hydraulics.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace grain::dig {
using Pose = std::array<double,4>;
constexpr double rad(double angle) { return angle*M_PI/180.; }

// Mechanism shared with world.angles(): boom/arm lengths and pivot height.
constexpr double boom_length=3.65, arm_length=2.85, pivot_height=1.38;
constexpr double boom_lo=-1.19, boom_hi=.12;
constexpr double arm_lo=.48, arm_hi=2.44, bucket_lo=-2.70, bucket_hi=.25;

// Same elbow-up branch and absolute pin coordinates as world.angles().
inline Pose ik(double r, double z, double pitch_deg, double yaw) {
  const double h=pivot_height-z;
  const double c=(r*r+h*h-boom_length*boom_length-arm_length*arm_length)/
                 (2*boom_length*arm_length);
  if (!(r>0 && std::abs(c)<1.)) throw std::domain_error("unreachable bucket pin");
  const double a=std::acos(c);
  const double b=std::atan2(h,r)-
                 std::atan2(arm_length*std::sin(a),boom_length+arm_length*c);
  const double k=rad(pitch_deg)-a-b;
  if (!(std::isfinite(yaw) && b>=boom_lo && b<=boom_hi && a>=arm_lo && a<=arm_hi &&
        k>=bucket_lo && k<=bucket_hi))
    throw std::domain_error("joint limit");
  return {yaw,b,a,k};
}

// Inverse of ik(): bucket pin {r, z} from measured boom/arm angles.
inline std::array<double,2> pin(const Pose &q) {
  return {boom_length*std::cos(q[1])+arm_length*std::cos(q[1]+q[2]),
          pivot_height-(boom_length*std::sin(q[1])+arm_length*std::sin(q[1]+q[2]))};
}

// Required time scale for a differential motion, with the same valve and
// shared pump budget as the DTT driver.
inline double flow_scale(const Pose &q, const Pose &velocity) {
  double pump=0., needed=0.;
  for (int j=0;j<4;++j) {
    const double jac=j ? DttHydraulics::speed_arm(Hydraulics::moment_arm(j,q[j])) : 1.;
    const double speed=velocity[j]*jac;
    const auto &v=zx::valve[j];
    const double flow=std::abs(speed)*(speed>0 ? v.head : v.rod);
    needed=std::max(needed,flow/(speed>0 ? v.extend : v.retract));
    pump+=flow;
  }
  return std::max(needed,pump/zx::PUMP_FLOW);
}

// Zero-endpoint cubic easing shared by every planned motion.
inline double smooth(double u) { return u*u*(3.-2.*u); }

struct JointSample { Pose q, velocity; };
template<class Path>
inline JointSample sample_motion(double u,double seconds,Path path) {
  JointSample point{path(u),{}};
  if (u>0. && u<1.) {
    const double e=std::min({1e-5,u,1.-u});
    const auto a=path(u-e), b=path(u+e);
    for (int j=0;j<4;++j) point.velocity[j]=(b[j]-a[j])/(2*e*seconds);
  }
  return point;
}

// Duration implied by the shared pump/valve budget along a unit-time path,
// rounded to 10 ms with a 15% margin.
template<class Sampler>
inline double flow_duration(double minimum, Sampler sample, double needed=0.) {
  for (int i=0;i<=40;++i) {
    const auto p=sample(i/40.);
    needed=std::max(needed,flow_scale(p.q,p.velocity));
  }
  return std::max(minimum,std::ceil(100*needed/.85)/100.);
}

// Sample the cubic velocity profile as in flow_plan.retime.
inline double duration(const Pose &from, const Pose &to, double minimum,
                       double swing_limit=zx::SWING_SPEED) {
  // Peak velocity of the zero-endpoint cubic is 1.5 times average.
  return flow_duration(minimum, [&](double u) {
    Pose q{}, velocity{};
    const double blend=smooth(u);
    for (int j=0;j<4;++j) {
      const double delta=to[j]-from[j];
      q[j]=from[j]+blend*delta;
      velocity[j]=6*u*(1-u)*delta;
    }
    return JointSample{q,velocity};
  }, 1.5*std::abs(to[0]-from[0])/swing_limit);
}

// Tooth endpoint of scripts/world.py in the bucket frame, rotated about +Y.
// Use actual pitch even when DTT lags the requested bucket attitude.
inline std::array<double,2> tooth_offset(double pitch) {
  return {-.89*std::cos(pitch)-.536*std::sin(pitch),
           .89*std::sin(pitch)-.536*std::cos(pitch)};
}

inline std::array<double,2> tip(const Pose &q) {
  const auto p=pin(q), t=tooth_offset(q[1]+q[2]+q[3]);
  return {p[0]+t[0],p[1]+t[1]};
}

// world.py plate(): the tooth extends 6 mm beyond its endpoint along
// the plate axis, with 25 mm half thickness normal to that axis.
inline double tooth_drop(double pitch) {
  const double angle=pitch-std::atan2(.011,.20);
  return .006*std::abs(std::sin(angle))+.025*std::abs(std::cos(angle));
}

inline double pitch_deg(const Pose &q) { return (q[1]+q[2]+q[3])*180./M_PI; }

// A cut fixes WHERE to dig (lane, entry, end). HOW DEEP is no longer a fixed
// number: [depth_min, depth_max] is the window the extremum seeker may move in,
// and tooth_z is only the starting point (surface - initial depth).
// Every pose takes the tooth height explicitly so the seeker's current depth
// can be turned into joint targets at any moment; the no-argument versions
// keep the old behaviour (initial depth).
struct Cut {
  double yaw, entry, end, surface, tooth_z;
  double depth_min=.02, depth_max=0.;       // metres below the surface
  bool progressive=false;
  bool touch_floor=false;
  // Terrain scores a strip using the legacy -9 deg pin coordinates.
  // Preserve its tooth radii while the bucket rotates through the cut.
  static constexpr double strip_pitch=-9.;
  static constexpr double curl_pitch=47.;
  static constexpr double curl_lift=.78;      // pin height above the tooth at curl
  static constexpr double curl_retract=.10;   // pin pull-back past the stroke end
  static constexpr double curl_clearance=.055; // minimum tooth height above the cut
  static double strip_offset() { return tooth_offset(rad(strip_pitch))[0]; }
  double entry_radius() const { return entry+strip_offset(); }
  double end_radius() const { return end+strip_offset(); }
  Pose start(double z) const {
    if (!progressive) return ik(entry,z,strip_pitch,yaw);
    // Open above the pile, then crowd inward as the teeth penetrate.
    constexpr double open_pitch=-62., above=.55, lift=.40;
    const auto open=tooth_offset(rad(open_pitch));
    return ik(entry_radius()+above-open[0],std::max(z,surface+lift-open[1]),open_pitch,yaw);
  }
  Pose stroke(double progress,double tooth) const {
    const double pitch=progressive ? -40.+31.*progress : strip_pitch;
    const auto offset=tooth_offset(rad(pitch));
    return ik(entry_radius()+(end-entry)*progress-offset[0],tooth-offset[1],pitch,yaw);
  }
  Pose insert(double tooth) const { return stroke(0.,tooth); }
  Pose scrape(double tooth) const { return stroke(1.,tooth); }
  Pose curl(double tooth) const { return ik(end-curl_retract,curl_lift+tooth,curl_pitch,yaw); }
  // Rotate about the measured pin, never return to the planned stroke end.
  // Give the shell its normal curl clearance, even on a very low cut.
  Pose curl_from(const Pose &from) const {
    const auto p=pin(from);
    return ik(p[0],std::max(p[1],curl_lift+std::max(curl_clearance,tip(from)[1])),
              curl_pitch,from[0]);
  }
  Pose insert() const { return insert(tooth_z); }
  Pose scrape() const { return scrape(tooth_z); }
  Pose curl() const { return curl(tooth_z); }
  double tooth_at(double depth) const { return surface-depth; }
  double initial_depth(double fraction) const {
    // Reserve the last 12 mm of descent for crowding. A steep insertion
    // can overshoot by several mm and close an empty bucket on thin grain.
    const double requested=fraction*depth_max;
    return std::max(depth_min,touch_floor ? std::min(requested,depth_max-.012) : requested);
  }
  double depth_of(const Pose &measured) const { return surface-tip(measured)[1]; }

  // Keep the planned arm and bucket joint paths. Apply the ESC correction
  // solely to the boom (paper eq. 25), rotating the tip about the boom pivot.
  Pose drag(double progress, double depth) const {
    if (!(progress>=0. && progress<=1. && depth>=depth_min && depth<=depth_max))
      throw std::domain_error("drag outside cut window");
    auto q=stroke(progress,tooth_z);
    const auto t=tip(q);
    const double h=pivot_height-t[1], radius=std::hypot(t[0],h);
    q[1]+=std::asin((pivot_height-tooth_at(depth))/radius)-std::atan2(h,t[0]);
    if (!(q[1]>=boom_lo && q[1]<=boom_hi)) throw std::domain_error("drag boom limit");
    return q;
  }

  // Keep one progress clock across trajectory replacements. The JTC gets
  // nonzero intermediate velocities and a stationary endpoint.
  using Sample=JointSample;
  Sample sample(double u, double depth, double seconds, bool deepen=false) const {
    auto path=[&](double t) {
      double progress=smooth(t);
      if (!deepen) return drag(progress,depth);
      // Brake near the expected contact so tracking lag doesn't consume
      // the remaining stroke. Without a hit, finish the nominal cut.
      constexpr double approach=.60, deepen_span=.50;
      if (touch_floor)
        progress=t<approach ? approach*smooth(t/approach)
                            : approach+(1.-approach)*smooth((t-approach)/(1.-approach));
      const double f=std::min(1.,progress/(touch_floor ? approach : deepen_span));
      const double d=depth+(depth_max-depth)*smooth(f);
      return stroke(progress,tooth_at(d));
    };
    return sample_motion(u,seconds,path);
  }

  double drag_duration(double minimum,bool deepen=false) const {
    if (deepen)
      return flow_duration(minimum,[&](double u){return sample(u,surface-tooth_z,1.,true);});
    double result=minimum;
    for (double d : {depth_min,depth_max})
      result=std::max(result,flow_duration(minimum,[&](double u){return sample(u,d,1.);}));
    return result;
  }
};

// Two successive motions, each initialized from measured feedback. Rotate
// about the teeth first, then crowd along the floor to the selected endpoint.
struct FloorMotion {
  Pose from;
  double radius, pitch, min_z;
  static constexpr double flat_pitch=-6.; // keep heel and side cutters clear
  static constexpr double min_pull=.05;
  static FloorMotion plan(const Cut &cut,const Pose &q,bool align) {
    const double r=tip(q)[0], angle=pitch_deg(q);
    const double target=std::max(angle,align ? std::min(flat_pitch,angle+12.) : flat_pitch);
    return {q,align ? r : std::min(r,cut.end_radius()),target,cut.tooth_at(cut.depth_max)};
  }
  JointSample sample(double u,double seconds) const {
    const auto start=tip(from);
    const double angle=pitch_deg(from);
    const double gap=start[1]-tooth_drop(rad(angle));
    return sample_motion(u,seconds,[&](double t) {
      const double f=smooth(t);
      const double p=angle+(pitch-angle)*f;
      const auto offset=tooth_offset(rad(p));
      const double r=start[0]+(radius-start[0])*f;
      // Ease off the plate after contact. Respect a shallower depth limit
      // if tracking error caused an unexpected early touchdown.
      const double z=std::max(tooth_drop(rad(p))+gap+(.002-gap)*f,
                              start[1]+(min_z-start[1])*f);
      return ik(r-offset[0],z-offset[1],p,from[0]);
    });
  }
  double seconds(double minimum) const {
    return flow_duration(minimum,[&](double u){return sample(u,1.);});
  }
};

// Keep room for a loose grain between the swept teeth and the near curb.
// During curl the pin retracts by Cut::curl_retract and the teeth sweep at
// full tooth radius about the pin. The inner face of the curb is at 2.68 m.
inline bool curl_clearance(const Cut &cut,double grain_radius) {
  constexpr double tooth_radius=std::hypot(.89,.536);
  const double nearest=(cut.end-Cut::curl_retract-tooth_radius)*std::cos(cut.yaw)
                      -.73*std::abs(std::sin(cut.yaw));
  return nearest>=2.68+2.*grain_radius;
}

struct SeekConfig {
  double lambda=.85;         // forgetting per RLS window
  double gain=.0005;         // integral gain per period [m^2]
  double kp=.00015;          // proportional gain [m^2]
  double step_max=.002;      // maximum nominal change per window [m]
  double dither=.010;        // sinusoidal probe amplitude [m]
  double dither_period=1.;   // [s]
  double period=.10;         // power averaging and update interval [s]
  double backoff=.85;        // nominal depth factor after a stall
  double p_floor=1.;         // minimum mean positive arm power [W]
  double cov0=100., cov_max=1000.;
  int warmup=5;
};

// Sotiropoulos & Asada (RA-L 2019), eqs. 22-29. Use measured tooth depth
// as the boom correction coordinate relative to the planned drag. Positive
// depth means down. This is the position form, not the rig's velocity loop.
class PowerSeeker {
 public:
  explicit PowerSeeker(SeekConfig c={}) : cfg_(c) {
    if (!(c.lambda>0 && c.lambda<=1 && c.gain>=0 && c.kp>=0 &&
          c.step_max>0 && c.step_max<=.01 && c.period>0 && c.dither>=0 &&
          c.dither<=.03 && c.dither_period>=4*c.period &&
          c.backoff>0 && c.backoff<1 && c.p_floor>0 && c.cov0>0 &&
          c.cov_max>=c.cov0 && c.warmup>=2 &&
          std::isfinite(c.gain+c.kp+c.step_max+c.dither+c.dither_period+c.p_floor+c.cov_max)))
      throw std::invalid_argument("invalid power seeker configuration");
  }

  void begin(const Cut &cut) {
    floor_=cut.depth_min;
    ceiling_=cut.depth_max;
    if (!(floor_>=0 && ceiling_>=floor_ && std::isfinite(ceiling_+cut.surface+cut.tooth_z)))
      throw std::invalid_argument("invalid cut depth window");
    if (!primed_) depth_=cut.surface-cut.tooth_z;
    primed_=true;
    depth_=std::clamp(depth_,floor_,ceiling_);
    restart();
  }

  // Power delivered by the crowd actuator during forward drag. Braking,
  // reversal, and motion of the boom/bucket must not look like productive work.
  static double arm_power(double torque, double speed) {
    return speed>0. && torque>0. ? torque*speed : 0.;
  }
  static double power(const Pose &torque,const Pose &speed) {
    return arm_power(torque[2],speed[2]);
  }

  double update(double stamp, double power, double measured_depth=NAN) {
    if (!primed_ || !std::isfinite(stamp)) return cmd_;
    if (started_ && stamp==last_) return cmd_;
    if (!started_ || stamp<last_ || stamp-last_>2*cfg_.period) {
      restart();
      started_=true;
      t0_=window_=stamp;
    }
    last_=stamp;
    if (std::isfinite(power) && power>=0 && std::isfinite(measured_depth)) {
      psum_+=power;
      dsum_+=measured_depth;
      ++n_;
    }
    if (stamp-window_>=cfg_.period-1e-9) {
      if (n_) learn(psum_/n_,dsum_/n_);
      window_=stamp;
      psum_=dsum_=0.;
      n_=0;
    }
    const double probe=cfg_.dither*std::sin(2*M_PI*(stamp-t0_)/cfg_.dither_period);
    return cmd_=std::clamp(depth_+probe,floor_,ceiling_);
  }

  void on_stall() {
    ceiling_=std::max(floor_,std::min(ceiling_,cfg_.backoff*std::max(cmd_,depth_)));
    depth_=std::clamp(cfg_.backoff*depth_,floor_,ceiling_);
    restart();
  }

  double depth() const { return depth_; }
  double ceiling() const { return ceiling_; }
  double gradient() const { return ref_>0 ? theta_[1]/ref_ : 0.; }  // relative dP/dD [1/m]
  int updates() const { return updates_; }

 private:
  void restart() {
    theta_={};
    cov_={{{cfg_.cov0,0.},{0.,cfg_.cov0}}};
    ref_=anchor_=previous_=spread_=mean_=0.;
    windows_=updates_=0;
    psum_=dsum_=0.; n_=0; started_=false; cmd_=depth_;
  }

  // RLS on P = theta0 + theta1*(D-anchor). Track variation in
  // measured (not commanded) depth to reject an unexcited regressor.
  void learn(double power, double depth_mean) {
    if (power<cfg_.p_floor) return;
    // Normalize only the PI input. A weak first window during acceleration
    // must not set the power scale of the entire stroke.
    if (ref_<=0.) { ref_=theta_[0]=power; anchor_=mean_=depth_mean; }
    else ref_+=.2*(power-ref_);
    const double change=depth_mean-mean_;
    mean_+=.2*change;
    spread_=.8*(spread_+.2*change*change);
    const double x=depth_mean-anchor_;
    const double p0=cov_[0][0]+cov_[0][1]*x, p1=cov_[1][0]+cov_[1][1]*x;
    const double den=cfg_.lambda+p0+x*p1;
    const double k0=p0/den, k1=p1/den;
    const double err=power-(theta_[0]+theta_[1]*x);
    theta_[0]+=k0*err; theta_[1]+=k1*err;
    // Eq. 24 is a symmetric rank-one update. Compute the cross term once:
    // forgetting would amplify even round-off asymmetry over long runs.
    cov_[0][0]=(cov_[0][0]-k0*p0)/cfg_.lambda;
    cov_[0][1]=cov_[1][0]=(cov_[0][1]-k0*p1)/cfg_.lambda;
    cov_[1][1]=(cov_[1][1]-k1*p1)/cfg_.lambda;
    const double tr=cov_[0][0]+cov_[1][1];
    if (tr>cfg_.cov_max)
      for (auto &row:cov_) for (auto &v:row) v*=cfg_.cov_max/tr;

    if (++windows_<cfg_.warmup || spread_<1e-6) return; // <1 mm rms
    // Incremental PI with trapezoidal integration, eqs. 26-27. Clamping
    // the state itself prevents integral wind-up at the depth limits.
    const double g=gradient();
    const double delta=cfg_.kp*(g-previous_)+.5*cfg_.gain*(g+previous_);
    previous_=g;
    depth_=std::clamp(depth_+std::clamp(delta,-cfg_.step_max,cfg_.step_max),floor_,ceiling_);
    ++updates_;
  }

  SeekConfig cfg_;
  double floor_{.02}, ceiling_{0.}, depth_{0.}, cmd_{0.};
  bool primed_{false}, started_{false};
  std::array<double,2> theta_{};
  std::array<std::array<double,2>,2> cov_{};
  double ref_{0.}, anchor_{0.}, previous_{0.}, spread_{0.}, mean_{0.};
  double t0_{0.}, last_{0.}, window_{0.}, psum_{0.}, dsum_{0.};
  int n_{0}, windows_{0}, updates_{0};
};

// Feedback for the next pass. Capacity and recovery are equivalent solid
// volumes of the ODE spheres, not loose bulk volume or actual soil mass.
struct LoadHistory {
  double capacity=.22, recovery=.40;
  std::optional<Cut> poor;
  double estimate(double volume) const { return std::min(capacity,volume*recovery); }
  void observe(const Cut &cut,double planned,double held) {
    if (planned<=0 || !std::isfinite(held) || held<0) return;
    poor.reset();
    if (held<.35*estimate(planned)) poor=cut;
    recovery=.7*recovery+.3*std::clamp(held/planned,.05,1.);
  }
  double merit(const Cut &cut,double volume) const {
    double score=estimate(volume);
    if (poor && std::abs(cut.yaw-poor->yaw)<.015 &&
        std::abs(cut.entry-poor->entry)<.07) score*=.80;
    return score;
  }
};

struct Terrain {
  // A-bin interior only. One column per 10 cm, ground returns count as
  // observations too, so a clear floor is distinct from a missing cloud.
  static constexpr int nx=28, ny=18;
  static constexpr double cell=.1, xmin=2.8, ymin=-.9;
  static constexpr double half_width=.68;  // bucket half-width
  struct Bin { double height{}; unsigned samples{}; };
  std::array<Bin,nx*ny> bins{};
  static double x(int i) { return xmin+(i%nx+.5)*cell; }
  static double y(int i) { return ymin+(i/nx+.5)*cell; }

  void add(double px,double py,double pz) {
    if (!(px>=xmin && px<xmin+nx*cell && py>=ymin && py<ymin+ny*cell &&
          pz>=-.02 && pz<.75)) return;
    int col=int((px-xmin)/cell), row=int((py-ymin)/cell);
    if (col>=nx || row>=ny) return;
    auto &b=bins[row*nx+col];
    ++b.samples;
    if (pz>.035) b.height=std::max(b.height,pz);
  }
  size_t observed() const {
    return std::count_if(bins.begin(),bins.end(),[](const Bin &b){return b.samples>0;});
  }
  double volume() const {
    double sum=0.;
    for (const auto &b:bins) sum+=b.height;
    return sum*cell*cell;
  }

  // DTT _plan_face analogue: integrate only observed columns intercepted
  // above the proposed cut floor, in m³. Unknown cells contribute no volume.
  double available(const Cut &cut,double tooth) const {
    const double c=std::cos(cut.yaw),s=std::sin(cut.yaw);
    const double offset=Cut::strip_offset();
    double sum=0.;
    for (int i=0;i<nx*ny;++i) {
      if (!bins[i].samples || bins[i].height<=tooth) continue;
      const double along=x(i)*c+y(i)*s;
      if (along>=cut.end+offset && along<=cut.entry+offset &&
          std::abs(y(i)*c-x(i)*s)<=half_width) sum+=bins[i].height-tooth;
    }
    return sum*cell*cell;
  }

  // Dynamic swept volume along the cutting-edge trajectory that will
  // actually be executed. Sample the same Cut::sample() path (including
  // progressive pitch and the deepen branch), project the tooth path
  // laterally by the bucket half-width, and count each observed column
  // once down to the deepest floor it visits. Unlike available(), the
  // floor varies with the trajectory instead of being one flat height,
  // and columns the tooth never passes over contribute nothing.
  double swept(const Cut &cut,double depth,bool deepen=false) const {
    constexpr int n=24;
    std::array<double,n+1> along{}, z{};
    const double c=std::cos(cut.yaw), s=std::sin(cut.yaw);
    for (int i=0;i<=n;++i) {
      const auto q=cut.sample(double(i)/n,depth,1.,deepen).q;
      const auto t=tip(q);
      along[i]=t[0];
      z[i]=t[1];
    }
    const auto [lo,hi]=std::minmax_element(along.begin(),along.end());
    double sum=0.;
    for (int k=0;k<nx*ny;++k) {
      if (!bins[k].samples) continue;
      const double a=x(k)*c+y(k)*s;
      if (a<*lo || a>*hi) continue;
      if (std::abs(y(k)*c-x(k)*s)>half_width) continue;
      double floor=std::numeric_limits<double>::infinity();
      for (int i=0;i<n;++i) {
        const double a0=along[i], a1=along[i+1];
        if ((a0<=a && a<=a1) || (a1<=a && a<=a0)) {
          const double f=(a-a0)/(a1-a0);
          floor=std::min(floor,z[i]+f*(z[i+1]-z[i]));
        }
      }
      if (std::isfinite(floor) && bins[k].height>floor)
        sum+=bins[k].height-floor;
    }
    return sum*cell*cell;
  }

  // Score the material intercepted by a swept tooth strip, not a single
  // high return. Leave lateral clearance for the 1.47 m bucket and bin rails.
  // Picks WHERE to cut. The depth window [depth_min, depth_max] is handed to
  // PowerSeeker; retry still shrinks that window by 25% per attempt.
  std::optional<Cut> select(double max_depth, int retry=0) const {
    return select(max_depth,retry,[](const Cut &){return true;});
  }

  template<class Allowed>
  std::optional<Cut> select(double max_depth, int retry, Allowed allowed,
                            const LoadHistory &loads={},double depth_fraction=1.,
                            bool progressive=false,bool deepen=false,bool floor_contact=false) const {
    const double offset=Cut::strip_offset();
    double best=-std::numeric_limits<double>::infinity();
    std::optional<Cut> choice;
    // Longer strokes carry more material per pass; the 2026-12 offline test
    // lifted 0.355 to 0.440 m3 when the stroke grew from 1.46 to 2.26 m.
    // Keep the short ones as fallback for curbs and thin corners.
    static constexpr std::array<double,8> lengths{1.15,1.30,1.46,1.62,1.78,1.94,2.10,2.26};
    // Entry pin radius: 5.16..6.20 m reaches 4.37..5.41 m at the teeth.
    for (int lane=-4;lane<=4;++lane) {
      const double yaw=.01*lane, c=std::cos(yaw), s=std::sin(yaw);
      for (double length : lengths) for (int k=0;k<=26;++k) {
        const double entry=5.16+.04*k;
        const double end=entry-length;
        std::array<double,nx*ny> heights;
        double lateral_moment=0.;
        int hits=0;
        for (int i=0;i<nx*ny;++i) {
          double z=bins[i].height;
          if (!z) continue;
          const double along=x(i)*c+y(i)*s, cross=std::abs(y(i)*c-x(i)*s);
          if (along<end+offset || along>entry+offset || cross>half_width) continue;
          heights[hits++]=z;
          lateral_moment+=cross*cross;
        }
        if (hits<3) continue;
        // A robust high surface keeps isolated returns from setting depth.
        const int rank=(hits-1)*9/10;
        std::nth_element(heights.begin(),heights.begin()+rank,heights.begin()+hits);
        const double surface=heights[rank];
        // (-.89, -.536) tooth offset at -9 deg is (-.795, -.669).
        // Reduce the feasible penetration too when the floor clips it.
        // Only a monitored deep scoop may seek the floor. Allow 1.5 mm
        // of compliance at the final pitch, inside the 5 mm floor guard.
        const bool monitored=floor_contact && progressive && deepen;
        const double bottom=monitored ? tooth_drop(rad(Cut::strip_pitch))-.0015 : .055;
        const double shallow=monitored ? .005 : .02;
        const double ceiling=std::min(max_depth,surface-bottom)*std::pow(.75,retry);
        if (ceiling<=shallow+.005) continue;
        const double depth0=std::max(shallow,.5*ceiling);
        Cut cut{yaw,entry,end,surface,surface-depth0,shallow,ceiling,progressive};
        cut.touch_floor=monitored && surface-ceiling<=tooth_drop(rad(Cut::strip_pitch));
        // Return volume is only meaningful after IK proves the stroke is
        // reachable at both ends and at the starting depth.
        try {
          cut.start(1.7);
          for (const double d : {shallow,depth0,ceiling}) {
            const double tooth=cut.tooth_at(d);
            cut.insert(tooth); cut.scrape(tooth); cut.curl(tooth);
          }
        } catch (const std::domain_error &) { continue; }
        // Rank by the swept trajectory volume at the depth that will really
        // be cut. Above the fill target, stop at the cap: a longer or deeper
        // cut that can only spill or cost time loses to the shorter one.
        const double depth_eval=cut.initial_depth(std::min(1.,depth_fraction));
        const double volume=swept(cut,depth_eval,deepen);
        const double fill_volume=loads.capacity/std::max(loads.recovery,.05);
        const double useful=std::min(volume,fill_volume);
        const double excess=std::max(0.,volume-fill_volume);
        const double score=loads.merit(cut,useful)*
            (1.-.22*lateral_moment/hits-.003*std::abs(lane))
          -5e-3*excess-1e-3*(length-1.15);
        if (score<=best) continue;
        if (!allowed(cut)) continue;
        choice=cut;
        best=score;
      }
    }
    return choice;
  }
};

struct Stall {
  double since=-1., last=-1.;
  bool update(double stamp, bool loaded, double delay) {
    if (!loaded || stamp<last || stamp-last>.12) since=-1.;
    last=stamp;
    if (!loaded) return false;
    if (since<0.) since=stamp;
    return stamp-since>=delay;
  }
  static bool loaded(double ref,double actual,double torque,double lo,double hi,
                     double pressure,double relief) {
    return std::abs(ref)>.025 && actual/ref<.25 && pressure>=.96*relief &&
           (ref>0 ? (hi>0 && torque>=.97*hi) : (lo<0 && torque<=.97*lo));
  }
};

// The inlet chamber follows the lagged spool. Exclude trapped return
// pressure and reversing commands. Each cylinder has its own debounce.
struct ScoopStop {
  std::array<Stall,4> pressure{};
  static double inlet(double spool,double target,double a,double b) {
    if (spool*target<=0.) return 0.;
    return spool>0. ? a : b;
  }
  int relief_joint(double stamp,const Pose &inlets,double threshold,double delay) {
    for (int j=1;j<4;++j)
      if (pressure[j].update(stamp,inlets[j]>=threshold,delay)) return j;
    return 0;
  }
  static bool full(double held,double capacity,double fraction) {
    return capacity>0. && held>=capacity*fraction-1.e-9;
  }
};
}  // namespace grain::dig
