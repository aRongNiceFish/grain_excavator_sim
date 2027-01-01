#pragma once
#include "zx_parameters.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>

namespace grain {
// SI units. The swing motor uses angle and displacement per radian in
// place of cylinder length and piston area. Cylinder areas include both rams.
struct Circuit {
  double length{}, jacobian{}, speed{}, spool{}, supply{}, pa{}, pb{}, torque{};
  double cap_a{}, cap_b{}, metered{}, actuator{};
};

class Hydraulics {
  using Vector = std::array<double, 4>;
  bool primed = false;
  // Pin spans at the limits in world.py, rounded outwards (metres).
  static constexpr Vector short_span{0., 1.59, .94, 1.71};
  static constexpr Vector long_span{0., 2.29, 2.30, 2.55};
  static constexpr Vector damping{75000., 85000., 23000., 1700.};  // N m s/rad

  // Preload at assembly. Subsequent loads act through piston motion.
  void preload(const Vector &q) {
    const auto moment = gravity_hold(q);
    for (int j=1; j<4; ++j) {
      auto &c = circuit[j];
      const auto &v = zx::valve[j];
      double force = std::abs(c.jacobian)>1e-6 ? moment[j]/c.jacobian : 0.;
      c.pa = std::clamp(force/v.head, 0., zx::P_PORT);
      c.pb = std::clamp(-force/v.rod, 0., zx::P_PORT);
    }
    primed = true;
  }

 public:
  std::array<Circuit, 4> circuit{};
  double pump = 0.;
  double bulk = 6.e8;  // effective modulus including hoses (Pa)
  double lag = .045;   // valve only, downstream of the velocity controller (s)

  static double swing_drag(double speed, double friction) {
    return damping[0]*speed + friction*std::tanh(speed/.02);
  }

  // Static holding torque from masses and COMs in world.py (N m).
  static Vector gravity_hold(const Vector &q) {
    double bucket = q[1]+q[2]+q[3];
    double mb = 190*(-.35*std::cos(bucket)-.32*std::sin(bucket));
    double ma = mb + (360*.5+190)*2.85*std::cos(q[1]+q[2]);
    double ml = ma + (560*.5+360+190)*3.65*std::cos(q[1]);
    return {0., -9.81*ml, -9.81*ma, -9.81*mb};
  }

  static double span(int j, double q) {
    using Point = std::complex<double>;
    Point r = std::polar(1., -q);
    if (j == 0) return q;
    if (j == 1) return std::abs(r*Point(1.7269,.7312)-Point(.472,-.357));
    if (j == 2) return std::abs(3.65+r*Point(-.7768,.2558)-Point(2.1816,.8777));
    // Same outer knuckle of the four-bar as the Gazebo visual plugin.
    Point g(2.4116,.0438), d = 2.85+r*Point(.3933,-.2316)-g;
    double n = std::abs(d), a = (.48*.48-.50*.50+n*n)/(2*n);
    double h = std::sqrt(std::max(0., .48*.48-a*a));
    return std::abs(g + d*Point(a,h)/n - Point(.3797,.503));
  }

  static double moment_arm(int j, double q) {
    constexpr double eps=1e-5;
    return j ? (span(j,q+eps)-span(j,q-eps))/(2*eps) : 1.;
  }

  // Sample the linkage once per physics step for both layers. Only the
  // command map may smooth the moment arm near a toggle.
  void sample(const Vector &q, const Vector &velocity) {
    for (int j=0;j<4;++j) {
      auto &c=circuit[j];
      c.length=span(j,q[j]);
      c.jacobian=moment_arm(j,q[j]);
      c.speed=c.jacobian*velocity[j];
    }
    if (!primed) preload(q);
  }

  // The caller chooses target or measured valve positions. All metered
  // oil is charged to the pump, including the arm crowd flow.
  static double allocate(const Vector &opening, Vector &supply) {
    double total=0.;
    for (int j=0;j<4;++j) {
      const auto &v=zx::valve[j];
      supply[j]=std::abs(opening[j])*(opening[j]>0. ? v.extend : v.retract);
      total+=supply[j];
    }
    const double share=total>zx::PUMP_FLOW ? zx::PUMP_FLOW/total : 1.;
    for (auto &flow : supply) flow*=share;
    return share;
  }

  // A controller switch closes valves but must retain trapped pressure.
  void close_valves() {
    pump=0.;
    for (auto &c : circuit) c.spool=c.supply=c.metered=0.;
  }
  void reset() {
    circuit={};
    pump=0.;
    primed=false;
  }

  // Chamber coordinates: positive spool extends a cylinder. DTT's joint
  // direction has to be converted by the signed linkage Jacobian upstream.
  Vector update_valves(double dt, const Vector &opening, bool stop=false) {
    Vector actual{};
    const double blend=lag>0. ? -std::expm1(-dt/lag) : 1.;
    for (int j=0;j<4;++j) {
      auto &c=circuit[j];
      const double target=std::isfinite(opening[j]) ? std::clamp(opening[j],-1.,1.) : 0.;
      c.spool+=blend*(target-c.spool);
      if (stop || std::abs(c.spool)<1e-7) c.spool=0.;
      actual[j]=c.spool;
    }
    return actual;
  }

  // Accept the already allocated pump-fed flow in m^3/s. The owner computes
  // shares after update_valves(), so valve lag/reversal cannot create flow.
  // pressure_a/b are integrated states, never inferred from a PD torque.
  void apply_flow(double dt, const Vector &supply, const Vector &velocity,
                  double relief=1., double swing_friction=0.) {
    pump=0.;
    for (int j=0;j<4;++j) {
      auto &c=circuit[j];
      const auto &v=zx::valve[j];
      c.supply=c.spool==0. ? 0. : std::max(0.,supply[j]);
      pump+=c.supply;
      c.metered=c.spool>0. ? c.supply/v.head : -c.supply/v.rod;
      const double va=j ? .0035+v.head*std::max(0.,c.length-short_span[j]) : .002;
      const double vb=j ? .0035+v.rod*std::max(0.,long_span[j]-c.length) : .002;
      const double compression=bulk*dt*(c.metered-c.speed);
      c.cap_a=j ? (c.spool>0. ? zx::P_RELIEF*relief : zx::P_PORT) : zx::P_SWING*relief;
      c.cap_b=j ? (c.spool<0. ? zx::P_RELIEF*relief : zx::P_PORT) : zx::P_SWING*relief;
      c.pa=std::clamp(c.pa+compression*v.head/va,0.,c.cap_a);
      c.pb=std::clamp(c.pb-compression*v.rod/vb,0.,c.cap_b);
      // Bleed equal opposing forces, preserving the load differential.
      const double bleed=std::min(c.pa*v.head,c.pb*v.rod) *
                         -std::expm1(-dt*std::abs(c.spool)/.025);
      c.pa-=bleed/v.head;
      c.pb-=bleed/v.rod;
      c.actuator=(c.pa*v.head-c.pb*v.rod)*c.jacobian;
      c.torque=c.actuator-(j ? damping[j]*velocity[j] : swing_drag(velocity[j],swing_friction));
    }
  }

  // Independent hydraulic mode retains its original velocity-to-valve map.
  void step(double dt, const Vector &q, const Vector &velocity, const Vector &request,
            bool stop=false) {
    sample(q,velocity);
    Vector opening{}, supply{};
    for (int j=0;j<4;++j) {
      const auto &v=zx::valve[j];
      const double demand=circuit[j].jacobian*request[j];
      opening[j]=demand*(demand>0. ? v.head/v.extend : v.rod/v.retract);
    }
    allocate(update_valves(dt,opening,stop),supply);
    apply_flow(dt,supply,velocity);
  }
};
}  // namespace grain
