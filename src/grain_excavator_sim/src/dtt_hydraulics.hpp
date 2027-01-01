#pragma once
// Adapted from Construction Site Simulation (Apache-2.0), revision 201ea9f,
// phase2/hydraulics.py and excavator_server.py (_hydraulics, hydraulics_kernel).
// Copyright 2026 DigitalTwin Technology GmbH and the Construction Site Simulation contributors.
// C++ command/flow supervisor cascaded with this project's chamber pressure model.
#include "fluid.hpp"

namespace grain {

class DttHydraulics {
  using Vector=std::array<double,4>;
  static constexpr Vector kp{1.6e6,6.e6,2.e6,2.e5};
  Vector reference{};
  bool initialized=false, stopped=false;
  Hydraulics pressure;

 public:
  struct Servo {
    double velocity{}, low{}, high{}, actuator{};
    double spool_target{}, supply_target{}, metered_velocity{}, reference_position{};
  };
  std::array<Servo,4> servo{};
  std::array<Circuit,4> circuit{};
  double pump=0.;
  double relief=1.;  // powered chamber limit; neutral cylinder ports retain P_PORT

  // A mode switch retains pressure. A world reset discards all fluid state.
  void reset(bool clear_pressure=false) {
    initialized=stopped=false;
    reference={};
    servo={};
    if (clear_pressure) pressure.reset();
    else pressure.close_valves();
    circuit=pressure.circuit;
    pump=0.;
  }

  static double speed_arm(double j) {
    return std::copysign(std::pow(std::pow(j,4)+std::pow(zx::J_MIN,4),.25),j);
  }

  // Planning only. At reduced relief even unloaded swing may be torque
  // limited well below its flow-limited speed. Solve drag(omega) = T_max.
  static double swing_speed_limit(double fraction) {
    const double torque=zx::P_SWING*fraction*zx::valve[0].head;
    double lo=0., hi=zx::SWING_SPEED;
    for (int i=0;i<40;++i) {
      const double mid=(lo+hi)*.5;
      if (Hydraulics::swing_drag(mid,zx::SWING_FRICTION)>torque) hi=mid;
      else lo=mid;
    }
    return hi;
  }

  void step(double dt, const Vector &q, const Vector &qd, const Vector &command,
            const Vector &lower, const Vector &upper, bool stop=false) {
    if (!initialized || (stop && !stopped)) {
      const auto hold=Hydraulics::gravity_hold(q);
      for (int j=0;j<4;++j) reference[j]=q[j]+hold[j]/kp[j];
      initialized=true;
    }
    stopped=stop;
    pressure.sample(q,qd);
    Vector opening{}, target_supply{}, supply{};
    for (int j=0;j<4;++j) {
      auto &s=servo[j];
      const double jac=pressure.circuit[j].jacobian;
      double request=stop || !std::isfinite(command[j]) ? 0. : command[j];
      if ((q[j]<=lower[j] && request<0.) || (q[j]>=upper[j] && request>0.)) request=0.;
      const double arm=j ? speed_arm(jac) : 1.;
      const bool extending=request*jac>0.;
      const auto &v=zx::valve[j];
      const double area=extending ? v.head : v.rod;
      const double max_flow=extending ? v.extend : v.retract;
      const double vmax=j ? max_flow/(area*std::abs(arm)) : zx::SWING_SPEED;
      const double joint_spool=std::clamp(request/vmax,-1.,1.);
      opening[j]=joint_spool*std::copysign(1.,jac);
      s.spool_target=opening[j];
      s.velocity=joint_spool*vmax;
    }

    // The static allocation predicts the requested speed for supervision.
    // Only the lagged openings draw oil, including during a reversal.
    const double target_share=Hydraulics::allocate(opening,target_supply);
    const auto actual=pressure.update_valves(dt,opening,stop);
    Hydraulics::allocate(actual,supply);
    pressure.apply_flow(dt,supply,qd,relief,zx::SWING_FRICTION);
    circuit=pressure.circuit;
    pump=pressure.pump;

    for (int j=0;j<4;++j) {
      const auto &c=circuit[j];
      auto &s=servo[j];
      s.supply_target=target_supply[j];
      s.velocity*=target_share;
      const auto &v=zx::valve[j];
      const double push=c.cap_a*v.head*c.jacobian;
      const double pull=-c.cap_b*v.rod*c.jacobian;
      s.low=std::min(push,pull);
      s.high=std::max(push,pull);
      // Bounded reference is supervisory state, not a parallel PD torque.
      // The pressure integrator is the sole source of actuator torque.
      double r=std::clamp(reference[j]+s.velocity*dt,lower[j],upper[j]);
      r=std::clamp(r,q[j]+s.low/kp[j],q[j]+s.high/kp[j]);
      reference[j]=std::clamp(r,lower[j],upper[j]);
      s.reference_position=reference[j];
      s.actuator=c.actuator;
      s.metered_velocity=std::abs(c.jacobian)>1e-6 ? c.metered/c.jacobian : 0.;
    }
  }
};
}  // namespace grain
