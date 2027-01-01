#include "dtt_hydraulics.hpp"
#include <gtest/gtest.h>
#include <limits>

namespace grain {
using Axes = std::array<double, 4>;
constexpr Axes ready{0., -.529, 1.093, -.721};
constexpr Axes lower{-1.e10, -1.19, .48, -2.70};
constexpr Axes upper{1.e10, .12, 2.44, .25};
constexpr double dt=.002;

TEST(Dtt, NeutralSupportAndStop) {
  DttHydraulics h;
  const auto hold=Hydraulics::gravity_hold(ready);
  h.step(0.,ready,{},{},lower,upper);
  EXPECT_EQ(h.pump,0.);
  for (int j=0;j<4;++j) EXPECT_NEAR(h.circuit[j].torque,hold[j],1e-7);
  for (int k=0;k<25;++k) h.step(dt,ready,{},{.4,-.5,-.5,.5},lower,upper);
  const auto loaded=h.circuit;
  EXPECT_GT(h.pump,0.);
  for (int k=0;k<100;++k) h.step(dt,ready,{},{.4,-.5,-.5,.5},lower,upper,true);
  EXPECT_DOUBLE_EQ(h.pump,0.);
  for (int j=0;j<4;++j) {
    EXPECT_EQ(h.servo[j].velocity,0.);
    EXPECT_EQ(h.circuit[j].spool,0.);
    EXPECT_EQ(h.circuit[j].supply,0.);
    EXPECT_DOUBLE_EQ(h.circuit[j].pa,loaded[j].pa);
    EXPECT_DOUBLE_EQ(h.circuit[j].pb,loaded[j].pb);
  }
  EXPECT_NEAR(h.servo[1].reference_position,ready[1]+hold[1]/6e6,1e-12);
}

TEST(Dtt, NegativeBoomArmAndValveStepResponse) {
  DttHydraulics h;
  h.step(dt,ready,{},{0.,-.1,0.,0.},lower,upper);
  const auto &v=zx::valve[1];
  const auto &c=h.circuit[1];
  const auto &s=h.servo[1];
  ASSERT_LT(c.jacobian,0.);
  const double target=.1*std::abs(h.speed_arm(c.jacobian))*v.head/v.extend;
  EXPECT_NEAR(s.spool_target,target,1e-12);
  EXPECT_NEAR(c.spool,target*(1.-std::exp(-dt/.045)),1e-12);
  EXPECT_NEAR(c.supply,c.spool*v.extend,1e-12);
  EXPECT_NEAR(s.metered_velocity,c.supply/(v.head*c.jacobian),1e-12);
  EXPECT_LT(s.metered_velocity,0.);
  EXPECT_GT(s.metered_velocity,s.velocity);
  const double va=.0035+v.head*(c.length-1.59);
  const double preload=Hydraulics::gravity_hold(ready)[1]/(c.jacobian*v.head);
  EXPECT_NEAR(c.pa,preload+6e8*dt*c.supply/va,1e-6);
  EXPECT_EQ(c.pb,0.);
}

TEST(Dtt, SharedPumpAccountsForLagAndReversal) {
  DttHydraulics h;
  for (int k=0;k<400;++k) {
    const Axes command=k<200 ? Axes{2.,-2.,2.,2.} : Axes{-2.,2.,-2.,-2.};
    h.step(dt,ready,{},command,lower,upper);
    double total=0., target=0., demand=0.;
    Axes branch{};
    for (int j=0;j<4;++j) {
      const auto &c=h.circuit[j];
      const auto &v=zx::valve[j];
      branch[j]=std::abs(c.spool)*(c.spool>0. ? v.extend : v.retract);
      demand+=branch[j];
      total+=c.supply;
      target+=h.servo[j].supply_target;
    }
    if (!k) EXPECT_LT(total,zx::PUMP_FLOW);
    if (k==199) EXPECT_NEAR(total,zx::PUMP_FLOW,1e-12);
    EXPECT_NEAR(total,h.pump,1e-12);
    EXPECT_NEAR(total,std::min(demand,zx::PUMP_FLOW),1e-12);
    EXPECT_NEAR(target,zx::PUMP_FLOW,1e-12);
    for (int j=0;j<4;++j)
      EXPECT_NEAR(h.circuit[j].supply,branch[j]*std::min(1.,zx::PUMP_FLOW/demand),1e-12);
  }
}

TEST(Dtt, ArmCrowdHasNoUnmeteredRegeneration) {
  DttHydraulics h;
  for (int k=0;k<200;++k) h.step(dt,ready,{},{0.,0.,2.,0.},lower,upper);
  const auto &c=h.circuit[2];
  EXPECT_GT(c.spool*zx::valve[2].extend,zx::PUMP_FLOW);
  EXPECT_NEAR(c.supply,zx::PUMP_FLOW,1e-12);
  EXPECT_NEAR(c.metered,zx::PUMP_FLOW/zx::valve[2].head,1e-12);
}

TEST(Dtt, BlockedCylinderReliefNeutralPortAndBoundedReference) {
  DttHydraulics h;
  h.relief=.4;
  const auto &s=h.servo[1];
  const auto &c=h.circuit[1];
  const Axes command{0.,-1.,0.,0.};
  h.step(dt,ready,{},command,lower,upper);
  const double relief=zx::P_RELIEF*h.relief;
  EXPECT_LT(c.pa,relief);
  for (int k=0;k<1000;++k) h.step(dt,ready,{},command,lower,upper);
  EXPECT_NEAR(c.pa,relief,1.);
  EXPECT_NEAR(s.low,relief*zx::valve[1].head*c.jacobian,1e-6);
  EXPECT_NEAR(s.actuator,s.low,1e-6);
  EXPECT_NEAR(s.reference_position,ready[1]+s.low/6e6,1e-12);
  // External motion can compress a trapped chamber up to port protection.
  for (int k=0;k<100;++k) h.step(dt,ready,{0.,1.,0.,0.},{},lower,upper,true);
  EXPECT_EQ(c.pa,zx::P_PORT);
  EXPECT_EQ(c.supply,0.);
  EXPECT_NEAR(s.actuator,s.low,1e-6);
}

TEST(Dtt, ReverseHasResidualFlowThenBuildsRodPressure) {
  DttHydraulics h;
  const auto &s=h.servo[3];
  const auto &c=h.circuit[3];
  for (int k=0;k<150;++k) h.step(dt,ready,{},{0.,0.,0.,.5},lower,upper);
  const double previous=c.pa;
  const Axes reverse{0.,0.,0.,-.5};
  h.step(dt,ready,{},reverse,lower,upper);
  EXPECT_LT(s.velocity,0.);
  EXPECT_LT(s.spool_target,0.);
  EXPECT_GT(c.spool,0.);
  EXPECT_GT(s.metered_velocity,0.);
  EXPECT_GE(c.pa,previous);
  for (int k=0;k<500;++k) h.step(dt,ready,{},reverse,lower,upper);
  EXPECT_LT(c.spool,0.);
  EXPECT_LT(s.metered_velocity,0.);
  EXPECT_EQ(c.pb,zx::P_RELIEF);
  EXPECT_NEAR(s.actuator,s.low,1e-6);
}

TEST(Dtt, PressureTorqueAndDampingOnly) {
  DttHydraulics h;
  const Axes damping{75000.,85000.,23000.,1700.};
  const Axes velocity{.07,-.02,.02,.03};
  h.relief=.4;
  for (int k=0;k<300;++k) {
    h.step(dt,ready,velocity,{1.,-.1,.2,-.3},lower,upper);
    for (int j=0;j<4;++j) {
      const auto &c=h.circuit[j];
      const auto &s=h.servo[j];
      const auto &v=zx::valve[j];
      const double hydraulic=(c.pa*v.head-c.pb*v.rod)*c.jacobian;
      const double friction=j ? 0. : zx::SWING_FRICTION*std::tanh(velocity[j]/.02);
      EXPECT_NEAR(s.actuator,hydraulic,1e-8);
      EXPECT_NEAR(c.torque,hydraulic-damping[j]*velocity[j]-friction,1e-8);
      EXPECT_LE(s.actuator,s.high+1e-8);
      EXPECT_GE(s.actuator,s.low-1e-8);
    }
  }
  EXPECT_NEAR(h.circuit[0].pa,zx::P_SWING*h.relief,1.);
}

TEST(Dtt, ControllerSwitchAndWorldReset) {
  DttHydraulics h;
  for (int k=0;k<100;++k) h.step(dt,ready,{},{0.,-1.,0.,0.},lower,upper);
  const double loaded=h.circuit[1].pa;
  h.reset();
  h.step(0.,ready,{},{},lower,upper);
  EXPECT_EQ(h.pump,0.);
  EXPECT_EQ(h.circuit[1].pa,loaded);
  h.reset(true);
  h.step(0.,ready,{},{},lower,upper);
  EXPECT_LT(h.circuit[1].pa,loaded);
  EXPECT_NEAR(h.circuit[1].torque,Hydraulics::gravity_hold(ready)[1],1e-7);
}

TEST(Dtt, OutwardAtStopsAndInvalidCommands) {
  DttHydraulics h;
  Axes q{0.,lower[1],upper[2],lower[3]};
  h.step(dt,q,{},{std::numeric_limits<double>::quiet_NaN(),-1.,1.,-1.},lower,upper);
  EXPECT_EQ(h.pump,0.);
  for (int j=0;j<4;++j) {
    EXPECT_EQ(h.servo[j].spool_target,0.);
    EXPECT_GE(h.servo[j].reference_position,lower[j]);
    EXPECT_LE(h.servo[j].reference_position,upper[j]);
    EXPECT_TRUE(std::isfinite(h.circuit[j].torque));
  }
  h.step(dt,q,{},{0.,1.,-1.,1.},lower,upper);
  for (int j=1;j<4;++j) EXPECT_GT(h.circuit[j].supply,0.);
}

TEST(Dtt, SwingHalfStep) {
  auto run=[](double step) {
    DttHydraulics h;
    Axes q=ready, v{};
    double peak=0.;
    for (int k=0;k*step<2.;++k) {
      h.step(step,q,v,{k*step<.5 ? .4 : 0.,0.,0.,0.},lower,upper);
      const auto &c=h.circuit[0];
      peak=std::max({peak,c.pa,c.pb});
      v[0]+=step*c.torque/14000.;
      q[0]+=step*v[0];
    }
    EXPECT_GT(q[0],0.);
    EXPECT_NEAR(v[0],0.,.02);
    return std::make_pair(q[0],peak);
  };
  auto coarse=run(.002), fine=run(.001);
  EXPECT_NEAR(coarse.first,fine.first,.0001);
  EXPECT_NEAR(coarse.second,fine.second,.02*fine.second);
}
}  // namespace grain
