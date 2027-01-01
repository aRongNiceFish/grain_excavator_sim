#include "fluid.hpp"
#include <gtest/gtest.h>

namespace grain {
using Axes = std::array<double, 4>;
constexpr Axes ready{0., -.529, 1.093, -.721};

TEST(Fluid, PinsAndGravity) {
  Hydraulics f;
  f.step(.002, ready, {}, {});
  // Reference from the scaled upstream Linkage.state in flow_plan.py.
  Axes lengths{0., 1.97003330, 1.34020574, 2.46533160};
  Axes jac{1., -.56334247, .79950039, .17797470};
  for (int j=0; j<4; ++j) {
    EXPECT_NEAR(f.circuit[j].length, lengths[j], 1e-7);
    EXPECT_NEAR(f.circuit[j].jacobian, jac[j], 1e-7);
  }
  EXPECT_LT(f.circuit[1].torque, -30000.);
  EXPECT_LT(f.circuit[2].torque, 0.);
  EXPECT_GT(f.circuit[3].torque, 0.);
  EXPECT_EQ(f.pump, 0.);
}

TEST(Fluid, SharedSupplyAndBlockedCylinder) {
  Hydraulics f;
  Axes demand{2.,-2.,2.,2.};
  f.step(.002, ready, {}, demand);
  EXPECT_GT(f.circuit[1].spool, 0.);
  EXPECT_LT(f.circuit[1].spool, .1);
  for (int k=0; k<500; ++k) f.step(.002, ready, {}, demand);
  double total = 0.;
  for (const auto &a : f.circuit) {
    EXPECT_GT(a.supply, 0.);
    EXPECT_LE(a.pa, zx::P_RELIEF);
    EXPECT_GE(a.pb, 0.);
    total += a.supply;
  }
  EXPECT_NEAR(total, zx::PUMP_FLOW, 1e-12);
  EXPECT_DOUBLE_EQ(f.circuit[1].pa, zx::P_RELIEF);
  f.step(.002, ready, {}, demand, true);
  EXPECT_EQ(f.pump, 0.);
  EXPECT_EQ(f.circuit[1].spool, 0.);
  for (int k=0; k<200; ++k) f.step(.002,ready,{0.,1.,0.,0.},{},true);
  EXPECT_DOUBLE_EQ(f.circuit[1].pa, zx::P_PORT);
}

TEST(Fluid, RetractAndBrake) {
  Hydraulics f;
  for (int k=0; k<250; ++k) f.step(.002, ready, {}, {0.,0.,0.,-1.});
  EXPECT_DOUBLE_EQ(f.circuit[3].pb, zx::P_RELIEF);
  EXPECT_LT(f.circuit[3].torque, 0.);
  f.step(.002, ready, {.5,0.,0.,0.}, {}, true);
  EXPECT_LT(f.circuit[0].torque, 0.);
}

TEST(Fluid, BleedPreservesDifferentialForce) {
  Hydraulics f;
  f.sample(ready,{});
  auto &c=f.circuit[1];
  const auto &v=zx::valve[1];
  c.pa=8e6;
  c.pb=5e6;
  const double force=c.pa*v.head-c.pb*v.rod;
  // Match piston displacement to inlet flow to isolate common pressure bleed.
  f.update_valves(.002,{0.,1.,0.,0.});
  Axes supply{0.,.001,0.,0.}, velocity{};
  velocity[1]=supply[1]/(v.head*c.jacobian);
  f.sample(ready,velocity);
  f.apply_flow(.002,supply,velocity);
  EXPECT_GT(c.pa,0.);
  EXPECT_GT(c.pb,0.);
  EXPECT_LT(c.pa,8e6);
  EXPECT_LT(c.pb,5e6);
  EXPECT_NEAR(c.actuator,force*c.jacobian,1e-8);
}

// Integrate an isolated house inertia for a 0.5 s pulse and 1.5 s coast.
TEST(Fluid, HalfStep) {
  auto run = [](double dt) {
    Hydraulics f;
    Axes q = ready, v{};
    double peak = 0., volume = 0.;
    for (int k=0; k*dt<2.; ++k) {
      f.step(dt, q, v, {k*dt < .5 ? .4 : 0.,0.,0.,0.});
      const auto &m = f.circuit[0];
      peak = std::max({peak,m.pa,m.pb});
      volume += m.supply*dt;
      v[0] += dt*m.torque/14000.;
      q[0] += dt*v[0];
    }
    EXPECT_NEAR(volume/zx::valve[0].head, .2, .00001);
    EXPECT_GT(q[0], 0.);
    EXPECT_LT(q[0], volume/zx::valve[0].head);
    EXPECT_NEAR(v[0], 0., .02);
    return std::make_pair(q[0],peak);
  };
  auto coarse = run(.002), fine = run(.001);
  EXPECT_NEAR(coarse.first,fine.first,.0001);
  EXPECT_NEAR(coarse.second,fine.second,.02*fine.second);
}
}  // namespace grain

