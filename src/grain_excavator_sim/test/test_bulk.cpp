#include "bulk/transfer.hpp"
#include <random>
#include <gtest/gtest.h>
using namespace grain::bulk;

TEST(Bulk, PhysicalParameters) {
  Material m;
  EXPECT_NEAR(m.repose_angle_deg(),25.,1.e-10);
  EXPECT_DOUBLE_EQ(m.mu_static,std::tan(25.*M_PI/180.));
  EXPECT_DOUBLE_EQ(m.friction(0.,0.),m.mu_static);
  EXPECT_GT(m.friction(5.,2000),m.mu_static);
  EXPECT_LT(m.friction(5.,2000),m.friction(5.,500));
  EXPECT_LT(m.friction(5.,500),m.mu_fast);
  m.i0=0.;
  EXPECT_THROW(Layer(20,.1,m),std::invalid_argument);
  EXPECT_THROW(Layer(-1,.1),std::invalid_argument);
}

TEST(Bulk, BelowYieldPileAtRest) {
  Layer l(81,.05);
  for (int k=0;k<l.n*l.n;++k)
    l.h[k]=std::max(0.,.6-.45*std::hypot(l.x(k),l.y(k)));
  const auto initial=l.h;
  for (int t=0;t<10;++t) l.step(.5);
  EXPECT_EQ(l.h,initial);
}

TEST(Bulk, ColumnCollapse) {
  Layer l(121,.05);
  for (int k=0;k<l.n*l.n;++k)
    if (std::max(std::abs(l.x(k)),std::abs(l.y(k)))<.4) l.h[k]=1.;
  const auto initial=l.volume();
  for (int t=0;t<60;++t) {
    l.step(.05);
    ASSERT_NEAR(l.volume(),initial,1.e-10);
    ASSERT_GE(*std::min_element(l.h.begin(),l.h.end()),0.);
  }
  EXPECT_GT(l.height(.6,0),.01);
  EXPECT_LT(l.height(0,0),.8);
  const auto settled=l.h;
  l.step(1.);
  double steepest=0.;
  for (int k=0;k<l.n*l.n;++k) {
    ASSERT_NEAR(l.h[k],settled[k],1.e-6);
    ASSERT_NEAR(l.h[k],l.h[l.n*l.n-1-k],1.e-9);
    if (k%l.n) steepest=std::max(steepest,std::abs(l.h[k]-l.h[k-1])/l.dx);
  }
  EXPECT_LE(steepest,l.material.mu_static+.001);
  EXPECT_GT(steepest,.2);
}

TEST(Bulk, PlateOpposesMotion) {
  Material m;
  const double force=plate_drag(m,1.36,.15,.5);
  EXPECT_LT(force,0.);
  EXPECT_LT(plate_drag(m,1.36,.30,.5),2*force);
  EXPECT_NEAR(plate_drag(m,1.36,.15,-.5),-force,1e-10);
  EXPECT_DOUBLE_EQ(plate_drag(m,1.36,0.,.5),0.);
  EXPECT_DOUBLE_EQ(plate_drag(m,1.36,.15,0.),0.);
  EXPECT_GT(-plate_drag(m,1.36,.15,.05),.6*std::abs(force));
}

static grain::BucketProfile profile() {
  return {{{-.30,-.01},{.16,-.035},{.32,-.18},{.37,-.35},{.32,-.455},
           {.16,-.525},{-.13,-.56},{-.455,-.545},{-.71,-.525}},.6875};
}
static Pose pinAt(double x,double z,double degrees) {
  Pose p=Pose::Identity();
  p.translation()=Vec(x,0,z);
  p.rotate(Eigen::AngleAxisd(degrees*M_PI/180.,Vec::UnitY()));
  return p;
}
TEST(Bulk, ScoopLiftTipAndSettle) {
  Transfer t(100,.1,{},profile());
  for (int i=0;i<10000;++i)
    t.bed.h[i]=std::clamp(.75-.48*std::hypot(t.bed.x(i)-1,t.bed.y(i)),0.,.4);
  const double initial=t.total();
  double peak=0.;
  auto step=[&](Pose p){
    t.step(p,.01);
    peak=std::max(peak,t.drag);
    EXPECT_NEAR(t.total(),initial,1.e-9);
    EXPECT_TRUE(t.force.allFinite() && t.torque.allFinite());
  };
  for(int i=0;i<=200;++i) step(pinAt(2.5-i*.006,.79,-9));
  const double load=t.bucket.volume();
  EXPECT_GT(load,.04);
  EXPECT_GT(peak,100.);
  for(int i=1;i<=100;++i) step(pinAt(1.3, .79+.012*i,-9+.56*i));
  EXPECT_GT(t.bucket.volume(),.8*load);
  EXPECT_NEAR(t.force.z(),-gravity*750.*t.bucket.volume(),1.e-7);
  for(int i=1;i<=200;++i) step(pinAt(1.3-.016*i,1.99,47));
  for(int i=1;i<=150;++i) step(pinAt(-1.9,1.99,47-.96*i));
  for(int i=1;i<=300;++i) step(pinAt(-1.9,1.99,-97));
  EXPECT_LT(t.bucket.volume(),.1*load);
  EXPECT_DOUBLE_EQ(t.airborne(),0.);
  EXPECT_DOUBLE_EQ(t.escaped,0.);
  double delivered=0;
  for(int k=0;k<10000;++k) if(t.bed.x(k)<-1.) delivered+=t.bed.h[k]*.01;
  EXPECT_GT(delivered,.6*load);
}

TEST(Bulk, DiagonalYield) {
  Layer l(20,.1);
  for (int k=0;k<400;++k) l.h[k]=1.+.39*(l.x(k)+l.y(k));
  const auto initial=l.h;
  l.step(.05);
  // Both Cartesian slopes are subcritical, their resultant is supercritical.
  EXPECT_NE(l.h,initial);
  EXPECT_NEAR(l.volume(),4.,1.e-10);
}

TEST(Bulk, CapacityResetAndBoundary) {
  Transfer t(20,.1,{},profile());
  const double added=t.bucket.admit(0.,1.);
  EXPECT_GT(added,.01);
  EXPECT_LT(added,.1);
  EXPECT_DOUBLE_EQ(t.bucket.admit(0.,1.),0.);
  EXPECT_NEAR(t.bucket.volume(),added,1.e-10);
  t.falling.push_back({Vec(.99,0.,1.),Vec(3.,0.,0.),.01});
  t.step(pinAt(0.,1.,0.),.01);
  EXPECT_DOUBLE_EQ(t.escaped,.01);
  EXPECT_NEAR(t.total(),added+.01,1.e-10);
  std::vector<double> flat(400,.2);
  t.reset(flat);
  EXPECT_DOUBLE_EQ(t.bucket.volume(),0.);
  EXPECT_DOUBLE_EQ(t.escaped,0.);
  EXPECT_DOUBLE_EQ(t.airborne(),0.);
  EXPECT_TRUE(t.force.isZero() && t.torque.isZero());
  t.step(pinAt(0.,1.,0.),.01);
  EXPECT_EQ(t.bed.h,flat);
  EXPECT_THROW(t.step(pinAt(0.,1.,0.),0.),std::invalid_argument);
  EXPECT_THROW(t.reset({}),std::invalid_argument);
}

TEST(Bulk, EmptyBedDoesNotCreateLoad) {
  Transfer t(40,.1,{},profile());
  for (int i=0;i<100;++i) t.step(pinAt(1.5-.01*i,.7,-9.),.01);
  EXPECT_TRUE(t.force.isZero());
  EXPECT_TRUE(t.torque.isZero());
  EXPECT_DOUBLE_EQ(t.total(),0.);
}

TEST(Bulk, ClosedWallsAndTimeResolution) {
  Layer a(36,.05), b(36,.05);
  for (int k=0;k<36*36;++k)
    if (a.x(k)<-.35 && a.y(k)<-.35) a.h[k]=b.h[k]=.6;
  const double initial=a.volume();
  for (int i=0;i<200;++i) {
    a.step(.01);
    b.step(.005);
    b.step(.005);
  }
  EXPECT_NEAR(a.volume(),initial,1.e-10);
  EXPECT_NEAR(b.volume(),initial,1.e-10);
  double diff=0;
  for (int i=0;i<36*36;++i) diff+=std::abs(a.h[i]-b.h[i])*a.dx*a.dx;
  EXPECT_LT(diff,.1*initial);
}

TEST(Bulk, MeshSensitivity) {
  // Same 0.8 x 0.8 x 1 m column aligned to all three meshes. Measure
  // runout to the last wet face on the centreline with a 1 mm threshold.
  std::array<double,3> radius{};
  for (int level=0;level<3;++level) {
    const int n=60<<level;
    Layer l(n,6./n);
    for (int k=0;k<n*n;++k)
      if (std::max(std::abs(l.x(k)),std::abs(l.y(k)))<.4) l.h[k]=1.;
    for (int i=0;i<100;++i) l.step(.02);
    ASSERT_NEAR(l.volume(),.64,1.e-10);
    for (int i=0;i<n;++i)
      if (l.h[n*n/2+i]>.001) radius[level]=l.x(i)+.5*l.dx;
    EXPECT_GT(radius[level],.4);
    EXPECT_LT(radius[level],3.);
  }
  EXPECT_NEAR(radius[1],radius[2],.1);
  EXPECT_NEAR(radius[0],radius[2],.25);
}

TEST(Bulk, ReposeThreshold) {
  for (double deg : {24.,25.,26.}) {
    Layer bed(41,.1);
    const double slope=std::tan(deg*M_PI/180.);
    for(int k=0;k<bed.n*bed.n;++k)
      bed.h[k]=std::max(0.,slope*(1.-std::hypot(bed.x(k),bed.y(k))));
    const auto initial=bed.h;
    const double volume=bed.volume();
    bed.step(1.);
    EXPECT_NEAR(bed.volume(),volume,1.e-10);
    if (deg>25.) EXPECT_LT(bed.height(0,0),slope-.001);
    else for (size_t i=0;i<initial.size();++i) EXPECT_NEAR(bed.h[i],initial[i],1.e-12);
  }
  Material m;
  m.bed_damping=-1.;
  EXPECT_THROW(Layer(10,.1,m),std::invalid_argument);
}

TEST(Bulk, ReposeAfterPouring) {
  // Start on bare floor. Measure the deposit, independently of the
  // cone initialization, by fitting height versus radius on the flanks.
  for (double dx : {.1,.05}) for (int steps : {200,500}) {
    SCOPED_TRACE(::testing::Message()<<"dx="<<dx<<" input duration="<<steps*.01);
    Layer bed(int(3./dx)+1,dx);
    for (int i=0;i<steps;++i) {
      bed.h[bed.cell(0,0)]+=.5/steps/(dx*dx);
      bed.step(.01);
    }
    // Require two consecutive quiet half-seconds within 15 s of shutoff.
    int quiet=0;
    for (int window=0;window<30 && quiet<2;++window) {
      const auto before=bed.h;
      for (int i=0;i<50;++i) bed.step(.01);
      double change=0.;
      for (size_t k=0;k<before.size();++k)
        change=std::max(change,std::abs(before[k]-bed.h[k]));
      quiet=change<=1.e-6 ? quiet+1 : 0;
    }
    ASSERT_EQ(quiet,2);
    EXPECT_NEAR(bed.volume(),.5,1.e-10);
    const double peak=*std::max_element(bed.h.begin(),bed.h.end());
    double r=0.,z=0.,rr=0.,rz=0.;
    int count=0;
    for (int k=0;k<bed.n*bed.n;++k) {
      const double h=bed.h[k], radius=std::hypot(bed.x(k),bed.y(k));
      if (h<=.2*peak || h>=.8*peak) continue;
      r+=radius;
      z+=h;
      rr+=radius*radius;
      rz+=radius*h;
      ++count;
    }
    ASSERT_GT(count,20);
    ASSERT_GT(count*rr-r*r,0.);
    const double angle=std::atan((r*z-count*rz)/(count*rr-r*r))*180./M_PI;
    RecordProperty("angle_"+std::to_string(std::lround(dx*100))+"cm_"+
                   std::to_string(steps/100)+"s",std::to_string(angle));
    EXPECT_NEAR(angle,25.,.5);
  }
}

namespace grain::bulk {
struct CavityProbe {
  static void permute(Cavity &c) {
    std::mt19937 engine(25);
    std::shuffle(c.faces_.begin(),c.faces_.end(),engine);
  }
  static double difference(const Cavity &a,const Cavity &b) {
    double err=0.;
    for (size_t i=0;i<a.cells_.size();++i)
      err=std::max(err,std::abs(a.cells_[i].fill-b.cells_[i].fill));
    return err;
  }
};
}

TEST(Bulk, FullCapacityMatchesAdmissibleVolume) {
  Cavity c(profile());
  EXPECT_GT(c.capacity(),.5);
  for (int j=0;j<14;++j) c.admit((j-6.5)*c.width()/14.,1.);
  EXPECT_NEAR(c.volume(),c.capacity(),1.e-10);
  EXPECT_DOUBLE_EQ(c.admit(0.,.1),0.);
  c.clear();
  EXPECT_DOUBLE_EQ(c.volume(),0.);
}

TEST(Bulk, CavityOrderAndDischarge) {
  Cavity a(profile());
  double initial=0.;
  for(int j=0;j<14;++j) initial+=a.admit((j-6.5)*a.width()/14.,.012);
  Cavity b=a;
  CavityProbe::permute(b);
  Material m;
  std::vector<Stream> pa,pb;
  auto last=pinAt(0.,1.5,0.);
  double drained=0.,max_diff=0.;
  for (int i=1;i<=700;++i) {
    // Hold level, curl, hold loaded, tip and drain without any bed contact.
    const double pitch=47.*std::clamp((i-100)/150.,0.,1.)-144.*std::clamp((i-350)/250.,0.,1.);
    auto p=pinAt(0.,1.5,pitch);
    const double release=a.flow(m,p,last,.01,pa);
    const double second=b.flow(m,p,last,.01,pb);
    drained+=release;
    Vec ca,cb;
    const double v=a.volume(&ca);
    EXPECT_NEAR(v+drained,initial,1.e-10);
    EXPECT_NEAR(v,b.volume(&cb),1.e-10);
    EXPECT_NEAR(release,second,1.e-10);
    if (v>1.e-6) EXPECT_LT((ca-cb).norm(),1.e-8);
    if (i==350) {
      EXPECT_GT(v,.8*initial);
      EXPECT_NEAR(ca.y(),0.,1.e-9);
    }
    max_diff=std::max(max_diff,CavityProbe::difference(a,b));
    last=p;
  }
  EXPECT_LT(max_diff,1.e-7);
  EXPECT_GT(drained,.9*initial);
  double emitted=0.;
  for (const auto &parcel:pa) emitted+=parcel.volume;
  EXPECT_NEAR(emitted,drained,1.e-10);
}

TEST(Bulk, ProfileBoundsAndLipAdmission) {
  auto shape=profile();
  for (auto &p:shape.outline) p.first+=.55;
  shape.half_width=.30;
  Cavity c(shape);
  Vec center;
  EXPECT_NEAR(c.width(),.6,1.e-10);
  EXPECT_NEAR(c.admit(.05,.0001),.0001,1.e-10);
  EXPECT_NEAR(c.volume(&center),.0001,1.e-10);
  EXPECT_LT(center.x(),shape.outline.back().first+.10);
  EXPECT_GT(c.admit(.05,.1),.01);
  shape.half_width=0.;
  EXPECT_THROW((Cavity{shape}),std::invalid_argument);
}

TEST(Bulk, FlatBedStripForceMomentAndPickup) {
  // Known uniform depth. All 28 strips must see the pre-cut surface.
  for (double depth:{.05,.15,.25}) for (double speed:{-.3,0.,.1,.4}) {
    Transfer t(64,.1,{},profile());
    std::fill(t.bed.h.begin(),t.bed.h.end(),depth+.1);
    const auto initial=t.total();
    auto p=pinAt(1.,.636,0.);
    t.step(p,.01);
    p.translation().x()-=speed*.01;
    t.step(p,.01);
    const double fx=-plate_drag(t.bed.material,t.bucket.width(),depth,speed);
    EXPECT_NEAR(t.contact_force.x(),fx,1.e-8);
    EXPECT_NEAR(t.contact_force.z(),0.,1.e-8);
    EXPECT_NEAR(t.contact_torque.y(),-.536*fx,1.e-8);
    EXPECT_NEAR(t.contact_torque.z(),0.,1.e-8);
    const double swept=t.bucket.width()*depth*std::max(speed,0.)*.01;
    EXPECT_NEAR(initial-t.bed.volume(),swept,1.e-9);
    EXPECT_NEAR(t.bucket.volume()+t.airborne(),swept,1.e-9);
    EXPECT_NEAR(t.total(),initial,1.e-9);
    EXPECT_LE(t.contact_force.dot(Vec(-speed,0.,0.)),1.e-10);
  }
}

TEST(Bulk, BallisticDepositLedger) {
  Transfer t(40,.1,{},profile());
  t.falling.push_back({Vec(0.,0.,.0004),Vec(.1,0.,0.),.01});
  const auto p=pinAt(0.,2.,0.);
  t.step(p,.01);
  const Vec v(.1,0.,-.01*gravity);
  EXPECT_NEAR((t.deposited_momentum-7.5*v).norm(),0.,1.e-10);
  EXPECT_NEAR(t.deposited_energy,.5*7.5*v.squaredNorm(),1.e-10);
  EXPECT_NEAR(t.total(),.01,1.e-10);
  t.reset(std::vector<double>(1600));
  EXPECT_DOUBLE_EQ(t.deposited_energy,0.);
  EXPECT_TRUE(t.deposited_momentum.isZero());
}

TEST(Bulk, RotationThresholdAndSubcriticalCreep) {
  for (double deg:{0.,22.5,45.}) for (double slope:{24.9,25.1}) {
    Layer l(31,.08);
    const double a=deg*M_PI/180.;
    for (int k=0;k<l.n*l.n;++k)
      l.h[k]=1.-std::tan(slope*M_PI/180.)*(l.x(k)*cos(a)+l.y(k)*sin(a));
    auto before=l.h;
    const double mass=l.volume();
    for(int i=0;i<20;++i) l.step(.1);
    if (slope<25.) EXPECT_EQ(l.h,before);
    else EXPECT_NE(l.h,before);
    EXPECT_NEAR(l.volume(),mass,1.e-9);
    EXPECT_GE(*std::min_element(l.h.begin(),l.h.end()),0.);
    EXPECT_GE(l.balance().kinetic,0.);
    EXPECT_TRUE(std::isfinite(l.peak_fr));
  }
}

TEST(Bulk, BuriedMouthCannotDischargeIntoPackedBed) {
  Transfer t(50,.10,{},profile());
  std::fill(t.bed.h.begin(),t.bed.h.end(),1.9);
  const double held=t.bucket.admit(0.,.02);
  const auto pin=pinAt(0.,1.,-97.);
  for(int i=0;i<80;++i) t.step(pin,.01);
  EXPECT_NEAR(t.bucket.volume(),held,1.e-10);
  EXPECT_NEAR(t.airborne(),0.,1.e-10);
  EXPECT_DOUBLE_EQ(t.deposited_energy,0.);
  for (int i=0;i<200;++i) t.step(pinAt(0.,3.,-97.),.01);
  EXPECT_LT(t.bucket.volume(),.10*held);
  EXPECT_GT(t.deposited_energy,0.);
}
