#include "excavation.hpp"
#include <gtest/gtest.h>

namespace grain::dig {
TEST(Autonomy, IkAndHydraulicRetiming) {
  const Pose q=ik(5.56,1.70,-9.,0.);
  EXPECT_NEAR(q[1],-.52916,1e-4);
  EXPECT_NEAR(q[2],1.09276,1e-4);
  EXPECT_NEAR(q[3],-.72068,1e-4);
  const double time=duration(q,ik(4.1,.70,-9.,0.),2.);
  EXPECT_GT(time,2.);
  auto swing=q;
  swing[0]=M_PI_2;
  EXPECT_GE(duration(q,swing,.1),1.5*M_PI_2/(.85*zx::SWING_SPEED));
  const double limit=DttHydraulics::swing_speed_limit(.45);
  EXPECT_NEAR(Hydraulics::swing_drag(limit,zx::SWING_FRICTION),
              .45*zx::P_SWING*zx::valve[0].head,1e-5);
  EXPECT_LT(limit,DttHydraulics::swing_speed_limit(1.));
  EXPECT_GE(duration(q,swing,2.2,limit),1.5*M_PI_2/(.85*limit));
  EXPECT_EQ(duration(q,ik(4.1,.70,-9.,0.),2.,limit),time);
  EXPECT_THROW(ik(20.,2.,0.,0.),std::domain_error);
}

TEST(Autonomy, HeightMapChoosesReachableMaterialSweep) {
  Terrain map;
  for(double x=2.85;x<5.65;x+=.1)
    for(double y=-.85;y<.86;y+=.1) map.add(x,y,0.);
  for(double x=3.5;x<4.8;x+=.08)
    for(double y=-.52;y<.53;y+=.08) {
      map.add(x,y,0.);
      map.add(x,y,.38);
    }
  ASSERT_GT(map.observed(),Terrain::nx*Terrain::ny*.80);
  const auto cut=map.select(.30);
  ASSERT_TRUE(cut.has_value());
  EXPECT_GT(cut->surface,.35);
  EXPECT_LT(cut->tooth_z,cut->surface);
  // The pile spans x=3.5..4.8 m. A 1.30 m stroke from about 5.6 m covers it
  // completely, so the planner takes the shortest stroke that does so.
  EXPECT_NEAR(cut->entry-cut->end,1.30,1e-12);
  EXPECT_GE(cut->tooth_at(cut->depth_max),.055-1e-9);
  auto short_cut=map.select(.32,0,[](const Cut &c){return c.entry-c.end<1.2;});
  ASSERT_TRUE(short_cut);
  EXPECT_NEAR(short_cut->entry-short_cut->end,1.15,1e-12);
  EXPECT_GE(short_cut->tooth_at(short_cut->depth_max),.055-1e-9);
  EXPECT_LT(std::abs(cut->yaw),.05);
}

TEST(Autonomy, SweptVolumeTracksTrajectoryDepthAndObservedCells) {
  Terrain flat;
  for(int i=0;i<Terrain::nx*Terrain::ny;++i)
    flat.add(Terrain::x(i),Terrain::y(i),.40);
  const Cut cut{0.,5.56,4.10,.40,.24,.02,.32,false};
  const double deep=flat.swept(cut,.32);
  const double shallow=flat.swept(cut,.16);
  const double band=flat.available(cut,cut.tooth_at(.32));
  EXPECT_GT(deep,0.);
  // Dynamic sweep stays below the static band, which ignores the curved
  // trajectory and counts the whole rectangle at one flat tooth height.
  EXPECT_LE(deep,band+1e-6);
  EXPECT_NEAR(shallow,deep*.5,.02);
  // Deepening never reduces the swept volume.
  EXPECT_GE(flat.swept(cut,.32,true),deep-1e-9);
  // Columns the tooth never passes over contribute nothing.
  Terrain far;
  for(double x=2.85;x<5.65;x+=.1)
    for(double y=-.85;y<.86;y+=.1) far.add(x,y,0.);
  far.add(3.05,.80,.40);
  EXPECT_DOUBLE_EQ(far.swept(cut,.32),0.);
}

TEST(Autonomy, LongerStrokeChosenWhenItCarriesMoreMaterial) {
  Terrain pile;
  for(double x=2.85;x<5.65;x+=.1)
    for(double y=-.85;y<.86;y+=.1) pile.add(x,y,0.);
  // A thick bed longer than the old 1.46 m maximum stroke.
  for(double x=3.2;x<5.3;x+=.08)
    for(double y=-.5;y<.51;y+=.08) {
      pile.add(x,y,0.);
      pile.add(x,y,.36);
    }
  const auto cut=pile.select(.32);
  ASSERT_TRUE(cut);
  EXPECT_GT(cut->entry-cut->end,1.46);
  const Cut short_cut{cut->yaw,cut->entry,cut->entry-1.46,cut->surface,
                      cut->surface-.5*cut->depth_max,.02,cut->depth_max,false};
  EXPECT_GT(pile.swept(*cut,cut->depth_max),
            pile.swept(short_cut,short_cut.depth_max)+.02);
}

TEST(Autonomy, FillTargetPrefersShorterStrokeOverSurplus) {
  Terrain flat;
  for(int i=0;i<Terrain::nx*Terrain::ny;++i)
    flat.add(Terrain::x(i),Terrain::y(i),.40);
  LoadHistory loads;
  loads.capacity=.10;
  loads.recovery=.5;
  const auto cut=flat.select(.32,0,[](const Cut &){return true;},loads,1.,false,false);
  ASSERT_TRUE(cut);
  // Every stroke saturates the 0.10 m3 target; the planner should not pay
  // for a longer stroke that predicts no extra retained volume.
  EXPECT_LE(cut->entry-cut->end,1.46+1e-12);
  EXPECT_NEAR(cut->entry-cut->end,1.15,1e-12);
}

TEST(Autonomy, RejectsFloorRailsOutliersAndIsolatedReturns) {
  Terrain map;
  map.add(4.05,.05,0.);
  map.add(4.05,1.05,.28);
  map.add(4.05,.15,NAN);
  map.add(4.05,.25,1.5);
  EXPECT_EQ(map.observed(),1u);
  EXPECT_DOUBLE_EQ(map.volume(),0.);
  EXPECT_FALSE(map.select(.32));
  map.add(4.05,.05,.16);
  EXPECT_FALSE(map.select(.32));
}

TEST(Autonomy, RelocatedPileChangesCutAndRetriesReducePenetration) {
  Terrain left, right;
  for (int i=0;i<5;++i) {
    left.add(3.05+.1*i,.55,.21);
    right.add(4.35+.1*i,-.55,.21);
  }
  auto a=left.select(.32), b=right.select(.32), retry=right.select(.32,1);
  ASSERT_TRUE(a && b && retry);
  EXPECT_LT(a->entry,b->entry);
  EXPECT_GT(a->yaw,0.);
  EXPECT_LT(b->yaw,0.);
  EXPECT_GT(retry->tooth_z,b->tooth_z);
  EXPECT_LT(retry->tooth_z,b->surface);
  EXPECT_NEAR(retry->surface-retry->tooth_z,.75*(b->surface-b->tooth_z),1e-8);
}

TEST(Autonomy, StallRequiresDirectionalTorqueAndContinuousFeedback) {
  Stall s;
  EXPECT_TRUE(Stall::loaded(-.2,.01,-108.,-110.,110.,34e6,34.3e6));
  EXPECT_FALSE(Stall::loaded(.2,.01,-108.,-110.,110.,34e6,34.3e6));
  EXPECT_FALSE(Stall::loaded(.2,.01,108.,-110.,110.,20e6,34.3e6));
  EXPECT_FALSE(s.update(1.,true,.15));
  EXPECT_FALSE(s.update(1.3,true,.15));
  EXPECT_FALSE(s.update(1.35,false,.15));
  EXPECT_FALSE(s.update(1.4,true,.15));
}

TEST(Autonomy, StallNeedsPressureTorqueAndPersistence) {
  Stall s;
  EXPECT_FALSE(s.update(1.,Stall::loaded(.2,.01,108.,0.,110.,34e6,34.3e6),.3));
  EXPECT_FALSE(s.update(1.1,true,.3));
  EXPECT_FALSE(s.update(1.2,true,.3));
  EXPECT_TRUE(s.update(1.31,true,.3));
  EXPECT_FALSE(Stall::loaded(.2,.19,100.,0.,110.,34e6,34.3e6));
  EXPECT_FALSE(Stall::loaded(.2,.01,50.,0.,110.,34e6,34.3e6));
}

TEST(Autonomy, DeepScoopStopsOnFullOrPoweredReliefWithDebounce) {
  EXPECT_FALSE(ScoopStop::full(.34,.5844,.60));
  EXPECT_TRUE(ScoopStop::full(.351,.5844,.60));
  EXPECT_FALSE(ScoopStop::full(.50,0.,.60));
  EXPECT_DOUBLE_EQ(ScoopStop::inlet(.5,.5,30e6,2e6),30e6);
  EXPECT_DOUBLE_EQ(ScoopStop::inlet(-.5,-.5,2e6,30e6),30e6);
  EXPECT_DOUBLE_EQ(ScoopStop::inlet(.5,-.5,30e6,2e6),0.);

  ScoopStop stop;
  Pose pressure{};
  pressure[2]=33e6;
  EXPECT_EQ(stop.relief_joint(1.,pressure,34e6,.06),0);
  EXPECT_EQ(stop.relief_joint(1.04,pressure,34e6,.06),0);
  EXPECT_EQ(stop.relief_joint(1.061,pressure,34e6,.06),0);
  pressure[2]=34e6;
  EXPECT_EQ(stop.relief_joint(1.07,pressure,34e6,.06),0);
  pressure[2]=0.;
  EXPECT_EQ(stop.relief_joint(1.08,pressure,34e6,.06),0);
  pressure[3]=34e6;
  EXPECT_EQ(stop.relief_joint(1.1,pressure,34e6,.06),0);
  EXPECT_EQ(stop.relief_joint(1.161,pressure,34e6,.06),3);
  EXPECT_EQ(stop.relief_joint(1.40,pressure,34e6,.06),0);
  EXPECT_EQ(stop.relief_joint(1.41,{34e6,0.,0.,0.},34e6,.06),0);
  EXPECT_EQ(stop.relief_joint(1.50,{34e6,0.,0.,0.},34e6,.06),0);
  EXPECT_DOUBLE_EQ(ScoopStop::inlet(0.,.1,39e6,39e6),0.);
  EXPECT_FALSE(ScoopStop::full(.35,.5844,1.));
  EXPECT_TRUE(ScoopStop::full(.5844,.5844,1.));
}

TEST(Autonomy, DeepCutStopsOnBlockedDttCylinders) {
  const Pose q=ik(4.6,.97,-28.,0.);
  const Pose lower{-1.e10,-1.19,.48,-2.70},upper{1.e10,.12,2.44,.25};
  for (int joint=1;joint<=3;++joint) for (double direction:{-1.,1.}) {
    DttHydraulics h;
    h.relief=joint==2 ? .45 : 1.;
    const double threshold=zx::P_RELIEF*h.relief;
    Pose command{},pressure{};
    command[joint]=direction;
    ScoopStop stop;
    int detected=0;
    double reached=-1.;
    for(int i=1;i<=500 && !detected;++i) {
      h.step(.002,q,{},command,lower,upper);
      if (i%10) continue;
      const auto &c=h.circuit[joint];
      pressure[joint]=ScoopStop::inlet(c.spool,h.servo[joint].spool_target,c.pa,c.pb);
      if (pressure[joint]>=threshold && reached<0.) reached=.002*i;
      detected=stop.relief_joint(.002*i,pressure,threshold,.06);
      if (detected) EXPECT_GE(.002*i-reached,.06);
    }
    EXPECT_GE(reached,0.);
    EXPECT_EQ(detected,joint);
  }
}

TEST(Autonomy, DeepenWithinCutAndCurlAtMeasuredPin) {
  const Cut cut{.01,5.4,3.94,.40,.112,.02,.32,true};
  const auto start_depth=cut.surface-cut.tooth_z;
  const auto time=cut.drag_duration(1.,true);
  double prior=start_depth;
  for (int i=0;i<=100;++i) {
    const auto point=cut.sample(i*.01,start_depth,time,true);
    const double d=cut.depth_of(point.q);
    EXPECT_GE(d,prior-1.e-9);
    EXPECT_GE(tip(point.q)[1],.055);
    EXPECT_LE(flow_scale(point.q,point.velocity),.852);
    if (i>=50) EXPECT_NEAR(d,cut.depth_max,1.e-9);
    const auto curl=cut.curl_from(point.q);
    EXPECT_NEAR(pin(curl)[0],pin(point.q)[0],1.e-9);
    EXPECT_GE(pin(curl)[1],pin(point.q)[1]-1.e-9);
    EXPECT_NEAR(curl[1]+curl[2]+curl[3],rad(47.),1.e-9);
    prior=d;
  }
}

TEST(Autonomy, OnlyMonitoredDeepScoopsCanReachThinMaterial) {
  Terrain thin;
  for(int i=0;i<Terrain::nx*Terrain::ny;++i)
    thin.add(Terrain::x(i),Terrain::y(i),.06);
  auto allowed=[](const Cut &c){return curl_clearance(c,.005);};
  EXPECT_FALSE(thin.select(.32,0,allowed,{},.90,true,true,false));
  EXPECT_FALSE(thin.select(.32,0,allowed,{},.90,true,false,true));
  auto c=thin.select(.32,0,allowed,{},.90,true,true,true);
  ASSERT_TRUE(c);
  EXPECT_TRUE(c->touch_floor);
  const double initial=c->initial_depth(.9);
  EXPECT_NEAR(c->depth_max-initial,.012,1e-9);
  const auto gap=[&](double t) {
    const auto q=c->sample(t,initial,3.,true).q;
    return tip(q)[1]-tooth_drop(q[1]+q[2]+q[3]);
  };
  EXPECT_GT(gap(0.),0.);
  EXPECT_GT(gap(.30),0.);
  EXPECT_LE(gap(.60),0.);
  const auto approach=c->sample(.60,initial,3.,true);
  EXPECT_NEAR(tip(approach.q)[0]-c->end_radius(),.4*(c->entry-c->end),1e-8);
  for(double v:approach.velocity) EXPECT_NEAR(v,0.,1e-4);
  EXPECT_NEAR(gap(1.),-.0015,1e-8);
  for (int i=0;i<=100;++i) EXPECT_GT(gap(i*.01),-.005);
  const auto retry=thin.select(.32,1,allowed,{},.90,true,true,true);
  ASSERT_TRUE(retry);
  EXPECT_FALSE(retry->touch_floor);
  EXPECT_LT(retry->depth_max,c->depth_max);
  const auto limited=thin.select(.02,0,allowed,{},.90,true,true,true);
  ASSERT_TRUE(limited);
  EXPECT_DOUBLE_EQ(limited->depth_max,.02);
  EXPECT_FALSE(limited->touch_floor);
}

TEST(Autonomy, FloorTrimKeepsTeethInPlaceThenPullsToOriginalEnd) {
  const Cut cut{.02,5.72,3.94,.12,.036,.005,.096,true,true};
  // Include an early contact during insertion as well as a late one.
  for (double progress:{0.,.6,.9}) {
    const auto stopped=cut.stroke(progress,tooth_drop(rad(-40.+31.*progress)));
    const auto trim=FloorMotion::plan(cut,stopped,true);
    EXPECT_GT(trim.pitch,pitch_deg(stopped));
    EXPECT_LE(trim.pitch,pitch_deg(stopped)+12.0001);
    EXPECT_LE(trim.pitch,FloorMotion::flat_pitch);
    const auto aligned=trim.sample(1.,1.).q;
    EXPECT_NEAR(tip(aligned)[0],tip(stopped)[0],1e-8);
    const auto pull=FloorMotion::plan(cut,aligned,false);
    double previous=tip(stopped)[0];
    for (const auto &motion:{trim,pull}) {
      const double seconds=motion.seconds(.8);
      for (int i=0;i<=100;++i) {
        const auto p=motion.sample(i*.01,seconds);
        const double gap=tip(p.q)[1]-tooth_drop(rad(pitch_deg(p.q)));
        EXPECT_GE(gap,-.002);
        EXPECT_LE(gap,.00201);
        EXPECT_LE(tip(p.q)[0],previous+1e-8);
        EXPECT_LE(flow_scale(p.q,p.velocity),.852);
        EXPECT_NEAR(p.q[0],stopped[0],1e-8);
        previous=tip(p.q)[0];
      }
    }
    const auto end=pull.sample(1.,1.).q;
    EXPECT_NEAR(tip(end)[0],cut.end_radius(),1e-8);
    EXPECT_NEAR(pitch_deg(end),FloorMotion::flat_pitch,1e-8);
    EXPECT_NEAR(pitch_deg(cut.curl_from(end)),47.,1e-8);
  }
}


TEST(Autonomy, DragCorrectsOnlyBoomAndRespectsDepthAndFlow) {
  const Cut cut{.02,5.56,4.10,.35,.19,.02,.32};
  const double seconds=cut.drag_duration(1.);
  EXPECT_GT(seconds,1.);
  EXPECT_NEAR(cut.depth_of(cut.insert()),.16,1e-10);
  EXPECT_NEAR(cut.depth_of(cut.scrape()),.16,1e-10);
  for (int i=0;i<=100;++i) {
    const double u=i/100.;
    const auto base=cut.sample(u,.16,seconds);
    for (double d : {.02,.08,.16,.24,.32}) {
      const auto p=cut.sample(u,d,seconds);
      EXPECT_NEAR(cut.depth_of(p.q),d,1e-9);
      for (int j : {0,2,3}) EXPECT_DOUBLE_EQ(p.q[j],base.q[j]);
      EXPECT_LE(flow_scale(p.q,p.velocity),.851);
      if (i==0 || i==100) EXPECT_EQ(p.velocity,Pose{});
      else EXPECT_GT(p.velocity[2],0.);
    }
  }
  EXPECT_THROW(cut.drag(.5,.33),std::domain_error);
  EXPECT_THROW(cut.drag(1.1,.16),std::domain_error);
}

TEST(Autonomy, DragPowerExcludesBrakingReversalAndOtherJoints) {
  const Pose torque{120.,500.,40.,300.};
  EXPECT_DOUBLE_EQ(PowerSeeker::power(torque,{1.,1.,.5,1.}),20.);
  EXPECT_DOUBLE_EQ(PowerSeeker::arm_power(-100.,.2),0.);
  EXPECT_DOUBLE_EQ(PowerSeeker::arm_power(-100.,-.2),0.);
  EXPECT_DOUBLE_EQ(PowerSeeker::arm_power(100.,0.),0.);
}

TEST(Autonomy, BulkEntersTeethFirstThenCrowdsAndCurls) {
  auto pitch=[](const Pose &q){return q[1]+q[2]+q[3];};
  Terrain map;
  for (int i=0;i<Terrain::nx*Terrain::ny;++i)
    map.add(Terrain::x(i),Terrain::y(i),.40);
  auto allowed=[](const Cut &c){return curl_clearance(c,.07);};
  const auto flat=map.select(.32,0,allowed,{},.9);
  const auto selected=map.select(.32,0,allowed,{},.9,true);
  ASSERT_TRUE(flat && selected);
  const auto &cut=*selected;
  EXPECT_NEAR(pitch(flat->insert()),rad(-9),1.e-9);
  EXPECT_NEAR(tip(cut.insert())[0],tip(flat->insert())[0],1.e-9);
  EXPECT_NEAR(tip(cut.scrape())[0],tip(flat->scrape())[0],1.e-9);
  const auto start=cut.start(1.70), entry=cut.insert();
  EXPECT_GT(tip(start)[1],cut.surface+.35);
  EXPECT_GT(tip(start)[0],tip(entry)[0]+.45);
  EXPECT_LT(pitch(start),rad(-55));
  EXPECT_LT(pitch(entry),rad(-35));
  EXPECT_GT(pitch(cut.curl()),rad(40));
  const double seconds=cut.drag_duration(1.);
  auto previous=entry;
  for (int i=1;i<=100;++i) {
    const double u=i/100.;
    const auto q=cut.sample(u,cut.surface-cut.tooth_z,seconds).q;
    EXPECT_LT(tip(q)[0],tip(previous)[0]);
    EXPECT_GT(q[2],previous[2]);
    EXPECT_GT(q[3],previous[3]);
    EXPECT_GT(pitch(q),pitch(previous));
    for (double d : {cut.depth_min,cut.depth_max}) {
      const auto p=cut.sample(u,d,seconds);
      EXPECT_NEAR(cut.depth_of(p.q),d,1.e-9);
      EXPECT_DOUBLE_EQ(p.q[3],q[3]);
      EXPECT_LE(flow_scale(p.q,p.velocity),.851);
    }
    previous=q;
  }
  EXPECT_NEAR(pitch(previous),pitch(cut.scrape()),1.e-9);
}

TEST(Autonomy, SeekerTracksMovingPowerPeakWithActuatorLag) {
  const Cut cut{0.,5.56,4.10,.35,.19,.02,.32};
  PowerSeeker seeker;
  seeker.begin(cut);
  double measured=seeker.depth();
  // Synthetic unimodal power response. Switch from soft to hard and
  // back, without telling the estimator the peak or the plant dynamics.
  int tick=0;
  for (double peak : {.21,.11,.20}) {
    for (int i=0;i<1500;++i) {
      double error=measured-peak;
      const double power=1500.*std::exp(-90.*error*error);
      const double before=seeker.depth();
      double cmd=seeker.update(.02*tick++,power,measured);
      EXPECT_GE(cmd,cut.depth_min);
      EXPECT_LE(cmd,cut.depth_max);
      EXPECT_LE(std::abs(seeker.depth()-before),.0020001);
      measured+=.3*(cmd-measured);
    }
    EXPECT_NEAR(seeker.depth(),peak,.01);
  }
}

TEST(Autonomy, NoLearningFromMissingSignalOrConstantDepth) {
  PowerSeeker seeker;
  seeker.begin({0.,5.56,4.1,.35,.19,.02,.32});
  for (int i=0;i<300;++i) {
    seeker.update(.02*i,i<100 ? 0. : 20.+i,i>=200 ? NAN : .16);
  }
  EXPECT_EQ(seeker.updates(),0);
  EXPECT_NEAR(seeker.depth(),.16,1e-10);
  EXPECT_DOUBLE_EQ(seeker.gradient(),0.);
  EXPECT_TRUE(std::isfinite(seeker.update(NAN,20.,.16)));
}

TEST(Autonomy, ProportionalAndIntegralCorrectionsFollowMeasuredDepth) {
  for (bool proportional : {false,true}) {
    SeekConfig cfg;
    cfg.kp=proportional ? .0001 : 0.;
    cfg.gain=proportional ? 0. : .0001;
    PowerSeeker seeker(cfg);
    seeker.begin({0.,5.56,4.1,.35,.19,.02,.32});
    for (int i=0;i<100;++i) {
      // Measured motion deliberately out of phase with the commanded dither.
      double measured=.16-.01*std::sin(2*M_PI*.02*i);
      seeker.update(.02*i,500.+3000.*(measured-.16),measured);
    }
    EXPECT_GT(seeker.gradient(),0.);
    EXPECT_GT(seeker.depth(),.16);
    const double learned=seeker.depth();
    seeker.update(5.,500.,.16);
    EXPECT_EQ(seeker.updates(),0);
    EXPECT_DOUBLE_EQ(seeker.depth(),learned);
    EXPECT_DOUBLE_EQ(seeker.gradient(),0.);
    seeker.update(1.,500.,.16);
    EXPECT_DOUBLE_EQ(seeker.depth(),learned);
  }
}

TEST(Autonomy, StallBackoffAndNewCutRespectBounds) {
  PowerSeeker seeker;
  Cut cut{0.,5.56,4.1,.35,.19,.02,.32};
  seeker.begin(cut);
  seeker.update(0.,100.,.16);
  seeker.on_stall();
  EXPECT_NEAR(seeker.depth(),.16*.85,1e-10);
  EXPECT_NEAR(seeker.ceiling(),.16*.85,1e-10);
  EXPECT_EQ(seeker.updates(),0);
  cut.depth_max=.09;
  seeker.begin(cut);
  EXPECT_DOUBLE_EQ(seeker.depth(),.09);
  for (int i=0;i<30;++i) seeker.on_stall();
  EXPECT_DOUBLE_EQ(seeker.depth(),cut.depth_min);
  EXPECT_DOUBLE_EQ(seeker.ceiling(),cut.depth_min);
}

TEST(Autonomy, RejectsInvalidSeekerSettings) {
  SeekConfig cfg;
  cfg.lambda=0.;
  EXPECT_THROW((PowerSeeker{cfg}),std::invalid_argument);
  cfg.lambda=1.;
  cfg.dither_period=.1;
  EXPECT_THROW((PowerSeeker{cfg}),std::invalid_argument);
  cfg.dither_period=1.;
  cfg.kp=NAN;
  EXPECT_THROW((PowerSeeker{cfg}),std::invalid_argument);
}
}  // namespace grain::dig

TEST(Autonomy, CurlLeavesSpaceForLooseGrainAtNearCurb) {
  grain::dig::Cut cut{0.,5.28,3.98,.25,.08};
  EXPECT_TRUE(grain::dig::curl_clearance(cut,.07));
  EXPECT_FALSE(grain::dig::curl_clearance(cut,.105));
  cut.end=4.13;
  cut.yaw=.04;
  EXPECT_TRUE(grain::dig::curl_clearance(cut,.105));
}
