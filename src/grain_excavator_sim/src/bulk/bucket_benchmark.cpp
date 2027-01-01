#include "transfer.hpp"
#include <iomanip>
#include <iostream>

// Controlled X-Z sweep with a finite-width, extruded ZX200 section.
// Record the prescribed trajectory alongside outputs so an independent
// experiment or offline reference solver can replay exactly these inputs.
int main() {
  using namespace grain::bulk;
  const grain::BucketProfile profile{{{-.30,-.01},{.16,-.035},{.32,-.18},{.37,-.35},
    {.32,-.455},{.16,-.525},{-.13,-.56},{-.455,-.545},{-.71,-.525}},.6875};
  Transfer t(100,.1,{},profile);
  const double rho=t.bed.material.density,dt=.01;
  for (int k=0;k<t.bed.n*t.bed.n;++k)
    t.bed.h[k]=std::clamp(t.bed.material.mu_static*(1.65-std::hypot(t.bed.x(k)-1.,t.bed.y(k))),0.,.4);
  const double initial=t.total();
  std::cout<<std::setprecision(10)
    <<"time_s,pin_x_m,pin_z_m,pitch_deg,fx_N,fz_N,my_Nm,held_kg,release_kg_s,"
      "local_cx_m,local_cy_m,local_cz_m,bed_kg,airborne_kg,mass_error_kg,"
      "contact_work_J,deposited_kinetic_J,deposited_px_kg_m_s,deposited_pz_kg_m_s\n";
  double work=0.,last_x=0.,last_z=0.,last_pitch=0.;
  for (int i=0;i<=1000;++i) {
    auto ramp=[&](int start,int length) {return std::clamp(double(i-start)/length,0.,1.);};
    const double x=2.5-1.2*ramp(0,200)-3.2*ramp(300,200);
    const double z=.79+1.2*ramp(200,100);
    const double pitch=-9.+56.*ramp(200,100)-144.*ramp(500,150);
    Pose p=Pose::Identity();
    p.translation()=Vec(x,0,z);
    p.rotate(Eigen::AngleAxisd(pitch*M_PI/180.,Vec::UnitY()));
    t.step(p,dt);
    const double error=rho*(t.total()-initial);
    if (!std::isfinite(error) || std::abs(error)>1.e-6 || t.escaped>0.)
      throw std::runtime_error("invalid mass balance");
    Vec center;
    const double held=t.bucket.volume(&center)*rho;
    const auto &f=t.contact_force;
    const double moment=t.contact_torque.y();
    if (i) work+=f.x()*(x-last_x)+f.z()*(z-last_z)+moment*(pitch-last_pitch)*M_PI/180.;
    last_x=x; last_z=z; last_pitch=pitch;
    std::cout<<i*dt<<','<<x<<','<<z<<','<<pitch<<','<<f.x()<<','<<f.z()<<','<<moment
      <<','<<held<<','<<rho*t.released/dt<<','<<center.x()<<','<<center.y()<<','<<center.z()
      <<','<<rho*t.bed.volume()<<','<<rho*t.airborne()<<','<<error<<','<<work
      <<','<<t.deposited_energy<<','<<t.deposited_momentum.x()<<','<<t.deposited_momentum.z()<<'\n';
  }
}
