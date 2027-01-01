#pragma once
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace grain::bulk {
constexpr double gravity=9.81;
constexpr double default_repose_angle_deg=25.;

struct Material {
  double density=750., solid=1300., diameter=.005;
  double mu_static=std::tan(default_repose_angle_deg*M_PI/180.), mu_fast=.78, i0=.30;
  double bed_damping=8.; // 1/s, relaxation of depth-averaged face velocities

  double repose_angle_deg() const {
    return std::atan(mu_static)*180./M_PI;
  }
  void validate() const {
    if (!(density>0 && solid>=density && diameter>0 && mu_static>0 &&
          mu_fast>=mu_static && i0>0 && bed_damping>=0 &&
          std::isfinite(density+solid+diameter+mu_fast+i0+bed_damping)))
      throw std::invalid_argument("Invalid bulk material");
  }
  double friction(double shear, double pressure) const {
    if (shear==0) return mu_static;
    const double rate=std::abs(shear)*diameter;
    return mu_static+(mu_fast-mu_static)*rate/
      (rate+i0*std::sqrt(std::max(0.,pressure)/solid));
  }
};

// Custom height/face-velocity approximation on a horizontal floor. One
// shared normal velocity per interior face. Boundary fluxes are zero.
class Layer {
  std::vector<double> u_, v_, next_u_, next_v_, delta_;
  double max_speed_=0.;
  // Resolve the trial velocity in a common tangent plane before taking
  // the face-normal component. At rest this reduces to a slope test.
  double face(double speed,double lateral,double slope,double cross,double depth,double dt) const {
    const double decay=1./(1.+dt*material.bed_damping);
    const double x=speed*decay+gravity*dt*slope;
    const double y=lateral*decay+gravity*dt*cross;
    // Neighbouring faces can remain mobile while this face is at rest.
    // Use the slope projection near rest so interpolated lateral speed
    // cannot keep a sub-yield face creeping indefinitely.
    const double norm=std::hypot(slope,cross);
    if (speed==0. && norm<=material.mu_static) return 0.;
    const double mu=material.friction(std::hypot(speed,lateral)/depth,material.density*gravity*depth);
    const double limit=gravity*dt*mu;
    const double projected=std::copysign(std::max(0.,std::abs(x)-limit*(norm>0 ? std::abs(slope)/norm : 1.)),x);
    constexpr double blend_speed=.05; // m/s, numerical crossover (see bulk benchmark)
    const double weight=std::min(1.,std::abs(speed)/blend_speed);
    const double trial=std::hypot(x,y);
    const double resolved=trial>limit ? x*(1.-limit/trial) : 0.;
    return projected+weight*(resolved-projected);
  }
  void substep(double dt) {
    std::fill(delta_.begin(),delta_.end(),0.);
    max_speed_=0.;
    auto flux=[&](int a,int b,double old,double &speed,int across,const std::vector<double> &other) {
      const double ha=h[a], hb=h[b];
      if (ha==0 && hb==0) { speed=0; return; }
      // Limited transverse difference avoids mobilizing the edge of a
      // subcritical cone where one neighbour lies on dry floor.
      double cross=0.,lateral=0.;
      if (across) {
        const double left=.5*(h[a-across]+h[b-across]);
        const double right=.5*(h[a+across]+h[b+across]);
        const double mid=.5*(ha+hb);
        if ((mid-left)*(right-mid)>0)
          cross=std::copysign(std::min(std::abs(mid-left),std::abs(right-mid))/dx,left-right);
        lateral=.25*(other[a-across]+other[b-across]+other[a]+other[b]);
      }
      const double cap=.25*dx/dt;
      speed=std::clamp(face(old,lateral,(ha-hb)/dx,cross,std::max(ha,hb),dt),-cap,cap);
      max_speed_=std::max(max_speed_,std::abs(speed));
      const double depth=std::max(ha,hb);
      if (std::abs(speed)>peak_speed) { peak_speed=std::abs(speed); peak_depth=depth; }
      if (depth>=material.diameter && speed!=0.)
        peak_fr=std::max(peak_fr,std::abs(speed)/std::sqrt(gravity*depth));
      // Limit export on each of the four faces to a quarter of donor
      // storage. The same volume enters the receiver, including dry cells.
      const double amount=speed*dt/dx*(speed>0?ha:hb);
      delta_[a]-=amount;
      delta_[b]+=amount;
    };
    for (int j=0,k=0;j<n;++j) for (int i=0;i<n;++i,++k) {
      if (i+1<n) flux(k,k+1,u_[k],next_u_[k],j>0 && j+1<n?n:0,v_);
      if (j+1<n) flux(k,k+n,v_[k],next_v_[k],i>0 && i+1<n?1:0,u_);
    }
    u_.swap(next_u_); v_.swap(next_v_);
    for (size_t i=0;i<h.size();++i) h[i]=std::max(0.,h[i]+delta_[i]);
  }
 public:
  // Maximum over the last step. Ignore sub-grain films in Fr diagnostics.
  double peak_speed=0.,peak_depth=0.,peak_fr=0.;
  const int n;
  const double dx;
  const Material material;
  std::vector<double> h;
  Layer(int cells,double spacing,Material mat={}):n(cells),dx(spacing),material(mat) {
    mat.validate();
    if (n<2 || n>1024 || !(dx>0 && std::isfinite(dx))) throw std::invalid_argument("Invalid layer grid");
    h.resize(n*n);
    u_=v_=next_u_=next_v_=delta_=h;
  }
  void reset(const std::vector<double> &initial) {
    if (initial.size()!=h.size()) throw std::invalid_argument("Invalid reset grid");
    h=initial;
    max_speed_=peak_speed=peak_depth=peak_fr=0.;
    std::fill(u_.begin(),u_.end(),0.);
    std::fill(v_.begin(),v_.end(),0.);
  }
  int cell(double x,double y) const {
    const double a=x/dx+.5*n,b=y/dx+.5*n;
    if (!(a>=0 && a<n && b>=0 && b<n)) return -1;
    return int(b)*n+int(a);
  }
  double x(int k) const { return (k%n+.5-.5*n)*dx; }
  double y(int k) const { return (k/n+.5-.5*n)*dx; }
  double volume() const { return std::accumulate(h.begin(),h.end(),0.)*dx*dx; }
  double height(double x,double y) const {
    const int k=cell(x,y);
    return k<0 ? 0. : h[k];
  }
  // Diagnostic only. These are cell-centred estimates, not conserved states.
  struct Balance { double px=0.,py=0.,kinetic=0.,potential=0.; };
  Balance balance() const {
    Balance b;
    for (int k=0;k<n*n;++k) {
      const double u=.5*(u_[k]+(k%n ? u_[k-1] : 0.));
      const double v=.5*(v_[k]+(k>=n ? v_[k-n] : 0.));
      const double mass=material.density*dx*dx*h[k];
      b.px+=mass*u; b.py+=mass*v;
      b.kinetic+=.5*mass*(u*u+v*v);
      b.potential+=.5*mass*gravity*h[k];
    }
    return b;
  }
  void step(double dt) {
    if (!(dt>0 && dt<=1.)) throw std::invalid_argument("Invalid layer timestep");
    peak_speed=peak_depth=peak_fr=0.;
    while (dt>0) {
      const double top=*std::max_element(h.begin(),h.end());
      if (top<=0) return;
      const double sub=std::min(dt,.22*dx/(std::sqrt(gravity*top)+max_speed_));
      substep(sub);
      dt-=sub;
    }
  }
};
} // namespace grain::bulk
