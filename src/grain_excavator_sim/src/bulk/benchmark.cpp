#include "layer.hpp"
#include <iostream>
#include <iomanip>
#include <string>

// Standalone, deterministic spatial and temporal refinement study.
// A circular cone is rotationally invariant: probe its radii along three
// rays. Rotate the actual initial condition for the square column.
namespace {
using namespace grain::bulk;
constexpr double angles[]={0.,22.5,45.};
double runout(const Layer &bed,double theta) {
  double r=0.;
  for (double s=0.;s<.5*bed.n*bed.dx;s+=bed.dx/10.)
    if (bed.height(s*std::cos(theta),s*std::sin(theta))>.001) r=s;
  return r;
}

void run(const std::string &kind,int cells,double dt,double angle=0.,int duration=0,int offset=0) {
  const bool square=kind=="square", cone=kind=="cone";
  const double dx=4./cells,theta=angle*M_PI/180.;
  Layer bed(cells+1,dx);
  const double cx=offset*dx*.25,cy=offset*dx*.125;
  std::vector<int> source;
  for (int k=0;k<bed.n*bed.n;++k) {
    const double x=bed.x(k),y=bed.y(k);
    if (square) {
      // Fractional cell coverage reduces aliasing of rotated edges.
      if (std::hypot(x,y)>.7) continue;
      for (int i=0;i<8;++i) for (int j=0;j<8;++j) {
        const double a=x+((i+.5)/8-.5)*dx,b=y+((j+.5)/8-.5)*dx;
        if (std::max(std::abs(a*cos(theta)+b*sin(theta)),
                     std::abs(b*cos(theta)-a*sin(theta)))<.4) bed.h[k]+=1./64.;
      }
    } else if (cone) bed.h[k]=std::max(0.,.8-std::hypot(x,y));
    else if (kind=="disk" && std::hypot(x-cx,y-cy)<=.125) source.push_back(k);
  }
  if (kind=="point") source.push_back(bed.cell(0.,0.));
  const double volume=square?.64:.5;
  if (!duration) {
    const double scale=volume/bed.volume();
    for (auto &z:bed.h) z*=scale;
  }
  const int steps=std::lround(duration/dt),window=std::lround(.5/dt);
  double peak_momentum=0.,peak_kinetic=0.;
  double max_speed=0.,peak_depth=0.,peak_fr=0.,mass_error=0.,settle=-1.;
  auto step=[&] {
    bed.step(dt);
    if (bed.peak_speed>max_speed) {
      max_speed=bed.peak_speed;
      peak_depth=bed.peak_depth;
    }
    peak_fr=std::max(peak_fr,bed.peak_fr);
    const auto b=bed.balance();
    peak_momentum=std::max(peak_momentum,std::hypot(b.px,b.py));
    peak_kinetic=std::max(peak_kinetic,b.kinetic);
  };
  for (int i=0;i<steps;++i) {
    for (int k:source) bed.h[k]+=volume/(steps*dx*dx*source.size());
    step();
  }
  int quiet=0;
  for (int i=1;i<=120;++i) {
    const auto before=bed.h;
    for (int j=0;j<window;++j) step();
    mass_error=std::max(mass_error,std::abs(bed.volume()-volume)*bed.material.density);
    double change=0.;
    for (size_t k=0;k<before.size();++k)
      change=std::max(change,std::abs(before[k]-bed.h[k]));
    quiet=change<=1.e-6 ? quiet+1 : 0;
    if (quiet==2) { settle=.5*i; break; }
  }
  const double peak=*std::max_element(bed.h.begin(),bed.h.end());
  double r=0.,z=0.,rr=0.,rz=0.;
  int samples=0;
  for (int k=0;k<bed.n*bed.n;++k) {
    const double h=bed.h[k],radius=std::hypot(bed.x(k)-cx,bed.y(k)-cy);
    if (h<=.2*peak || h>=.8*peak) continue;
    ++samples;
    r+=radius; z+=h; rr+=radius*radius; rz+=radius*h;
  }
  if (!(samples*rr>r*r && mass_error<1.e-6 && settle>0.))
    throw std::runtime_error("invalid fit, mass drift or failure to settle: "+kind);
  const double fit=std::atan((r*z-samples*rz)/(samples*rr-r*r))*180./M_PI;
  auto emit=[&](double deg) {
    std::cout<<kind<<','<<dx<<','<<dt<<','<<deg<<','<<duration<<','<<offset<<','
             <<volume*bed.material.density<<','<<mass_error<<','<<peak<<','<<fit<<','
             <<runout(bed,deg*M_PI/180.)<<','<<settle<<','<<max_speed<<','<<peak_depth
             <<','<<peak_fr<<','<<peak_momentum<<','<<peak_kinetic<<','<<bed.balance().potential<<'\n';
  };
  if (cone) for(double a:angles) emit(a);
  else emit(angle);
}
}
int main() {
  std::cout<<std::setprecision(10)
    <<"case,dx_m,dt_s,angle_deg,pour_s,offset_index,mass_kg,max_mass_error_kg,"
      "peak_m,flank_deg,runout_m,settle_s,peak_speed_m_s,depth_at_peak_m,peak_fr,peak_net_momentum_kg_m_s,peak_kinetic_J,final_potential_J\n";
  for (int n:{40,60,80}) for (double dt:{.01,.005,.0025}) {
    run("cone",n,dt);
    for (double a:angles) run("square",n,dt,a);
    for (int t:{2,5}) {
      run("point",n,dt,0.,t);
      for(int offset=0;offset<3;++offset) run("disk",n,dt,0.,t,offset);
    }
  }
}
