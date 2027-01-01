#pragma once
#include "../bucket.hpp"
#include "plate.hpp"
#include <Eigen/Geometry>
#include <array>

namespace grain::bulk {
using Vec=Eigen::Vector3d;
using Pose=Eigen::Isometry3d;

struct Stream {
  Vec position, velocity;
  double volume;
};

struct SurfaceSample {
  Vec local_pos;
  Vec local_normal;
  double area;
};

// Sample the outer shell and side cheeks of the extruded bucket section.
// Normals point away from the bucket cavity and are chosen by testing the
// profile interior, so the result does not depend on outline winding.
inline std::vector<SurfaceSample> bucket_surface_samples(
    const BucketProfile &shape,int strips=14,double ds=.05) {
  std::vector<SurfaceSample> out;
  const auto &o=shape.outline;
  if (!(shape.half_width>0.) || o.size()<3) return out;
  const double width=2*shape.half_width,dy=width/strips;
  const double eps=1e-4;
  for (size_t s=0;s+1<o.size();++s) {
    const double x0=o[s].first,z0=o[s].second;
    const double x1=o[s+1].first,z1=o[s+1].second;
    const double lx=x1-x0,lz=z1-z0,len=std::hypot(lx,lz);
    if (!(len>1e-9)) continue;
    double nx=lz/len,nz=-lx/len;
    const double mx=.5*(x0+x1),mz=.5*(z0+z1);
    if (shape.contains(mx+eps*nx,0.,mz+eps*nz)) { nx=-nx; nz=-nz; }
    const int n=std::max(1,int(std::ceil(len/ds)));
    const double sub=len/n;
    for (int a=0;a<n;++a) {
      const double t=(a+.5)/n,x=x0+t*lx,z=z0+t*lz;
      for (int j=0;j<strips;++j) {
        const double y=(j+.5-.5*strips)*dy;
        out.push_back({{x,y,z},{nx,0.,nz},sub*dy});
      }
    }
  }
  // Side cheeks: sample the filled cross-section on both outer faces.
  double xmin=o.front().first,xmax=xmin,zmin=o.front().second,zmax=zmin;
  for (const auto &p:o) {
    xmin=std::min(xmin,p.first); xmax=std::max(xmax,p.first);
    zmin=std::min(zmin,p.second); zmax=std::max(zmax,p.second);
  }
  const int nx=std::max(1,int(std::ceil((xmax-xmin)/ds)));
  const int nz=std::max(1,int(std::ceil((zmax-zmin)/ds)));
  const double ax=(xmax-xmin)/nx,az=(zmax-zmin)/nz;
  for (int i=0;i<nx;++i) for (int k=0;k<nz;++k) {
    const double x=xmin+(i+.5)*ax,z=zmin+(k+.5)*az;
    if (!shape.contains(x,0.,z)) continue;
    for (int side:{-1,1})
      out.push_back({{x,side*shape.half_width,z},{0.,double(side),0.},ax*az});
  }
  return out;
}

// Local finite-volume fill fractions in the pin frame. Clipped to the
// bucket section, with two solid cheeks and an open chord at the teeth.
class Cavity {
  struct Face { int a,b,axis; };
  struct Voxel { Vec center; double fill=0.; };
  std::vector<Voxel> cells_;
  std::vector<Face> faces_;
  struct Flux { int from,to; double fraction,speed; };
  std::vector<Flux> fluxes_;
  std::vector<double> incoming_,outgoing_,delta_,pressure_;
  std::vector<std::vector<int>> inlet_;
  std::vector<std::vector<int>> columns_;
  double dy_,dv_;
 public:
  static constexpr double dx=.05;
  explicit Cavity(const BucketProfile &shape,double repose_slope=Material{}.mu_static) {
    if (!(shape.half_width>0 && shape.half_width<=10. && repose_slope>0.) ||
        shape.outline.size()<3) throw std::invalid_argument("Invalid bucket");
    const int lanes=std::max(1,int(std::ceil(2*shape.half_width/.10)));
    inlet_.resize(lanes);
    dy_=2*shape.half_width/lanes;
    dv_=dx*dx*dy_;
    // Voxel centres aligned to the pin. Derive bounds from the shell.
    double xmin=0.,xmax=0.,zmin=0.,zmax=0.;
    for (const auto &[x,z]:shape.outline) {
      if (!(std::abs(x)<10. && std::abs(z)<10.)) throw std::invalid_argument("Invalid bucket outline");
      xmin=std::min(xmin,x); xmax=std::max(xmax,x);
      zmin=std::min(zmin,z); zmax=std::max(zmax,z);
    }
    const int x0=std::floor(xmin/dx),z0=std::floor(zmin/dx);
    const int nx=int(std::ceil(xmax/dx))-x0,nz=int(std::ceil(zmax/dx))-z0;
    if (nx*nz*lanes>1000000) throw std::invalid_argument("Excessive bucket grid");
    columns_.resize(nx*lanes);
    std::vector<int> grid(nx*nz*lanes,-1);
    const auto &top=shape.outline.front(), &lip=shape.outline.back();
    if (top.second<=lip.second) throw std::invalid_argument("Expected an open bucket chord");
    for (int i=0;i<nx;++i) for (int k=0;k<nz;++k) for (int j=0;j<lanes;++j) {
      Vec p((x0+i+.5)*dx,(j+.5)*dy_-shape.half_width,(z0+k+.5)*dx);
      if (!shape.contains(p.x(),p.y(),p.z())) continue;
      const int id=cells_.size(),at=(i*nz+k)*lanes+j;
      grid[at]=id;
      cells_.push_back({p});
      inlet_[j].push_back(id);
      columns_[i*lanes+j].push_back(id);
      if (i && grid[at-nz*lanes]>=0) faces_.push_back({grid[at-nz*lanes],id,0});
      else if (p.z()>=lip.second && p.z()<=top.second &&
               p.x()<=top.first+(lip.first-top.first)*(p.z()-top.second)/(lip.second-top.second)+dx)
        faces_.push_back({-1,id,0});
      if (k && grid[at-lanes]>=0) faces_.push_back({grid[at-lanes],id,2});
      if (j) faces_.push_back({id-1,id,1});
    }
    if (cells_.empty()) throw std::invalid_argument("Empty bucket grid");
    // Prefer a wedge growing inwards from the cutting lip. This is an
    // admission heuristic, not a pressure solve or a prescribed final slope.
    auto head=[&](int i) {
      const Vec &p=cells_[i].center;
      return p.z()+repose_slope*std::abs(p.x()-lip.first);
    };
    for (auto &row:inlet_) std::stable_sort(row.begin(),row.end(),[&](int a,int b) {
      return head(a)<head(b);
    });
    fluxes_.reserve(faces_.size());
    incoming_.resize(cells_.size());
    outgoing_.resize(cells_.size());
    delta_.resize(cells_.size());
    pressure_.assign(cells_.size(),0.);
  }
  void clear() {
    for (auto &c:cells_) c.fill=0.;
    std::fill(pressure_.begin(),pressure_.end(),0.);
  }
  double width() const { return dy_*inlet_.size(); }
  double capacity() const { return cells_.size()*dv_; }
  double admit(double lateral,double request) {
    const int lanes=inlet_.size();
    const int j=std::clamp(int(lateral/dy_+lanes*.5),0,lanes-1);
    double left=request;
    for (int i:inlet_[j]) {
      auto &c=cells_[i];
      const double dv=std::min(left,(1.-c.fill)*dv_);
      c.fill=std::min(1.,c.fill+dv/dv_);
      left-=dv;
      if (left<=0.) break;
    }
    return request-left;
  }
  double volume(Vec *center=nullptr) const {
    Vec sum=Vec::Zero();
    double v=0;
    for (const auto &c:cells_) {
      v+=c.fill;
      if (center) sum+=c.center*c.fill;
    }
    if (center) *center=sum/std::max(v,1.e-15);
    return v*dv_;
  }
  // Hydrostatic pressure from the local column free surface. A tilted
  // bucket is only approximate here, so there is no pressure projection or
  // plastic stress solve; this replaces the old empirical fill-jump drive.
  void update_pressure(const Material &m,const Vec &down) {
    std::fill(pressure_.begin(),pressure_.end(),0.);
    const double half=.5*(dx*(std::abs(down.x())+std::abs(down.z()))+
                          dy_*std::abs(down.y()));
    const double rho_g=m.density*gravity;
    for (const auto &col:columns_) {
      int top=-1;
      for (int k=int(col.size())-1;k>=0;--k)
        if (cells_[col[k]].fill>0.) { top=k; break; }
      if (top<0) continue;
      const auto &tc=cells_[col[top]];
      const double d_surface=down.dot(tc.center)+half*(1.-2.*tc.fill);
      for (int k=0;k<=top;++k) {
        const int id=col[k];
        if (cells_[id].fill<=0.) continue;
        pressure_[id]=rho_g*std::max(0.,down.dot(cells_[id].center)-d_surface);
      }
    }
  }
  // Diagnostic only; Pa, from the most recent flow pressure update.
  double peak_pressure() const {
    return pressure_.empty() ? 0. : *std::max_element(pressure_.begin(),pressure_.end());
  }
  // Assemble all candidate fluxes from ONE state. A voxel cannot export
  // material received in this step, or consume capacity freed in this step.
  double flow(const Material &m,const Pose &pin,const Pose &previous,double dt,
              std::vector<Stream> &out,const Layer *bed=nullptr) {
    const Vec down=-pin.linear().row(2).transpose();
    fluxes_.clear();
    std::fill(incoming_.begin(),incoming_.end(),0.);
    std::fill(outgoing_.begin(),outgoing_.end(),0.);
    std::fill(delta_.begin(),delta_.end(),0.);
    update_pressure(m,down);
    for (const auto &f:faces_) {
      const double l=f.axis==1?dy_:dx;
      double drive;
      // At the open mouth the outside is air, so use the free-surface
      // boundary condition: only the gravity component drives outflow.
      if (f.a<0) drive=down[f.axis];
      else drive=down[f.axis]+(pressure_[f.a]-pressure_[f.b])/(m.density*gravity*l);
      const int a=drive>0?f.a:f.b, b=drive>0?f.b:f.a;
      const double slope=std::abs(drive);
      if (a<0 || cells_[a].fill<=0 || slope<=m.mu_static) continue;
      // A submerged mouth has no free outlet. Only uncovered cells
      // can create ballistic parcels; contact pickup is handled separately.
      if (b<0 && bed) {
        const Vec edge=pin*cells_[a].center;
        if (edge.z()<=bed->height(edge.x(),edge.y())) continue;
      }
      const double speed=std::sqrt(gravity*l*(slope-m.mu_static));
      const double mu=m.friction(speed/l,m.density*gravity*l*cells_[a].fill);
      const double room=b<0 ? 1. : 1.-cells_[b].fill;
      const double fraction=std::min({cells_[a].fill,room,dt*std::sqrt(gravity/l*std::max(0.,slope-mu))});
      if (fraction<=0.) continue;
      fluxes_.push_back({a,b,fraction,speed});
    }
    // Canonical reduction also fixes floating-point summation and emitted
    // parcel order when the face list is permuted.
    std::sort(fluxes_.begin(),fluxes_.end(),[](const Flux &a,const Flux &b) {
      return a.from!=b.from ? a.from<b.from : a.to<b.to;
    });
    for (const auto &[a,b,fraction,speed]:fluxes_) {
      outgoing_[a]+=fraction;
      if (b>=0) incoming_[b]+=fraction;
    }
    double released=0.;
    for (const auto &[a,b,fraction,speed]:fluxes_) {
      double scale=std::min(1.,cells_[a].fill/outgoing_[a]);
      if (b>=0) scale=std::min(scale,(1.-cells_[b].fill)/incoming_[b]);
      const double sent=fraction*scale;
      delta_[a]-=sent;
      if (b>=0) delta_[b]+=sent;
      else {
        const Vec position=pin*cells_[a].center;
        const Vec velocity=(position-previous*cells_[a].center)/dt;
        out.push_back({position,velocity-pin.linear().col(0)*speed,sent*dv_});
        released+=sent*dv_;
      }
    }
    for (size_t i=0;i<cells_.size();++i)
      cells_[i].fill=std::clamp(cells_[i].fill+delta_[i],0.,1.);
    return released;
  }
  // Test fixture can permute face storage without exposing mutable cells.
  friend struct CavityProbe;
  template<class F> void occupied(F emit) const {
    for (const auto &c:cells_) if (c.fill>.01) emit(c.center,Vec(dx,dy_,dx*c.fill));
  }
};

class Transfer {
  bool started_=false;
  Pose previous_=Pose::Identity();
 public:
  Layer bed;
  Cavity bucket;
  std::vector<SurfaceSample> shell;
  std::vector<Stream> falling;
  Vec force=Vec::Zero(), torque=Vec::Zero(); // world wrench at pin
  // Separate contact wrench from the carried weight (world axes, pin origin).
  // contact_* is the moving-blade part; static_* is the at-rest embedding
  // reaction. Both are included in force/torque.
  Vec contact_force=Vec::Zero(),contact_torque=Vec::Zero();
  Vec static_force=Vec::Zero(),static_torque=Vec::Zero();
  Vec deposited_momentum=Vec::Zero();
  double escaped=0.,drag=0.,released=0.,deposited_energy=0.;
  Transfer(int n,double spacing,Material m,const BucketProfile &shape)
    :bed(n,spacing,m),bucket(shape,m.mu_static),shell(bucket_surface_samples(shape)) {}
  void reset(const std::vector<double> &initial) {
    bed.reset(initial);
    bucket.clear();
    falling.clear();
    started_=false;
    escaped=drag=released=deposited_energy=0.;
    deposited_momentum.setZero();
    contact_force.setZero(); contact_torque.setZero();
    static_force.setZero(); static_torque.setZero();
    force.setZero(); torque.setZero();
  }
  double airborne() const {
    double v=0.;
    for (const auto &p:falling) v+=p.volume;
    return v;
  }
  double total() const { return bed.volume()+bucket.volume()+airborne()+escaped; }
  void step(const Pose &pin,double dt) {
    if (!(dt>0 && dt<=.05) || !pin.matrix().allFinite()) throw std::invalid_argument("Invalid bulk step");
    if (!started_) { previous_=pin; started_=true; }
    force.setZero();
    torque.setZero();
    drag=0.;
    const auto &m=bed.material;
    constexpr int strips=28;
    const double width=bucket.width()/strips;
    const double cell_area=bed.dx*bed.dx;
    // All contacts read the same bed. Split a shared cell's available
    // volume before admitting anything, independent of strip traversal.
    // Bilinear footprint on cell centres. Use the same support for the
    // depth estimate and the swept volume, including near a dry edge.
    struct Request { int cell; double y,volume,available; };
    std::array<Request,4*strips> requests;
    int count=0;
    const Vec side=pin.linear().col(1);
    const Vec pull(-side.y(),side.x(),0.);
    for (int i=0;i<strips;++i) {
      const double y=(i+.5-.5*strips)*width;
      const Vec edge(-.89,y,-.536);
      const Vec tip=pin*edge, motion=tip-previous_*edge;
      if (bed.cell(tip.x(),tip.y())<0) continue;
      const double speed=motion.dot(pull)/dt;
      auto coord=[&](double a) {
        return std::clamp(a/bed.dx+.5*(bed.n-1),0.,double(bed.n-1));
      };
      const double xg=coord(tip.x()),yg=coord(tip.y());
      const int col=std::min(int(xg),bed.n-2),row=std::min(int(yg),bed.n-2);
      const double fx=xg-col,fy=yg-row;
      double depth=0.;
      for (int j=0;j<=1;++j) for(int l=0;l<=1;++l) {
        const int k=(row+j)*bed.n+col+l;
        const double weight=(j ? fy : 1.-fy)*(l ? fx : 1.-fx);
        const double cut=bed.h[k]-std::max(0.,tip.z());
        if (weight<=0. || cut<=0.) continue;
        depth+=weight*cut;
        if (speed>0 && pin.linear()(2,0)<.65) {
          const double request=weight*cut*width*std::min(bed.dx,speed*dt);
          requests[count++]={k,y,request,cut*cell_area};
        }
      }
      if (depth<=0) continue;
      const double resistance=plate_drag(m,width,depth,speed);
      const Vec f=resistance*pull+Vec(0,0,plate_drag(m,width,depth,std::min(0.,motion.z()/dt)));
      drag+=std::abs(resistance);
      force+=f;
      torque+=(tip-pin.translation()).cross(f);
    }
    contact_force=force;
    contact_torque=torque;
    // At-rest embedding reaction from an approximate K0 stress state. It
    // fades with the same tanh scale as plate_drag so the two contributions
    // hand over continuously rather than double-counting at low speed.
    static_force.setZero();
    static_torque.setZero();
    const double k0=static_pressure_coefficient(m);
    const double rho_g=m.density*gravity;
    for (const auto &s:shell) {
      const Vec world=pin*s.local_pos;
      const double depth=bed.height(world.x(),world.y())-world.z();
      if (depth<=0. || !(s.area>0.)) continue;
      const double speed=(world-previous_*s.local_pos).norm()/dt;
      const double weight=1.-std::tanh(speed/.025);
      if (weight<=0.) continue;
      const Vec n=pin.linear()*s.local_normal;
      const double sigma=rho_g*depth*(k0+(1.-k0)*n.z()*n.z());
      const Vec f=-(sigma*s.area*weight)*n;
      static_force+=f;
      static_torque+=(world-pin.translation()).cross(f);
    }
    force+=static_force;
    torque+=static_torque;
    for (int i=0;i<count;++i) {
      const auto &r=requests[i];
      double sum=0.,available=r.available;
      for (int j=0;j<count;++j) if (requests[j].cell==r.cell) {
        sum+=requests[j].volume;
        available=std::min(available,requests[j].available);
      }
      const double moved=bucket.admit(r.y,r.volume*std::min(1.,available/sum));
      bed.h[r.cell]=std::max(0.,bed.h[r.cell]-moved/cell_area);
    }
    released=bucket.flow(m,pin,previous_,dt,falling,&bed);
    Vec center;
    const double held=bucket.volume(&center);
    const Vec weight(0,0,-gravity*m.density*held);
    force+=weight;
    torque+=(pin.linear()*center).cross(weight);
    previous_=pin;
    for (auto it=falling.begin();it!=falling.end();) {
      auto &p=*it;
      p.position+=dt*p.velocity;
      p.position.z()-=.5*gravity*dt*dt;
      p.velocity.z()-=gravity*dt;
      const int k=bed.cell(p.position.x(),p.position.y());
      if (k<0) escaped+=p.volume;
      else if (p.position.z()<=bed.h[k]) {
        // Record what the inelastic deposit discards; do not feed that
        // momentum into the height-only source or back into the bucket.
        const double mass=m.density*p.volume;
        deposited_momentum+=mass*p.velocity;
        deposited_energy+=.5*mass*p.velocity.squaredNorm();
        bed.h[k]+=p.volume/cell_area;
      }
      else { ++it; continue; }
      *it=falling.back();
      falling.pop_back();
    }
    bed.step(dt);
  }
};
} // namespace grain::bulk
