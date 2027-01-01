#include "motion.hpp"
#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path/piecewise_poly_path.hpp>

namespace grain::dig {
namespace {
using namespace toppra;
constexpr double reserve=.85;
constexpr int intervals=40;

// On each straight joint-space edge q'=delta. flow_scale(q,delta) is
// homogeneous for positive path speeds. It includes the combined pump
// demand, direction-dependent valve limits and cylinder moment arms.
class FlowLimit final : public constraint::LinearJointVelocity {
  Pose start,delta;
  double swing;
 public:
  FlowLimit(Pose q,Pose dq,double limit)
    : LinearJointVelocity(-Vector::Constant(4,2.5),Vector::Constant(4,2.5)),
      start(q),delta(dq),swing(limit) {}
  void computeVelocityLimits(double s) override {
    Pose q=start;
    for (int j=0;j<4;++j) q[j]+=s*delta[j];
    const double load=std::max(flow_scale(q,delta),std::abs(delta[0])/swing);
    for (int j=0;j<4;++j)
      m_upper[j]=delta[j]==0. ? 2.5 : std::min(2.5,reserve*std::abs(delta[j])/load);
    m_lower=-m_upper;
  }
};

void append(Profile &out,const Pose &goal,double swing) {
  const auto start=out.back().q;
  Pose delta;
  Matrix coeff=Matrix::Zero(4,4);
  for (int j=0;j<4;++j) {
    delta[j]=goal[j]-start[j];
    coeff(2,j)=delta[j];
    coeff(3,j)=start[j];
  }
  if (coeff.row(2).norm()<1e-6) return;
  auto edge=std::make_shared<PiecewisePolyPath>(Matrices{coeff},std::vector<double>{0,1});
  Vector accel(4);
  accel<<.85,1.0,1.25,1.6;  // rad/s², simulation tuning, not machine ratings
  algorithm::TOPPRA solver({std::make_shared<FlowLimit>(start,delta,swing),
    std::make_shared<constraint::LinearJointAcceleration>(-accel,accel)},edge);
  solver.setN(intervals);
  if (solver.computePathParametrization()!=ReturnCode::OK)
    throw std::domain_error("TOPPRA infeasible");
  const auto &data=solver.getParameterizationData();
  double previous=0.;
  for (int i=1;i<=intervals;++i) {
    const double v=std::sqrt(std::max(0.,data.parametrization[i]));
    if (!std::isfinite(data.parametrization[i]) || v+previous<=0.)
      throw std::domain_error("invalid TOPPRA speed");
    const double dt=2.*(data.gridpoints[i]-data.gridpoints[i-1])/(previous+v);
    lidar::Waypoint p;
    p.time=out.back().time+dt;
    for (int j=0;j<4;++j) {
      p.q[j]=start[j]+data.gridpoints[i]*delta[j];
      p.v[j]=v*delta[j];
    }
    out.push_back(p);
    previous=v;
  }
}
}  // namespace

Profile retime(const Route &route,double minimum,double swing_limit) {
  if (route.size()<2 || !(swing_limit>0 && minimum>0)) throw std::domain_error("invalid route");
  Profile out{{route.front(),{},0.}};
  for (size_t i=1;i<route.size();++i) append(out,route[i],swing_limit);
  if (out.size()==1) return {out[0],{route.back(),{},minimum}};
  double dilation=std::max(1.,minimum/out.back().time);
  // Recheck between grid nodes at constant path acceleration. A common
  // dilation preserves the geometry and continuity of the JTC interpolant.
  for (size_t i=1;i<out.size();++i) {
    const auto &a=out[i-1], &b=out[i];
    for (int k=0;k<=8;++k) {
      Pose q,v;
      for (int j=0;j<4;++j) {
        v[j]=a.v[j]+(b.v[j]-a.v[j])*k/8.;
        q[j]=a.q[j]+.5*(a.v[j]+v[j])*(b.time-a.time)*k/8.;
      }
      dilation=std::max(dilation,flow_scale(q,v)/reserve);
    }
  }
  for (auto &p:out) {
    p.time*=dilation;
    for (auto &v:p.v) v/=dilation;
  }
  return out;
}
}  // namespace grain::dig
