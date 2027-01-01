#pragma once
#include "layer.hpp"

namespace grain::bulk {
// Integrated passive pressure on a vertical strip plus momentum of the
// incoming stream. The regularized friction force always opposes motion.
inline double plate_drag(const Material &m,double width,double depth,double speed) {
  if (depth<=0 || speed==0.) return 0.;
  double p=.5*m.density*gravity*depth;
  const double mu=m.friction(speed/depth,p);
  const double passive=std::pow(std::hypot(1.,mu)+mu,2);
  return -width*depth*(passive*p*std::tanh(speed/.025)+m.density*speed*std::abs(speed));
}

// Jaky at-rest lateral pressure coefficient for a stationary embedded
// surface. This is a quasi-static approximation, not a stress-history
// model; the caller combines it with the moving-blade drag above.
inline double static_pressure_coefficient(const Material &m) {
  const double phi=std::atan(m.mu_static);
  return 1.-std::sin(phi);
}
} // namespace grain::bulk
