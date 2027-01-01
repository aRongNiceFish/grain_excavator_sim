#pragma once
#include <cmath>
#include <utility>
#include <vector>

namespace grain {
// DTT bucket_profile_fill_kernel approach, expressed in the local SDF pin
// frame. Treat the mouth as a chord and count only particle centres inside.
struct BucketProfile {
  std::vector<std::pair<double,double>> outline;
  double half_width{};
  bool contains(double x,double y,double z) const {
    if (std::abs(y)>half_width || outline.size()<3) return false;
    bool inside=false;
    auto a=outline.back();
    for (const auto &b:outline) {
      if ((a.second>z)!=(b.second>z) &&
          x<a.first+(z-a.second)*(b.first-a.first)/(b.second-a.second))
        inside=!inside;
      a=b;
    }
    return inside;
  }
};
}  // namespace grain
