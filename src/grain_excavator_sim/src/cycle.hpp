#pragma once
#include <sdf/sdf.hh>
#include <array>
#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace grain {
using Angles = std::array<double, 4>;
constexpr const char* joints[] = {"swing_joint", "boom_joint", "arm_joint", "bucket_joint"};
constexpr double effort[] = {200000, 260000, 130000, 60000};
struct Stage {
  std::string name;
  double dt;
  Angles q;
};

struct Target {
  int cycle;
  std::string phase;
  Angles q, velocity;
};

struct Plan {
  std::vector<Stage> stages;
  int cycles, count;
  double yaw, duration = 0;
  explicit Plan(sdf::ElementPtr plugin) {
    cycles = plugin->Get<int>("cycles");
    count = plugin->Get<int>("count");
    yaw = plugin->Get<double>("yaw");
    for (auto s = plugin->GetElement("stage"); s; s = s->GetNextElement("stage")) {
      Stage a;
      a.name = s->GetAttribute("name")->GetAsString();
      std::istringstream row(s->Get<std::string>());
      if (!(row >> a.dt >> a.q[0] >> a.q[1] >> a.q[2] >> a.q[3]) || a.dt <= 0)
        throw std::runtime_error("Invalid stage: " + a.name);
      duration += a.dt;
      stages.push_back(a);
    }
    if (stages.empty()) throw std::runtime_error("Missing trajectory");
  }

  // SDF joint positions are relative to the assembled pose at t = 0.
  Target sample(double t) const {
    if (t >= duration * cycles) return {cycles, "done", {}, {}};
    int round = static_cast<int>(t / duration);
    t -= round * duration;
    const Angles* prev = &stages.front().q;
    for (auto& stage : stages) {
      if (t < stage.dt) {
        Target result{round + 1, stage.name, {}, {}};
        double u = t / stage.dt;
        for (int j = 0; j < 4; ++j) {
          double delta = stage.q[j] - (*prev)[j];
          result.q[j] = (*prev)[j] - stages.front().q[j] + delta*u*u*(3-2*u);
          result.velocity[j] = 6*delta*u*(1-u)/stage.dt;
        }
        return result;
      }
      t -= stage.dt;
      prev = &stage.q;
    }
    return {round + 1, stages.back().name, {}, {}};
  }

  bool in_bin(double x, double y, double z, double angle) const {
    double radial = x*std::cos(angle) + y*std::sin(angle);
    double lateral = -x*std::sin(angle) + y*std::cos(angle);
    return std::abs(radial-4.2) < 1.52 && std::abs(lateral) < 1.02 && z > 0 && z < .75;
  }
};

inline double motor(const Target& target, int j, double actual) {
  return std::clamp(target.velocity[j] + 18*(target.q[j]-actual), -2.5, 2.5);
}
}  // namespace grain
