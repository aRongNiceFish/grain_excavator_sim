// Visual linkage only. Pin locations in metres after tools/convert_zx200.py.
// The four physics joints remain the sole source of link motion.
#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/rendering/Visual.hh>
#include <algorithm>
#include <cmath>

namespace gazebo {
using Vec = ignition::math::Vector3d;
using Pose = ignition::math::Pose3d;

class GrainHydraulics : public VisualPlugin {
  std::weak_ptr<rendering::Visual> part;
  std::string name;
  event::ConnectionPtr connection;

  static rendering::VisualPtr child(rendering::VisualPtr parent, const std::string &link) {
    const auto full = parent->Name() + "::" + link;
    for (unsigned i = 0; i < parent->GetChildCount(); ++i) {
      auto v = parent->GetChild(i);
      if (v->Name() == full || v->Name() == link) return v;
    }
    return {};
  }

  void update() {
    auto visual = part.lock();
    if (!visual) return;
    auto swing = visual->GetParent();
    if (!swing || !swing->GetParent()) return;
    auto model = swing->GetParent();
    auto boom = child(model, "boom");
    auto arm = child(model, "arm");
    auto bucket = child(model, "bucket");
    if (!boom || !arm || !bucket) return;
    const auto inv = swing->WorldPose().Inverse();
    auto pin = [&](rendering::VisualPtr link, double x, double z) {
      return (inv * link->WorldPose() * Pose(x, 0, z, 0, 0, 0)).Pos();
    };
    Vec start, end;
    double barrel = 0., rod = 0.;
    if (name.find("boom_") == 0) {
      barrel = 1.42; rod = 1.10;
      start.Set(.472, 0, -.357);
      end = pin(boom, 1.7269, .7312);
    } else if (name.find("arm_") == 0) {
      barrel = 1.14; rod = 1.01;
      start = pin(boom, 2.1816, .8777);
      end = pin(arm, -.7768, .2558);
    } else {
      // The common knuckle is the outer intersection of two circles in XZ.
      Vec g = pin(arm, 2.4116, .0438), k = pin(bucket, .3933, -.2316);
      Vec d = k-g;
      const double span = std::max(1e-6, d.Length());
      const double a = (.48*.48 - .50*.50 + span*span)/(2*span);
      const double h = std::sqrt(std::max(0., .48*.48 - a*a));
      Vec common = g + (d*a + Vec(-d.Z(), 0, d.X())*h)/span;
      if (name == "guide") {
        start = g;
        end = common;
      } else if (name == "side") {
        start = common;
        end = k;
      } else {
        barrel = 1.51; rod = 1.34;
        start = pin(arm, .3797, .503);
        end = common;
      }
    }
    // Fixed-length tubes and rods telescope over the default trajectory.
    // For custom poses outside the available stroke, keep both eyes attached.
    Vec delta = end-start;
    if (barrel > 0) {
      const double span = std::max(1e-6, delta.Length());
      const double fit = std::clamp(1., span/(barrel+rod-.05), span/(barrel+.05));
      if (name.find("_rod") != std::string::npos)
        start = end - delta*(fit*rod/span);
      else
        end = start + delta*(fit*barrel/span);
    }
    visual->SetScale({(end-start).Length(), 1, 1});
    visual->SetPose(Pose(start, ignition::math::Quaterniond(0, -std::atan2(delta.Z(),delta.X()), 0)));
  }

 public:
  void Load(rendering::VisualPtr visual, sdf::ElementPtr sdf) override {
    part = visual;
    name = sdf->Get<std::string>("part");
    connection = event::Events::ConnectPreRender([this]() { update(); });
  }
};
GZ_REGISTER_VISUAL_PLUGIN(GrainHydraulics)
}  // namespace gazebo
