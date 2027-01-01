#pragma once

#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <sensor_msgs/msg/joy.hpp>

namespace grain {
// Signed, normalized lever positions: left/right track, swing, boom, arm, bucket.
class Levers {
  using Clock = std::chrono::steady_clock;
  using Command = std::array<double, 6>;
  Command request{}, output{};
  Clock::time_point received{};
  std::mutex mutex;
  bool locked = false;

 public:
  void receive(const sensor_msgs::msg::Joy &msg) {
    std::lock_guard<std::mutex> lock(mutex);
    request.fill(0.);
    if (!msg.buttons.empty() && msg.buttons[0]) locked = true;
    if (locked && msg.buttons.size() > 1 && !msg.buttons[0] && msg.buttons[1] &&
        msg.axes.size() == 6 && std::all_of(msg.axes.begin(), msg.axes.end(),
                                          [](float x) { return x == 0; })) {
      locked = false;
      return;
    }
    if (locked || msg.axes.size() != request.size() ||
        !std::all_of(msg.axes.begin(), msg.axes.end(),
                     [](float v) { return std::isfinite(v) && std::abs(v) <= 1.; }))
      return;
    std::copy(msg.axes.begin(), msg.axes.end(), request.begin());
    received = Clock::now();
  }

  void stop() {
    std::lock_guard<std::mutex> lock(mutex);
    locked = true;
    request.fill(0.);
  }

  void reset() {
    std::lock_guard<std::mutex> lock(mutex);
    request.fill(0.);
    output.fill(0.);
  }

  Command sample(double dt, bool *blocked = nullptr) {
    std::lock_guard<std::mutex> lock(mutex);
    // Wall time still advances when Gazebo is paused or the keyboard process dies.
    if (Clock::now() - received > std::chrono::milliseconds(250))
      request.fill(0.);
    if (blocked) *blocked = locked;
    const double step = std::clamp(dt, 0., .05)*4.;
    for (size_t i = 0; i < output.size(); ++i) {
      if (request[i] == 0.) output[i] = 0.;
      else output[i] += std::clamp(request[i]-output[i], -step, step);
    }
    return output;
  }
};
}  // namespace grain
