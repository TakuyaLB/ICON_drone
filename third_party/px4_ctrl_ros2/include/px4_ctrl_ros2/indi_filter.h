#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

// Experimental acceleration feedback. The input and output use world-frame
// specific force in m/s^2. This filter does not model actuator saturation.
class IndiFilter {
 public:
  using Vec = std::array<double, 3>;
  void reset() { initialized_ = false; }
  Vec update(const Vec& desired, const Vec& measured, double dt, double gravity) {
    for (int i = 0; i < 3; ++i)
      if (!std::isfinite(desired[i]) || !std::isfinite(measured[i])) throw std::invalid_argument("nonfinite INDI input");
    if (!std::isfinite(dt) || dt <= 0 || dt > .05 || !std::isfinite(gravity) || gravity <= 0) {
      reset(); return desired;
    }
    if (!initialized_) {
      measured_ = measured; previous_ = desired; command_ = desired;
      initialized_ = true; return desired;
    }
    const double alpha = dt / (.02 + dt);
    Vec delta{}; double norm2 = 0;
    for (int i=0;i<3;++i) {
      measured_[i] += alpha * (measured[i]-measured_[i]);
      command_[i] += alpha * (previous_[i]-command_[i]);
      delta[i] = desired[i]-measured_[i]; norm2 += delta[i]*delta[i];
    }
    const double scale = norm2 > 25 ? 5/std::sqrt(norm2) : 1;
    for (int i=0;i<3;++i) previous_[i] = command_[i] + scale*delta[i];
    previous_[2] = std::max(previous_[2], .1*gravity);
    return previous_;
  }
 private:
  bool initialized_ = false;
  Vec measured_{}, command_{}, previous_{};
};
