#include "max_thrust_estimator/max_thrust_estimator.h"

#include <chrono>
#include <cmath>

MaxThrustEstimator::MaxThrustEstimator(double g, double hover_percentage)
: g_(g), hover_percentage_(hover_percentage)
{
  reset();
}

void MaxThrustEstimator::reset()
{
  const double h_perc = (hover_percentage_ > 0.05) ? hover_percentage_ : 0.4;
  thr2acc_ = g_ / h_perc;
  P_ = 1e6;
  applyGuards();
}

double MaxThrustEstimator::computeThrottle(double acc_z)
{
  // 1. Repair an invalid thr2acc_ (e.g. after a NaN accelerometer reading)
  if (std::isnan(thr2acc_) || std::abs(thr2acc_) < 1e-5) {
    double h_perc = hover_percentage_;
    if (std::isnan(h_perc) || h_perc < 0.05) {
      h_perc = 0.4;
    }
    thr2acc_ = g_ / h_perc;
    applyGuards();
  }

  // 2. Throttle
  double throttle = acc_z / thr2acc_;

  // 3. Catch NaN / Inf in the desired acceleration or the division
  if (std::isnan(throttle) || std::isinf(throttle)) {
    throttle = hover_percentage_;
  }

  // 4. Clamp
  if (throttle < kMinThrottle) throttle = kMinThrottle;
  if (throttle > kMaxThrottle) throttle = kMaxThrottle;
  return throttle;
}

void MaxThrustEstimator::recordSentThrottle(int64_t t_ns, double throttle)
{
  sent_.emplace_back(t_ns, throttle);
  while (sent_.size() > kMaxSent) {
    sent_.pop_front();
  }
}

bool MaxThrustEstimator::update(int64_t t_ns, double imu_acc_z)
{
  while (!sent_.empty()) {
    // Age in seconds, computed exactly as rclcpp::Duration::seconds() does.
    const double time_passed =
      std::chrono::duration<double>(std::chrono::nanoseconds(t_ns - sent_.front().first)).count();
    if (time_passed > kDelayMax) {
      sent_.pop_front();
      continue;
    }
    if (time_passed < kDelayMin) {
      return false;
    }

    const double thr = sent_.front().second;
    sent_.pop_front();
    if (guards_on_ && thr < learning_throttle_min_) {
      return false;
    }

    const double gamma = 1 / (kForgetting + thr * P_ * thr);
    const double K = gamma * P_ * thr;
    thr2acc_ = thr2acc_ + K * (imu_acc_z - thr * thr2acc_);
    P_ = (1 - K * thr) * P_ / kForgetting;
    applyGuards();
    return true;
  }
  return false;
}

bool MaxThrustEstimator::setGuards(double hover_throttle_min, double hover_throttle_max,
                                   double learning_throttle_min)
{
  const bool valid = hover_throttle_min >= kMinThrottle && hover_throttle_min < hover_throttle_max &&
                     hover_throttle_max <= kMaxThrottle && learning_throttle_min >= 0.0 &&
                     learning_throttle_min < hover_throttle_max;
  if (!valid) {
    guards_on_ = false;
    return false;
  }
  guards_on_ = true;
  thr2acc_min_ = g_ / hover_throttle_max;
  thr2acc_max_ = g_ / hover_throttle_min;
  learning_throttle_min_ = learning_throttle_min;
  applyGuards();
  return true;
}

bool MaxThrustEstimator::atGuardLimit() const
{
  return guards_on_ && (thr2acc_ <= thr2acc_min_ || thr2acc_ >= thr2acc_max_);
}

void MaxThrustEstimator::applyGuards()
{
  // A NaN is left for computeThrottle() to repair, as before.
  if (!guards_on_ || std::isnan(thr2acc_)) {
    return;
  }
  if (thr2acc_ < thr2acc_min_) thr2acc_ = thr2acc_min_;
  if (thr2acc_ > thr2acc_max_) thr2acc_ = thr2acc_max_;
}
