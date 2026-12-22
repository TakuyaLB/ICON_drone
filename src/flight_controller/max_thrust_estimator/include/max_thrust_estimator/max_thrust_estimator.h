#ifndef MAX_THRUST_ESTIMATOR__MAX_THRUST_ESTIMATOR_H
#define MAX_THRUST_ESTIMATOR__MAX_THRUST_ESTIMATOR_H

#include <cstddef>
#include <cstdint>
#include <deque>
#include <utility>

// Online-learned max thrust, shared by every controller that sends a throttle to PX4.
//
// 1. Model: a = k * u  (u = throttle, between 0 and 1; a = upward acceleration from thrust in m/s^2; k = thr2acc).
//    k = acceleration at full throttle = max thrust / mass ("max thrust per kg"). It gives:
//      hover throttle u_hover = g / k   (drone_250: k ~ 36.3 -> 0.27; x500 sim: k ~ 12.85 -> 0.76)
//      any throttle   u = a / k         (computeThrottle for desired acceleration a, clamped to 0.05-0.90)
//    Thrust isn't linear in throttle, but near hover a line is close enough, and k is re-fitted.
//
// 2. Measuring k: an accelerometer feels every force except gravity, divided by mass (0 in free
//    fall: the proof mass falls with the box). In flight that is mainly thrust along body z, so
//    imu_acc_z = thrust / mass = k * u: 9.81 in hover, more in a climb, less in a descent, whatever
//    the tilt or velocity. No position, velocity or mass needed.
//
// 3. Delay: the motors respond ~40 ms late, so a reading belongs to the throttle sent 35-45 ms
//    earlier. Every throttle sent is stored (recordSentThrottle); update() pairs each reading with it.
//
// 4. Learning, recursive least squares with forgetting, once per pair (u, a):
//      e = a - k*u                     prediction error
//      K = P*u / (lambda + u*P*u)      gain: how much to trust this sample
//      k = k + K*e
//      P = (1 - K*u) * P / lambda      uncertainty
//    reset() sets P = 1e6, so the first sample alone sets k; P then shrinks and each sample only
//    nudges k. lambda (kForgetting = 0.998) keeps P above 0: memory ~1/(1 - lambda) = 500 samples
//    (~5 s at 100 Hz), so k follows battery sag.
//
// 5. Guards (setGuards, per drone, optional): k is clamped so g / k stays in [hover_throttle_min,
//    hover_throttle_max], the starting guess included; samples with u < learning_throttle_min are
//    skipped (on the ground the floor pushes too, so any throttle reads as +g).
//
// 6. In px4_command_node: reset() at each takeoff; in states 2 and 3, update() every tick. Every
//    controller converts with computeThrottle() and records what it sends (px4ctrl hover/FUEL:
//    des_acc_z; MPC: g + dT / agent_mass), so whoever flies keeps k current for the next one.
//
// 7. Limits: least accurate far from hover (curved thrust); fast throttle changes blur the 35-45 ms
//    pairing (the guards bound any drift).
//
// Owned by px4_command_node; px4ctrl's LinearControl gets a reference to it, so both use one value.
// Same math as px4ctrl LinearControl's former estimateThrustModel /
// computeDesiredCollectiveThrustSignal / resetThrustMapping, bit for bit, when the guards are off;
// renamed and free of ROS types.
class MaxThrustEstimator
{
public:
  MaxThrustEstimator(double g, double hover_percentage);

  // Back to the initial guess thr2acc = g / hover_percentage, with no confidence in it (P = 1e6).
  void reset();

  // Throttle (0.05-0.90) for a body-z acceleration acc_z (m/s^2, g included). Does not record it:
  // the caller passes the throttle it actually sends to recordSentThrottle(). The only state it
  // changes is repairing a NaN thr2acc, as px4ctrl did.
  double computeThrottle(double acc_z);

  // Remember a throttle sent at time t_ns (ROS time, nanoseconds), for update().
  void recordSentThrottle(int64_t t_ns, double throttle);

  // Call every control tick while flying. One RLS step at time t_ns (ROS time, nanoseconds): pairs
  // imu_acc_z (accelerometer, body z, m/s^2) with the throttle sent 35-45 ms earlier. Returns false
  // (and learns nothing) when there is no such throttle.
  bool update(int64_t t_ns, double imu_acc_z);

  double getThr2acc() const { return thr2acc_; }

  // Optional per-drone guards, off until called. Keep the learned hover throttle g / thr2acc within
  // [hover_throttle_min, hover_throttle_max], and learn only from throttles >= learning_throttle_min
  // (below it the drone may still be on the ground, where the accelerometer reads +g whatever the
  // throttle). Also applied at once to the current value and from then on to reset(). Returns false,
  // leaving the guards off, unless 0.05 <= hover_throttle_min < hover_throttle_max <= 0.90 and
  // 0 <= learning_throttle_min < hover_throttle_max.
  bool setGuards(double hover_throttle_min, double hover_throttle_max, double learning_throttle_min);

  // True when the guards are on and thr2acc sits at one of the hover throttle limits.
  bool atGuardLimit() const;

private:
  static constexpr double kForgetting = 0.998; // RLS forgetting factor
  static constexpr double kDelayMin = 0.035;   // s, from sending a throttle to measuring its acceleration
  static constexpr double kDelayMax = 0.045;   // s
  static constexpr std::size_t kMaxSent = 100; // throttles kept for update()
  static constexpr double kMinThrottle = 0.05;
  static constexpr double kMaxThrottle = 0.90;

  double g_;
  double hover_percentage_;
  double thr2acc_;
  double P_;
  std::deque<std::pair<int64_t, double>> sent_; // (t_ns, throttle), oldest first

  // Clamp thr2acc_ into [thr2acc_min_, thr2acc_max_] when the guards are on.
  void applyGuards();

  bool guards_on_{false};
  double thr2acc_min_{0.0}; // g / hover_throttle_max
  double thr2acc_max_{0.0}; // g / hover_throttle_min
  double learning_throttle_min_{0.0};
};

#endif
