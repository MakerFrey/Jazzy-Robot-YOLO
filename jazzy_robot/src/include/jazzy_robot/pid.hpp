#ifndef JAZZY_ROBOT_INCLUDE_JAZZY_ROBOT_PID_HPP_
#define JAZZY_ROBOT_INCLUDE_JAZZY_ROBOT_PID_HPP_

#include <algorithm>
#include <cmath>

namespace jazzy_robot {
/// Output limits and gains for one PID axis.
struct Gains {
  double kp;
  double ki;
  double kd;
  double limit;
};

/// One PID axis history for integral and derivative.
class Pid {
 public:
  /// Advanced over elapsed time dt in seconds.
  double Update(double error, double dt, const Gains& gains) {
    const double raw_derivative = initialized_ ? (error - previous_) / dt : 0.0;
    // Smoothing the difference.
    derivative_ += dt / (0.12 + dt) * (raw_derivative - derivative_);
    previous_ = error;
    initialized_ = true;

    const double next_integral = std::clamp(integral_ + error * dt, -0.5, 0.5);
    const double estimate =
        gains.kp * error + gains.ki * next_integral + gains.kd * derivative_;
    // Only integrate inside when error would unwind saturation.
    if (gains.ki > 0.0 &&
        (std::abs(estimate) <= gains.limit || estimate * error < 0.0)) {
      integral_ = next_integral;
    }
    return std::clamp(
        gains.kp * error + gains.ki * integral_ + gains.kd * derivative_,
        -gains.limit, gains.limit);
  }

  /// Clears controller history for a new target.
  void Reset() { *this = Pid{}; }

 private:
  double integral_ = 0.0;
  double previous_ = 0.0;
  double derivative_ = 0.0;
  bool initialized_ = false;
};
}  // namespace jazzy_robot

#endif  // JAZZY_ROBOT_INCLUDE_JAZZY_ROBOT_PID_HPP_
