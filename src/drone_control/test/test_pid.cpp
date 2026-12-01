#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>

class PIDController {
public:
  PIDController(double kp, double ki, double kd, double max_i, double max_out)
      : kp_(kp), ki_(ki), kd_(kd), max_i_(max_i), max_out_(max_out) {}

  double compute(double error, double dt) {
    integral_ = std::clamp(integral_ + error * dt, -max_i_, max_i_);
    double deriv = (error - prev_error_) / dt;
    prev_error_ = error;
    return std::clamp(kp_ * error + ki_ * integral_ + kd_ * deriv, -max_out_, max_out_);
  }

  double get_integral() const { return integral_; }

private:
  double kp_, ki_, kd_, max_i_, max_out_;
  double integral_{0.0};
  double prev_error_{0.0};
};

TEST(PIDControlTest, ZeroErrorProducesZeroOutput) {
  PIDController pid(0.5, 0.1, 0.05, 2.0, 1.0);
  EXPECT_DOUBLE_EQ(pid.compute(0.0, 0.05), 0.0);
}

TEST(PIDControlTest, AntiWindupClampsIntegral) {
  PIDController pid(0.5, 1.0, 0.0, 1.5, 5.0);
  for (int i = 0; i < 100; ++i) {
    pid.compute(10.0, 0.05);
  }
  EXPECT_DOUBLE_EQ(pid.get_integral(), 1.5);
}

TEST(PIDControlTest, OutputRespectsSaturationLimits) {
  PIDController pid(2.0, 0.0, 0.0, 1.0, 0.65);
  EXPECT_DOUBLE_EQ(pid.compute(1.0, 0.05), 0.65);
  EXPECT_DOUBLE_EQ(pid.compute(-1.0, 0.05), -0.65);
}