#include "robot_patrol_base/kinematic_4wd.hpp"

#include <cmath>

namespace robot_patrol_base
{

Kinematic4WD::Kinematic4WD(
  double ppr_fl, double ppr_fr, double ppr_rl, double ppr_rr,
  double wheel_radius_m, double wheel_separation_m, double skid_angular_gain)
: ppr_{ppr_fl, ppr_fr, ppr_rl, ppr_rr},
  wheel_radius_m_(wheel_radius_m),
  wheel_separation_m_(wheel_separation_m),
  skid_angular_gain_(skid_angular_gain)
{
}

void Kinematic4WD::reset(double x, double y, double theta_rad)
{
  state_.x = x;
  state_.y = y;
  state_.theta_rad = normalizeAngle(theta_rad);
  state_.vx = 0.0;
  state_.vy = 0.0;
  state_.vyaw = 0.0;
  initialized_ = false;
}

double Kinematic4WD::normalizeAngle(double rad)
{
  while (rad > M_PI) {
    rad -= 2.0 * M_PI;
  }
  while (rad <= -M_PI) {
    rad += 2.0 * M_PI;
  }
  return rad;
}

WheelRadPerSec Kinematic4WD::inverse(double vx_mps, double vyaw_rps) const
{
  const double effective_w = vyaw_rps * skid_angular_gain_;
  const double half_sep = 0.5 * wheel_separation_m_;
  const double v_left = vx_mps - effective_w * half_sep;
  const double v_right = vx_mps + effective_w * half_sep;

  const double w_left = v_left / wheel_radius_m_;
  const double w_right = v_right / wheel_radius_m_;

  return WheelRadPerSec{w_left, w_right, w_left, w_right};
}

double Kinematic4WD::ticksToMeters(int idx, int32_t cur, int32_t prev, double dt_sec) const
{
  int64_t delta = static_cast<int64_t>(cur) - static_cast<int64_t>(prev);
  if (delta < -2147483648LL) {
    delta += 4294967296LL;
  } else if (delta > 2147483648LL) {
    delta -= 4294967296LL;
  }

  const double wheel_circ = 2.0 * M_PI * wheel_radius_m_;
  const double ticks_per_meter = ppr_[idx] / wheel_circ;
  // Guard spike encoder tidak masuk akal (> 4 m/s * 3 margin)
  const int64_t max_ticks = static_cast<int64_t>(4.0 * dt_sec * 3.0 * ticks_per_meter) + 50;
  if (delta > max_ticks || delta < -max_ticks) {
    delta = 0;
  }

  return (static_cast<double>(delta) / ppr_[idx]) * wheel_circ;
}

void Kinematic4WD::updateOdometry(
  const std::array<int32_t, 4> & enc_ticks,
  double imu_yaw_rad,
  bool use_imu_yaw,
  double dt_sec)
{
  if (dt_sec <= 0.0) {
    dt_sec = 0.03;
  }

  if (!initialized_) {
    prev_ticks_ = enc_ticks;
    if (use_imu_yaw) {
      state_.theta_rad = normalizeAngle(imu_yaw_rad);
    }
    initialized_ = true;
    return;
  }

  const double d_fl = ticksToMeters(0, enc_ticks[0], prev_ticks_[0], dt_sec);
  const double d_fr = ticksToMeters(1, enc_ticks[1], prev_ticks_[1], dt_sec);
  const double d_rl = ticksToMeters(2, enc_ticks[2], prev_ticks_[2], dt_sec);
  const double d_rr = ticksToMeters(3, enc_ticks[3], prev_ticks_[3], dt_sec);

  const double ds_left = 0.5 * (d_fl + d_rl);
  const double ds_right = 0.5 * (d_fr + d_rr);
  const double ds = 0.5 * (ds_left + ds_right);
  const double dtheta_wheel = (ds_right - ds_left) / (wheel_separation_m_ * skid_angular_gain_);

  const double prev_theta = state_.theta_rad;
  double dtheta = dtheta_wheel;
  if (use_imu_yaw) {
    const double target_theta = normalizeAngle(imu_yaw_rad);
    dtheta = normalizeAngle(target_theta - prev_theta);
    state_.theta_rad = target_theta;
  } else {
    state_.theta_rad = normalizeAngle(prev_theta + dtheta_wheel);
  }

  // Integrasi midpoint untuk akurasi saat berbelok
  const double mid_theta = prev_theta + 0.5 * dtheta;
  state_.x += ds * std::cos(mid_theta);
  state_.y += ds * std::sin(mid_theta);

  state_.vx = ds / dt_sec;
  state_.vy = 0.0;

  const double raw_vyaw = dtheta / dt_sec;
  constexpr double kThetaAlpha = 0.35;
  state_.vyaw = kThetaAlpha * raw_vyaw + (1.0 - kThetaAlpha) * state_.vyaw;

  prev_ticks_ = enc_ticks;
}

}  // namespace robot_patrol_base
