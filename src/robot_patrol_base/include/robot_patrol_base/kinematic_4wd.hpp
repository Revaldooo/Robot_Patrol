#ifndef ROBOT_PATROL_BASE_KINEMATIC_4WD_HPP
#define ROBOT_PATROL_BASE_KINEMATIC_4WD_HPP

#include <array>
#include <cstdint>

namespace robot_patrol_base
{

struct WheelRadPerSec
{
  double fl{0.0};
  double fr{0.0};
  double rl{0.0};
  double rr{0.0};
};

struct OdomState
{
  double x{0.0};
  double y{0.0};
  double theta_rad{0.0};
  double vx{0.0};
  double vy{0.0};
  double vyaw{0.0};
};

class Kinematic4WD
{
public:
  Kinematic4WD(
    double ppr_fl, double ppr_fr, double ppr_rl, double ppr_rr,
    double wheel_radius_m, double wheel_separation_m, double skid_angular_gain = 1.0);

  void reset(double x = 0.0, double y = 0.0, double theta_rad = 0.0);

  WheelRadPerSec inverse(double vx_mps, double vyaw_rps) const;

  void updateOdometry(
    const std::array<int32_t, 4> & enc_ticks,
    double imu_yaw_rad,
    bool use_imu_yaw,
    double dt_sec);

  const OdomState & state() const { return state_; }

private:
  double ticksToMeters(int idx, int32_t cur, int32_t prev, double dt_sec) const;
  static double normalizeAngle(double rad);

  std::array<double, 4> ppr_;
  double wheel_radius_m_;
  double wheel_separation_m_;
  double skid_angular_gain_;

  bool initialized_{false};
  std::array<int32_t, 4> prev_ticks_{0, 0, 0, 0};
  OdomState state_{};
};

}  // namespace robot_patrol_base

#endif  // ROBOT_PATROL_BASE_KINEMATIC_4WD_HPP
