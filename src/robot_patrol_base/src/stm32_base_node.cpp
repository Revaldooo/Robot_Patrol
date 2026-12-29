#include "robot_patrol_base/stm32_base_node.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace robot_patrol_base
{

Stm32BaseNode::Stm32BaseNode()
: Node("stm32_base_node")
{
  loadParameters();
  setupHardware();
  setupRos();

  last_loop_time_ = now();
  last_cmd_time_ = last_loop_time_;
  last_log_time_ = last_loop_time_;
  last_stm_rx_time_ = last_loop_time_;

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / loop_hz_),
    std::bind(&Stm32BaseNode::controlLoop, this));

  RCLCPP_INFO(
    get_logger(),
    "STM32 4WD PG45 Ethernet driver siap (STM32=%s:%d, local_port=%d, odom=%s, imu=%s)",
    stm_ip_.c_str(), stm_port_, local_port_, odom_topic_.c_str(), imu_topic_.c_str());
}

Stm32BaseNode::~Stm32BaseNode()
{
  if (udp_link_) {
    CmdPacket stop_pkt{};
    stop_pkt.seq = tx_seq_++;
    stop_pkt.v = 0;
    stop_pkt.w = 0;
    stop_pkt.diag = 0;
    udp_link_->sendPacket(stop_pkt);
    udp_link_->stopReceiver();
  }
}

void Stm32BaseNode::loadParameters()
{
  stm_ip_ = declare_parameter<std::string>("stm_ip", "192.168.0.50");
  stm_port_ = declare_parameter<int>("stm_port", 5000);
  local_ip_ = declare_parameter<std::string>("local_ip", "");
  local_port_ = declare_parameter<int>("local_port", 5001);

  loop_hz_ = declare_parameter<double>("loop_hz", 50.0);
  rpm_target_ = declare_parameter<double>("rpm_target", 100.0);
  rpm_target_turn_ = declare_parameter<double>("rpm_target_turn", 110.0);
  max_linear_mps_ = declare_parameter<double>("max_linear_mps", 0.0);
  max_angular_rps_ = declare_parameter<double>("max_angular_rps", 0.0);
  cmd_scale_ = declare_parameter<double>("cmd_scale", 1.0);
  min_cmd_norm_ = declare_parameter<double>("min_cmd_norm", 0.16);
  invert_linear_ = declare_parameter<bool>("invert_linear", false);
  invert_angular_ = declare_parameter<bool>("invert_angular", false);

  const double default_ppr = declare_parameter<double>("pulses_per_rev", 537.6);
  ppr_fl_ = declare_parameter<double>("ppr_fl", default_ppr);
  ppr_fr_ = declare_parameter<double>("ppr_fr", default_ppr);
  ppr_rl_ = declare_parameter<double>("ppr_rl", default_ppr);
  ppr_rr_ = declare_parameter<double>("ppr_rr", default_ppr);

  wheel_radius_m_ = declare_parameter<double>("wheel_radius_m", 0.07);
  wheel_separation_m_ = declare_parameter<double>("wheel_separation_m", 0.42);
  skid_angular_gain_ = declare_parameter<double>("skid_angular_gain", 1.8);

  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  imu_frame_ = declare_parameter<std::string>("imu_frame", "base_link");
  gps_frame_ = declare_parameter<std::string>("gps_frame", "base_link");
  odom_topic_ = declare_parameter<std::string>("odom_topic", "/wheel_odom");
  imu_topic_ = declare_parameter<std::string>("imu_topic", "/stm32/imu/data");
  gps_topic_ = declare_parameter<std::string>("gps_topic", "/stm32/gps/fix");
  publish_tf_ = declare_parameter<bool>("publish_tf", false);
  publish_gps_ = declare_parameter<bool>("publish_gps", true);
  use_razor_imu_in_odom_ = declare_parameter<bool>("use_razor_imu_in_odom", true);
  use_stm_tick_dt_ = declare_parameter<bool>("use_stm_tick_dt", true);
  invert_imu_yaw_ = declare_parameter<bool>("invert_imu_yaw", false);
  yaw_offset_deg_ = declare_parameter<double>("yaw_offset_deg", 0.0);

  cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);
  joy_timeout_ = declare_parameter<double>("joy_timeout", 0.1);
  test_timeout_ = declare_parameter<double>("test_timeout", 0.5);
  smoothing_enable_ = declare_parameter<bool>("smoothing_enable", true);
  linear_accel_limit_ = declare_parameter<double>("linear_accel_limit", 2.0);
  angular_accel_limit_ = declare_parameter<double>("angular_accel_limit", 5.0);
  stop_decel_scale_ = declare_parameter<double>("stop_decel_scale", 2.0);
  log_interval_ = declare_parameter<double>("log_interval", 1.0);
}

void Stm32BaseNode::setupHardware()
{
  kinematic_ = std::make_unique<Kinematic4WD>(
    ppr_fl_, ppr_fr_, ppr_rl_, ppr_rr_,
    wheel_radius_m_, wheel_separation_m_, skid_angular_gain_);

  udp_link_ = std::make_unique<UdpLink>(local_port_, local_ip_, stm_ip_, stm_port_);
  if (!udp_link_->isOpen()) {
    RCLCPP_ERROR(get_logger(), "Gagal membuka socket UDP port %d!", local_port_);
    return;
  }

  udp_link_->startReceiver([this](const TelemPacket & pkt) {
    std::lock_guard<std::mutex> lk(stm_mtx_);
    latest_stm_ = pkt;
    ++stm_rx_count_;
    stm_rx_ready_ = true;
    last_stm_rx_time_ = this->now();
  });
}

void Stm32BaseNode::setupRos()
{
  using std::placeholders::_1;
  using std::placeholders::_2;
  auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

  cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel", cmd_qos, std::bind(&Stm32BaseNode::onCmdVel, this, _1));
  joy_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/joy_vel", cmd_qos, std::bind(&Stm32BaseNode::onJoyVel, this, _1));
  test_sub_ = create_subscription<geometry_msgs::msg::Twist>(
    "/test_vel", cmd_qos, std::bind(&Stm32BaseNode::onTestVel, this, _1));

  reset_srv_ = create_service<std_srvs::srv::Trigger>(
    "/base/reset_odom", std::bind(&Stm32BaseNode::onResetOdom, this, _1, _2));

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
  imu_pub_ = create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 20);
  if (publish_gps_) {
    gps_pub_ = create_publisher<sensor_msgs::msg::NavSatFix>(gps_topic_, 5);
  }
  yaw_pub_ = create_publisher<std_msgs::msg::Float64>("/stm32/yaw", 10);
  cur_ch1_pub_ = create_publisher<std_msgs::msg::Float32>("/stm32/current_ch1", 10);
  cur_ch2_pub_ = create_publisher<std_msgs::msg::Float32>("/stm32/current_ch2", 10);
  flags_pub_ = create_publisher<std_msgs::msg::UInt8>("/stm32/flags", 10);
  estop_pub_ = create_publisher<std_msgs::msg::Bool>("/stm32/estop", 10);

  if (publish_tf_) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  }
}

void Stm32BaseNode::onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(cmd_mtx_);
  cmd_vel_.vx = msg->linear.x;
  cmd_vel_.w = msg->angular.z;
  last_cmd_time_ = now();
}

void Stm32BaseNode::onJoyVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(cmd_mtx_);
  joy_vel_.vx = msg->linear.x;
  joy_vel_.w = msg->angular.z;
  joy_time_ = now();
  joy_ready_ = true;
}

void Stm32BaseNode::onTestVel(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  std::lock_guard<std::mutex> lk(cmd_mtx_);
  test_vel_.vx = msg->linear.x;
  test_vel_.w = msg->angular.z;
  test_time_ = now();
  test_ready_ = true;
}

void Stm32BaseNode::onResetOdom(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  (void)req;
  reset_requested_.store(true);
  res->success = true;
  res->message = "Odometry dan BNO08x yaw offset akan di-reset ke 0.";
}

double Stm32BaseNode::normalizeDeg(double deg)
{
  while (deg > 180.0) {
    deg -= 360.0;
  }
  while (deg <= -180.0) {
    deg += 360.0;
  }
  return deg;
}

double Stm32BaseNode::slewToward(double cur, double tgt, double max_delta)
{
  double d = tgt - cur;
  if (d > max_delta) {
    d = max_delta;
  } else if (d < -max_delta) {
    d = -max_delta;
  }
  return cur + d;
}

double Stm32BaseNode::calcDt(const rclcpp::Time & t_now)
{
  double dt = (t_now - last_loop_time_).seconds();
  if (dt <= 0.0 || dt > 0.5) {
    dt = 1.0 / loop_hz_;
  }
  last_loop_time_ = t_now;
  return dt;
}

MotionTarget Stm32BaseNode::resolveTarget(const rclcpp::Time & t_now, bool & timed_out)
{
  std::lock_guard<std::mutex> lk(cmd_mtx_);
  MotionTarget target{};
  timed_out = false;

  if ((t_now - last_cmd_time_).seconds() < cmd_vel_timeout_) {
    target = cmd_vel_;
  } else {
    timed_out = true;
  }
  if (joy_ready_ && (t_now - joy_time_).seconds() < joy_timeout_) {
    target = joy_vel_;
    timed_out = false;
  }
  if (test_ready_ && (t_now - test_time_).seconds() < test_timeout_) {
    target = test_vel_;
    timed_out = false;
  }
  return target;
}

MotionTarget Stm32BaseNode::applySmoothing(const MotionTarget & target, double dt, bool timed_out)
{
  if (!smoothing_enable_ || dt <= 0.0) {
    smoothed_ = target;
    return target;
  }
  const double clamped_dt = std::min(dt, 0.1);
  double lin_step = linear_accel_limit_ * clamped_dt;
  double ang_step = angular_accel_limit_ * clamped_dt;
  if (timed_out) {
    lin_step *= stop_decel_scale_;
    ang_step *= stop_decel_scale_;
  }

  MotionTarget out{};
  out.vx = slewToward(smoothed_.vx, target.vx, lin_step);
  out.w = slewToward(smoothed_.w, target.w, ang_step);
  if (target.vx == 0.0 && std::fabs(out.vx) < 0.01) {
    out.vx = 0.0;
  }
  if (target.w == 0.0 && std::fabs(out.w) < 0.02) {
    out.w = 0.0;
  }
  smoothed_ = out;
  return out;
}

void Stm32BaseNode::twistToNormalizedCmd(
  double vx_mps, double w_rps, int16_t & out_v, int16_t & out_w) const
{
  const double vx_use = invert_linear_ ? -vx_mps : vx_mps;
  const double w_use = invert_angular_ ? -w_rps : w_rps;

  const WheelRadPerSec wheel_w = kinematic_->inverse(vx_use, w_use);
  const double active_rpm = (std::fabs(w_use) < 1e-4) ? rpm_target_ : rpm_target_turn_;
  const double w_wheel_ref = std::max(1e-3, active_rpm * (2.0 * M_PI / 60.0));

  double v_norm = (max_linear_mps_ > 0.0)
    ? (vx_use / max_linear_mps_)
    : (0.5 * (wheel_w.fl + wheel_w.fr) / w_wheel_ref);
  double w_norm = (max_angular_rps_ > 0.0)
    ? (w_use / max_angular_rps_)
    : (0.5 * (wheel_w.fr - wheel_w.fl) / w_wheel_ref);

  v_norm *= cmd_scale_;
  w_norm *= cmd_scale_;

  if (min_cmd_norm_ > 0.0) {
    if (std::fabs(vx_use) > 1e-4 && std::fabs(v_norm) < min_cmd_norm_) {
      v_norm = std::copysign(min_cmd_norm_, v_norm);
    }
    if (std::fabs(w_use) > 1e-4 && std::fabs(w_norm) < min_cmd_norm_) {
      w_norm = std::copysign(min_cmd_norm_, w_norm);
    }
  }

  v_norm = std::max(-1.0, std::min(1.0, v_norm));
  w_norm = std::max(-1.0, std::min(1.0, w_norm));

  out_v = static_cast<int16_t>(std::lround(v_norm * 1000.0));
  out_w = static_cast<int16_t>(std::lround(w_norm * 1000.0));
}

void Stm32BaseNode::updateFromStm(const TelemPacket & pkt, double dt)
{
  const bool imu_ok = (pkt.flags & kTelemFlagImuOk) != 0;
  if (imu_ok) {
    double raw_att_yaw_deg = static_cast<double>(pkt.att[2]) / 100.0;
    if (invert_imu_yaw_) {
      raw_att_yaw_deg = -raw_att_yaw_deg;
    }
    const double raw_yaw = normalizeDeg(raw_att_yaw_deg + yaw_offset_deg_);
    if (!have_imu_zero_) {
      have_imu_zero_ = true;
      last_raw_yaw_deg_ = raw_yaw;
      rel_yaw_deg_ = 0.0;
      razor_vyaw_rps_ = 0.0;
    } else {
      const double d_deg = normalizeDeg(raw_yaw - last_raw_yaw_deg_);
      // Abaikan lonjakan tidak wajar > 90 deg dalam 1 interval telemetri
      if (std::fabs(d_deg) < 90.0) {
        rel_yaw_deg_ = normalizeDeg(rel_yaw_deg_ + d_deg);
        const double raw_vyaw = (d_deg * M_PI / 180.0) / dt;
        constexpr double kImuAlpha = 0.4;
        razor_vyaw_rps_ = kImuAlpha * raw_vyaw + (1.0 - kImuAlpha) * razor_vyaw_rps_;
      }
      last_raw_yaw_deg_ = raw_yaw;
    }
  }

  // TelemPacket enc[4] berurutan {FL, RL, FR, RR}; Kinematic4WD memakai {FL, FR, RL, RR}
  const std::array<int32_t, 4> enc{pkt.enc[0], pkt.enc[2], pkt.enc[1], pkt.enc[3]};
  const bool use_imu = use_razor_imu_in_odom_ && imu_ok;
  const double yaw_rad = rel_yaw_deg_ * M_PI / 180.0;
  kinematic_->updateOdometry(enc, yaw_rad, use_imu, dt);
}

void Stm32BaseNode::publishTelemetry(const TelemPacket & pkt, const rclcpp::Time & t_now)
{
  const auto & st = kinematic_->state();

  // 1. Publish /wheel_odom
  nav_msgs::msg::Odometry odom;
  odom.header.stamp = t_now;
  odom.header.frame_id = odom_frame_;
  odom.child_frame_id = base_frame_;
  odom.pose.pose.position.x = st.x;
  odom.pose.pose.position.y = st.y;
  odom.pose.pose.orientation.z = std::sin(0.5 * st.theta_rad);
  odom.pose.pose.orientation.w = std::cos(0.5 * st.theta_rad);
  odom.pose.covariance[0] = 0.01;
  odom.pose.covariance[7] = 0.01;
  odom.pose.covariance[35] = 0.05;
  odom.twist.twist.linear.x = st.vx;
  odom.twist.twist.linear.y = 0.0;
  odom.twist.twist.angular.z = st.vyaw;
  odom.twist.covariance[0] = 0.01;
  odom.twist.covariance[7] = 0.01;
  odom.twist.covariance[35] = 0.05;
  odom_pub_->publish(odom);

  if (publish_tf_ && tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = t_now;
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = st.x;
    tf.transform.translation.y = st.y;
    tf.transform.rotation.z = odom.pose.pose.orientation.z;
    tf.transform.rotation.w = odom.pose.pose.orientation.w;
    tf_broadcaster_->sendTransform(tf);
  }

  // 2. Publish /stm32/imu/data (BNO08x dari STM32) hanya saat IMU valid
  const bool imu_ok = (pkt.flags & kTelemFlagImuOk) != 0;
  if (imu_ok) {
    constexpr double kDegToRad = M_PI / 180.0;
    constexpr double kGravityMps2 = 9.80665;
    const double roll = (static_cast<double>(pkt.att[0]) / 100.0) * kDegToRad;
    const double pitch = (static_cast<double>(pkt.att[1]) / 100.0) * kDegToRad;
    const double yaw = rel_yaw_deg_ * kDegToRad;

    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);

    sensor_msgs::msg::Imu imu_msg;
    imu_msg.header.stamp = t_now;
    imu_msg.header.frame_id = imu_frame_;
    imu_msg.orientation.w = cr * cp * cy + sr * sp * sy;
    imu_msg.orientation.x = sr * cp * cy - cr * sp * sy;
    imu_msg.orientation.y = cr * sp * cy + sr * cp * sy;
    imu_msg.orientation.z = cr * cp * sy - sr * sp * cy;
    imu_msg.orientation_covariance[0] = 0.01;
    imu_msg.orientation_covariance[4] = 0.01;
    imu_msg.orientation_covariance[8] = 0.005;

    const double gx_rps = (static_cast<double>(pkt.imu[4]) / kImuGyroLsbPerDps) * kDegToRad;
    const double gy_rps = (static_cast<double>(pkt.imu[5]) / kImuGyroLsbPerDps) * kDegToRad;
    double gz_rps = (static_cast<double>(pkt.imu[6]) / kImuGyroLsbPerDps) * kDegToRad;
    if (invert_imu_yaw_) {
      gz_rps = -gz_rps;
    }
    imu_msg.angular_velocity.x = gx_rps;
    imu_msg.angular_velocity.y = gy_rps;
    imu_msg.angular_velocity.z = gz_rps;
    imu_msg.angular_velocity_covariance[0] = 0.002;
    imu_msg.angular_velocity_covariance[4] = 0.002;
    imu_msg.angular_velocity_covariance[8] = 0.002;

    imu_msg.linear_acceleration.x =
      (static_cast<double>(pkt.imu[0]) / kImuAccelLsbPerG) * kGravityMps2;
    imu_msg.linear_acceleration.y =
      (static_cast<double>(pkt.imu[1]) / kImuAccelLsbPerG) * kGravityMps2;
    imu_msg.linear_acceleration.z =
      (static_cast<double>(pkt.imu[2]) / kImuAccelLsbPerG) * kGravityMps2;
    imu_msg.linear_acceleration_covariance[0] = 0.05;
    imu_msg.linear_acceleration_covariance[4] = 0.05;
    imu_msg.linear_acceleration_covariance[8] = 0.05;
    imu_pub_->publish(imu_msg);

    std_msgs::msg::Float64 yaw_msg;
    yaw_msg.data = rel_yaw_deg_;
    yaw_pub_->publish(yaw_msg);
  }

  // 3. Publish diagnostik arus ACS758, flags STM32, status pengaman (tilt/impact), dan GPS
  std_msgs::msg::Float32 cur1;
  cur1.data = static_cast<float>(pkt.acs_cA[0]) / 100.0f;
  cur_ch1_pub_->publish(cur1);

  std_msgs::msg::Float32 cur2;
  cur2.data = static_cast<float>(pkt.acs_cA[1]) / 100.0f;
  cur_ch2_pub_->publish(cur2);

  std_msgs::msg::UInt8 flags_msg;
  flags_msg.data = pkt.flags;
  flags_pub_->publish(flags_msg);

  std_msgs::msg::Bool estop_msg;
  estop_msg.data = (pkt.flags & (kTelemFlagTilt | kTelemFlagImpact)) != 0;
  estop_pub_->publish(estop_msg);

  if (publish_gps_ && gps_pub_ && (pkt.flags2 & kTelemFlag2GpsOk) != 0) {
    sensor_msgs::msg::NavSatFix gps_msg;
    gps_msg.header.stamp = t_now;
    gps_msg.header.frame_id = gps_frame_;
    gps_msg.status.status = (pkt.fix >= 2)
      ? sensor_msgs::msg::NavSatStatus::STATUS_FIX
      : sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
    gps_msg.status.service = sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
    gps_msg.latitude = static_cast<double>(pkt.lat_e7) * 1e-7;
    gps_msg.longitude = static_cast<double>(pkt.lon_e7) * 1e-7;
    gps_msg.altitude = 0.0;
    const double hacc_m = std::max(0.5, static_cast<double>(pkt.hacc_dm) * 0.1);
    const double var = hacc_m * hacc_m;
    gps_msg.position_covariance[0] = var;
    gps_msg.position_covariance[4] = var;
    gps_msg.position_covariance[8] = 4.0 * var;
    gps_msg.position_covariance_type = sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_APPROXIMATED;
    gps_pub_->publish(gps_msg);
  }
}

void Stm32BaseNode::controlLoop()
{
  const auto t_now = now();
  const double dt = calcDt(t_now);

  if (reset_requested_.exchange(false)) {
    kinematic_->reset(0.0, 0.0, 0.0);
    have_imu_zero_ = false;
    rel_yaw_deg_ = 0.0;
    razor_vyaw_rps_ = 0.0;
    have_stm_tick_ = false;
  }

  TelemPacket snap{};
  bool rx_ready = false;
  uint64_t rx_count = 0;
  rclcpp::Time rx_time{0, 0, RCL_ROS_TIME};
  double rx_age = 999.0;
  {
    std::lock_guard<std::mutex> lk(stm_mtx_);
    snap = latest_stm_;
    rx_ready = stm_rx_ready_;
    rx_count = stm_rx_count_;
    rx_time = last_stm_rx_time_;
    if (rx_ready) {
      rx_age = (t_now - rx_time).seconds();
    }
  }

  if (rx_ready && rx_count != last_processed_rx_count_) {
    double dt_telem = 0.05;
    if (have_stm_tick_) {
      if (use_stm_tick_dt_) {
        const uint32_t dt_ms = snap.tick_ms - last_stm_tick_ms_;
        dt_telem = static_cast<double>(dt_ms) / 1000.0;
      } else {
        dt_telem = (rx_time - last_processed_rx_time_).seconds();
      }
      if (dt_telem <= 0.001 || dt_telem > 0.5) {
        dt_telem = (rx_time - last_processed_rx_time_).seconds();
      }
      if (dt_telem <= 0.001 || dt_telem > 0.5) {
        dt_telem = 0.05;
      }
    }
    last_processed_rx_count_ = rx_count;
    last_processed_rx_time_ = rx_time;
    last_stm_tick_ms_ = snap.tick_ms;
    have_stm_tick_ = true;

    updateFromStm(snap, dt_telem);
    publishTelemetry(snap, t_now);
  }

  const bool safety_tripped =
    rx_ready && (rx_age < 1.0) &&
    ((snap.flags & (kTelemFlagTilt | kTelemFlagImpact)) != 0);

  bool timed_out = false;
  MotionTarget target = resolveTarget(t_now, timed_out);
  if (safety_tripped) {
    target = MotionTarget{0.0, 0.0};
    timed_out = true;
  }
  const MotionTarget shaped = applySmoothing(target, dt, timed_out);

  CmdPacket cmd{};
  cmd.seq = tx_seq_++;
  cmd.diag = 0;
  twistToNormalizedCmd(shaped.vx, shaped.w, cmd.v, cmd.w);

  if (udp_link_) {
    udp_link_->sendPacket(cmd);
  }

  if ((t_now - last_log_time_).seconds() >= log_interval_) {
    last_log_time_ = t_now;
    if (!rx_ready || rx_age > 1.0) {
      RCLCPP_WARN(
        get_logger(),
        "Menunggu paket UDP dari STM32 (%s:%d -> port %d) | cmd v=%d w=%d",
        stm_ip_.c_str(), stm_port_, local_port_, cmd.v, cmd.w);
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Vel(%.2f,%.2f) Cmd(v:%d,w:%d) Enc[FL:%d RL:%d FR:%d RR:%d] RPM[%.1f %.1f %.1f %.1f] Yaw:%.1fdeg Flags:0x%02X",
        shaped.vx, shaped.w, cmd.v, cmd.w,
        snap.enc[0], snap.enc[1], snap.enc[2], snap.enc[3],
        snap.rpm10[0] * 0.1, snap.rpm10[1] * 0.1, snap.rpm10[2] * 0.1, snap.rpm10[3] * 0.1,
        rel_yaw_deg_, snap.flags);
    }
  }
}

}  // namespace robot_patrol_base

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<robot_patrol_base::Stm32BaseNode>());
  rclcpp::shutdown();
  return 0;
}
