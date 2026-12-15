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
    PCtoSTM32 stop_pkt{};
    stop_pkt.header = kPcToStmHeader;
    udp_link_->sendPacket(stop_pkt);
    udp_link_->stopReceiver();
  }
}

void Stm32BaseNode::loadParameters()
{
  stm_ip_ = declare_parameter<std::string>("stm_ip", "192.168.0.4");
  stm_port_ = declare_parameter<int>("stm_port", 2002);
  local_ip_ = declare_parameter<std::string>("local_ip", "");
  local_port_ = declare_parameter<int>("local_port", 2023);

  loop_hz_ = declare_parameter<double>("loop_hz", 33.33);
  rpm_max_ = declare_parameter<double>("rpm_max", 428.0);
  pwm_max_ = declare_parameter<double>("pwm_max", 225.0);
  pwm_scale_ = declare_parameter<double>("pwm_scale", 0.932);

  const double default_ppr = declare_parameter<double>("pulses_per_rev", 7500.0);
  ppr_fl_ = declare_parameter<double>("ppr_fl", default_ppr);
  ppr_fr_ = declare_parameter<double>("ppr_fr", default_ppr);
  ppr_rl_ = declare_parameter<double>("ppr_rl", default_ppr);
  ppr_rr_ = declare_parameter<double>("ppr_rr", default_ppr);

  wheel_radius_m_ = declare_parameter<double>("wheel_radius_m", 0.07);
  wheel_separation_m_ = declare_parameter<double>("wheel_separation_m", 0.40);
  skid_angular_gain_ = declare_parameter<double>("skid_angular_gain", 1.0);

  odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
  base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
  imu_frame_ = declare_parameter<std::string>("imu_frame", "base_link");
  odom_topic_ = declare_parameter<std::string>("odom_topic", "/wheel_odom");
  imu_topic_ = declare_parameter<std::string>("imu_topic", "/stm32/imu/data");
  publish_tf_ = declare_parameter<bool>("publish_tf", false);
  use_razor_imu_in_odom_ = declare_parameter<bool>("use_razor_imu_in_odom", true);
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

  udp_link_->startReceiver([this](const STM32toPC & pkt) {
    std::lock_guard<std::mutex> lk(stm_mtx_);
    latest_stm_ = pkt;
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
  yaw_pub_ = create_publisher<std_msgs::msg::Float64>("/stm32/yaw", 10);
  bat_pc_pub_ = create_publisher<std_msgs::msg::Float32>("/stm32/battery_pc", 10);
  bat_motor_pub_ = create_publisher<std_msgs::msg::Float32>("/stm32/battery_motor", 10);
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
  kinematic_->reset(0.0, 0.0, 0.0);
  have_imu_zero_ = false;
  rel_yaw_deg_ = 0.0;
  razor_vyaw_rps_ = 0.0;
  reset_odom_pulse_.store(1);
  res->success = true;
  res->message = "Odometry dan Razor yaw offset di-reset ke 0.";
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

int16_t Stm32BaseNode::radToPwm(double rad_per_sec) const
{
  const double rpm = rad_per_sec * 60.0 / (2.0 * M_PI);
  const double raw = (rpm / rpm_max_) * pwm_max_ * pwm_scale_;
  const double clamped = std::max(-pwm_max_, std::min(pwm_max_, raw));
  return static_cast<int16_t>(std::lround(clamped));
}

void Stm32BaseNode::updateFromStm(const STM32toPC & pkt, double dt)
{
  const double raw_yaw = normalizeDeg(static_cast<double>(pkt.yaw_deg) + yaw_offset_deg_);
  if (!have_imu_zero_) {
    have_imu_zero_ = true;
    last_raw_yaw_deg_ = raw_yaw;
    rel_yaw_deg_ = 0.0;
    razor_vyaw_rps_ = 0.0;
  } else {
    const double d_deg = normalizeDeg(raw_yaw - last_raw_yaw_deg_);
    // Abaikan lonjakan tidak wajar > 45 deg dalam 1 loop
    if (std::fabs(d_deg) < 45.0) {
      rel_yaw_deg_ = normalizeDeg(rel_yaw_deg_ + d_deg);
      const double raw_vyaw = (d_deg * M_PI / 180.0) / dt;
      constexpr double kImuAlpha = 0.4;
      razor_vyaw_rps_ = kImuAlpha * raw_vyaw + (1.0 - kImuAlpha) * razor_vyaw_rps_;
    }
    last_raw_yaw_deg_ = raw_yaw;
  }

  const std::array<int32_t, 4> enc{pkt.enc_fl, pkt.enc_fr, pkt.enc_rl, pkt.enc_rr};
  const double yaw_rad = rel_yaw_deg_ * M_PI / 180.0;
  kinematic_->updateOdometry(enc, yaw_rad, use_razor_imu_in_odom_, dt);
}

void Stm32BaseNode::publishTelemetry(const STM32toPC & pkt, const rclcpp::Time & t_now)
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

  // 2. Publish /stm32/imu/data (Razor IMU)
  const double imu_yaw_rad = rel_yaw_deg_ * M_PI / 180.0;
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp = t_now;
  imu_msg.header.frame_id = imu_frame_;
  imu_msg.orientation.z = std::sin(0.5 * imu_yaw_rad);
  imu_msg.orientation.w = std::cos(0.5 * imu_yaw_rad);
  imu_msg.orientation_covariance[0] = 0.01;
  imu_msg.orientation_covariance[4] = 0.01;
  imu_msg.orientation_covariance[8] = 0.005;
  imu_msg.angular_velocity.z = razor_vyaw_rps_;
  imu_msg.angular_velocity_covariance[8] = 0.002;
  imu_msg.linear_acceleration.x = static_cast<double>(pkt.accel_x);
  imu_msg.linear_acceleration.y = static_cast<double>(pkt.accel_y);
  imu_msg.linear_acceleration.z = 9.81;
  imu_msg.linear_acceleration_covariance[0] = 0.05;
  imu_msg.linear_acceleration_covariance[4] = 0.05;
  imu_msg.linear_acceleration_covariance[8] = 0.05;
  imu_pub_->publish(imu_msg);

  // 3. Publish diagnostik yaw, baterai, dan status E-Stop
  std_msgs::msg::Float64 yaw_msg;
  yaw_msg.data = rel_yaw_deg_;
  yaw_pub_->publish(yaw_msg);

  std_msgs::msg::Float32 b_pc;
  b_pc.data = pkt.battery_pc;
  bat_pc_pub_->publish(b_pc);

  std_msgs::msg::Float32 b_mot;
  b_mot.data = pkt.battery_motor;
  bat_motor_pub_->publish(b_mot);

  std_msgs::msg::Bool estop_msg;
  estop_msg.data = (pkt.estop_state != 0);
  estop_pub_->publish(estop_msg);
}

void Stm32BaseNode::controlLoop()
{
  const auto t_now = now();
  const double dt = calcDt(t_now);

  STM32toPC snap{};
  bool rx_ready = false;
  double rx_age = 999.0;
  {
    std::lock_guard<std::mutex> lk(stm_mtx_);
    snap = latest_stm_;
    rx_ready = stm_rx_ready_;
    if (rx_ready) {
      rx_age = (t_now - last_stm_rx_time_).seconds();
    }
  }

  if (rx_ready) {
    updateFromStm(snap, dt);
    publishTelemetry(snap, t_now);
  }

  bool timed_out = false;
  MotionTarget target = resolveTarget(t_now, timed_out);
  if (rx_ready && snap.estop_state != 0) {
    target = MotionTarget{0.0, 0.0};
    timed_out = true;
  }
  const MotionTarget shaped = applySmoothing(target, dt, timed_out);

  const WheelRadPerSec wheel_w = kinematic_->inverse(shaped.vx, shaped.w);
  PCtoSTM32 pc2stm{};
  pc2stm.header = kPcToStmHeader;
  pc2stm.pwm_fl = radToPwm(wheel_w.fl);
  pc2stm.pwm_fr = radToPwm(wheel_w.fr);
  pc2stm.pwm_rl = radToPwm(wheel_w.rl);
  pc2stm.pwm_rr = radToPwm(wheel_w.rr);
  pc2stm.reset_odom = reset_odom_pulse_.exchange(0);
  pc2stm.estop_cmd = (rx_ready && snap.estop_state != 0) ? 1 : 0;

  if (udp_link_) {
    udp_link_->sendPacket(pc2stm);
  }

  if ((t_now - last_log_time_).seconds() >= log_interval_) {
    last_log_time_ = t_now;
    if (!rx_ready || rx_age > 1.0) {
      RCLCPP_WARN(
        get_logger(),
        "Menunggu paket UDP dari STM32 (%s:%d) | cmd PWM FL=%d FR=%d RL=%d RR=%d",
        stm_ip_.c_str(), stm_port_,
        pc2stm.pwm_fl, pc2stm.pwm_fr, pc2stm.pwm_rl, pc2stm.pwm_rr);
    } else {
      RCLCPP_INFO(
        get_logger(),
        "Vel(%.2f, %.2f) PWM[FL:%d FR:%d RL:%d RR:%d] Enc[%d %d %d %d] Yaw:%.1fdeg Bat(PC:%.1fV Mot:%.1fV)",
        shaped.vx, shaped.w,
        pc2stm.pwm_fl, pc2stm.pwm_fr, pc2stm.pwm_rl, pc2stm.pwm_rr,
        snap.enc_fl, snap.enc_fr, snap.enc_rl, snap.enc_rr,
        rel_yaw_deg_, snap.battery_pc, snap.battery_motor);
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
