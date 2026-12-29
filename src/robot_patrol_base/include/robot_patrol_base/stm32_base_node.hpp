#ifndef ROBOT_PATROL_BASE_STM32_BASE_NODE_HPP
#define ROBOT_PATROL_BASE_STM32_BASE_NODE_HPP

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "robot_patrol_base/kinematic_4wd.hpp"
#include "robot_patrol_base/udp_link.hpp"

namespace robot_patrol_base
{

struct MotionTarget
{
  double vx{0.0};
  double w{0.0};
};

class Stm32BaseNode : public rclcpp::Node
{
public:
  Stm32BaseNode();
  ~Stm32BaseNode() override;

private:
  void loadParameters();
  void setupHardware();
  void setupRos();

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onJoyVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onTestVel(const geometry_msgs::msg::Twist::SharedPtr msg);
  void onResetOdom(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
    std::shared_ptr<std_srvs::srv::Trigger::Response> res);

  void controlLoop();
  double calcDt(const rclcpp::Time & t_now);
  MotionTarget resolveTarget(const rclcpp::Time & t_now, bool & timed_out);
  MotionTarget applySmoothing(const MotionTarget & target, double dt, bool timed_out);
  void twistToNormalizedCmd(double vx_mps, double w_rps, int16_t & out_v, int16_t & out_w) const;

  void updateFromStm(const TelemPacket & pkt, double dt);
  void publishTelemetry(const TelemPacket & pkt, const rclcpp::Time & t_now);

  static double normalizeDeg(double deg);
  static double slewToward(double cur, double tgt, double max_delta);

  // Parameters
  std::string stm_ip_{"192.168.0.50"};
  int stm_port_{5000};
  std::string local_ip_{""};
  int local_port_{5001};

  double loop_hz_{50.0};
  double rpm_target_{100.0};
  double rpm_target_turn_{110.0};
  double max_linear_mps_{0.0};
  double max_angular_rps_{0.0};
  double cmd_scale_{1.0};
  double min_cmd_norm_{0.16};
  bool invert_linear_{false};
  bool invert_angular_{false};

  double ppr_fl_{537.6};
  double ppr_fr_{537.6};
  double ppr_rl_{537.6};
  double ppr_rr_{537.6};
  double wheel_radius_m_{0.07};
  double wheel_separation_m_{0.42};
  double skid_angular_gain_{1.8};

  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
  std::string imu_frame_{"base_link"};
  std::string gps_frame_{"base_link"};
  std::string odom_topic_{"/wheel_odom"};
  std::string imu_topic_{"/stm32/imu/data"};
  std::string gps_topic_{"/stm32/gps/fix"};
  bool publish_tf_{false};
  bool publish_gps_{true};
  bool use_razor_imu_in_odom_{true};
  bool use_stm_tick_dt_{true};
  bool invert_imu_yaw_{false};
  double yaw_offset_deg_{0.0};

  double cmd_vel_timeout_{0.5};
  double joy_timeout_{0.1};
  double test_timeout_{0.5};
  bool smoothing_enable_{true};
  double linear_accel_limit_{2.0};
  double angular_accel_limit_{5.0};
  double stop_decel_scale_{2.0};
  double log_interval_{1.0};

  // Hardware & Kinematics
  std::unique_ptr<UdpLink> udp_link_;
  std::unique_ptr<Kinematic4WD> kinematic_;

  std::mutex stm_mtx_;
  TelemPacket latest_stm_{};
  bool stm_rx_ready_{false};
  uint64_t stm_rx_count_{0};
  uint64_t last_processed_rx_count_{0};
  rclcpp::Time last_stm_rx_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_processed_rx_time_{0, 0, RCL_ROS_TIME};
  bool have_stm_tick_{false};
  uint32_t last_stm_tick_ms_{0};
  uint8_t tx_seq_{0};

  // BNO08x / IMU relative yaw tracking
  bool have_imu_zero_{false};
  double last_raw_yaw_deg_{0.0};
  double rel_yaw_deg_{0.0};
  double razor_vyaw_rps_{0.0};
  std::atomic<bool> reset_requested_{false};

  // Motion command buffers
  std::mutex cmd_mtx_;
  MotionTarget cmd_vel_{};
  MotionTarget joy_vel_{};
  MotionTarget test_vel_{};
  MotionTarget smoothed_{};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time joy_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time test_time_{0, 0, RCL_ROS_TIME};
  bool joy_ready_{false};
  bool test_ready_{false};

  rclcpp::Time last_loop_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_log_time_{0, 0, RCL_ROS_TIME};

  // ROS 2 interfaces
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr joy_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr test_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr yaw_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cur_ch1_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr cur_ch2_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr flags_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace robot_patrol_base

#endif  // ROBOT_PATROL_BASE_STM32_BASE_NODE_HPP
