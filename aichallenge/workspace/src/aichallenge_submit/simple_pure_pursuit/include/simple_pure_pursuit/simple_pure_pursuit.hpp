#ifndef SIMPLE_PURE_PURSUIT_HPP_
#define SIMPLE_PURE_PURSUIT_HPP_

#include <autoware_auto_control_msgs/msg/ackermann_control_command.hpp>
#include <autoware_auto_vehicle_msgs/msg/gear_command.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory.hpp>
#include <autoware_auto_planning_msgs/msg/trajectory_point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>

namespace simple_pure_pursuit {

using autoware_auto_control_msgs::msg::AckermannControlCommand;
using autoware_auto_vehicle_msgs::msg::GearCommand;
using autoware_auto_planning_msgs::msg::Trajectory;
using autoware_auto_planning_msgs::msg::TrajectoryPoint;
using geometry_msgs::msg::Pose;
using geometry_msgs::msg::PointStamped;
using geometry_msgs::msg::Twist;
using nav_msgs::msg::Odometry;

AckermannControlCommand zeroAckermannControlCommand(rclcpp::Time stamp);

// Pure-pursuit lookahead distance: grows linearly with target speed.
double calcLookaheadDistance(
  double lookahead_gain, double target_vel, double lookahead_min_distance);

// Pure-pursuit steering angle from the heading error (alpha) to the lookahead point.
double calcSteeringAngle(double alpha, double wheel_base, double lookahead_distance);

class SimplePurePursuit : public rclcpp::Node {
 public:
  explicit SimplePurePursuit();
  
  // subscribers
  rclcpp::Subscription<Odometry>::SharedPtr sub_kinematics_;
  rclcpp::Subscription<Trajectory>::SharedPtr sub_trajectory_;
  
  // publishers
  rclcpp::Publisher<AckermannControlCommand>::SharedPtr pub_cmd_;
  rclcpp::Publisher<AckermannControlCommand>::SharedPtr pub_raw_cmd_;
  rclcpp::Publisher<PointStamped>::SharedPtr pub_lookahead_point_;
  // 【DRIVE ギアを出す・2026-08-01】AWSIM は gear_cmd が DRIVE に入るまで
  // 一切動かない。mpc_controller はこれを出しているが simple_pure_pursuit は
  // 出していなかったため、control_method=pure_pursuit にすると車が静止した
  // まま（実測: 制御100Hz・指令は出ているのに壁までの距離が全サンプル同値）。
  rclcpp::Publisher<GearCommand>::SharedPtr pub_gear_;

  // timer
  rclcpp::TimerBase::SharedPtr timer_;

  // updated by subscribers
  Trajectory::SharedPtr trajectory_;
  Odometry::SharedPtr odometry_;



  // pure pursuit parameters
  const double wheel_base_;
  const double lookahead_gain_;
  const double lookahead_min_distance_;
  const double speed_proportional_gain_;
  const bool use_external_target_vel_;
  const double external_target_vel_;
  // 指令速度の上限[m/s]。35km/h(9.72m/s) を超えると AWSIM が OVER ペナルティで
  // 車速を 5km/h に固定するため、その直下に張り付ける。0以下で無効。
  const double hard_speed_limit_;
  // セレクタ構成ではギアを出さない（発行者を1つに絞るため）
  const bool suppress_gear_;
  // 指令加速度の上限[m/s^2]。MPC の a_max(1.37=AWSIM の physics.maxAcceleration)
  // に合わせる。抑えないと停止状態で 9.6m/s^2 を指令して速度が吹き抜ける。
  const double accel_limit_;
  const double steering_tire_angle_gain_;


 private:
  void onTimer();
  bool subscribeMessageAvailable();
};

}  // namespace simple_pure_pursuit

#endif  // SIMPLE_PURE_PURSUIT_HPP_
