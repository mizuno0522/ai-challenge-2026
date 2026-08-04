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
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <vector>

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
  //
  // 【const を外した・2026-08-04】検証ハーネスのために走行中に変えられる必要が出た。
  // 「前を塞がれて詰まったところから抜けられるか」を測るには、相手を任意の地点で
  // 止めて障害物にするのが唯一の決定論的な方法で、そのためにこの1つだけ動的にする。
  // 実戦では launch から与えた値のまま動かないので挙動は変わらない。
  double hard_speed_limit_;
  // セレクタ構成ではギアを出さない（発行者を1つに絞るため）
  const bool suppress_gear_;
  // 指令加速度の上限[m/s^2]。MPC の a_max(1.37=AWSIM の physics.maxAcceleration)
  // に合わせる。抑えないと停止状態で 9.6m/s^2 を指令して速度が吹き抜ける。
  const double accel_limit_;
  const double steering_tire_angle_gain_;

  // ---- 2026-08-02 追加。実測で「注視距離が長いとコーナーをショートカットして
  //      壁へ膨らむ」ことが分かった（gain0.5/min3.5 で cte 最大 2.09m。参照線の
  //      壁クリアランス1.79mから車体半径0.906mを引いた余裕 0.88m の2.4倍）。----

  // 注視距離の上限[m]。速度だけで決めると 9.6m/s で 8.3m になり、このコースの
  // 最小半径 4.46m に対して長すぎる。0以下で無効。
  const double lookahead_max_distance_;
  // 先読み区間の曲率で注視距離を縮める係数。ld /= (1 + k*|kappa|*ld)。
  // コーナーほど短く、直線ではそのまま。0 で無効。
  const double lookahead_curvature_gain_;
  // 【Stanley の横偏差項】Pure Pursuit だけだと定常的な横偏差が残る（注視点へ
  // 向かうだけで、経路上に戻る力が無い）。Stanley 制御の
  //   delta_e = atan2(k_e * cte, k_soft + v)
  // を足す。低速ほど強く効き、高速では自然に弱まる。0 で無効。
  const double cte_gain_;
  const double cte_soft_;
  // 【低速時は復帰を優先】この速度未満では注視距離を下限まで詰め、経路へ戻ることを
  // 優先する。スタック明けや詰まりからの復帰で、遠くを見て膨らむのを防ぐ。
  const double low_speed_threshold_;
  // 【横加速度で速度を抑える】舵角の上限やダイナミクスを無視すると、曲がれない
  // 速度で進入して膨らむ。v <= sqrt(ay_max/|kappa|) で頭打ちにする。0で無効。
  const double lateral_accel_limit_;
  // 舵角そのものの上限[rad]（32度）と、その変化率の上限[rad/s]。
  const double max_steering_angle_;
  const double steering_rate_limit_;

  // レート制限のための前回値
  double prev_steer_{0.0};
  double prev_steer_time_{0.0};
  bool has_prev_steer_{false};


 private:
  void onTimer();
  bool subscribeMessageAvailable();
  rcl_interfaces::msg::SetParametersResult onParam(
    const std::vector<rclcpp::Parameter> & params);
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

}  // namespace simple_pure_pursuit

#endif  // SIMPLE_PURE_PURSUIT_HPP_
