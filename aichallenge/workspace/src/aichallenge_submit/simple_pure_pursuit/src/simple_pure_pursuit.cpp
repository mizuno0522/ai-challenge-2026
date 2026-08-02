#include "simple_pure_pursuit/simple_pure_pursuit.hpp"

#include <motion_utils/motion_utils.hpp>
#include <tier4_autoware_utils/tier4_autoware_utils.hpp>

#include <tf2/utils.h>

#include <algorithm>

namespace simple_pure_pursuit
{

using motion_utils::findNearestIndex;
using tier4_autoware_utils::calcLateralDeviation;
using tier4_autoware_utils::calcYawDeviation;

SimplePurePursuit::SimplePurePursuit()
: Node("simple_pure_pursuit"),
  // initialize parameters
  wheel_base_(declare_parameter<float>("wheel_base", 2.14)),
  lookahead_gain_(declare_parameter<float>("lookahead_gain", 1.0)),
  lookahead_min_distance_(declare_parameter<float>("lookahead_min_distance", 1.0)),
  speed_proportional_gain_(declare_parameter<float>("speed_proportional_gain", 1.0)),
  use_external_target_vel_(declare_parameter<bool>("use_external_target_vel", false)),
  external_target_vel_(declare_parameter<float>("external_target_vel", 0.0)),
  hard_speed_limit_(declare_parameter<double>("hard_speed_limit", 9.6)),
  suppress_gear_(declare_parameter<bool>("suppress_gear", false)),
  accel_limit_(declare_parameter<double>("accel_limit", 1.37)),
  steering_tire_angle_gain_(declare_parameter<float>("steering_tire_angle_gain", 1.0))
{
  pub_cmd_ = create_publisher<AckermannControlCommand>("output/control_cmd", 1);
  // 【DRIVE ギア・2026-08-01】AWSIM は gear_cmd が DRIVE に入るまで動かない。
  // mpc_controller は出しているがこちらは出していなかったため、
  // control_method=pure_pursuit にすると車が静止したままだった（実測）。
  // 絶対トピック名にするのは mpc_controller と同じ規約に合わせるため。
  pub_gear_ = create_publisher<GearCommand>("/control/command/gear_cmd", 1);
  pub_raw_cmd_ = create_publisher<AckermannControlCommand>("output/raw_control_cmd", 1);
  pub_lookahead_point_ = create_publisher<PointStamped>("/control/debug/lookahead_point", 1);

  const auto bv_qos = rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile().best_effort();
  sub_kinematics_ = create_subscription<Odometry>(
    "input/kinematics", bv_qos, [this](const Odometry::SharedPtr msg) { odometry_ = msg; });
  sub_trajectory_ = create_subscription<Trajectory>(
    "input/trajectory", bv_qos, [this](const Trajectory::SharedPtr msg) { trajectory_ = msg; });

  using namespace std::literals::chrono_literals;
  timer_ = create_wall_timer(10ms, std::bind(&SimplePurePursuit::onTimer, this));
}

AckermannControlCommand zeroAckermannControlCommand(rclcpp::Time stamp)
{
  AckermannControlCommand cmd;
  cmd.stamp = stamp;
  cmd.longitudinal.stamp = stamp;
  cmd.longitudinal.speed = 0.0;
  cmd.longitudinal.acceleration = 0.0;
  cmd.lateral.stamp = stamp;
  cmd.lateral.steering_tire_angle = 0.0;
  return cmd;
}

double calcLookaheadDistance(
  double lookahead_gain, double target_vel, double lookahead_min_distance)
{
  return lookahead_gain * target_vel + lookahead_min_distance;
}

double calcSteeringAngle(double alpha, double wheel_base, double lookahead_distance)
{
  return std::atan2(2.0 * wheel_base * std::sin(alpha), lookahead_distance);
}

void SimplePurePursuit::onTimer()
{
  // check data
  if (!subscribeMessageAvailable()) {
    return;
  }

  size_t closet_traj_point_idx =
    findNearestIndex(trajectory_->points, odometry_->pose.pose.position);

  // publish zero command
  AckermannControlCommand cmd = zeroAckermannControlCommand(get_clock()->now());

  // get closest trajectory point from current position
  TrajectoryPoint closet_traj_point = trajectory_->points.at(closet_traj_point_idx);

  // calc longitudinal speed and acceleration
  double target_longitudinal_vel =
    use_external_target_vel_ ? external_target_vel_ : closet_traj_point.longitudinal_velocity_mps;
  // 【35km/h ガバナーの直下に張り付ける・2026-08-01】この追従器には速度上限が無く、
  // 参照線の速度（config は v_max=50km/h 設定）をそのまま出していた。AWSIM は
  // 35km/h を超えると OVER ペナルティで車速を 5km/h に固定するため、スタート直後に
  // 引っかかってノロノロ走行になる（実測、シミュレータ画面で確認）。
  // 対戦相手の PP も同じ理由で hard_speed_limit=9.694m/s(34.9km/h) を持っている。
  if (hard_speed_limit_ > 0.0) {
    target_longitudinal_vel = std::min(target_longitudinal_vel, hard_speed_limit_);
  }
  double current_longitudinal_vel = odometry_->twist.twist.linear.x;

  cmd.longitudinal.speed = target_longitudinal_vel;
  cmd.longitudinal.acceleration =
    speed_proportional_gain_ * (target_longitudinal_vel - current_longitudinal_vel);
  // 【加速度も抑える・2026-08-01】比例ゲイン1.0のままだと停止状態で
  // 1.0*(9.6-0) = 9.6m/s^2 を指令する（MPC の a_max は 1.37）。AWSIM はこれで
  // 速度が吹き抜け、35km/h 超過の OVER ペナルティで車速を 5km/h に固定される。
  // 実測でスタート直後に必ず引っかかった。速度の上限だけでは足りない。
  cmd.longitudinal.acceleration = std::clamp(
    cmd.longitudinal.acceleration,
    static_cast<decltype(cmd.longitudinal.acceleration)>(-accel_limit_),
    static_cast<decltype(cmd.longitudinal.acceleration)>(accel_limit_));

  // calc lateral control
  //// calc lookahead distance
  double lookahead_distance =
    calcLookaheadDistance(lookahead_gain_, target_longitudinal_vel, lookahead_min_distance_);
  //// calc center coordinate of rear wheel
  // 【ヨー角の取り違えを修正・2026-08-01】ここは orientation.z（クォータニオンのz成分）を
  // そのまま角度として cos/sin に入れていた。z はヨー角ではないので幾何的な意味が無い。
  // すぐ下の alpha は tf2::getYaw を使っており、同じ関数の中で規約が食い違っていた。
  const double ego_yaw = tf2::getYaw(odometry_->pose.pose.orientation);
  double rear_x = odometry_->pose.pose.position.x - wheel_base_ / 2.0 * std::cos(ego_yaw);
  double rear_y = odometry_->pose.pose.position.y - wheel_base_ / 2.0 * std::sin(ego_yaw);

  //// search lookahead point
  // 【線分上で補間する・2026-08-01】以前は「注視距離を最初に超えた waypoint」を
  // そのまま注視点にしていた。参照線は点間隔が約1m（350点/345m）で、注視距離は
  // 0.5*v+3.5 なので 9.6m/s では8点先、低速では3〜4点先になる。注視点が1点ずつ
  // 飛ぶため alpha が階段状に変化し、操舵が段々になってコーナーで膨らむ。
  // 参照線の点数を増やす手もあるが、同じ経路を MPC も読んでおり、あちらは
  // ReferencePath が resolution=0.6 で引き直す一方 _adopt_width_from が
  // 点数の二乗で効くので、密にすると制御周期を削る。PP の中で解くほうが安く、
  // かつ「注視円と経路の交点」を厳密に求められる。
  auto lookahead_point_itr = std::find_if(
    trajectory_->points.begin() + closet_traj_point_idx, trajectory_->points.end(),
    [&](const TrajectoryPoint & point) {
      return std::hypot(point.pose.position.x - rear_x, point.pose.position.y - rear_y) >=
             lookahead_distance;
    });
  if (lookahead_point_itr == trajectory_->points.end()) {
    lookahead_point_itr = trajectory_->points.end() - 1;
  }
  double lookahead_point_x = lookahead_point_itr->pose.position.x;
  double lookahead_point_y = lookahead_point_itr->pose.position.y;
  if (lookahead_point_itr != trajectory_->points.begin()) {
    // 一つ手前の点（注視距離の内側）との線分上で、注視円と交わる位置を線形に求める。
    const auto & prev = (lookahead_point_itr - 1)->pose.position;
    const double d_prev = std::hypot(prev.x - rear_x, prev.y - rear_y);
    const double d_next = std::hypot(lookahead_point_x - rear_x, lookahead_point_y - rear_y);
    const double denom = d_next - d_prev;
    if (std::abs(denom) > 1e-6) {
      const double t = std::clamp((lookahead_distance - d_prev) / denom, 0.0, 1.0);
      lookahead_point_x = prev.x + t * (lookahead_point_x - prev.x);
      lookahead_point_y = prev.y + t * (lookahead_point_y - prev.y);
    }
  }

  geometry_msgs::msg::PointStamped lookahead_point_msg;
  lookahead_point_msg.header.stamp = get_clock()->now();
  lookahead_point_msg.header.frame_id = "map";
  lookahead_point_msg.point.x = lookahead_point_x;
  lookahead_point_msg.point.y = lookahead_point_y;
  lookahead_point_msg.point.z = closet_traj_point.pose.position.z;
  pub_lookahead_point_->publish(lookahead_point_msg);

  // calc steering angle for lateral control
  double alpha = std::atan2(lookahead_point_y - rear_y, lookahead_point_x - rear_x) - ego_yaw;
  cmd.lateral.steering_tire_angle =
    steering_tire_angle_gain_ * calcSteeringAngle(alpha, wheel_base_, lookahead_distance);

  pub_cmd_->publish(cmd);
  // 【セレクタ構成では出さない・2026-08-02 実測で修正】
  // /control/command/gear_cmd を mpc_controller・このノード・control_selector の
  // 3つが publish しており、DRIVE を出す2つが復帰の REVERSE を上書きして
  // 後退できなかった。発行者は1つに絞る。
  if (suppress_gear_) { return; }
  // ギアは毎周期出す。AWSIM 側は最後に受けた値を保持するが、取りこぼしても
  // 次の周期で復帰できるようにしておく（1回だけ出す実装は起動順に依存して脆い）。
  GearCommand gear;
  gear.stamp = cmd.stamp;
  gear.command = GearCommand::DRIVE;
  pub_gear_->publish(gear);
  cmd.lateral.steering_tire_angle /=  steering_tire_angle_gain_;
  pub_raw_cmd_->publish(cmd);
}

bool SimplePurePursuit::subscribeMessageAvailable()
{
  if (!odometry_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000 /*ms*/, "odometry is not available");
    return false;
  }
  if (!trajectory_) {
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000 /*ms*/, "trajectory is not available");
    return false;
  }
  if (trajectory_->points.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000 /*ms*/,  "trajectory points is empty");
      return false;
    }
  return true;
}
}  // namespace simple_pure_pursuit
