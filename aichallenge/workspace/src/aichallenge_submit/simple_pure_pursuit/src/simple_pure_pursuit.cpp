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
  steering_tire_angle_gain_(declare_parameter<float>("steering_tire_angle_gain", 1.0)),
  // 注視距離の上限[m]。速度依存だけだと 9.6m/s で 8.3m になり、最小半径 4.46m の
  // コーナーには長すぎてショートカットする。
  lookahead_max_distance_(declare_parameter<double>("lookahead_max_distance", 6.0)),
  // コーナーで注視距離を縮める。kappa=0.224(最小半径)・ld=6m で 6/(1+3*0.224*6)=1.4m
  // …効きすぎるので 1.0 から始める（6/(1+1.34)=2.6m）。
  lookahead_curvature_gain_(declare_parameter<double>("lookahead_curvature_gain", 1.0)),
  // Stanley の横偏差項。k_e/k_soft。8m/s で cte 1m のとき atan2(1.0, 1.0+8)=0.11rad。
  cte_gain_(declare_parameter<double>("cte_gain", 1.0)),
  cte_soft_(declare_parameter<double>("cte_soft", 1.0)),
  low_speed_threshold_(declare_parameter<double>("low_speed_threshold", 2.0)),
  // 参照線が要求する横加速度は最大ちょうど 18.00m/s^2（生成時の ay_max で飽和）。
  // よってこの値は参照線上では効かず、追い越しで横シフトして曲率が上がった経路
  // ——PP が運転している区間——でだけ効く。
  lateral_accel_limit_(declare_parameter<double>("lateral_accel_limit", 18.0)),
  // 舵角と舵角レートの上限。MPC の delta_max_deg=32 / steer_rate_max=0.7 に合わせる
  // （0.7 は実測で見つけた膝。AWSIM の物理上限 1.40 より手前）。
  max_steering_angle_(declare_parameter<double>("max_steering_angle", 0.559)),
  steering_rate_limit_(declare_parameter<double>("steering_rate_limit", 0.7))
{
  pub_cmd_ = create_publisher<AckermannControlCommand>("output/control_cmd", 1);

  // 【走行中に上限速度を変えられるようにする・2026-08-04】
  // 検証ハーネス専用の口。相手役の車を任意の地点で止めて障害物にするために要る。
  // 実戦では launch から与えた値のまま誰も触らないので挙動は変わらない。
  param_cb_ = add_on_set_parameters_callback(
    std::bind(&SimplePurePursuit::onParam, this, std::placeholders::_1));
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

// 先読み区間の曲率で注視距離を縮め、上下限で挟む。
// 速度だけで決めると 9.6m/s で 8.3m になり、最小半径 4.46m のコーナーには長すぎて
// 内側をショートカットする（実測 cte 最大 2.09m、許容余裕 0.88m の2.4倍）。
double shapeLookaheadDistance(
  double ld, double kappa_ahead, double curvature_gain,
  double min_distance, double max_distance)
{
  if (curvature_gain > 0.0) {
    ld /= (1.0 + curvature_gain * std::abs(kappa_ahead) * ld);
  }
  ld = std::max(ld, min_distance);
  if (max_distance > 0.0) { ld = std::min(ld, max_distance); }
  return ld;
}

// 3点から曲率を出す（menger curvature）。参照線が kappa 列を運んでこないため。
double curvatureAt(
  const geometry_msgs::msg::Point & a, const geometry_msgs::msg::Point & b,
  const geometry_msgs::msg::Point & c)
{
  const double ax = b.x - a.x, ay = b.y - a.y;
  const double bx = c.x - b.x, by = c.y - b.y;
  const double cross = ax * by - ay * bx;
  const double la = std::hypot(ax, ay), lb = std::hypot(bx, by);
  const double lc = std::hypot(c.x - a.x, c.y - a.y);
  const double denom = la * lb * lc;
  return (denom < 1e-6) ? 0.0 : 2.0 * cross / denom;
}

double calcSteeringAngle(double alpha, double wheel_base, double lookahead_distance)
{
  return std::atan2(2.0 * wheel_base * std::sin(alpha), lookahead_distance);
}

rcl_interfaces::msg::SetParametersResult SimplePurePursuit::onParam(
  const std::vector<rclcpp::Parameter> & params)
{
  for (const auto & p : params) {
    if (p.get_name() == "hard_speed_limit" &&
        p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      hard_speed_limit_ = p.as_double();
      RCLCPP_WARN(get_logger(), "hard_speed_limit -> %.3f m/s", hard_speed_limit_);
    }
  }
  rcl_interfaces::msg::SetParametersResult r;
  r.successful = true;
  return r;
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

  // 【先読み区間の曲率】参照線は kappa 列を運んでこないので3点から出す。
  // 点間隔は約1m（350点/345m）なので、2点飛ばしで約2m のスケールを見る。
  double kappa_ahead = 0.0;
  {
    const size_t n = trajectory_->points.size();
    // 見る範囲は「いま止まるまでに進む距離」≒注視距離ぶん。速度で伸ばす。
    const size_t horizon =
      static_cast<size_t>(std::clamp(2.0 + 0.8 * target_longitudinal_vel, 3.0, 12.0));
    for (size_t k = 0; k < horizon && n >= 5; ++k) {
      const size_t i0 = (closet_traj_point_idx + k) % n;
      const size_t i1 = (closet_traj_point_idx + k + 2) % n;
      const size_t i2 = (closet_traj_point_idx + k + 4) % n;
      const double kv = curvatureAt(
        trajectory_->points[i0].pose.position, trajectory_->points[i1].pose.position,
        trajectory_->points[i2].pose.position);
      if (std::abs(kv) > std::abs(kappa_ahead)) { kappa_ahead = kv; }
    }
  }

  // 【横加速度で速度を抑える・2026-08-02】舵角の上限やダイナミクスを無視すると、
  // 曲がれない速度でコーナーへ進入して外へ膨らむ。v <= sqrt(ay_max/|kappa|)。
  // 追い越し中は経路が横シフトして曲率が上がる一方、速度列は参照線のまま運ばれる
  // ため、ここで落とさないと物理的に曲がれない指令になる。
  if (lateral_accel_limit_ > 0.0 && std::abs(kappa_ahead) > 1e-4) {
    const double v_curve = std::sqrt(lateral_accel_limit_ / std::abs(kappa_ahead));
    target_longitudinal_vel = std::min(target_longitudinal_vel, v_curve);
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
  lookahead_distance = shapeLookaheadDistance(
    lookahead_distance, kappa_ahead, lookahead_curvature_gain_,
    lookahead_min_distance_, lookahead_max_distance_);
  // 【低速時はコース復帰を優先・2026-08-02】スタック明けや詰まりからの復帰では、
  // 遠くの注視点へ向かうと経路から離れたまま大回りする。下限まで詰めて、まず
  // 経路上へ戻ることを優先する。横偏差項（下）も 1/(k_soft+v) で低速ほど強く効く。
  if (low_speed_threshold_ > 0.0 &&
      std::abs(odometry_->twist.twist.linear.x) < low_speed_threshold_) {
    lookahead_distance = lookahead_min_distance_;
  }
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
  double steer = calcSteeringAngle(alpha, wheel_base_, lookahead_distance);

  // 【Stanley の横偏差項・2026-08-02】Pure Pursuit は注視点へ向かうだけなので、
  // 経路と平行にずれた状態では alpha がほぼ 0 になり、戻る力が働かない（定常偏差）。
  //   delta_e = -atan2(k_e * cte, k_soft + v)     cte は左を正
  // 左にずれていれば右へ切る。分母に v があるので低速ほど強く、高速では弱まる
  // ——高速で強く効かせると振動するため、この速度依存が要る。
  if (cte_gain_ > 0.0) {
    const double path_yaw = tf2::getYaw(closet_traj_point.pose.orientation);
    const double dx = odometry_->pose.pose.position.x - closet_traj_point.pose.position.x;
    const double dy = odometry_->pose.pose.position.y - closet_traj_point.pose.position.y;
    const double cte = std::cos(path_yaw) * dy - std::sin(path_yaw) * dx;
    const double v_abs = std::abs(odometry_->twist.twist.linear.x);
    steer -= std::atan2(cte_gain_ * cte, cte_soft_ + v_abs);
  }

  // 【舵角の上限・2026-08-02】タイヤは 32度までしか切れない。上限を無視した指令は
  // そのぶん実車で実現されず、制御としては「効いているつもり」になる。MPC は
  // delta_max_deg=32 を制約に入れている。
  if (max_steering_angle_ > 0.0) {
    steer = std::clamp(steer, -max_steering_angle_, max_steering_angle_);
  }
  // 【舵角レートの上限・2026-08-02】AWSIM の物理上限は 1.40rad/s だが、実測では
  // 0.7rad/s が膝だった（[[speed_breakthrough_20260729]]）。切れない速さで指令を
  // 出すと実舵が追従せず、位相が遅れて振動する。
  if (steering_rate_limit_ > 0.0 && has_prev_steer_) {
    const double now = this->now().seconds();
    const double dt = std::clamp(now - prev_steer_time_, 1e-3, 0.2);
    const double d_max = steering_rate_limit_ * dt;
    steer = prev_steer_ + std::clamp(steer - prev_steer_, -d_max, d_max);
  }
  prev_steer_ = steer;
  prev_steer_time_ = this->now().seconds();
  has_prev_steer_ = true;

  cmd.lateral.steering_tire_angle = steering_tire_angle_gain_ * steer;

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
