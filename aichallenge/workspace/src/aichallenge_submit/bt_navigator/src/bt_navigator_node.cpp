#include <deque>
#include "bt_navigator/bt_navigator_node.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>
#include <functional>
#include <fstream>
#include <sstream>

// 【AI Challenge 準拠】カスタムノード登録のためにヘッダーのみをインクルード
// ※ロジックの実体（ExecuteOvertakeAction等）は src/bt_nodes/*.cpp 側にあるため、
//   このファイル内に関数の再定義（実体）は一切記述しません（重複定義エラーの完全排除）。
#include "bt_navigator/bt_nodes/action_nodes.hpp"
#include "bt_navigator/bt_nodes/condition_nodes.hpp"

// BehaviorTree.CPP v4 の通信・ログ連携用実体ヘッダー（Groot2・コンソール検証用）
#include "behaviortree_cpp/loggers/groot2_publisher.h"
#include "behaviortree_cpp/loggers/bt_cout_logger.h"

using namespace std::chrono_literals;

namespace bt_navigator
{

// 横オフセットがこの量に達したら Pure Pursuit へ運転を渡す[m]。
// 【0.5 -> 0.05・2026-08-01 実測で修正】0.5 にすると「オフセットが 0.5m まで育つ間」は
// MPC が運転することになる。しかし横に出す動作そのものが PP の出番なので、これでは
// 一番効いてほしい区間を MPC に任せることになり、実現率が -0.12 に留まった。
// ランプが始まった瞬間に渡す。applied_offset は 0 のときちょうど 0 になるので、
// 点滅の心配は無い（走行ラインの揺れではなくオフセット指令そのものを見ている）。
constexpr double kPurePursuitHandoverOffsetM = 0.05;
// 【ヒステリシスと最短保持・2026-08-01 実測で追加】上のしきい値だけで判定すると、
// オフセットがこの値を上下に跨ぐたびに切り替わる。実測では**1周で28回**往復し、
// QP緩和が 7→47回、ペナルティが 2→12件へ悪化した（同じ設定の別の本は8回で2件）。
// 1位チームも「トリガが点滅してモードが 0.4〜2.6秒ごとに往復(27〜29回/走行)」と
// 同じ症状を記録している。入りは敏感に、出は鈍く。
constexpr double kPurePursuitReleaseOffsetM = 0.02;   // これを下回るまで戻さない
constexpr double kPurePursuitMinHoldSec = 0.8;        // 一度渡したら最低これだけ保持

// これ以上は緩めない[m]。パラメータ min_overtake_clearance_floor の既定値で、
// 実行中に ros2 param set で変えられる（A/B のたびに再ビルドしないため）。
//
// 【1.32 はこのコースでは高すぎる・2026-08-04 実測】最新レース(24)のログでは
// 着手判定 170回すべてが見送りで成功0回、うち123件が分離不足。そのときに実際に
// 使えた分離 sep は 0.68〜1.45m・**中央値1.15m** で、下限1.32でも通るのは
// 123件中29件(24%)だけだった。下限別の通過数:
//   1.45(緩和なし) 6件 / 1.32 29件 / 1.20 57件 / 1.10 67件 / 1.00 80件
// この下限が効くのは「3m/s未満 かつ 前走車30m以内 が5秒以上続いた」ときだけなので、
// 清走のラップには影響しない。張り付きの損失は1周40〜50秒、接触は10.2秒/件。
constexpr double kMinSepFloorDefaultM = 1.32;

// 前走車とみなす最小の前方距離[m]（自車の姿勢基準）。これ以下は真横〜後ろ扱い。
constexpr double kFrontMinLongM = 0.5;


// -----------------------------------------------------------------------------
// コンストラクタ
// -----------------------------------------------------------------------------
BtNavigatorNode::BtNavigatorNode(const rclcpp::NodeOptions & options)
: Node("bt_navigator_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Initializing BtNavigatorNode for AI Challenge...");

  // 自車ID（V2X配列から自分自身を除外するために使用。空なら距離ベースのフォールバックで除外）
  ego_vehicle_id_ = this->declare_parameter<std::string>("ego_vehicle_id", "");
  load_corridor(this->declare_parameter<std::string>("corridor_csv", ""));
  // 前方車までの距離に比例した速度上限。0 で無効（既定）。
  collision_guard_gain_ = this->declare_parameter<double>("collision_guard_gain", 0.0);
  // シーン切替（テレポート）検知の距離。0 で無効（§83）。
  scene_jump_m_ = this->declare_parameter<double>("scene_jump_m", 0.0);
  // MPC のコリドー違反スラックの重み。0 で無効（既定＝publish しない）。
  slack_base_weight_ = this->declare_parameter<double>("slack_base_weight", 0.0);
  slack_unpred_gain_ = this->declare_parameter<double>("slack_unpred_gain", 2.0);
  slack_room_gain_ = this->declare_parameter<double>("slack_room_gain", 0.3);
  collision_guard_min_speed_ =
    this->declare_parameter<double>("collision_guard_min_speed", 1.0);
  load_occupancy_grid(this->declare_parameter<std::string>("occupancy_grid_yaml", ""));

  // ROS 2 の通信インタフェース（Sub/Pub）の初期化
  init_ros_interfaces();

  // Behavior Tree のファクトリー登録とツリー構築
  init_behavior_tree();

  // パラメータの動的反映（探索・チューニング用）
  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&BtNavigatorNode::on_parameters_set, this, std::placeholders::_1));

  RCLCPP_INFO(this->get_logger(), "BtNavigatorNode initialization completed.");
}

// -----------------------------------------------------------------------------
// 【スマートポインタ健全化】デストラクタの実装
// -----------------------------------------------------------------------------
BtNavigatorNode::~BtNavigatorNode() = default;

// -----------------------------------------------------------------------------
// コリドーCSVの読み込み（x_m,y_m,ub_m,lb_m）。ub/lb は参照線からの左右の余裕[m]。
// -----------------------------------------------------------------------------
// -----------------------------------------------------------------------------
// 占有格子（自車位置から実際の空きを測るため）
// -----------------------------------------------------------------------------
void BtNavigatorNode::load_occupancy_grid(const std::string & yaml_path)
{
  if (yaml_path.empty()) {
    RCLCPP_WARN(this->get_logger(),
                "occupancy_grid_yaml is not set: lateral offsets will be clamped by the "
                "reference-line corridor only (see OccGrid comment in the header)");
    return;
  }
  std::ifstream yf(yaml_path);
  if (!yf) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open occupancy_grid_yaml: %s",
                 yaml_path.c_str());
    return;
  }
  // 必要なのは image / resolution / origin の3つだけなので、YAMLパーサは使わない。
  std::string image_rel;
  std::vector<double> origin;
  double resolution = 0.1;
  std::string line;
  bool in_origin = false;
  while (std::getline(yf, line)) {
    const auto strip = [](std::string s) {
      const size_t a = s.find_first_not_of(" \t\r");
      const size_t b = s.find_last_not_of(" \t\r");
      return (a == std::string::npos) ? std::string() : s.substr(a, b - a + 1);
    };
    const std::string t = strip(line);
    if (t.rfind("image:", 0) == 0) {
      image_rel = strip(t.substr(6));
      in_origin = false;
    } else if (t.rfind("resolution:", 0) == 0) {
      resolution = std::stod(strip(t.substr(11)));
      in_origin = false;
    } else if (t.rfind("origin:", 0) == 0) {
      in_origin = true;
    } else if (in_origin && t.rfind("- ", 0) == 0) {
      origin.push_back(std::stod(strip(t.substr(2))));
    } else if (!t.empty() && t[0] != '-') {
      in_origin = false;
    }
  }
  if (image_rel.empty() || origin.size() < 2) {
    RCLCPP_ERROR(this->get_logger(), "occupancy_grid_yaml lacks image/origin: %s",
                 yaml_path.c_str());
    return;
  }
  const std::string dir = yaml_path.substr(0, yaml_path.find_last_of('/') + 1);
  const std::string pgm = (image_rel[0] == '/') ? image_rel : dir + image_rel;

  std::ifstream pf(pgm, std::ios::binary);
  if (!pf) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open occupancy grid image: %s", pgm.c_str());
    return;
  }
  // P5 (binary PGM) のみ対応。ヘッダはコメント行(#)を飛ばしつつ 幅 高さ 最大値 を読む。
  std::string magic;
  pf >> magic;
  if (magic != "P5") {
    RCLCPP_ERROR(this->get_logger(), "occupancy grid image is not binary PGM (P5): %s",
                 pgm.c_str());
    return;
  }
  auto read_int = [&pf]() {
    int v = -1;
    while (pf >> std::ws) {
      if (pf.peek() == '#') { std::string skip; std::getline(pf, skip); continue; }
      pf >> v;
      break;
    }
    return v;
  };
  const int w = read_int(), h = read_int(), maxval = read_int();
  if (w <= 0 || h <= 0 || maxval <= 0) {
    RCLCPP_ERROR(this->get_logger(), "occupancy grid image header is broken: %s", pgm.c_str());
    return;
  }
  pf.get();  // ヘッダ直後の1バイトの空白
  std::vector<uint8_t> raw(static_cast<size_t>(w) * static_cast<size_t>(h));
  pf.read(reinterpret_cast<char *>(raw.data()), static_cast<std::streamsize>(raw.size()));
  if (pf.gcount() != static_cast<std::streamsize>(raw.size())) {
    RCLCPP_ERROR(this->get_logger(), "occupancy grid image is truncated: %s", pgm.c_str());
    return;
  }
  // 走行可能=白(255)、壁=黒(0)。MPC 側の読み方（free_thresh/occupied_thresh）と揃える。
  occ_.data.resize(raw.size());
  for (size_t i = 0; i < raw.size(); ++i) { occ_.data[i] = (raw[i] < 100) ? 1 : 0; }
  occ_.width = w;
  occ_.height = h;
  occ_.origin_x = origin[0];
  occ_.origin_y = origin[1];
  occ_.resolution = resolution;
  occ_.valid = true;
  RCLCPP_INFO(this->get_logger(),
              "Loaded occupancy grid %dx%d res=%.3f origin=(%.1f, %.1f) from %s",
              w, h, resolution, origin[0], origin[1], pgm.c_str());
}

double BtNavigatorNode::ray_to_wall(
  double x, double y, double dir_x, double dir_y, double limit) const
{
  if (!occ_.valid) { return limit; }
  const double step = occ_.resolution * 0.5;
  for (double d = 0.0; d <= limit; d += step) {
    const double px = x + dir_x * d;
    const double py = y + dir_y * d;
    const int col = static_cast<int>((px - occ_.origin_x) / occ_.resolution);
    const int row = occ_.height - 1 - static_cast<int>((py - occ_.origin_y) / occ_.resolution);
    if (row < 0 || row >= occ_.height || col < 0 || col >= occ_.width) { return d; }
    if (occ_.data[static_cast<size_t>(row) * occ_.width + col]) { return d; }
  }
  return limit;
}

void BtNavigatorNode::load_corridor(const std::string & path)
{
  corridor_.clear();
  if (path.empty()) {
    RCLCPP_WARN(this->get_logger(),
                "corridor_csv is not set: overtake offsets will not be clamped to the "
                "track width (this is what used to steer the car into walls).");
    return;
  }
  std::ifstream ifs(path);
  if (!ifs) {
    RCLCPP_ERROR(this->get_logger(), "Failed to open corridor_csv: %s", path.c_str());
    return;
  }
  std::string line;
  std::getline(ifs, line);  // header
  while (std::getline(ifs, line)) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::istringstream iss(line);
    CorridorPoint c{};
    if (iss >> c.x >> c.y >> c.ub >> c.lb) { corridor_.push_back(c); }
  }
  // 【累積弧長・2026-08-18】禁止帯の判定に使う。行間隔はほぼ1mだが仮定しない。
  corridor_arc_.clear();
  corridor_arc_.reserve(corridor_.size());
  double acc = 0.0;
  for (size_t i = 0; i < corridor_.size(); ++i) {
    if (i > 0) {
      acc += std::hypot(corridor_[i].x - corridor_[i - 1].x,
                        corridor_[i].y - corridor_[i - 1].y);
    }
    corridor_arc_.push_back(acc);
  }
  RCLCPP_INFO(this->get_logger(), "Loaded corridor with %zu points from %s",
              corridor_.size(), path.c_str());
}

// -----------------------------------------------------------------------------
// パラメータの動的反映
//   ROSパラメータ名 X は Blackboard の "param_X" に対応する（init_behavior_tree の
//   橋渡しと同じ規約）。走行中に ros2 param set した値をそのまま反映する。
// -----------------------------------------------------------------------------
rcl_interfaces::msg::SetParametersResult BtNavigatorNode::on_parameters_set(
  const std::vector<rclcpp::Parameter> & params)
{
  for (const auto & p : params) {
    // 【bool を先に処理する・2026-08-01】この下の型フィルタは double 以外を弾くので、
    // bool のパラメータはここで扱わないと *設定は成功するのに反映されない*。
    // use_planned_pass を実行時に切り替えて A/B を対で測ろうとして、
    // `ros2 param get` は True を返すのに挙動が変わらない、という形で踏んだ。
    if (p.get_type() == rclcpp::ParameterType::PARAMETER_BOOL) {
      if (p.get_name() == "legacy_before_0801") {
        legacy_before_0801_ = p.as_bool();
        RCLCPP_WARN(this->get_logger(), "legacy_before_0801 -> %s",
                    legacy_before_0801_ ? "true（2026-08-01の変更を無効化）" : "false");
      } else if (p.get_name() == "pin_require_ahead") {
        // 【2026-08-12】同一ビルドで A/B するために動的化。レース中は誰も set しないので
        // 挙動は変わらない。false で従来の全方位 pin 判定へ戻る。
        pin_require_ahead_ = p.as_bool();
        RCLCPP_INFO(this->get_logger(), "param pin_require_ahead -> %s",
                    pin_require_ahead_ ? "true" : "false");
      } else if (p.get_name() == "use_planned_pass") {
        use_planned_pass_ = p.as_bool();
        blackboard_->set("use_planned_pass", use_planned_pass_);
        RCLCPP_INFO(this->get_logger(), "use_planned_pass -> %s",
                    use_planned_pass_ ? "true" : "false");
      }
      continue;
    }
    if (p.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      continue;  // 文字列(bt_xml_path/ego_vehicle_id)は対象外
    }
    const double v = p.as_double();
    if (p.get_name() == "boost_clearance_m") {
      boost_clearance_m_ = v;  // これだけ Blackboard ではなくメンバ
    } else if (p.get_name() == "offset_yaw_margin_scale") {
      offset_yaw_margin_scale_ = v;
    } else if (p.get_name() == "offset_yaw_margin_max_m") {
      offset_yaw_margin_max_m_ = v;
    } else if (p.get_name() == "pin_lateral_max_m") {
      pin_lateral_max_m_ = v;
    } else if (p.get_name() == "start_boost_min_gap_m") {
      // 【2026-08-12】同上。0 でスタート窓の前方ギャップ判定を無効化（従来動作）。
      start_boost_min_gap_m_ = v;
    } else if (p.get_name() == "corridor_lookahead") {
      corridor_lookahead_m_ = v;  // 同上。update_front_vehicle() が直接参照する
    } else if (p.get_name() == "corridor_hold") {
      corridor_hold_m_ = v;
    } else if (p.get_name() == "corridor_near_window") {
      corridor_near_window_m_ = v;  // 0 で 2026-08-13 以前の動作へ切り戻す
    } else if (p.get_name() == "overtake_gate_pass_point_span") {
      overtake_gate_pass_point_span_m_ = v;  // 0 で自車位置基準へ切り戻す
    } else if (p.get_name() == "front_vehicle_path_first") {
      front_vehicle_path_first_ = v;  // 0 で「縦距離が最も近い1台」へ切り戻す
    } else if (p.get_name() == "front_vehicle_arc_ahead_range") {
      front_vehicle_arc_ahead_range_ = v;  // 0 で常に自車の姿勢基準へ切り戻す
    } else if (p.get_name() == "offset_speed_scale_v") {
      blackboard_->set("param_offset_speed_scale_v", v);      // 0 で無効
    } else if (p.get_name() == "offset_speed_scale_min") {
      blackboard_->set("param_offset_speed_scale_min", v);
    } else if (p.get_name() == "straight_kappa_threshold") {
      straight_kappa_threshold_ = v;
    } else if (p.get_name() == "overtake_abort_decel") {
      overtake_abort_decel_ = v;  // 同上。update_overtake_viability() が直接参照する
    } else if (p.get_name() == "debug_force_offset") {
      debug_force_offset_ = v;  // 切り分け用。走行中に振れるようメンバで持つ
    } else if (p.get_name() == "debug_lattice_offset") {
      debug_lattice_offset_ = v;
    } else if (p.get_name() == "debug_lattice_length") {
      debug_lattice_length_ = v;
    } else {
      blackboard_->set("param_" + p.get_name(), v);
    }
    RCLCPP_INFO(this->get_logger(), "param %s -> %.3f", p.get_name().c_str(), v);
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  return result;
}

// -----------------------------------------------------------------------------
// ROS 2 初期化関数
// -----------------------------------------------------------------------------
void BtNavigatorNode::init_ros_interfaces()
{
  // 軌道系はコース中で simple_trajectory_generator / MPC と QoS を合わせる必要がある。
  //   （両者とも best_effort / KEEP_LAST(1)。reliable のままだと QoS 非互換で購読が成立しない）
  const auto traj_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  // オドメトリ／V2Xは既存ノード群に合わせて reliable / depth 1。
  const auto state_qos = rclcpp::QoS(rclcpp::KeepLast(1));

  // サブスクライバーの初期化（トピック名は relative にして launch 側の remap に委ねる）
  sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "input/odometry", state_qos,
    std::bind(&BtNavigatorNode::on_odometry, this, std::placeholders::_1));

  sub_base_trajectory_ = this->create_subscription<autoware_auto_planning_msgs::msg::Trajectory>(
    "input/base_trajectory", traj_qos,
    std::bind(&BtNavigatorNode::on_base_trajectory, this, std::placeholders::_1));

  // 【前方車両検知】V2X 他車位置配列を購読
  sub_rivals_ = this->create_subscription<v2x_msgs::msg::V2XVehiclePositionArray>(
    "input/rivals", state_qos,
    std::bind(&BtNavigatorNode::on_rivals, this, std::placeholders::_1));

  // 車体基準の空き（mpc_controller が占有格子から測って配る）。絶対トピック名で受ける。
  sub_free_space_ = this->create_subscription<std_msgs::msg::Float32MultiArray>(
    "/localization/free_space", rclcpp::QoS(1),
    [this](const std_msgs::msg::Float32MultiArray::SharedPtr msg) {
      // 0=前 / 45 / 90=左 / 135 / 180=後 / 225 / 270=右 / 315
      if (msg->data.size() < 8) { return; }
      free_space_left_ = msg->data[2];
      free_space_right_ = msg->data[6];
      // 【8本の最小値も取る・2026-08-09 race68 の壁接触で追加】
      // ここは長らく左(2)と右(6)の2本しか読んでおらず、残り6本を捨てていた。
      // そのため「真横は空いているが斜め前が壁」という状態が見えない。実測(race68):
      //     t=145.8 T1 で ego_lat=-1.80m からスタック脱出の後退を開始
      //     t=147.4 壁余裕 0.00m で接触（速度 1.15m/s）
      //     t=149.7 🧭 脱出方向=右 (左の空き5.40m / 右の空き6.70m)
      //   **壁に触れているのに 5-6m 空いていると自己申告していた。**
      // 8方向の最小は「どの向きであれ一番近い障害物までの距離」なので、
      // 車体が壁へ寄っていればどれかのレイが小さくなる。脱出の後退を止める
      // 判断だけに使う（オフセットの上限には使わない。2026-08-01 に真横のレイを
      // 上限へ使ってペナルティ 6->15件に悪化させた前科があるが、あれは量も用途も別）。
      free_space_min_ = *std::min_element(msg->data.begin(), msg->data.begin() + 8);
      // data[0] は真正面のレイ（最大8m）。**V2X に載らない NPC もここには映る**ので、
      // スタートダッシュの「前が塞がっているか」判定はこれで見る。
      free_space_front_ = msg->data[0];
      free_space_stamp_ = this->now();
    });

  // パブリッシャーの初期化（変形した最終軌道を MPC 側へ渡す。MPC の購読 QoS に合わせる）
  pub_mpc_trajectory_ = this->create_publisher<autoware_auto_planning_msgs::msg::Trajectory>(
    "output/mpc_trajectory", traj_qos);

  // mpc_controller の減速専用チャンネル。mpc_controller はこのノード自身の
  // 名前空間(/planning/scenario_planning)に属さない絶対パスで購読しているため、
  // ここも絶対トピック名で作成し、bt_navigator側の名前空間prefixを回避する。
  pub_stop_request_ = this->create_publisher<std_msgs::msg::Empty>(
    "/control/mpc/stop_request", rclcpp::QoS(1));
  pub_control_mode_request_ = this->create_publisher<std_msgs::msg::Bool>(
    "/control/control_mode_request_topic", rclcpp::QoS(1));

  // ブースト許可。boost_supervisor はこのノードとは別の名前空間で動くため絶対名で作る。
  // latch(transient_local)にはしない：許可は「今この瞬間の状況」であり、古い許可が
  // 残り続けると停止中や脱出中にブーストが撃たれうる。
  pub_boost_permitted_ = this->create_publisher<std_msgs::msg::Bool>(
    "/bt_navigator/boost_permitted", rclcpp::QoS(1));
  // 追い越し中フラグ。control_selector がこれを見て MPC <-> PP を切り替える。
  pub_overtake_active_ = this->create_publisher<std_msgs::msg::Bool>(
    "/control/overtake_active", 1);
  pub_slack_weight_ = this->create_publisher<std_msgs::msg::Float32>(
    "/planning/slack_weight", 1);
  pub_applied_offset_ = this->create_publisher<std_msgs::msg::Float32>(
    "/bt_navigator/applied_offset", rclcpp::QoS(1));

  // スタック脱出の後退要求（mpc_controller が実行する）。stop_request と同じく
  // mpc_controller の名前空間に合わせて絶対名で作る。
  pub_reverse_request_ = this->create_publisher<std_msgs::msg::Float32MultiArray>(
    "/control/mpc/escape_command", rclcpp::QoS(1));

  // 周期実行用のタイマー（100ms周期 = 10Hz）
  timer_ = this->create_wall_timer(100ms, std::bind(&BtNavigatorNode::on_timer, this));
}

// -----------------------------------------------------------------------------
// BehaviorTree 初期化関数
// -----------------------------------------------------------------------------
void BtNavigatorNode::init_behavior_tree()
{
  // 【登録漏れ解消】XML が参照する全カスタムノードをファクトリーへ登録する。
  //   1つでも欠けると createTreeFromFile が例外を投げ、ツリーが構築されない。
  factory_.registerNodeType<IsCollisionImminent>("IsCollisionImminent");
  factory_.registerNodeType<EmergencyStopAction>("EmergencyStopAction");
  factory_.registerNodeType<IsRivalAhead>("IsRivalAhead");
  factory_.registerNodeType<ExecuteOvertakeAction>("ExecuteOvertakeAction");
  factory_.registerNodeType<FollowVehicleAction>("FollowVehicleAction");
  factory_.registerNodeType<FollowBaseTrajectoryAction>("FollowBaseTrajectoryAction");
  factory_.registerNodeType<IsPathBlocked>("IsPathBlocked");
  factory_.registerNodeType<IsOvertakeViable>("IsOvertakeViable");
  factory_.registerNodeType<IsStuck>("IsStuck");
  factory_.registerNodeType<EscapeManeuverAction>("EscapeManeuverAction");

  // Blackboard（データ共有空間）の生成
  blackboard_ = BT::Blackboard::create();

  // 【config連動】yaml（dry_aggressive/wet_safety）のROSパラメータを Blackboard の
  //   {param_*} キーへ橋渡しする。これで XML の走行スタイル切替が実際に効くようになる。
  const double time_to_collision = this->declare_parameter<double>("time_to_collision", 1.5);
  // 【停止距離ベースの切迫判定・2026-08-14】固定TTCは接近速度に追随できず、実測では
  // 必要TTC 1.39秒に対し 0.89秒でしか発火していなかった（追突16件中15件が物理的に
  // 間に合わない距離から制動開始、不足 中央2.57m）。0 で従来動作。
  // 詳細は condition_nodes.cpp の IsCollisionImminent::tick()。
  const double emergency_brake_decel =
    this->declare_parameter<double>("emergency_brake_decel", 2.5);
  const double emergency_brake_standoff =
    this->declare_parameter<double>("emergency_brake_standoff", 2.0);
  const double target_distance   = this->declare_parameter<double>("target_distance", 15.0);
  const double offset_d          = this->declare_parameter<double>("offset_d", 1.8);
  const double maneuver_length   = this->declare_parameter<double>("maneuver_length", 25.0);
  // 追い越しオフセットが完成するまでに通る区間の幅を見る。既定はマニューバ長そのもの。
  corridor_lookahead_m_ = this->declare_parameter<double>("corridor_lookahead", maneuver_length);
  corridor_hold_m_ = this->declare_parameter<double>("corridor_hold", 15.0);
  corridor_near_window_m_ = this->declare_parameter<double>("corridor_near_window", 2.0);
  // 【2026-08-13 race122/124/125】追い越しの着手判定を「相手が居る地点」の素の幅で行う。
  // その地点の前後この距離[m]の最小幅を使う。0 で従来（自車位置の corridor_ub/lb）。
  // 経緯: update_overtake_viability の該当ブロック
  overtake_gate_pass_point_span_m_ =
    this->declare_parameter<double>("overtake_gate_pass_point_span", 6.0);
  // 前走車の選択で「経路上の車」を優先するか。0 で従来動作。
  // 経緯: update_front_vehicle() の該当ブロック（race142 の追突）
  front_vehicle_path_first_ =
    this->declare_parameter<double>("front_vehicle_path_first", 1.0);
  // これより遠い車の「前方」判定を弧長で行う[m]。0 で常に自車の姿勢基準（従来）。
  front_vehicle_arc_ahead_range_ =
    this->declare_parameter<double>("front_vehicle_arc_ahead_range", 8.0);
  // 直線とみなす曲率のしきい値。boost_supervisor の straight_kappa_threshold(0.02) は
  // ブースト用に厳しく、追い越しに必要な18m以上の直線が1周に2箇所しか取れない。
  // 0.05 なら3箇所（実測: traj_mincurv.csv より）。
  straight_kappa_threshold_ = this->declare_parameter<double>("straight_kappa_threshold", 0.05);
  const double offset_rate       = this->declare_parameter<double>("offset_rate", 1.0);
  // 追い越し着手そのものを許可するかどうかの安全マージン（TTC）。
  //   time_to_collision（緊急ブレーキの最終ライン）より必ず大きい値にすること。
  //   これにより「止まるべきか」を追い越し開始前に判定でき、静止障害物へ
  //   横スライドしてから止まりきれずに接触する事態を防ぐ。
  const double overtake_safety_margin = this->declare_parameter<double>("overtake_safety_margin", 2.5);
  // 追い越し中のSafetyLayer専用TTC閾値（time_to_collisionより小さくすること）。
  // 詳細は IsCollisionImminent::tick() のコメント参照。
  const double overtake_time_to_collision = this->declare_parameter<double>("overtake_time_to_collision", time_to_collision);
  // ExecuteOvertakeActionが「着手前に減速すべき速度」を逆算する際に使う横加速度上限。
  // MPC側のay_max（config.yaml）に安全マージンを見込んだ値にすること。
  const double max_lateral_accel = this->declare_parameter<double>("max_lateral_accel", 5.0);
  // 【追い越し中の速度上限・2026-07-30 に 25.0 から変更】ExecuteOvertakeAction は
  // 軌道の各点を min(target_speed/3.6, v_safe) でクランプする。旧値 25.0km/h は
  // behavior_tree.xml に直書きされており（ROSパラメータですらなかった）、自車の
  // 巡航 33-35km/h とライバルの 30-32km/h の両方を下回っていた。つまり追い越しに
  // 着手した瞬間に相手より遅くなる設定で、原理的に抜けない。
  // 実測（クラウド予選 run 20260729-221950、d1）: 追い越し tick 360回・完了0回、
  // EmergencyStop 135回（うち19%は完全停止）。speed_cap は一度も 6.94m/s
  // (=25km/h ちょうど) を超えず、56%のtickで6m/s未満、追い越し中の自車速度中央値は
  // 2.09m/s。相手 d2 は 8-9m/s。結果は25m差の2位。
  // 相手の巡航速度を確実に上回る値にすること（下回ると必ずこの詰み方をする）。
  // 実際の上限は v_safe（マニューバ曲率と max_lateral_accel から決まる）との小さい方
  // なので、ここを上げてもコーナーでの横加速度は増えない。
  const double target_speed = this->declare_parameter<double>("target_speed", 45.0);
  // 衝突切迫のラッチ解除に必要な車間。target_distance程度は離れないと解除しない。
  const double release_gap = this->declare_parameter<double>("release_gap", target_distance);
  // 自車が既に前方車と横方向にこれだけ離れていれば、縦方向のTTCだけを見て
  // 緊急停止(EmergencyStop)を発動しない。追い越し中に横へ避け始めているのに
  // 縦距離だけで急停止し、そのまま二度と動けなくなる（gapが伸びず release_gap に
  // 到達できない）デッドロックを防ぐための閾値。
  const double lateral_clear_margin = this->declare_parameter<double>("lateral_clear_margin", 1.0);
  // 【前方封鎖検知】前方の複数台が互いにこの間隔以下で並んでいたら「1台をかわしても
  // すぐ次がいる/避けようがない封鎖」とみなし、ExecuteOvertakeActionが避け先の道幅を
  // 見ずに突入する前に緊急停止させる（詳細は update_front_vehicle / IsPathBlocked 参照）。
  // gate2/gate3（複数台だが単独ずつ追い越す前提、車間~8m）を誤って封鎖判定しないよう、
  // それより明確に短い値にすること。
  const double blockade_cluster_gap = this->declare_parameter<double>("blockade_cluster_gap", 5.0);
  // 追い越しに必要な中心線間の横分離。実車幅1.45m（両車の半幅の和）が物理的な下限。
  const double min_overtake_clearance =
    this->declare_parameter<double>("min_overtake_clearance", 1.45);
  // 抜けないまま低速で張り付いたときに、上の要求をどこまで緩めてよいか[m]。
  // 根拠は kMinSepFloorDefaultM のコメント。
  const double min_overtake_clearance_floor =
    this->declare_parameter<double>("min_overtake_clearance_floor", kMinSepFloorDefaultM);
  // 【接近していないときに need_sep を縦の要求へ足すか・2026-08-17】
  // 既定 1.0 で従来どおり。0.0 にすると「横は足りているのに縦が 0.2m 足りない」
  // だけで着手できないデッドロック（A/A 実測で見送りの 35%）が解ける。
  const double overtake_need_room_sep_scale_not_closing =
    this->declare_parameter<double>("overtake_need_room_sep_scale_not_closing", 1.0);
  // 【両者停止なら closing_ratio の最悪値を外す・2026-08-20】既定 0.0 ＝ 無効（挙動不変）。
  // 正の値[s] を入れると「自車も相手も stopped_rival_speed 以下」が
  // その秒数だけ続いたとき、closing_ratio を 0 にする。詳細は
  // update_overtake_viability の closing_ratio のコメント。
  const double overtake_both_stopped_closing_sec =
    this->declare_parameter<double>("overtake_both_stopped_closing_sec", 0.0);
  // 【前が空いているなら脱出を後退から始めない・2026-08-20】0.0 で無効（挙動不変）。
  // 単位 m。詳細は ExecuteEscapeAction の forward_first のコメント。
  const double escape_forward_first_clear_m =
    this->declare_parameter<double>("escape_forward_first_clear_m", 0.0);
  // 【脱出の解除に要る前進量・2026-08-20】既定 3.0 ＝ 挙動不変。単位 m。
  // 「最後退地点から」測る（基準点は変えない）。詳細は condition_nodes.cpp のコメント。
  const double escape_release_progress_m =
    this->declare_parameter<double>("escape_release_progress_m", 3.0);
  // 【脱出まわりの3件・2026-08-23 クラウド run32（1回の接触から219秒の復帰）から】
  // ① 前方が塞がっているとき前進の速度を出さない[m]。0 で無効（既定）。
  //    run32 は `🛣️ 前方の空き 0.60m` を自分で publish しながら +2.000m/s を出し続けた。
  const double escape_forward_clear_gate_m =
    this->declare_parameter<double>("escape_forward_clear_gate_m", 2.0);
  // ② heading_abort で打ち切られた後退を「塞がっていた」と数えない。0 で無効（既定）。
  //    打ち切りが自分で次回の抑止を無効化する自己強化ループを切る。
  const double escape_reverse_blocked_skip_on_abort =
    this->declare_parameter<double>("escape_reverse_blocked_skip_on_abort", 1.0);
  // 【戻り切れる分だけ許す・2026-08-20】0.0 で無効（挙動不変）。単位 m/s。
  // **車体が実際に横へ戻れる速さ**を入れる（指令の offset_rate ではない）。
  // 詳細は update_corridor_bounds の retreat_ub のコメント。
  const double corridor_retreat_rate_mps =
    this->declare_parameter<double>("corridor_retreat_rate_mps", 0.0);
  // 【着手の側を到達地点の広さで選ぶ・2026-08-21】0.0 で無効（挙動不変）。単位 m。
  // 到達地点(マニューバ長先)の左右の許容差がこの値を超えたときだけ、広い側を採る。
  const double overtake_side_arrival_bias_m =
    this->declare_parameter<double>("overtake_side_arrival_bias_m", 0.0);
  // 【ヘアピン追い越し禁止帯・2026-08-18】既定 -1 ＝ 無効。詳細は update_overtake_viability。
  overtake_forbid_s_min_ = this->declare_parameter<double>("overtake_forbid_s_min", -1.0);
  // 【禁止帯の「復活」にも持続を要求する・2026-08-20】既定 0.0 ＝ 従来（1tickで復活）。
  // 詳細は update_overtake_viability の rival_dead_ のコメント。
  overtake_forbid_revive_sec_ =
    this->declare_parameter<double>("overtake_forbid_revive_sec", 0.0);
  overtake_forbid_s_max_ = this->declare_parameter<double>("overtake_forbid_s_max", -1.0);
  // 【横応答時間 T・2026-08-17】着手ゲートは実質 need_room = T*closing + need_sep。
  // 既定 3.5 は従来どおり。詳しい経緯は l_response を計算している箇所のコメント。
  // ⚠️ 既定値は下の kLateralResponseSec と**同じ値**にすること。あちらは無名名前空間で
  //    この関数より後に宣言されているので、ここからは参照できない。
  const double lateral_response_sec =
    this->declare_parameter<double>("lateral_response_sec", 3.5);
  // 追い越し予定地点の得点で、横余地をどこまで評価するか[m]。1.8 は従来どおりで
  // 挙動不変（＝1.8m以上の候補が全部同点になる）。根拠は update_pass_plan の
  // 「幅の寄与を頭打ちにしない」コメント。
  const double pass_room_score_cap =
    this->declare_parameter<double>("pass_room_score_cap", 1.8);
  // 【止まらない・2026-08-08】巡航の最低速度[km/h]と緊急停止の禁止。
  // 詳細は apply_min_cruise_speed のコメント。0 / false で従来動作。
  const double min_cruise_speed_kmh =
    this->declare_parameter<double>("min_cruise_speed_kmh", 15.0);
  min_cruise_speed_mps_ = std::max(0.0, min_cruise_speed_kmh / 3.6);
  forbid_emergency_stop_ =
    this->declare_parameter<bool>("forbid_emergency_stop", true);
  RCLCPP_WARN(this->get_logger(),
              "🚦 最低速度 %.1fkm/h (%.2fm/s) / 緊急停止 %s（後退中も含む）",
              min_cruise_speed_kmh, min_cruise_speed_mps_,
              forbid_emergency_stop_ ? "禁止" : "許可");

  // 【他車に挟まれて動けない(pin)の検知・2026-08-09 race57 で追加】
  // race57 は T8 (s=279m) で相手2台が停止したまま居座り、自車がその間に挟まった。
  // 実測(rosbag2_autoware(57).mcap, 停止した186.8秒間):
  //     d3 との距離 1.81〜5.23m（99%が3m以内）／ d2 との距離 最短1.23m（82%が3m以内）
  //     control_cmd は speed 1.50〜9.17m/s・accel +1.37m/s² を **全区間** 出し続け
  //     車は正味 1.37m しか動かなかった
  // それでも bt_navigator は 187秒ずっと blocking_gap=-1.00m（前方車なし）だった。
  // 原因は update_front_vehicle の前方車判定が弧長/自車前方成分の帯だけを見ており、
  // 真横〜斜めに居る車が1台も入らないこと。**目の前1.2mに2台居るのに「前は空いて
  // いる」と判定してフルスロットルで押し続けた3分間**が Lap2 の292秒を作った。
  // 追い越し対象の選定（front_vehicle_*）は従来どおり前方だけを見る。ここで足すのは
  // 「実距離で近い車が居て、自車がまったく動けていない」という別の観測。
  pin_radius_m_ = this->declare_parameter<double>("pin_radius_m", 3.0);
  pin_ego_speed_mps_ = this->declare_parameter<double>("pin_ego_speed_mps", 0.3);
  pin_duration_sec_ = this->declare_parameter<double>("pin_duration_sec", 2.0);
  // 挟まれているあいだの前進上限。0 にはしない（[[stopping_costs_15_seconds]]:
  // 完全に止めると復帰に10秒以上かかる）。押し続けても動かないことは実測済みなので、
  // 「押す力を捨てる」のではなく「壁と相手を削りながら全開で押す」のをやめるだけ。
  pin_creep_speed_mps_ = this->declare_parameter<double>("pin_creep_speed_mps", 1.0);
  // 【2026-08-12 race104】pin は前進を絞る機構なので前方に車が居ることを必須にする。
  // false で従来（全方位の実距離のみ）へ戻る。経緯: memory/pin_fires_on_the_car_behind.md
  pin_require_ahead_ = this->declare_parameter<bool>("pin_require_ahead", true);
  // 【横に出切るまで詰めない・2026-08-09 race57 で有効化】
  // ExecuteOvertakeAction の speed_cap は最終段の最低速度に上書きされて一度も
  // 車に届いていなかった。詳細は apply_min_cruise_speed のコメント。
  close_quarters_min_mps_ =
    this->declare_parameter<double>("close_quarters_min_mps", 1.0);
  // 【近接保護を実測の車間で決める・2026-08-09 race67 で追加】
  // close_quarters_cap は追い越し枝でしか書かれないので、EmergencyStop/Follow の
  // tick では床が満額になり、前方2mの車へ 4.17m/s で突っ込んでいた（85件/965件）。
  // 詳細は apply_min_cruise_speed() のコメント。どちらも 0 で従来動作。
  close_quarters_release_gap_m_ =
    this->declare_parameter<double>("close_quarters_release_gap_m", 0.0);
  emergency_release_gap_m_ =
    this->declare_parameter<double>("emergency_release_gap_m", 0.0);
  // 【床の解除を停止距離で決める・2026-08-15】
  // 緊急制動(IsCollisionImminent)を停止距離ベースにしても効かなかった理由がここにある。
  // 新判定は **接近が速いほど遠くで撃つ** が、床の梯子は固定の車間で決まるので
  // **遠いほど床が高い**（gap>=6.0m→4.17 / 3.5-6.0→3.0 / <3.5→前車速度）。
  // 実測（2つの独立したハーネス）:
  //     発火時の車間が >=6.0m の帯: こちら 6/10 / 別セッション 14/18 (78%)
  //     EmergencyStop 指令の **83%** が床に持ち上げられている（別セッション計測）
  //   例: 🛑 gap=7.17m -> v_target=4.13 → 🚦最低速度15.0km/h適用 → 📤 v_traj=0.75→4.17
  // ＝ **床を直さない限り、制動側を何にしても相殺される。**
  // A/B の実測でも 14ペアで有意差ゼロ（crash罰秒 p=0.073、総罰秒と1周あたり秒は悪化側）。
  //
  // ここでは解除の車間を、緊急制動と**同じ式**で伸ばす。既定 0.0 で従来動作。
  // 床は 0 ではなく **前車の速度** にするので、走り去る相手の後ろで自分だけ止まる形には
  // ならない（gap<3.5m で既に同じ実装が入っており、その拡張にあたる）。
  // ⚠️ 床を丸ごと外すのは過去に大退行している（床なしの race49 は v<0.5 が 69.4%）。
  min_cruise_brake_release_decel_ =
    this->declare_parameter<double>("min_cruise_brake_release_decel", 0.0);
  min_cruise_brake_release_standoff_ =
    this->declare_parameter<double>("min_cruise_brake_release_standoff", 2.0);
  // 【グリッドでは下限が接触を作る・2026-08-09 実測】詳細は apply_min_cruise_speed。
  min_cruise_start_window_m_ =
    this->declare_parameter<double>("min_cruise_start_window_m", 100.0);
  const double min_cruise_start_kmh =
    this->declare_parameter<double>("min_cruise_start_kmh", 0.0);
  min_cruise_start_mps_ = std::max(0.0, min_cruise_start_kmh / 3.6);
  RCLCPP_WARN(this->get_logger(),
              "🚦 スタート窓 %.0fm は最低速度 %.1fkm/h (%.2fm/s)（%s）",
              min_cruise_start_window_m_, min_cruise_start_kmh, min_cruise_start_mps_,
              min_cruise_start_window_m_ > 0.0 ? "有効" : "無効=常時15km/h");
  pin_since_ = this->now();
  RCLCPP_WARN(this->get_logger(),
              "🧲 挟まれ検知: 半径%.1fm / 自車%.2fm/s 未満が%.1f秒 -> 前進を%.1fm/s に制限 (%s)",
              pin_radius_m_, pin_ego_speed_mps_, pin_duration_sec_, pin_creep_speed_mps_,
              pin_radius_m_ > 0.0 ? "有効" : "無効");

  const double corridor_margin = this->declare_parameter<double>("corridor_margin", 0.8);
  // 【壁越しの他車を拾わない】他車はベース軌道への最近傍投影だけで判定しており、
  // 間に壁があるかは見ていない。占有格子の実測コリドー半幅は中央値2.50m/p5 1.99mなので、
  // 既定の3.0mでは自車コリドーの外＝壁の向こう側を走る車まで追い越し対象になり、
  // 存在しない相手を避けようとして横へ寄り壁へ当たる。コリドー内に収まる値にする。
  const double rival_lateral_tolerance =
    this->declare_parameter<double>("rival_lateral_tolerance", 2.0);
  // 【スタック脱出（RecoveryLayer）】壁衝突等でego_speedが張り付いたことを検知し、
  //   後退なし（v_min=0固定のため）で横オフセット+低速前進による脱出を試みる。
  //   詳細はIsStuck/EscapeManeuverActionのヘッダーコメント参照。
  // 【層を減らす A/B・2026-08-08】既定は true ＝ 現行構成と完全に同一。
  // false にすると、そのノードが常に FAILURE を返して Fallback が下の層へ落ちる。
  // 追い越しを切れば FollowLayer（前方車へ速度を合わせる）へ、脱出を切れば
  // RecoveryLayer 自体が成立せず SafetyLayer/DrivingLayer だけで走る。
  const bool enable_overtake = this->declare_parameter<bool>("enable_overtake", true);
  const bool enable_stuck_recovery = this->declare_parameter<bool>("enable_stuck_recovery", true);
  if (!enable_overtake) {
    RCLCPP_WARN(this->get_logger(), "⚙️ 追い越し層を無効化した（enable_overtake=false）");
  }
  if (!enable_stuck_recovery) {
    RCLCPP_WARN(this->get_logger(), "⚙️ 脱出層を無効化した（enable_stuck_recovery=false）");
  }
  // 【★壁擦り検知・2026-08-29】既定 0.0 ＝ 無効（挙動不変）。自車の左右の空き−半幅が
  // これ未満の状態が scrape_duration 続き、かつ **v>0.5（動いている）** なら復帰へ。
  // 速度だけの検知（v<0.3 が 2秒）では、壁を擦りながら 7-10m 動く型を永久に拾えない。
  const double scrape_clearance = this->declare_parameter<double>("scrape_clearance", 0.0);
  const double scrape_duration = this->declare_parameter<double>("scrape_duration", 1.5);
  const double scrape_cooldown = this->declare_parameter<double>("scrape_cooldown", 10.0);
  const double stuck_speed_threshold = this->declare_parameter<double>("stuck_speed_threshold", 0.3);
  const double stuck_duration = this->declare_parameter<double>("stuck_duration", 2.0);
  const double stuck_release_speed_threshold = this->declare_parameter<double>("stuck_release_speed_threshold", 1.0);
  const double stuck_moving_threshold = this->declare_parameter<double>("stuck_moving_threshold", 2.0);
  // MainTree のゲート専用のより長い閾値。前方車の後ろでTTC停止しただけの正常な状態を
  // 「スタック」と見なして後退を始めないようにする（stuck_duration=1.5sだと通常の
  // 渋滞停止が毎回スタック扱いになり、3台走行で周回数が半減するのを実測）。
  // ライバルが居ない壁スタックは SafetyLayer がそもそもFAILUREなので RecoveryLayer に
  // 到達でき、そちらは従来どおり短い stuck_duration で反応する。
  const double hard_stuck_duration = this->declare_parameter<double>("hard_stuck_duration", 6.0);
  const double escape_offset = this->declare_parameter<double>("escape_offset", 1.5);
  const double escape_side = this->declare_parameter<double>("escape_side", -1.0);
  const double escape_offset_rate = this->declare_parameter<double>("escape_offset_rate", 0.5);
  const double escape_maneuver_length = this->declare_parameter<double>("escape_maneuver_length", 8.0);
  const double escape_speed = this->declare_parameter<double>("escape_speed", 8.0);
  // 壁に刺さった状態は横オフセット前進だけでは抜けられないため、まず少し後退する。
  // 実際の後退は mpc_controller が代行する（MPCは弧長パラメータ化で後退不可）。
  const double escape_reverse_sec = this->declare_parameter<double>("escape_reverse_sec", 1.5);
  const double escape_forward_sec = this->declare_parameter<double>("escape_forward_sec", 2.5);
  const double escape_forward_progress_m =
    this->declare_parameter<double>("escape_forward_progress_m", 0.5);
  // 【直線ゲート・後退操舵】behavior_tree.xml が {param_*} で参照しているのに
  // ここで declare/bridge されていなかった5つ。Blackboard にキーが無いと
  // getInput が失敗し、yaml の値ではなく action_nodes.cpp のハードコード既定が
  // 使われる。実測(2026-07-29 run 20260729-194416)では racing.yaml が
  // min_straight_margin=3.0 と書いているのに既定の10.0が効いており、必要直線長が
  // 15+3=18m ではなく 15+10=25m になっていた。この長さの直線は現行の参照線
  // (traj_mincurv_opt, 閾値0.06)では1周に1箇所しかなく、追い越しはほぼ常に
  // 「直線待ち」で見送られていた。
  const double min_straight_margin = this->declare_parameter<double>("min_straight_margin", 10.0);
  const double max_entry_m = this->declare_parameter<double>("max_entry_m", 8.0);
  const double stopped_rival_speed = this->declare_parameter<double>("stopped_rival_speed", 1.5);
  const double low_speed_overtake_speed =
    this->declare_parameter<double>("low_speed_overtake_speed", 4.0);
  // 追い越しを断念したときに見込む減速度。SafetyLayer を降ろす条件の保険側。
  overtake_abort_decel_ = this->declare_parameter<double>("overtake_abort_decel", 2.0);
  // ExecuteOvertakeAction の「詰めてよい限界車間」の計算にも使う（BT側から参照）。
  blackboard_->set("param_overtake_abort_decel", overtake_abort_decel_);
  // 【切り分け用】0以外にすると、ツリーの出力を無視してベース軌道を丸ごとこの量だけ
  // 横へずらして publish する。「MPCはずらした軌道に追従できるのか」だけを見るための
  // デバッグ経路（レース走行では必ず0）。詳細は on_timer の使用箇所を参照。
  debug_force_offset_ = this->declare_parameter<double>("debug_force_offset", 0.0);
  // 【2026-08-01 の変更を一括で無効化する・2026-08-02 追加】
  // スタート窓 / 封鎖の横位置チェック / 着手条件の相対速度基準 の3つを同時に切る。
  // これらは steer_rate_max 0.90 と**同じ壊れた測定方法**（基準を一度測って固定し、
  // 候補を別の時間帯に測る）で採用しており、その方法は 2026-08-02 の交互A/Bで
  // 逆の結論を出した実績がある。同一ビルドで交互に測り直すために用意する。
  // corridor_hold は元から実行時パラメータなので、そちらは別途 15.0 に戻して測る。
  legacy_before_0801_ = this->declare_parameter<bool>("legacy_before_0801", false);
  // Pure Pursuit へ渡さない区間[m]（参照線上の弧長）。end <= start で無効。
  pp_no_handover_start_ = this->declare_parameter<double>("pp_no_handover_start", 285.0);
  pp_no_handover_end_ = this->declare_parameter<double>("pp_no_handover_end", 320.0);
  debug_lattice_offset_ = this->declare_parameter<double>("debug_lattice_offset", 0.0);
  debug_lattice_length_ = this->declare_parameter<double>("debug_lattice_length", 25.0);
  // 【A/B用の実行時スイッチ・2026-08-01】記録したライバルのプロファイルから
  // 追い越し地点を先に決める方式を使うか。false なら従来どおり瞬間の幾何で判断する。
  // 走行中に ros2 param set で切り替えられるので、ビルドし直さずに対で比較できる。
  // 【既定は false のまま・2026-08-01】予定地点方式は n=6 で中央値6.5・幅12、
  // 選定式を「自車が速い場所×距離割引」に直した版は n=3 で 2/9/21件（中央値9・幅19）と
  // さらに悪化した。基準値は 5/6/7（中央値6・幅2）。どちらも不採用。
  // 記録と選定のコードは残してあるが、有効にしてはいけない。理由は
  // [[overtake-night-20260801-all-attempts-failed]] を参照。
  use_planned_pass_ = this->declare_parameter<bool>("use_planned_pass", false);
  blackboard_->set("use_planned_pass", use_planned_pass_);
  const double reverse_steer_gain = this->declare_parameter<double>("reverse_steer_gain", 0.30);
  const double reverse_steer_max = this->declare_parameter<double>("reverse_steer_max", 0.45);
  // 【2026-08-12 race109】向きが60度以上崩れたときだけ使う操舵上限。
  // ⚠️ 使うのは**前進フェーズ**（向きの回復は前進で行う）。旧名 reverse_steer_recover_max
  //    は「後退の舵を開く」と誤読されるので 2026-08-12 に改名した。後退の舵は
  //    reverse_steer_max(0.15rad) のまま据え置きで、開く案は否決済み。
  // reverse_steer_max と同値にすれば従来動作。経緯: action_nodes.cpp の該当分岐
  const double heading_recover_steer_max =
    this->declare_parameter<double>("heading_recover_steer_max", 0.45);
  // 【ブースト許可】前方にこの距離以内のライバルが居たらブーストを許可しない。
  // boost_supervisor 側の forward_clearance_m を置き換えるもの（あちらは V2X 配列から
  // 自車を除外しておらず、自車自身との車間0mで常に不許可になっていた）。
  boost_clearance_m_ = this->declare_parameter<double>("boost_clearance_m", 15.0);
  // スタート窓の前方クリアランス免除を、グリッド何番手まで認めるか。
  // 3 で従来どおり（＝常に免除）、0 で発進ブーストを一切撃たない。
  //
  // 【既定を 2 から 3 に戻した・2026-08-05 実レースで退行を確認】
  // 「P3 は前も横も塞がっているので発進ブーストは無意味」という理屈で 2 にしたが、
  // **直近の実レースは2本とも P3 スタートだった**（race26/27 のログに
  // 「グリッド位置 P3（前方に2台）」）。結果、旧方針で2回撃てていたブーストが
  // race27 では **0回** になった。撃てる状況自体は 196 tick あった。
  // さらにグリッド位置の確定が 19.9秒 と遅く、発進の機会をその間に逃していた。
  // 無駄撃ちを1回減らすつもりが全部撃たなくなったので、この判定は既定で無効にする。
  // 窓(s=26-63 / 132-167)と速度(<=6.5m/s)による選別だけを残す。
  start_boost_max_grid_ = this->declare_parameter<int>("start_boost_max_grid", 3);
  // 【2026-08-12 race104】スタート窓は前方ギャップ判定を丸ごと迂回しており、
  // 真正面1.04mでブーストが発火して追突した。0 で従来動作へ切り戻し。
  start_boost_min_gap_m_ = this->declare_parameter<double>("start_boost_min_gap_m", 3.0);
  // 【2026-08-12 第2版】pin を発動させる前方車の横成分の上限。実測で発火5件中3件が
  // 横1.7-2.4m の「真横に居るだけ」だった。0 以下で横を見ない（第1版へ切り戻し）。
  pin_lateral_max_m_ = this->declare_parameter<double>("pin_lateral_max_m", 1.5);
  // 【2026-08-12】ヨーで車体の張り出しが半幅を超えるぶんをコリドーから引く。
  // 0 で無効（切り戻し）。上限は T4 の p99 相当。
  offset_yaw_margin_scale_ = this->declare_parameter<double>("offset_yaw_margin_scale", 1.0);
  offset_yaw_margin_max_m_ = this->declare_parameter<double>("offset_yaw_margin_max_m", 0.45);
  blackboard_->set("param_time_to_collision", time_to_collision);
  blackboard_->set("param_emergency_brake_decel", emergency_brake_decel);
  blackboard_->set("param_emergency_brake_standoff", emergency_brake_standoff);
  blackboard_->set("param_target_distance", target_distance);
  blackboard_->set("param_offset_d", offset_d);
  blackboard_->set("param_maneuver_length", maneuver_length);
  blackboard_->set("param_offset_rate", offset_rate);
  blackboard_->set("param_overtake_safety_margin", overtake_safety_margin);
  blackboard_->set("param_overtake_time_to_collision", overtake_time_to_collision);
  blackboard_->set("param_max_lateral_accel", max_lateral_accel);
  blackboard_->set("param_target_speed", target_speed);
  blackboard_->set("param_release_gap", release_gap);
  blackboard_->set("param_lateral_clear_margin", lateral_clear_margin);
  blackboard_->set("param_blockade_cluster_gap", blockade_cluster_gap);
  blackboard_->set("param_min_overtake_clearance", min_overtake_clearance);
  blackboard_->set("param_min_overtake_clearance_floor", min_overtake_clearance_floor);
  blackboard_->set("param_overtake_need_room_sep_scale_not_closing",
                   overtake_need_room_sep_scale_not_closing);
  blackboard_->set("param_overtake_both_stopped_closing_sec",
                   overtake_both_stopped_closing_sec);
  blackboard_->set("param_corridor_retreat_rate_mps", corridor_retreat_rate_mps);
  blackboard_->set("param_overtake_side_arrival_bias_m", overtake_side_arrival_bias_m);
  blackboard_->set("param_escape_forward_first_clear_m", escape_forward_first_clear_m);
  blackboard_->set("param_escape_release_progress_m", escape_release_progress_m);
  blackboard_->set("param_escape_forward_clear_gate_m", escape_forward_clear_gate_m);
  blackboard_->set("param_escape_reverse_blocked_skip_on_abort",
                   escape_reverse_blocked_skip_on_abort);
  blackboard_->set("param_lateral_response_sec", lateral_response_sec);
  blackboard_->set("param_pass_room_score_cap", pass_room_score_cap);
  // 実測の空きを脱出方向の判定に使うか。既定 false ＝従来どおり（挙動不変）。
  // 【既定を 0.0 -> 1.0 へ・2026-08-08】脱出の左右判定に、参照線基準の投影ではなく
  // mpc_controller が占有格子から車体基準で測った実測値を使う。
  // race46 で 14件を占有格子の真値と突き合わせた結果（レース25の87件と同じ傾向）:
  //     申告 左1.29/右0.91  実測 左2.35/右4.90   ← 逆の側を選ぶ
  //     申告 左-1.83/右4.32 実測 左2.80/右8.00   ← 「壁の中」と言う場所に2.8mある
  //   申告値の左右合計は常に 2.2〜2.6m で一定（＝コリドー幅から ego_lat を引いただけ）
  //   なのに真値の合計は 6〜12m。物理的に広い側を当てられたのは 10/14 (71%)。
  // 実測値の配信・購読・利用は既に実装済みで、既定が 0.0 で使われていなかっただけ。
  blackboard_->set("param_use_measured_free_space",
                   this->declare_parameter<double>("use_measured_free_space", 1.0));
  // 前方に車が居て詰まったとき、片側にこれだけ空いていれば「待つ」をやめて避けて通る[m]。
  // 0 で無効（既定＝従来どおり待つ）。根拠は condition_nodes.cpp の「避けて通れるなら
  // 打ち切らない」コメント。
  blackboard_->set("param_escape_blocked_min_room",
                   this->declare_parameter<double>("escape_blocked_min_room", 0.0));
  // 【打ち切りの原因が居なくなったら抑止を解除する・2026-08-09 race59 の敗北で追加】
  // 前方車を理由に脱出を打ち切ると 10秒 再発動しないが、その車が走り去った後も
  // 抑止だけが残る。race59 は T7 入口でこれに 7回・計84.6秒（レースの17%）を空費した。
  // 前方車が窓の外に居続けた時間がこの値[s]を超えたら抑止を捨てる。0 で従来動作。
  // 詳細は condition_nodes.cpp の IsStuck::tick() のコメント。
  blackboard_->set("param_escape_suppress_release_sec",
                   this->declare_parameter<double>("escape_suppress_release_sec", 0.5));
  // 【止まったままなら諦めの抑止も解除する・2026-08-12 race114/116/117 で追加】
  // 「諦め」の抑止は「通常走行へ返せばMPCが線へ戻せる」が前提だが、鼻先を壁へ
  // 突っ込んだ状態では通常走行は何もできず、指令9.60m/s のまま実車速0.00m/s で
  // 抑止明けを待つだけになる。この時間だけ完全停止が続いたら抑止を捨てる[s]。
  // 実測の空費: race115(6周) 0秒 / race116(5周) 19秒 / race117(5周) 63秒 / race114(1周) 116秒。
  // 動けてさえいれば発動しないので、最良の race115 では挙動が変わらない。
  // 0 で従来動作。詳細は condition_nodes.cpp の IsStuck::tick() のコメント。
  blackboard_->set("param_escape_giveup_release_stopped_sec",
                   this->declare_parameter<double>("escape_giveup_release_stopped_sec", 2.0));
  // 【諦めの距離閾値・2026-08-17】既定 5.0 は従来どおり。実戦42本の『諦め』246件は
  // 正味移動が二峰性（0.0-0.5m が 30.5% / 4.5-5.0m が 36.2%）で、**4.5m 以上動いて
  // いたのに諦めた件が 49.2%**。相の実測（後退2.03m / 前進0.21m ＝ 1サイクル約1.8m）
  // から 12秒で出せる正味は約3.3m なので、**5.0m は構造的に届かない**。
  // 下げると「本当に詰まっている」ときだけ諦める。詳細は condition_nodes.cpp。
  blackboard_->set("param_escape_giveup_progress_m",
                   this->declare_parameter<double>("escape_giveup_progress_m", 5.0));
  // 【脱出方向の反転を止める・2026-08-09 race66 の壁接触の分類で追加】
  // 壁への接触は全部リカバリー中の這い速度(1.10-1.20m/s)で起きており、原因は
  // free_space_* のノイズで脱出方向が反転して車が左右に振られること。
  // 詳細は action_nodes.cpp の kSideSwitchMarginM のコメント。1.0/1.0 で従来動作。
  // 【壁に触れる前に後退をやめる・2026-08-09 race68 の壁接触で追加】
  // /localization/free_space の 8本の最小値がこれを下回ったら後退フェーズを打ち切る。
  // 詳細は action_nodes.cpp の「壁に触れる前に後退をやめる」コメント。0 で無効。
  blackboard_->set("param_escape_wall_abort_clearance_m",
                   this->declare_parameter<double>("escape_wall_abort_clearance_m", 0.0));
  // 【深い楔（|e_psi|>60度）での後退の舵スケール・2026-08-18】1.0 で従来どおり、
  // 0.0 で「楔ではまっすぐ下がる」。詳細は action_nodes.cpp の該当コメント。
  blackboard_->set("param_escape_reverse_heading_scale",
                   this->declare_parameter<double>("escape_reverse_heading_scale", 1.0));
  // 【接触域の床ゼロ・2026-08-18】既定 0.0 ＝ 無効。詳細は apply_min_cruise_speed。
  min_cruise_contact_zero_gap_m_ =
    this->declare_parameter<double>("min_cruise_contact_zero_gap_m", 0.0);
  // 【3.00床の押し込み・2026-08-19】既定 0.0 ＝ 無効。
  min_cruise_ladder_rival_margin_ =
    this->declare_parameter<double>("min_cruise_ladder_rival_margin", 0.0);
  // 【向きの階段・2026-08-19】既定 0 ＝ 無効。詳細は action_nodes.cpp の前進相。
  blackboard_->set("param_escape_attempt_heading_step_deg",
    this->declare_parameter<double>("escape_attempt_heading_step_deg", 0.0));
  // 【穴1・穴2・2026-08-19】既定 0.0 ＝ 無効。詳細は各使用箇所。
  blackboard_->set("param_emergency_brake_envelope_decel",
    this->declare_parameter<double>("emergency_brake_envelope_decel", 0.0));
  blocking_latch_close_m_ =
    this->declare_parameter<double>("blocking_latch_close_m", 0.0);
  // 【スタートダッシュの横オフセット・2026-08-10】詳細は action_nodes.cpp の
  // start_dash_target のコメント。0 で無効。
  blackboard_->set("param_start_dash_offset_m",
                   this->declare_parameter<double>("start_dash_offset_m", 0.0));
  blackboard_->set("param_start_dash_end_m",
                   this->declare_parameter<double>("start_dash_end_m", 30.0));
  // +1 で左、-1 で右。既定は右。
  blackboard_->set("param_start_dash_side",
                   this->declare_parameter<double>("start_dash_side", -1.0));
  // この番手以上（＝前に車が居る）のときだけ寄る。P1 は避ける相手が居ない。
  blackboard_->set("param_start_dash_min_grid",
                   this->declare_parameter<double>("start_dash_min_grid", 2.0));
  // 真正面レイ(最大8m)がこれ以下なら「前が塞がっている」とみなす。
  // スタートダッシュ中、真横レイで見た障害物と車体側面のあいだに残す距離[m]。
  blackboard_->set("param_start_dash_wall_keep_m",
                   this->declare_parameter<double>("start_dash_wall_keep_m", 0.5));
  // 【③ 寄せ先に真横の相手が居るあいだは寄せを育てない・2026-08-24】
  // `start_dash_target` は側と振幅の**定数を返すだけ**で他車を一切見ない。註釈は
  // 「d2 がその横位置に来る時点で縦は +3.0m 先で接触距離 2.064m の外」と書いていたが、
  // 13走行の実測がこれを反証する（ピアの解析・run50-55 + 過去7本）:
  //     t=5..16s の d2 最接近が接触域(<2.064m)に入った走行 **9/13**（1.27-1.94m）
  //     最接近時の縦gap 0.55-0.69m ＝ **真横**、横差 1.63-1.72m
  //     ＝ 自車が -2.30m へ動くあいだに d2 自身が -3.54 → -2.37 と**左へ寄ってくる**
  //        （相手がラインへ合流する）。相手が動くので固定の幾何では守れない。
  // この箱[m]（|縦| と |横| の両方）に相手が居るあいだ寄せを**据え置く**。
  // 0.0 で無効（既定＝挙動不変）。側も振幅も変えない。
  boost_front_slow_gap_m_ =
    this->declare_parameter<double>("boost_front_slow_gap_m", 15.0);
  boost_front_slow_speed_mps_ =
    this->declare_parameter<double>("boost_front_slow_speed_mps", 3.0);
  // ★ブースト判定用の横フィルタ（§63）。0 = 従来（横不問）。1.5 で「同レーンの車だけ」。
  boost_front_lat_m_ =
    this->declare_parameter<double>("boost_front_lat_m", 0.0);
  blackboard_->set("param_start_dash_hold_box_m",
                   this->declare_parameter<double>("start_dash_hold_box_m", 0.0));
  // 発進ブーストを「横に出切るまで」待たせる閾値[m]。0 で従来どおり待たない。
  start_dash_boost_min_offset_m_ =
    this->declare_parameter<double>("start_dash_boost_min_offset_m", 0.0);
  // 【案 R・09-14 §129.4-B】発進窓では grid 上限の迂回（!front_valid / 15m 空き）を
  // 認めず start_boost_ok を要求する。0.0 で従来どおり。double で受けるのは
  // launch の $(env) が文字列を渡すため（bool だと "0.0" が真になる型の罠がある）。
  boost_start_require_grid_ =
    this->declare_parameter<double>("boost_start_require_grid", 0.0) > 0.5;
  blackboard_->set("param_escape_side_switch_margin_m",
                   this->declare_parameter<double>("escape_side_switch_margin_m", 1.0));
  blackboard_->set("param_escape_side_switch_hold_sec",
                   this->declare_parameter<double>("escape_side_switch_hold_sec", 1.0));
  // 【低速でコーナーの外側へ寄せる・2026-08-06 実測で追加】
  // 壁0.9m未満のサンプル1008件のうち1007件が v<2m/s、高速では0件。地点は
  // T2右(s=63-89) が747件で、s=74〜78 に集中し、自車は参照線の右へ1.31m（内側）。
  // 0 で無効（既定）。詳細は action_nodes.cpp の low_speed_corner_target。
  blackboard_->set("param_low_speed_corner_offset",
                   this->declare_parameter<double>("low_speed_corner_offset", 0.0));
  blackboard_->set("param_low_speed_corner_vmax",
                   this->declare_parameter<double>("low_speed_corner_vmax", 3.0));
  blackboard_->set("param_low_speed_corner_kappa",
                   this->declare_parameter<double>("low_speed_corner_kappa", 0.02));
  // 脱出の前進フェーズを「繋ぎ経路への追従」にするか。0 で従来の2項式（既定＝挙動不変）。
  blackboard_->set("param_escape_use_return_path",
                   this->declare_parameter<double>("escape_use_return_path", 0.0));
  // 【繋ぎ経路の始点接線を縮める・2026-08-11 race89 の実測で追加】
  // 3次エルミートは始点で自車の向きに接するので、壁を向いたまま繋ぐと経路自体が
  // 壁へ向かって出発する。実測では |方位誤差|>60度 から繋いだ4件が3秒で4〜5度しか
  // 戻らず、停止か後退に落ちた。cos(方位誤差) を接線の倍率にし、この値で下限を打つ。
  // 0 で無効（既定＝挙動不変）。⚠️ 高速では絶対に効かせない（キンクで e_y が反転した
  // 前科がある）ので、下の max_speed でゲートする。
  blackboard_->set("param_return_tangent_min",
                   this->declare_parameter<double>("return_tangent_min", 0.0));
  blackboard_->set("param_return_tangent_max_speed",
                   this->declare_parameter<double>("return_tangent_max_speed", 2.0));
  // 【後退フェーズを回頭量で終える・2026-08-11】単位は rad。0 で無効（既定＝挙動不変）。
  // 根拠と単体試験の数字は action_nodes.cpp の「回頭できたら時間を待たずに前進へ」参照。
  blackboard_->set("param_escape_reverse_yaw_target",
                   this->declare_parameter<double>("escape_reverse_yaw_target", 0.0));
  // 一度出した追い越しオフセットを引き戻さないための下限。ピークのこの割合を保持する。
  // 0 で無効（既定）。根拠は action_nodes.cpp の「一度出したら引き戻さない」コメント。
  blackboard_->set("param_overtake_commit_hold",
                   this->declare_parameter<double>("overtake_commit_hold", 0.0));
  blackboard_->set("param_overtake_commit_min",
                   this->declare_parameter<double>("overtake_commit_min", 1.0));
  // 追い越しの横オフセットが「何に拘束されたか」を1行で出す診断ログ。0 で無効（既定）。
  // 指令を潰しているのが live_allowed であることは実測済みだが、その live_allowed を
  // 作る sustain が先の狭さを shape で割って甘く見積もっているかは未検証で、
  // sustain / 生の room / live_allowed のどれもログに出ていない。
  blackboard_->set("param_debug_allowed_log",
                   this->declare_parameter<double>("debug_allowed_log", 0.0));
  // 掃引ガード。0.0 で無効（既定）。詳細は on_timer() 内のコメント。
  sweep_guard_horizon_s_ = this->declare_parameter<double>("sweep_guard_horizon_s", 0.0);
  sweep_guard_clearance_m_ =
    this->declare_parameter<double>("sweep_guard_clearance_m", 0.20);
  // ⚠️【到達不能な設定・2026-08-20 実測で判明】この値は**効かない**。
  // 補正量は `cut = min(max_correction, clearance - sweep_margin)` で、
  // sweep_margin >= 0 なので **cut <= clearance** が構造的な上限。
  // clearance=0.20 のまま max_correction を 0.40 にしても 0.20 を超えられない。
  // 実測（autoware(9)）も 0.05 / 0.10 / 0.15m と `0.20 - sweep_margin` に一字一句一致:
  //     余裕0.15 → 1.80→1.75  / 余裕0.10 → 1.80→1.70 / 余裕0.05 → 1.80→1.65
  // 誤解を避けるため既定を実効値と揃えた（挙動は変わらない）。補正を強めたいなら
  // 触るのは **clearance のほう**（ただし発火頻度も上がる）。
  sweep_guard_max_correction_m_ =
    this->declare_parameter<double>("sweep_guard_max_correction_m", 0.20);
  // 【診断レイの長さ・2026-08-20】0 以下で従来式。補正の権限とは無関係で、
  // 「掃引余裕」を何mまで測れるかだけを決める（詳細は tick 側のコメント）。
  sweep_guard_probe_m_ =
    this->declare_parameter<double>("sweep_guard_probe_m", 0.0);
  corridor_margin_low_speed_bonus_ =
    this->declare_parameter<double>("corridor_margin_low_speed_bonus", 0.0);
  corridor_margin_bonus_vmax_ =
    this->declare_parameter<double>("corridor_margin_bonus_vmax", 5.0);
  blackboard_->set("param_sweep_guard_clearance_m", sweep_guard_clearance_m_);
  blackboard_->set("param_sweep_guard_max_correction_m", sweep_guard_max_correction_m_);
  // 着手後は追従へ落とさない（＝速度を相手に合わせて落とさない）。0 で従来どおり。
  blackboard_->set("param_overtake_no_yield",
                   this->declare_parameter<double>("overtake_no_yield", 0.0));
  // 復帰を独立ノード(stuck_recovery)へ一本化するとき 1。こちらの脱出を完全に降ろす。
  // 0 で従来どおり（既定）。詳細は condition_nodes.cpp の IsStuck::tick 冒頭。
  blackboard_->set("param_use_external_recovery",
                   this->declare_parameter<double>("use_external_recovery", 0.0));
  // 【減速を早く緩くする・2026-08-06 実測】上位チームは相手の 15.7m 手前から減速を
  // 始めるのに対し、我々は 6.5〜9.6m まで詰めてから落としていた（減速開始時の車間、
  // race27:6.5 / race26:9.6 / 上位28:15.7m）。詰めてから止まるとそのまま0m/sになり
  // スタック検知(0.3m/s・1.5秒)に入る。実際 race26 ではスタック検知の80%が
  // 前方2.9mの状態だった。早く緩く合わせれば止まらずに済む。
  blackboard_->set("param_follow_target_gap",
                   this->declare_parameter<double>("follow_target_gap", 9.0));
  blackboard_->set("param_follow_gap_gain",
                   this->declare_parameter<double>("follow_gap_gain", 0.6));
  // 【車間を開けるのに止まる必要はない・2026-08-07 本番実測で追加】
  // 上の target_gap を大きくする対策は「早く」減速させたが、同時に「近づいた側で
  // 強く」も効いてしまい、race34 では相手が走り去っている最中に指令0を7回出した。
  // 相手より open_rate だけ遅い速度を追従指令の下限にする。詳細は
  // FollowVehicleAction::tick() のコメント。
  blackboard_->set("param_follow_open_rate",
                   this->declare_parameter<double>("follow_open_rate", 1.5));
  // 【車間が安全なうちは相手より遅く走らない・2026-08-09 race57/58 の実測で追加】
  // open_rate は「どこまで遅くしてよいか」の下限にすぎず、target_gap を割った瞬間から
  // 常に相手より遅い指令が出ていた（race58 実測: 車間 10-15m で下回り90%、6-10m で94%)。
  // 追い越し中の速度上限 v_safe は着手時の速度の約2.6倍に固定されるので、接近で
  // 捨てた速度がそのまま追い越しの上限になる。詳細は FollowVehicleAction::tick()。
  blackboard_->set("param_follow_hold_gap",
                   this->declare_parameter<double>("follow_hold_gap", 6.0));
  // 【緊急停止も相手の速度を下回らない・2026-08-07】同じ性質の欠陥が SafetyLayer にも
  // あった。詳細は EmergencyStopAction::tick() のコメント。0 で従来動作（必ず0まで落とす）。
  blackboard_->set("param_emergency_open_rate",
                   this->declare_parameter<double>("emergency_open_rate", 1.5));
  // 【打ち切り直後の見送りを「停止中だから」で消さない・2026-08-07】
  // 詳細は ExecuteOvertakeAction::tick() のコメント。0 で従来動作。
  blackboard_->set("param_overtake_retry_move_m",
                   this->declare_parameter<double>("overtake_retry_move_m", 3.0));
  blackboard_->set("param_corridor_margin", corridor_margin);
  blackboard_->set("param_rival_lateral_tolerance", rival_lateral_tolerance);
  blackboard_->set("param_enable_overtake", enable_overtake);
  blackboard_->set("param_enable_stuck_recovery", enable_stuck_recovery);
  blackboard_->set("param_scrape_clearance", scrape_clearance);
  blackboard_->set("param_scrape_duration", scrape_duration);
  blackboard_->set("param_scrape_cooldown", scrape_cooldown);
  blackboard_->set("param_stuck_speed_threshold", stuck_speed_threshold);
  blackboard_->set("param_stuck_duration", stuck_duration);
  blackboard_->set("param_stuck_release_speed_threshold", stuck_release_speed_threshold);
  blackboard_->set("param_stuck_moving_threshold", stuck_moving_threshold);
  blackboard_->set("param_hard_stuck_duration", hard_stuck_duration);
  blackboard_->set("param_escape_offset", escape_offset);
  blackboard_->set("param_escape_side", escape_side);
  blackboard_->set("param_escape_offset_rate", escape_offset_rate);
  blackboard_->set("param_escape_maneuver_length", escape_maneuver_length);
  blackboard_->set("param_escape_speed", escape_speed);
  blackboard_->set("param_escape_reverse_sec", escape_reverse_sec);
  blackboard_->set("param_escape_forward_sec", escape_forward_sec);
  blackboard_->set("param_escape_forward_progress_m", escape_forward_progress_m);
  blackboard_->set("param_min_straight_margin", min_straight_margin);
  blackboard_->set("param_max_entry_m", max_entry_m);
  blackboard_->set("param_stopped_rival_speed", stopped_rival_speed);
  blackboard_->set("param_low_speed_overtake_speed", low_speed_overtake_speed);
  blackboard_->set("param_reverse_steer_gain", reverse_steer_gain);
  blackboard_->set("param_reverse_steer_max", reverse_steer_max);
  blackboard_->set("param_heading_recover_steer_max", heading_recover_steer_max);
  // 【2026-08-12 race113】後退中にコース向きから何度ずれたら後退を打ち切るか[deg]。
  // 0 で無効（従来動作）。経緯: action_nodes.cpp の heading_abort
  blackboard_->set("param_escape_heading_abort_deg",
                   this->declare_parameter<double>("escape_heading_abort_deg", 60.0));
  // 【2026-08-13 race119】上の打ち切りを「前進が塞がっていた」ときに見送る抑制の上限[deg]。
  // ここを超えたら塞がっていても打ち切る。0 で上限なし（2026-08-13 以前の動作）。
  // 経緯: action_nodes.cpp の suppress_allowed
  blackboard_->set("param_escape_heading_suppress_max_deg",
                   this->declare_parameter<double>("escape_heading_suppress_max_deg", 65.0));
  // 【2026-08-13 race125】脱出の **前進** フェーズで舵の上限を開くずれ角[deg]。
  // 60 で従来動作（＝60度未満は 8.6度で飽和）。経緯: action_nodes.cpp の fwd_max
  blackboard_->set("param_escape_forward_steer_open_deg",
                   this->declare_parameter<double>("escape_forward_steer_open_deg", 20.0));
  // 【2026-08-13 race122-128】這っている間だけ指令オフセットを絞る。
  // 実効 offset = allowed * clamp(v / offset_speed_scale_v, offset_speed_scale_min, 1.0)
  // 0 で無効（従来動作）。経緯: action_nodes.cpp の「低速では指令オフセットを絞る」
  blackboard_->set("param_offset_speed_scale_v",
                   this->declare_parameter<double>("offset_speed_scale_v", 3.0));
  blackboard_->set("param_offset_speed_scale_min",
                   this->declare_parameter<double>("offset_speed_scale_min", 0.35));

  // 横オフセットの永続状態（レーン復帰の共有状態）と tick 周期を Blackboard へ。
  //   tick_dt はタイマー周期(100ms)と一致させること（レート制限の時間刻みに使用）。
  blackboard_->set("applied_offset", 0.0);
  blackboard_->set("tick_dt", 0.1);

  // 前方車両状態の初期値（未検知）を先に置いておく（条件ノードが空読みで落ちないように）
  blackboard_->set("front_vehicle_valid", false);
  blackboard_->set("front_vehicle_gap", std::numeric_limits<double>::max());
  blackboard_->set("front_vehicle_lateral", 0.0);
  blackboard_->set("front_vehicle_lateral_rel", 0.0);
  blackboard_->set("front_vehicle_closing_speed", 0.0);
  blackboard_->set("front_vehicle_still_sec", 0.0);
  // セーフティ判定専用（複数台封鎖対応、詳細は update_front_vehicle 参照）
  blackboard_->set("blocking_vehicle_valid", false);
  blackboard_->set("blocking_vehicle_gap", std::numeric_limits<double>::max());
  blackboard_->set("blocking_vehicle_closing_speed", 0.0);
  // 前方封鎖（密集した複数台）検知フラグ。詳細は update_front_vehicle / IsPathBlocked 参照
  blackboard_->set("path_blocked", false);
  // 他車に挟まれて動けない（詳細は update_front_vehicle の「実距離で挟まれを見る」）
  blackboard_->set("vehicle_pin_active", false);
  blackboard_->set("vehicle_pin_dist", -1.0);
  blackboard_->set("vehicle_pin_lateral_rel", 0.0);
  // 横に出切るまで詰めないための速度上限。ExecuteOvertakeAction が立てる。
  // 詳細は apply_min_cruise_speed の「下限が上限を上書きしていた」コメント。
  blackboard_->set("close_quarters_cap", std::numeric_limits<double>::max());
  // スタート窓（詳細はヘッダの start_distance_m_ のコメント）。odometry が来る前でも
  // 参照されうるので、ここで true にしておく。
  blackboard_->set("in_start_window", true);
  blackboard_->set("race_moving_started", false);
  blackboard_->set("ego_speed", 0.0);
  blackboard_->set("ego_speed_signed", 0.0);
  blackboard_->set("ego_lateral_from_base", 0.0);
  // コリドー未ロード時は制限なし扱い（従来動作）にフォールバックする。
  blackboard_->set("corridor_ub", 99.0);
  blackboard_->set("corridor_lb", -99.0);
  // 【各点のコリドーを配る・2026-08-02】従来はスカラー1個（自車位置での ub/lb）
  // しか渡していなかったため、回避経路は「着手地点で許された量」を最後まで
  // 一定で使い、**先で広がっても使い切れなかった**。実測ではこの制約で
  // 分離が 1.32m に留まり、必要な 1.45m に 13cm 届かない見送りが繰り返された。
  // corridor.csv は参照線と同じ350点で1:1に対応するので、そのまま配れる。
  blackboard_->set("corridor_points",
                   std::make_shared<std::vector<CorridorPoint>>(corridor_));
  blackboard_->set("tick_seq", tick_seq_);
  // IsStuck が毎tick更新する（MainTreeのゲートとして必ず評価されるため）。
  blackboard_->set("stuck_active", false);
  // 自分で緊急停止しているか。_prev は IsStuck が読む1tick前の値（tick 順の都合）。
  blackboard_->set("emergency_stop_active", false);
  blackboard_->set("emergency_stop_active_prev", false);
  // スタック episode の通し番号と、後退要求フラグ（EscapeManeuverAction が立てる）。
  blackboard_->set("stuck_episode", static_cast<uint64_t>(0));
  blackboard_->set("reverse_request", false);
  blackboard_->set("reverse_steer", 0.0);
  blackboard_->set("escape_direction", -1.0);

  // 【起動バナー・2026-07-30】追い越しの成否を左右する値だけをログ先頭に出す。
  // クラウド予選のログを後から読むとき、bt_navigator が起動していたのか、
  // どの速度上限で走っていたのかが一目で分かるようにするため。
  // （実際に「bt_navigator がプロセスに居ない」「speed_cap が 25km/h に張り付いていた」
  //   という2つの失敗を、走行後の rosbag 解析まで気づけなかった。）
  // target_speed が低いこと自体は異常ではない（25.0 は A/B の結果あえて残している値。
  // 経緯は racing.yaml の target_speed と、下の l_eff のコメントを参照）。
  RCLCPP_WARN(this->get_logger(),
              "OVERTAKE ACTIVE: target_speed=%.1fkm/h offset_d=%.2fm "
              "min_overtake_clearance=%.2fm maneuver_length=%.1fm detection=%.1fm",
              target_speed, offset_d, min_overtake_clearance, maneuver_length, target_distance);

  // パラメータからXMLのパスを取得
  this->declare_parameter<std::string>("bt_xml_path", "");
  std::string bt_xml_path = this->get_parameter("bt_xml_path").as_string();

  if (bt_xml_path.empty()) {
    RCLCPP_ERROR(this->get_logger(), "Behavior Tree XML path is empty! Check your launch/config file.");
    return;
  }

  // ツリーのビルド
  try {
    tree_ = factory_.createTreeFromFile(bt_xml_path, blackboard_);
    bt_loaded_ = true;
    RCLCPP_INFO(this->get_logger(), "Successfully loaded BT from: %s", bt_xml_path.c_str());
  } catch (const std::exception & e) {
    bt_loaded_ = false;
    RCLCPP_ERROR(this->get_logger(), "Failed to create Behavior Tree: %s", e.what());
    return;
  }

  // 【重要】以下は可視化・デバッグ専用であり、走行には一切不要。ツリー構築と同じ
  // try ブロックに入れていたため、Groot2Publisher の固定TCPポート衝突
  // （"Address already in use"）だけで bt_loaded_ が false に巻き戻り、正常に
  // 読み込めていたツリーごと無効化されて on_timer が毎tickスキップ、trajectory が
  // 一切発行されず mpc_controller が起動タイムアウトで落ちていた。複数台走行では
  // host networking で全車が同じポートを取り合うため、2台目以降が必ずこれで死ぬ
  // （dev2/dev3 の d2/d3 で実測）。既定で無効にし、有効化しても走行には影響しない
  // よう独立した try で囲う。
  const bool enable_groot2 = this->declare_parameter<bool>("enable_groot2", false);
  // 複数台で同時に有効化する場合は車両ごとに別ポートを与えること。
  const int groot2_port = this->declare_parameter<int>("groot2_port", 1667);
  // BTの全ノード遷移を標準出力へ流す。実測で1分あたり1万行以上出るため既定で無効。
  const bool enable_cout_logger = this->declare_parameter<bool>("enable_bt_cout_logger", false);

  if (enable_groot2) {
    try {
      groot2_publisher_ = std::make_unique<BT::Groot2Publisher>(
        tree_, static_cast<unsigned>(groot2_port));
      RCLCPP_INFO(this->get_logger(), "Groot2 publisher listening on port %d", groot2_port);
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(),
                  "Groot2 publisher disabled (%s). Driving is unaffected.", e.what());
    }
  }

  if (enable_cout_logger) {
    try {
      std_cout_logger_ = std::make_unique<BT::StdCoutLogger>(tree_);
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(), "BT cout logger disabled (%s).", e.what());
    }
  }
}

// -----------------------------------------------------------------------------
// コールバック関数群
// -----------------------------------------------------------------------------
void BtNavigatorNode::on_odometry(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  current_odom_ = msg;
  blackboard_->set("current_odom", current_odom_);

  // 自車の縦方向速度（追い越し判断・TTC計算で使用）
  const double vx = msg->twist.twist.linear.x;
  const double vy = msg->twist.twist.linear.y;
  blackboard_->set("ego_speed", std::hypot(vx, vy));

  // 【スタート窓の管理・2026-08-01】動き出してからの走行距離を積み、既定 60m を
  //  超えたら通常判定へ戻す。時間ではなく距離で見るのは、詰まって進めない場合に
  //  窓だけが先に閉じるのを避けるため。詳細はヘッダの start_distance_m_ のコメント。
  {
    constexpr double kStartWindowM = 60.0;
    const double x = msg->pose.pose.position.x;
    const double y = msg->pose.pose.position.y;
    // 【★シーン切替で状態を初期化・2026-09-07 §83】安全ゲート all はシーン間で車をテレポートするが、
    // BT の状態（IsStuck の has_moved_/継続秒・EscapeManeuver の cycle/型・ExecuteOvertake の打ち切り/
    // 見送り/倍率・EmergencyStop の凍結秒・スタート窓）が持ち越され、次シーンの発進 2 秒で
    // 「同じ場所で再発 cycle=3」の深い後退が出て test4 を落とした（p4S4/p4S5）。
    // レースにテレポートは無いので既定 0.0（無効）。ゲート profile で 8.0（MPPI の pit_rearm と同値）。
    // ★速度の不連続（1 tick で 3 m/s 以上落ちて 0 付近）も切替とみなす（§84）: 前シーンの終点が次の発進点に
    //   重なると位置の跳びでは検知できない（raceG_1 test6）。テレポートは速度を 0 に戻す。
    const double sp_now = std::hypot(vx, vy);
    // 0.3 s 窓の最大速度と比べる（自己位置推定がテレポート後の速度を数 tick かけて滑らせる）
    const double t_now = this->now().seconds();
    speed_hist_.emplace_back(t_now, sp_now);
    while (!speed_hist_.empty() && t_now - speed_hist_.front().first > 0.3) speed_hist_.pop_front();
    double v_max_win = 0.0;
    for (const auto & p : speed_hist_) v_max_win = std::max(v_max_win, p.second);
    const bool v_drop = (v_max_win - sp_now) > 3.0 && sp_now < 0.5;
    if (v_drop) speed_hist_.clear();
    if (scene_jump_m_ > 0.0 && has_last_xy_) {
      const double dj = std::hypot(x - last_x_, y - last_y_);
      if (dj > scene_jump_m_ || v_drop) {
        ++scene_epoch_;
        start_distance_m_ = 0.0;
        start_window_done_ = false;
        travelled_m_ = 0.0;
        race_moving_started_ = false;
        blackboard_->set("overtake_retry_scale", 1.0);
        blackboard_->set("overtake_retry_reset", false);
        RCLCPP_WARN(this->get_logger(),
                    "🔄 シーン切替 #%lu: 位置が %.1f m 跳んだ → BT 状態（スタック/脱出/追い越し/緊急停止/スタート窓）を初期化",
                    static_cast<unsigned long>(scene_epoch_), dj);
      }
    }
    blackboard_->set("scene_epoch", scene_epoch_);
    if (has_last_xy_) {
      const double d = std::hypot(x - last_x_, y - last_y_);
      // 位置飛びは無視。start_distance_m_ と違い、こちらは窓が閉じても積み続ける
      // （最低速度の除外窓は 60m より長く取りたい。理由は下の設定箇所のコメント）。
      if (d < 5.0) { travelled_m_ += d; }
    }
    if (!start_window_done_) {
      if (has_last_xy_) {
        const double d = std::hypot(x - last_x_, y - last_y_);
        if (d < 5.0) { start_distance_m_ += d; }   // 位置飛びは無視
      }
      if (start_distance_m_ > kStartWindowM) {
        start_window_done_ = true;
        RCLCPP_INFO(this->get_logger(),
                    "🏁 スタート窓を終了（%.0fm 走行）。以後は通常の封鎖/TTC判定に戻る。",
                    start_distance_m_);
      }
    }
    last_x_ = x; last_y_ = y; has_last_xy_ = true;
    blackboard_->set("in_start_window", !start_window_done_ && !legacy_before_0801_);
    // スタートダッシュのオフセット（FollowBaseTrajectoryAction）が使う走行距離。
    // 窓(60m)より短い距離で切りたいので、生の値をそのまま配る。
    blackboard_->set("start_distance_m", start_distance_m_);
    // グリッド位置（1=最前列…。0 は未確定）。スタート挙動を番手で分けるために配る。
    blackboard_->set("grid_position", static_cast<double>(grid_position_));
    {
      const bool fs_ok =
        (this->now() - free_space_stamp_).seconds() < 0.5 && free_space_front_ >= 0.0;
      blackboard_->set("free_space_front", fs_ok ? free_space_front_ : -1.0);
    }
    // 【一度でも走り出したか・2026-08-06 追加】
    // 「前の車も止まっているなら待たずに脱出する」の安全弁に使う。グリッドでは
    // 号砲まで全車が止まっているので、それだけを根拠にすると発進直後に後退する。
    // ⚠️ in_start_window は安全弁に使えない。あれは *走行距離* 60m で閉じるので、
    // 序盤で詰まると閉じない（実測 autoware(29).log: 窓が閉じたのは t=355秒。
    // 2回の長い停止 t=26 と t=198 は走行 38m / 44.7m で両方とも窓の中だった）。
    // 号砲後に一度でも速度が出ていれば、そこから先の停止はグリッドではない。
    constexpr double kRaceMovingSpeed = 2.0;
    if (!race_moving_started_ && std::hypot(vx, vy) > kRaceMovingSpeed) {
      race_moving_started_ = true;
      RCLCPP_INFO(this->get_logger(), "🏁 発進を確認（%.1fm/s）。以後の停止はグリッドではない",
                  std::hypot(vx, vy));
    }
    blackboard_->set("race_moving_started", race_moving_started_);
  }
  // 【符号付きの前後方向速度】IsStuck の解除判定専用。ego_speed は hypot で絶対値に
  // なっているため、後退中も「速く動いている」と評価されてしまう。実測ではこれが原因で、
  // 後退が 0.6m/s（stuck_release_speed_threshold）を超えた瞬間にスタック判定が解除され、
  // RecoveryLayer が止まり、脱出要求が途切れていた。つまり後退は効き始めた瞬間に
  // 自分で自分をキャンセルしており、毎回 1.6秒・0.7m で "request released" と
  // なって距離上限(2.0m)にも時間上限にも到達していなかった（2026-07-28、run 194502）。
  // 「回復した」とは前進していることであって、動いていることではない。
  // AWSIM は後退時に velocity_status を負で返すので、vx をそのまま使えば符号が付く。
  blackboard_->set("ego_speed_signed", vx);
}

void BtNavigatorNode::on_base_trajectory(const autoware_auto_planning_msgs::msg::Trajectory::SharedPtr msg)
{
  base_trajectory_ = msg;
  blackboard_->set("base_trajectory", base_trajectory_);
}

void BtNavigatorNode::on_rivals(const v2x_msgs::msg::V2XVehiclePositionArray::SharedPtr msg)
{
  update_front_vehicle(msg);
}

// -----------------------------------------------------------------------------
// 前方車両検知：ベース軌道への投影で「前方かつ最至近」の1台を選び、Blackboardへ集約
// -----------------------------------------------------------------------------
void BtNavigatorNode::update_front_vehicle(const v2x_msgs::msg::V2XVehiclePositionArray::SharedPtr & msg)
{
  // 自車位置・ベース軌道が未着ならまだ判断できない
  if (!current_odom_ || !base_trajectory_ || base_trajectory_->points.empty()) {
    return;
  }

  const auto & pts = base_trajectory_->points;
  const double ego_x = current_odom_->pose.pose.position.x;
  const double ego_y = current_odom_->pose.pose.position.y;

  // (1) ベース軌道の累積距離 s と、自車の最至近点インデックスを求める
  std::vector<double> s_dist(pts.size(), 0.0);
  for (size_t i = 1; i < pts.size(); ++i) {
    const double dx = pts[i].pose.position.x - pts[i - 1].pose.position.x;
    const double dy = pts[i].pose.position.y - pts[i - 1].pose.position.y;
    s_dist[i] = s_dist[i - 1] + std::hypot(dx, dy);
  }

  auto nearest_index = [&](double px, double py) -> size_t {
    size_t idx = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < pts.size(); ++i) {
      const double d = std::hypot(pts[i].pose.position.x - px, pts[i].pose.position.y - py);
      if (d < best) { best = d; idx = i; }
    }
    return idx;
  };

  // 軌道接線に対する法線成分の符号付き距離（横方向オフセット）。自車・他車どちらにも使う。
  auto compute_lateral = [&](size_t idx, double px, double py) -> double {
    size_t j = idx;
    if (j + 1 >= pts.size() && j > 0) { j -= 1; }
    if (j + 1 >= pts.size()) { return 0.0; }
    const double tx = pts[j + 1].pose.position.x - pts[j].pose.position.x;
    const double ty = pts[j + 1].pose.position.y - pts[j].pose.position.y;
    const double tlen = std::hypot(tx, ty);
    if (tlen <= 1e-3) { return 0.0; }
    const double nx = -ty / tlen;
    const double ny = tx / tlen;
    return (px - pts[idx].pose.position.x) * nx + (py - pts[idx].pose.position.y) * ny;
  };

  const size_t ego_idx = nearest_index(ego_x, ego_y);
  const double s_ego = s_dist[ego_idx];
  profile_track_length_ = s_dist.back();

  // 【プロファイルの定期出力・第1段階】30秒ごとに、溜まった各車の速度と走行ラインを
  // 出す。まだ挙動には使わない。狙いは「どこで相手が遅いか」「相手はどちら側を
  // 走るか」が実際に取れているかの確認。取れていれば第2段階で
  // 「速度差が大きく、相手の反対側に幅がある地点」を選んで着手できる。
  {
    const int now_sec = static_cast<int>(this->now().seconds());
    if (now_sec / 30 != profile_report_lap_) {
      profile_report_lap_ = now_sec / 30;
      for (const auto & [vid, bins] : rival_profile_) {
        int filled = 0;
        double v_min = 1e9, v_max = -1e9;
        size_t s_slow = 0;
        for (size_t i = 0; i < bins.size(); ++i) {
          if (bins[i].count < 2) { continue; }
          ++filled;
          const double vv = bins[i].speed_sum / bins[i].count;
          if (vv < v_min) { v_min = vv; s_slow = i; }
          v_max = std::max(v_max, vv);
        }
        if (filled > 5) {
          const double lat_slow = bins[s_slow].lat_sum / bins[s_slow].count;
          RCLCPP_INFO(this->get_logger(),
                      "📈 %s のプロファイル: %d/%zu ビン, 速度 %.2f-%.2f m/s, "
                      "最遅は s=%.0fm (%.2fm/s, その地点の走行ライン %+.2fm)",
                      vid.c_str(), filled, bins.size(), v_min, v_max,
                      s_slow * profile_bin_m_, v_min, lat_slow);
        }
      }
    }
  }
  // 自車が「ベース軌道の中心線から実際に今どれだけ横へ動けているか」。
  // ExecuteOvertakeAction が積み上げる applied_offset（先まで滑らかに伸びる目標オフセット）とは違い、
  // 自車の現在位置そのものの横ズレなので、IsCollisionImminent の横方向クリアランス判定に使う。
  const double ego_lateral = compute_lateral(ego_idx, ego_x, ego_y);

  // SafetyLayer が「自車の今の横位置と重なっている」と見なす許容幅。
  // param_lateral_clear_margin は ROS パラメータ由来で init_behavior_tree() 側で
  // Blackboard へ書き込み済み。
  double lateral_clear_margin = 1.0;
  blackboard_->get("param_lateral_clear_margin", lateral_clear_margin);

  const rclcpp::Time now = this->now();

  // (2) 各他車を軌道へ投影する。ここで2種類の集約を同時に行う：
  //   ・front_vehicle_*  … 前方(s_rel>0)かつ最至近の1台（追い越し対象の選定に使用）
  //   ・blocking_vehicle_* … 自車の現在の横位置と実際に重なっている(|ego_lateral-lateral|
  //     <= lateral_clear_margin)車の中で最至近の1台（SafetyLayerの緊急停止判定に使用）
  //   単一の「最至近1台」だけを見ていると、複数台が横に並んで進路を塞ぐ場面(gate1の
  //   全幅封鎖)で、たまたま選ばれたその1台がたまたま自車から横に離れていた場合に
  //   「クリアした」と誤判定し、実際に自車の真正面にいる別の車を完全に見落として
  //   衝突する。blocking_vehicle_* は front_vehicle_* とは独立に、配列内の全車を
  //   毎tick評価して求める。
  bool found = false;
  // 選ばれている1台が「経路上（線からの横距離が rival_lateral_tolerance 以内）」か。
  // 経路上の候補が1台でも現れたら、以後は経路上の候補だけで最至近を競わせる。
  bool best_on_path = false;
  double best_gap = std::numeric_limits<double>::max();
  double best_lateral = 0.0;
  double best_lateral_rel = 0.0;
  double best_closing = 0.0;
  double best_still_sec = 0.0;

  // 【自車の姿勢基準で測る相対横距離のための前計算・2026-07-31】
  // front_vehicle_lateral は「相手の位置での参照線からの横距離」、ego_lateral_from_base は
  // 「自車の位置での参照線からの横距離」。両者は別の弧長位置で測った値なので、
  // コースが曲がっていれば差を取っても実際の横方向の余裕にならない。
  // 実測(run 20260731-232249、相手が25m以内の756サンプル)では
  //     |ego_lat - front_lat| の中央値 0.57m
  //     自車姿勢基準の実横距離   の中央値 2.35m   （誤差 中央値-1.28m / p90 11.44m）
  // と系統的に過小評価しており、車間8m以内でも 0.54m 対 1.42m だった。
  // このため「実クリアランスが必要な1.45mに届かない」という観測はほぼ測定の誤りで、
  // 追突防止の速度制限が常時発動して前走車に張り付く原因になっていた。
  const double ego_yaw_now = [this]() {
    const auto & q = current_odom_->pose.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }();
  const double ego_cos = std::cos(ego_yaw_now);
  const double ego_sin = std::sin(ego_yaw_now);

  bool blocking_found = false;
  double best_blocking_gap = std::numeric_limits<double>::max();
  double best_blocking_closing = 0.0;

  // 【実距離で挟まれを見る・2026-08-09】下の front/blocking の集計は、どちらも
  // 「前方(long_rel > kFrontMinLongM もしくは s_rel > 0)」で足切りしてから始まる。
  // その足切りは正しい（真横の車を gap=0m の前走車として流すと完全停止する）が、
  // **どの集計にも入らない車ができる**という副作用がある。race57 ではそれが
  // 3分間の全開空回りになった。ここは足切りの前で、全車について自車中心からの
  // 実距離だけを取る。用途は「動けているか」の判定のみで、追い越しにも追従にも
  // 使わない（横に並んだ車で減速させると 2026-08-08 の完全停止が再発する）。
  double nearest_rival_dist = std::numeric_limits<double>::max();
  double nearest_rival_long = 0.0;
  double nearest_rival_lat = 0.0;
  // ③ 発進の寄せの据え置き判定（詳細は param_start_dash_hold_box_m のコメント）
  // ⚠️ bb_double はこの位置より後で定義されるので使えない（同種の註釈が :1917 にもある）
  // 【集計は常時・2026-08-24】箱の判定は**指令を変えない計測**なので param で囲わない。
  // 囲うと BASE 腕で「箱に相手が何秒居たのか」＝**被覆率が取れず**、A/B の希釈率を
  // 見積もれない（[[dilution_kills_the_ab]]: 被覆率を掛けずに必要本数を22→469本と
  // 誤ったことがある）。指令を変えるかどうかは action_nodes 側が param で決める。
  double sd_hold_box = 0.0;
  blackboard_->get("param_start_dash_hold_box_m", sd_hold_box);
  if (sd_hold_box <= 0.0) { sd_hold_box = 2.5; }   // 影計測の既定の箱
  bool sd_block_left = false, sd_block_right = false;
  double sd_block_long = 0.0, sd_block_lat = 0.0;
  // 【前方だけの最寄り・2026-08-12 race104 で追加】pin は「前進を絞る」機構なので、
  // 発動条件には **前に車が居ること** を要求する。詳細は下の pin 判定のコメント。
  double nearest_ahead_dist = std::numeric_limits<double>::max();

  // 前方封鎖（密集した複数台）検知用：前方にいる全車のsを集めておき、ループの後で
  // 隣接間隔を調べる。IsPathBlocked / path_blocked の詳細はヘッダーのコメント参照。
  std::vector<double> forward_s_list;

  double ego_speed = 0.0;
  blackboard_->get("ego_speed", ego_speed);

  // グリッド位置の確定用。前方(s_rel > kGridAheadMargin)にいる他車の台数を数える。
  // 真横に並んでいる車は s_rel ≒ 0 なので「前」には数えない。
  constexpr double kGridAheadMargin = 0.5;
  int ahead_count = 0;

  for (const auto & v : msg->vehicles) {
    // 自車自身を除外（IDが一致 or IDが無ければ位置が極端に近いもの）
    if (!ego_vehicle_id_.empty() && v.vehicle_id == ego_vehicle_id_) {
      continue;
    }
    const double vx_pos = v.position.x;
    const double vy_pos = v.position.y;
    if (ego_vehicle_id_.empty() && std::hypot(vx_pos - ego_x, vy_pos - ego_y) < 0.5) {
      continue;  // 距離ベースの自己除外フォールバック
    }

    // 挟まれ検知用の実距離。**この下のどの continue よりも前で取る**こと。
    // 前方/後方/横のどれであっても、動けないときは等しく障害物である。
    {
      const double d_real = std::hypot(vx_pos - ego_x, vy_pos - ego_y);
      const double long_rel = ego_cos * (vx_pos - ego_x) + ego_sin * (vy_pos - ego_y);
      // ③ 発進の寄せ: 側ごとに「箱の中に居るか」を集める（continue の前で取ること）。
      if (sd_hold_box > 0.0) {
        const double lat_rel_sd = -ego_sin * (vx_pos - ego_x) + ego_cos * (vy_pos - ego_y);
        if (std::abs(long_rel) <= sd_hold_box && std::abs(lat_rel_sd) <= sd_hold_box) {
          if (lat_rel_sd >= 0.0) {
            sd_block_left = true;
            sd_block_lat = (std::abs(sd_block_lat) < 1e-9) ? lat_rel_sd : sd_block_lat;
          } else {
            sd_block_right = true;
            sd_block_lat = (std::abs(sd_block_lat) < 1e-9) ? lat_rel_sd : sd_block_lat;
          }
          if (std::abs(long_rel) < std::abs(sd_block_long) ||
              std::abs(sd_block_long) < 1e-9) {
            sd_block_long = long_rel;
          }
        }
      }
      if (d_real < nearest_rival_dist) {
        nearest_rival_dist = d_real;
        nearest_rival_long = long_rel;
        nearest_rival_lat = -ego_sin * (vx_pos - ego_x) + ego_cos * (vy_pos - ego_y);
      }
      // 「進路を塞いでいる車」だけの最寄り。「最寄りが前か」ではなく「進路上にも
      // 車が居るか」を見るため別に持つ（前後を挟まれた本来の pin では最寄りが
      // 後ろの車でありうる）。
      //
      // 【横成分も見る・2026-08-12 第2版】第1版は long_rel > 0 だけを足したが、
      // pin_radius_m_ は全方位の半径なので **真横に居るだけの車** が残っていた。
      // 2台ハーネスの実測（run 20260812-094936）で発火5件を分解すると:
      //     最寄り2.09m 前後+1.17m → 横1.73m   ← 進路上にない
      //     最寄り1.07m 前後+0.45m → 横0.97m   ← 塞いでいる
      //     最寄り1.28m 前後+0.67m → 横1.09m   ← 塞いでいる
      //     最寄り2.52m 前後+1.33m → 横2.14m   ← 進路上にない
      //     最寄り2.61m 前後+1.02m → 横2.40m   ← 進路上にない
      // **5件中3件が真横**で、進路を塞いでいないのに前進を pin_creep_speed_mps へ
      // 絞っていた。racing.yaml のコメント自身が「真横の車で減速させると 2026-08-08 の
      // 完全停止が再発する」と警告している類型。車体が重なるのは
      // 自車半幅0.725 + 相手半幅0.725 = 1.45m 以内なので、既定 1.5m とする。
      const double lat_rel = -ego_sin * (vx_pos - ego_x) + ego_cos * (vy_pos - ego_y);
      if (long_rel > 0.0 &&
          (pin_lateral_max_m_ <= 0.0 || std::abs(lat_rel) <= pin_lateral_max_m_)) {
        nearest_ahead_dist = std::min(nearest_ahead_dist, d_real);
      }
    }

    const size_t vidx = nearest_index(vx_pos, vy_pos);
    // 【周回の巻き戻り】s は 0..track_length で一周して0へ戻るため、素の引き算では
    // スタート/ゴール線をまたいだ瞬間に符号が反転する。3m前方の車が -345m（＝後方
    // 扱いで無視）に、3m後方の車が +345m（＝前方扱い）になっていた。周長で正規化し
    // -L/2..+L/2 に収める。
    double s_rel = s_dist[vidx] - s_ego;  // 自車から見た軌道沿いの前方距離
    const double track_length = s_dist.empty() ? 0.0 : s_dist.back();
    if (track_length > 1e-3) {
      s_rel = std::fmod(s_rel + track_length * 0.5, track_length);
      if (s_rel < 0.0) { s_rel += track_length; }
      s_rel -= track_length * 0.5;
    }
    // 自車が横オフセット中は、生の中心線に対する最至近点探索が1tickだけぶれて
    // s_rel の符号が反転することがある。わずかな後方(-1.0m)まで許容し、
    // 「前方車が一瞬消えた」ように見えるのを防ぐ（下のミスストリークと二重の対策）。
    if (s_rel > kGridAheadMargin) {
      ++ahead_count;
    }

    if (s_rel <= -1.0) {
      continue;  // 明確に後方の車は追い越し対象外
    }

    // 【負の gap を下流へ流さない】上の -1.0m はインデックスのぶれを吸収するための
    // 許容であって「1m後方の車も追い越し対象」という意味ではない。生の s_rel をそのまま
    // gap として渡すと、IsRivalAhead は gap<detection_distance しか見ないため負の gap を
    // 通してしまい、真後ろの車に対して ExecuteOvertakeAction が回避オフセットを出す
    // （＝理由もなく横へ寄って壁へ当たる）。IsCollisionImminent も ttc=gap/closing が
    // 負になり緊急停止しうる。距離としては0以上に丸める。
    const double gap = std::max(0.0, s_rel);

    // 横方向オフセット d（軌道接線に対する法線成分の符号付き距離）
    const double lateral = compute_lateral(vidx, vx_pos, vy_pos);

    // 自車の姿勢を基準にした相手の相対横位置（+が左）。参照線を経由しないので
    // 弧長のズレとコース曲率の影響を受けない。上の前計算のコメント参照。
    // 【注意】これを「横方向の余裕」として使ってはいけない。相手が遠くカーブの先に
    // 居ると横成分が巨大になる（実測で中央値9.44m・最大38.86m）。2026-08-01 に
    // これで追突防止を判定して 16km/h のペナルティを 6件->11件に悪化させ差し戻した。
    const double lateral_rel =
      -ego_sin * (vx_pos - ego_x) + ego_cos * (vy_pos - ego_y);

    // 【走行プロファイルの記録・第1段階】挙動には一切使わず、溜めてログに出すだけ。
    // 速度は有限差分（下で veh_vx/veh_vy を出しているが、ここでは接線成分ではなく
    // 単純な速さで足りる）。ヘッダの RivalBin のコメント参照。
    if (profile_track_length_ > 1.0 && !v.vehicle_id.empty()) {
      auto it_prev = rival_prev_samples_.find(v.vehicle_id);
      if (it_prev != rival_prev_samples_.end()) {
        const double pdt = (now - it_prev->second.stamp).seconds();
        if (pdt > 1e-3 && pdt < 1.0) {
          const double sp = std::hypot(vx_pos - it_prev->second.x,
                                       vy_pos - it_prev->second.y) / pdt;
          if (sp < 20.0) {   // V2X の飛びを除外
            auto & bins = rival_profile_[v.vehicle_id];
            const size_t nb = static_cast<size_t>(
              std::ceil(profile_track_length_ / profile_bin_m_)) + 1;
            if (bins.size() != nb) { bins.assign(nb, RivalBin{}); }
            const size_t bi = std::min(
              nb - 1, static_cast<size_t>(s_dist[vidx] / profile_bin_m_));
            bins[bi].speed_sum += sp;
            bins[bi].lat_sum += lateral;
            bins[bi].count += 1;
          }
        }
      }
    }

    // 接近速度（closing speed）の推定：軌道接線方向での自車速度 - 他車速度。
    // 他車の速度は有限差分で推定する（vehicle_id ごとに直前サンプルを保持）。
    // 選定される/されないに関わらず全車のサンプルを更新しておくことで、
    // 「次tickにどの車が選ばれても」速度推定がいきなり0からにならないようにする。
    double veh_vx = 0.0, veh_vy = 0.0;
    auto it = rival_prev_samples_.find(v.vehicle_id);
    if (it != rival_prev_samples_.end()) {
      const double dt = (now - it->second.stamp).seconds();
      if (dt > 1e-3 && dt < 1.0) {  // 妥当な時間差のみ採用（ジャンプ/停滞を除外）
        veh_vx = (vx_pos - it->second.x) / dt;
        veh_vy = (vy_pos - it->second.y) / dt;
      }
    }
    rival_prev_samples_[v.vehicle_id] = RivalSample{now, vx_pos, vy_pos};

    // 【止まり続けている時間の推定・2026-08-06 本番敗北から追加】
    // 上の有限差分（veh_vx/veh_vy）は1tickぶんなので「止まっている」の判定には
    // 使えない。基準点から kStillMoveM 以上動いたときだけ基準点を打ち直し、
    // 打ち直しからの経過時間を止まり続けている時間とする。
    constexpr double kStillMoveM = 0.5;
    double veh_still_sec = 0.0;
    {
      auto it_still = rival_stillness_.find(v.vehicle_id);
      if (it_still == rival_stillness_.end()) {
        rival_stillness_[v.vehicle_id] = RivalStillness{now, vx_pos, vy_pos};
      } else {
        auto & st = it_still->second;
        if (std::hypot(vx_pos - st.anchor_x, vy_pos - st.anchor_y) > kStillMoveM) {
          st = RivalStillness{now, vx_pos, vy_pos};
        } else {
          const double el = (now - st.anchor_stamp).seconds();
          if (el > 0.0 && el < 600.0) { veh_still_sec = el; }
        }
      }
    }

    // 軌道接線方向へ射影
    size_t j = vidx;
    if (j + 1 >= pts.size() && j > 0) { j -= 1; }
    double tx = 1.0, ty = 0.0;
    if (j + 1 < pts.size()) {
      const double dx = pts[j + 1].pose.position.x - pts[j].pose.position.x;
      const double dy = pts[j + 1].pose.position.y - pts[j].pose.position.y;
      const double tlen = std::hypot(dx, dy);
      if (tlen > 1e-3) { tx = dx / tlen; ty = dy / tlen; }
    }
    const double veh_tangential = veh_vx * tx + veh_vy * ty;
    const double closing_speed = ego_speed - veh_tangential;  // 正なら自車が追いついている

    // 追い越し対象（前方かつ最至近の1台）
    //
    // 【真横の車を「前方0m」にしない・2026-08-08 実測で追加】
    // 上の gap は std::max(0.0, s_rel) で下を丸めており、-1.0 < s_rel <= 0 の車
    // ＝ **真横〜わずかに後ろ** の車が gap=0.00m の前走車として下流へ流れていた。
    // gap=0 は下流のどの層から見ても最大限の警戒値なので、横に並んだだけで
    //     🔥 前方 0.00m のライバルを捕捉
    //     🚗💨 車間追従: gap=0.00m -> v_cmd=0.00m/s (最終防衛線で停止)
    // となって完全停止する（実測 run 20260808-195316、スタート直後に発生し1周も
    // できなかった）。そこから IsStuck -> 脱出 -> 後方が塞がって後退できない、と
    // 連鎖する。真横の車に対して「追従」は定義できない。避けるかどうかは横方向の
    // 判定（sep / corridor）の仕事なので、縦方向の追従対象からは外す。
    //
    // 判定は弧長ではなく自車の姿勢基準で行う（弧長は曲率で符号がぶれる）。
    const double long_rel_for_front =
      ego_cos * (vx_pos - ego_x) + ego_sin * (vy_pos - ego_y);

    // 【遠方はコースが曲がっているので弧長で見る・2026-08-14 追加】
    // 上の姿勢基準は**近傍では正しい**（真横の車を前走車にしない）。しかし遠方に
    // 効かせると、**カーブの先に居る車が丸ごと見えなくなる**。コースは周回で曲がって
    // いるので、弧長で30-40m前方の車は自車の正面には居ない。
    // ★実測（8レース・bagで再現、「経路上(線から2.0m以内)に前方車が居る」時間に対して）:
    //     その全員が姿勢基準で消えていた時間 … race141 18.6% / race142 16.0% /
    //     race129 8.1% / race127 8.1% / 他 2.5-6.1%
    //     消えていた車の弧長gap … **中央 30.5-40.0m**（＝計画を立てたい距離帯そのもの）
    // ★切り替え半径の掃引（同8レース、新たに前方車として見えるようになる秒）:
    //     R=4m 147.0 / R=6m 147.0 / **R=8m 147.0** / R=12m 131.1 / R=20m 63.4
    //   便益は R<=8 で頭打ち（新たに見える車はすべて8m以遠）なので、
    //   **近傍の厳格判定を最大限残せる 8m** を既定にする。グリッドの車間は2-4.5mで、
    //   2026-08-08 の「真横の車が gap=0.00m の前走車になり完全停止」はこの内側の話。
    // ★病的ケース（弧長では至近 gap<5m なのに空間的に遠い >6m ＝ ヘアピンの向こう側）は
    //   **全半径で 0.0秒**。この周回にそういう折り返しは存在しない。
    // front_vehicle_arc_ahead_range=0 で従来（常に姿勢基準）へ切り戻せる。
    // d_real は上の「挟まれ検知用」ブロック内の局所変数なのでここでは取り直す。
    const double dist_real = std::hypot(vx_pos - ego_x, vy_pos - ego_y);
    const bool is_front_vehicle =
      (front_vehicle_arc_ahead_range_ <= 0.0 || dist_real < front_vehicle_arc_ahead_range_)
        ? (long_rel_for_front > kFrontMinLongM)   // 近傍: 従来どおり自車の姿勢で
        : (s_rel > kFrontMinLongM);               // 遠方: 弧長で
    if (!is_front_vehicle) {
      continue;   // 真横または後ろ。前走車ではない
    }

    // 【横に外れた手前の車が、真正面の車を隠す・2026-08-14 race142 で判明】
    // ここは縦距離(gap)だけで1台に絞り、その1台の lateral を front_vehicle_lateral として
    // 下流へ流す。ところが IsRivalAhead は
    //     if (|lateral| > rival_lateral_tolerance(2.0)) return FAILURE;
    // と、**選ばれた1台だけを見て棄却する**。次の候補へ落ちる経路が無い。
    // ＝ 線から外れた手前の車が居ると、その後ろの「経路上の車」ごと見えなくなる。
    // ★race142 の敗因（d2 6.12周 vs 自 6.05周、差24m）:
    //     t=6.1-10.1 の4秒間、真正面2.5-4.1m に d3 が居るのに OvertakeLayer も
    //     FollowLayer も IsRivalAhead で FAILURE。最後のフォールバック
    //     ↩️Lane(オフセット)（gap も速度も見ない）が走り、指令9.60/加速+1.37 の
    //     フルスロットルのまま追突。実減速 -7.0m/s²（a_min は -2.50）。
    //     以後 9.6秒 1.39m/s に張り付き＝負け幅(≒3.5秒)を単独で超える。
    //     隠していたのは d2（1.9m先・線から3.2m外）。最初の 🔥捕捉 は **衝突の1秒後**。
    // ★頻度（8レース・bagで再現）: 「選ばれた1台が棄却され、かつ45m以内の前方に
    //   通る候補が別に居た」時間は前方車ありの **0.9-5.2%**（race142 は 4.3%、
    //   隠された車の縦gap 中央 4.5m ＝ すぐ目の前）。
    // ここでは経路上の候補を優先する。**経路上の候補が1台も無ければ従来どおり**
    // 最至近を選ぶので、front_vehicle_* が新たに無効になる場面は生じない。
    // front_vehicle_path_first=0 で従来動作へ切り戻せる。
    double rival_lateral_tolerance = 2.0;
    blackboard_->get("param_rival_lateral_tolerance", rival_lateral_tolerance);
    const bool on_path = (front_vehicle_path_first_ > 0.0) &&
      (std::abs(lateral) <= rival_lateral_tolerance);

    // 経路上の候補が現れたら、それまでの「経路外の最至近」は捨てて置き換える。
    const bool take = on_path ? (!best_on_path || gap < best_gap)
                              : (!best_on_path && gap < best_gap);
    if (take) {
      found = true;
      best_on_path = on_path;
      best_gap = gap;
      best_lateral = lateral;
      best_lateral_rel = lateral_rel;
      best_closing = closing_speed;
      best_still_sec = veh_still_sec;
    }

    // セーフティ上のブロッカー（自車の現在の横位置と重なっている車の中で最至近の1台）
    if (std::abs(ego_lateral - lateral) <= lateral_clear_margin && gap < best_blocking_gap) {
      blocking_found = true;
      best_blocking_gap = gap;
      best_blocking_closing = closing_speed;
    }

    // 【封鎖判定は自分の進路上の車だけで行う・2026-08-01 クラウド実測で修正】
    // ここは弧長距離 gap だけを集めており、*横位置を一切見ていなかった*。そのため
    //   ・隣の列を走っている車（横3.4m）
    //   ・後方の車（gap = max(0, s_rel) で 0m に丸められる）
    // まで「前方の密集」に数えられ、実際には空いているのに封鎖と判定していた。
    // 実測(run 20260731-211814、P2スタート)では d2 が横 -3.42m の隣列、d3 が同じ列の
    // 4.0m 前で、弧長差 3.0m のため「2台が密集」と誤判定。レース開始から15秒間
    // 封鎖が立ち続け、緊急停止で加速できず 60秒で 46m 離された（最終差36m）。
    // 自分の進路に重なっていない車は、そもそも進路を塞いでいない。
    if (legacy_before_0801_ ||
        (s_rel > 0.0 && std::abs(ego_lateral - lateral) <= lateral_clear_margin)) {
      forward_s_list.push_back(gap);
    }
  }

  // 【挟まれ(pin)の判定・2026-08-09】「実距離で近い車が居る」だけでは足りない。
  // 追い越しの最中は必ず 1-2m まで近づくので、それだけで発動させると横に出る動作を
  // 自分で殺す（2026-08-08 に横の車で減速して1周もできなかったのと同じ形）。
  // **自車がまったく動けていないこと**を必須条件にし、動き出した瞬間に解除する。
  // 実測の分離: race57 の挟まれは 186.8秒間ずっと 0.00-0.03m/s、一方 race58 の
  // 追い越し中の最低速度は 0.5m/s を下回らなかった。
  // 【前方に車が居ることを必須にする・2026-08-12 race104 で追加】
  // pin は「前進を pin_creep_speed_mps に絞る」機構なのに、発動条件が全方位の実距離
  // だけだった。nearest_rival_long は算出してログにも出しているのに条件に入っておらず、
  // **後ろの車で前進を殺していた**。race104(敗/4.02周) の実測:
  //     🧲 …最寄り 1.56m (前後 -1.41m 左右-0.67m) … 前進を 1.0m/s に制限する
  //     🧲 …最寄り 1.38m (前後 -1.30m 左右-0.44m) … 同上
  //     🧲 …最寄り 1.76m (前後 -1.70m 左右-0.44m) … 同上
  // 停止158秒のうち **79秒が「3m以内は後ろの車だけ」**（勝った race97/98 は 2s/6s）。
  // 同時に脱出の後退相はその後ろの車へ下がろうとして「移動 0.00/3.0m」を繰り返し、
  // 前も後ろも塞がった状態を自分で作っていた。経緯: memory/pin_fires_on_the_car_behind.md
  //
  // 元の意図（race57 の「他車2台に挟まれた」）では**前にも車が居る**ので、
  // 「前方に車が居ること」を足しても本来の pin は失われない。
  // ★ pin_require_ahead: false で従来の全方位判定へ戻せる（切り戻し用）。
  // ⚠️ [[emergency_stop_relax_rejected]]: 「後方の車で止まる」欠陥を過去に直したとき
  //    壁1→10件・停止6→110秒に悪化した。ただしあれは 🛑EmergencyStop で別機構。
  //    ここは pin のみを符号条件の追加だけで直す。検証は2台ハーネスで各3本。
  if (pin_radius_m_ > 0.0) {
    const bool ahead_present =
      !pin_require_ahead_ || (nearest_ahead_dist <= pin_radius_m_);
    const bool cond =
      (nearest_rival_dist <= pin_radius_m_) &&
      ahead_present &&
      (std::abs(ego_speed) < pin_ego_speed_mps_);
    if (!cond) {
      if (pin_active_) {
        RCLCPP_WARN(this->get_logger(),
                    "🧲 挟まれ解除（最寄りの車 %.2fm, 前方の車 %.2fm, 自車 %.2fm/s）",
                    nearest_rival_dist,
                    (nearest_ahead_dist > 900.0) ? -1.0 : nearest_ahead_dist, ego_speed);
      }
      pin_active_ = false;
      pin_timing_ = false;
    } else {
      if (!pin_timing_) {
        pin_timing_ = true;
        pin_since_ = now;
      } else if (!pin_active_ &&
                 (now - pin_since_).seconds() >= pin_duration_sec_) {
        pin_active_ = true;
        RCLCPP_WARN(this->get_logger(),
                    "🧲 他車に挟まれて動けない: 最寄り %.2fm (前後%+.2fm 左右%+.2fm), "
                    "自車 %.2fm/s が %.1f秒。前進を %.1fm/s に制限する",
                    nearest_rival_dist, nearest_rival_long, nearest_rival_lat,
                    ego_speed, pin_duration_sec_, pin_creep_speed_mps_);
      }
    }
  }
  // ③ 発進の寄せ: 側ごとの「真横に相手が居る」を渡す。判定は action_nodes 側で側と突き合わせる。
  blackboard_->set("start_dash_block_left", sd_block_left);
  blackboard_->set("start_dash_block_right", sd_block_right);
  blackboard_->set("start_dash_block_long", sd_block_long);
  blackboard_->set("start_dash_block_lat", sd_block_lat);
  blackboard_->set("vehicle_pin_active", pin_active_);
  blackboard_->set("vehicle_pin_dist",
                   (nearest_rival_dist > 900.0) ? -1.0 : nearest_rival_dist);
  blackboard_->set("vehicle_pin_lateral_rel", nearest_rival_lat);

  // 【グリッド位置の確定・2026-08-04】まだ発進していない（ego_speed < 1.0）うちに、
  // 前方の台数からグリッド位置を1回だけ決める。走り出したあとの順位変動でここが
  // 動くと、スタートのブースト判断が周回中にひっくり返ってしまうので latch する。
  if (grid_position_ == 0 && !msg->vehicles.empty() && ego_speed < 1.0) {
    bool in_start = false;
    blackboard_->get("in_start_window", in_start);
    if (in_start) {
      grid_position_ = 1 + ahead_count;
      RCLCPP_INFO(this->get_logger(),
                  "🏁 グリッド位置 P%d（前方に%d台）。発進ブーストは P%d まで許可",
                  grid_position_, ahead_count, start_boost_max_grid_);
    }
  }

  // 前方封鎖の判定：前方の車を軌道沿いの距離順に並べ、隣接する2台の間隔が
  // blockade_cluster_gap 以下の組が1つでもあれば「密集した封鎖」とみなす。
  // gate2/gate3は複数台いても互いに約8m離れており(単独ずつ追い越す設計)、
  // gate1は約2.6〜2.7m間隔で密集しているため、閾値(既定5.0m)で明確に区別できる。
  double blockade_cluster_gap = 5.0;
  blackboard_->get("param_blockade_cluster_gap", blockade_cluster_gap);
  std::sort(forward_s_list.begin(), forward_s_list.end());
  bool path_blocked = false;
  for (size_t i = 1; i < forward_s_list.size(); ++i) {
    if (forward_s_list[i] - forward_s_list[i - 1] <= blockade_cluster_gap) {
      path_blocked = true;
      break;
    }
  }
  // 【スタート窓では密集を封鎖と見なさない・2026-08-01】グリッドは3台が4.5m以内に
  // 並ぶので、この判定は必ず成立してしまう。実測(run 20260731-211814)ではレース開始
  // から15秒間ずっと「前方封鎖」が立ち続け、緊急停止で加速できなかった。
  // 並んでいるだけの隊列は「抜けない封鎖」ではない。至近距離の衝突回避は
  // IsCollisionImminent が別途担う。
  if (path_blocked) {
    bool in_start = false;
    blackboard_->get("in_start_window", in_start);
    if (in_start) {
      path_blocked = false;
      static rclcpp::Clock start_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(this->get_logger(), start_clock, 2000,
                           "🏁 スタート窓のため封鎖判定を無効化（走行%.0fm）",
                           start_distance_m_);
    }
  }
  blackboard_->set("path_blocked", path_blocked);

  // (3) Blackboard へ集約（BTの条件ノードはここだけを見る）。
  //   数tick連続でロストするまでは、直前の検知結果を保持する（デバウンス）。
  //   即座に front_vehicle_valid=false にすると、IsRivalAhead/IsCollisionImminent が
  //   揃って一瞬FAILUREになり、追い越し中の横オフセットが0へ引き戻されてしまう。
  constexpr int kMissToleranceTicks = 3;
  if (found) {
    front_vehicle_miss_streak_ = 0;
    blackboard_->set("front_vehicle_valid", true);
    blackboard_->set("front_vehicle_gap", best_gap);
    blackboard_->set("front_vehicle_lateral", best_lateral);
    blackboard_->set("front_vehicle_lateral_rel", best_lateral_rel);
    blackboard_->set("front_vehicle_closing_speed", best_closing);
    blackboard_->set("front_vehicle_still_sec", best_still_sec);
  } else if (++front_vehicle_miss_streak_ > kMissToleranceTicks) {
    blackboard_->set("front_vehicle_valid", false);
    blackboard_->set("front_vehicle_gap", std::numeric_limits<double>::max());
    blackboard_->set("front_vehicle_still_sec", 0.0);
  }
  // else: デバウンス中。前回検知した front_vehicle_* を書き換えずに残す。

  if (blocking_found) {
    blocking_vehicle_miss_streak_ = 0;
    blocking_prev_gap_ = best_blocking_gap;
    blocking_lost_at_s_ = -1.0;
    blackboard_->set("blocking_vehicle_valid", true);
    blackboard_->set("blocking_vehicle_gap", best_blocking_gap);
    blackboard_->set("blocking_vehicle_closing_speed", best_blocking_closing);
  } else if (blocking_latch_close_m_ > 0.0 && found &&
             blocking_prev_gap_ < blocking_latch_close_m_ &&
             best_gap < blocking_latch_close_m_ &&
             std::abs(ego_lateral - best_lateral) < 1.45)
  {
    // 【穴2: 至近の blocking ロストにラッチ・2026-08-19】既定 0.0 ＝ 無効。
    // 封鎖実測 t+158.0: gap≈9m で自車が横オフセット保持中に相手が blocking 回廊から
    // 外れ blocking_gap=-1.00 → 出所が ↩️Lane 9.60 に復帰＝**衝突2.4秒前に加速指令**。
    // 至近（latch_close_m 未満）で直前まで blocking だった相手は、横の実クリアランスが
    // 車体限界(1.45m)未満のあいだ front_vehicle の値で blocking を継続する。
    // ＝「本当に横に抜けきる（>=1.45m）まで、前の車は前の車」。
    blocking_vehicle_miss_streak_ = 0;
    blocking_prev_gap_ = best_gap;
    blackboard_->set("blocking_vehicle_valid", true);
    blackboard_->set("blocking_vehicle_gap", best_gap);
    blackboard_->set("blocking_vehicle_closing_speed", best_closing);
    static rclcpp::Clock latch_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(this->get_logger(), latch_clock, 1000,
                         "🧷 blocking をラッチ: gap=%.2fm 横差=%.2fm（クリア1.45m未満）",
                         best_gap, std::abs(ego_lateral - best_lateral));
  } else if (blocking_latch_close_m_ > 0.0 &&
             blocking_prev_gap_ < blocking_latch_close_m_ &&
             (blocking_lost_at_s_ <= 0.0 ||
              (this->now().seconds() - blocking_lost_at_s_) < 3.0))
  {
    // ⚠️【2026-08-19 再修正】初回ロスト tick は blocking_lost_at_s_=-1 のままなので、
    // 時刻ガードを先に評価すると (now-(-1)) が巨大になり**恒久的に偽**＝第2経路も
    // 到達不能だった（A/B 39本・前提場面295回で発火0の原因）。未初期化(-1)を許可する。
    // 【🧷第2経路・2026-08-19 バグ修正】B″の実測 t+882.7 で第1経路（front値の流用）が
    // 不発だった。原因: 回廊から外れた相手は front_vehicle のパスフィルタからも同時に
    // 落ちることがあり、found を要求する第1経路は**構造的に発火できない**。
    // 至近（latch 未満）で見失った直後 3.0秒は、直前の gap を凍結して保持する
    // （保守側: 凍結 gap は実際より小さい方向にしか外れない＝ブレーキが早い側）。
    if (blocking_lost_at_s_ <= 0.0) { blocking_lost_at_s_ = this->now().seconds(); }
    blackboard_->set("blocking_vehicle_valid", true);
    blackboard_->set("blocking_vehicle_gap", blocking_prev_gap_);
    static rclcpp::Clock latch2_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(this->get_logger(), latch2_clock, 1000,
                         "🧷 blocking を凍結保持: gap=%.2fm（見失い後 %.1fs/3.0s）",
                         blocking_prev_gap_, this->now().seconds() - blocking_lost_at_s_);
  } else if (++blocking_vehicle_miss_streak_ > kMissToleranceTicks) {
    blocking_prev_gap_ = std::numeric_limits<double>::max();
    blocking_lost_at_s_ = -1.0;
    blackboard_->set("blocking_vehicle_valid", false);
    blackboard_->set("blocking_vehicle_gap", std::numeric_limits<double>::max());
  }
  // else: デバウンス中。前回検知した blocking_vehicle_* を書き換えずに残す。

  blackboard_->set("ego_lateral_from_base", ego_lateral);
  // 追い越しを禁止する区間の判定に使う（publish_applied_offset 参照）
  blackboard_->set("ego_arc_s", s_ego);

  // 【進行方向のズレ・2026-07-29】ベース軌道の接線に対する自車ヨーの符号付き差
  // [-pi, pi]。正なら「左へ向き直すべき」。
  // これが無いと EscapeManeuverAction は横ずれ(ego_lateral)だけで舵を決めるため、
  // 車が逆を向いてしまった状態から向きを戻せない（横ずれが小さければ舵もほぼ0で、
  // 後退と前進を繰り返すだけで一生Uターンできない。実測 run 20260729-223911）。
  {
    size_t j = ego_idx;
    if (j + 1 >= pts.size() && j > 0) { j -= 1; }
    double heading_err = 0.0;
    if (j + 1 < pts.size()) {
      const double tx = pts[j + 1].pose.position.x - pts[j].pose.position.x;
      const double ty = pts[j + 1].pose.position.y - pts[j].pose.position.y;
      if (std::hypot(tx, ty) > 1e-3) {
        const auto & q = current_odom_->pose.pose.orientation;
        const double ego_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        heading_err = std::atan2(ty, tx) - ego_yaw;
        while (heading_err > M_PI) { heading_err -= 2.0 * M_PI; }
        while (heading_err < -M_PI) { heading_err += 2.0 * M_PI; }
      }
    }
    blackboard_->set("ego_heading_error", heading_err);
    // コリドー公開時にヨーの張り出しを引くのに使う。bb_double はこの位置より後で
    // 定義されるのでブラックボードから読み戻せない（同ファイル内の既存の注意と同じ）。
    last_heading_err_ = heading_err;
  }

  // 【コリドー連動・先読み版】これから走るマニューバ区間で「ずっと」使える幅を公開する。
  //
  // 【なぜ最近傍1点ではダメか・2026-07-28 実測】以前はここで自車位置の最近傍点の
  // ub/lb だけを publish していた。ExecuteOvertakeAction は
  //   allowed = min(offset_d, corridor_ub - corridor_margin)
  // でオフセットを丸めるが、その判定は着手した「その瞬間の自車位置」の幅で行われる。
  // オフセットは anchor から maneuver_length かけて焼き込まれ、その後も維持されるため、
  // 幅の広い地点で「1.8m出せる」と判断して着手し、そのオフセットを抱えたまま狭い区間へ
  // 突入する、という事故が起きる。offset_d=0.9 の頃は出る量が小さく顕在化しなかったが、
  // 1.8 に上げた途端に露出した：実測で ego_lateral_from_base が -2.87〜+2.82m まで振れ、
  // コリドー半幅（中央値2.50m）を超えて QP緩和126回・スタック16回、ラップは70〜240秒。
  //
  // 対策として、自車位置から LOOKAHEAD_M 先までの区間の最小の走行可能幅（ub の最小、
  // lb の最大）を publish する。これで「区間の最も狭いところでも収まる量」しか
  // 指令されなくなる。追い越せる場所は減るが、出た先が壁という事態は無くなる。
  if (!corridor_.empty()) {
    size_t best = 0;
    double best_d = std::numeric_limits<double>::max();
    for (size_t i = 0; i < corridor_.size(); ++i) {
      const double dx = corridor_[i].x - ego_x;
      const double dy = corridor_[i].y - ego_y;
      const double d = dx * dx + dy * dy;
      if (d < best_d) { best_d = d; best = i; }
    }
    corridor_ego_idx_ = best;
    corridor_ego_idx_valid_ = true;

    // 【ランプ形状を考慮する】単純に区間の最小幅を取ると二重に保守的になる。
    // build_offset_trajectory はオフセットを anchor からの弧長 s に対して
    //   shape(s) = (1 - cos(pi * s / maneuver_length)) / 2      (s >= maneuver_length なら 1)
    // のコサインブレンドで焼き込む。つまり区間の手前ではまだほとんど横に出ていない。
    // そこが狭いという理由で追い越し全体を却下するのは誤りで、実際に見るべきは各地点で
    // 「そこで出ている量」が幅に収まるか、すなわち
    //   sustainable = min_s ( (幅(s) - corridor_margin) / shape(s) )
    // である。これを corridor_margin ぶん足し戻して publish すれば、
    // ExecuteOvertakeAction 側の room = corridor_ub - corridor_margin がそのまま
    // 「マニューバ全体で維持できる最大オフセット」になる（呼び出し側は無改修）。
    //
    // 窓長はマニューバ長だけでは足りない。満オフセットに達した後も、前走車を抜き切って
    // レーンへ戻るまでその横位置を保つため、その保持区間ぶんを足して見る。
    const double maneuver_len = std::max(1.0, corridor_lookahead_m_);
    double margin = 0.8;
    blackboard_->get("param_corridor_margin", margin);

    // 【この変更は実測で差し戻した・2026-07-31】以下は「窓を退避距離まで短くすれば
    // 出せるオフセットが 0.62m -> 1.80m になる」という変更で、幾何の狙いどおりには
    // 効いた（実クリアランス >=1.45m が 4% -> 18%、最大2.96m）。しかし
    //     接触ペナルティ 0件 -> 3件、壁までの距離 最小0.98m -> 0.00m、
    //     車体半径0.906mを下回った時間 0.00% -> 1.96%
    // となり不合格（run 20260731-230725 vs 20260731-225447、いずれも制御32-33Hz）。
    //
    // 【なぜ壁に当たるのか】コリドーは *参照線からの幅* だが、車は参照線の上を
    // 走っていない。追い越し中の実測では車の横位置が指令オフセットと逆符号の時間が
    // 55%、コーナーでは参照線から 2-3m 外れる（コース形状由来の自然なズレ。
    // 2026-07-29 の「ego_lateral=+2.45m は左カーブで自然に生じるもので安全を意味しない」
    // と同じ現象）。つまり corridor_ub - margin は「車が居ない位置での余裕」であり、
    // 窓45mでオフセットが 0.5m に潰れていた間は、その 2-3m のモデル誤差を偶然
    // 吸収できていただけだった。1.8m 出した瞬間にコーナリングのズレと足し算になる。
    //
    // 直すなら窓の長さではなく「どこを基準に余裕を測るか」＝ego の実位置基準に
    // すること。それができるまでは 45m のまま使う（下の window_m）。
    //
    // 【差し戻した実装・2026-07-31】
    // constexpr double kCorridorReactionM = 5.0;
    // constexpr double kMinCorridorWindowM = 10.0;
    // window_m = clamp(ego_speed * (offset_d / offset_rate) + kCorridorReactionM,
    //                  kMinCorridorWindowM, maneuver_len + corridor_hold_m_);
    const double window_m = maneuver_len + std::max(0.0, corridor_hold_m_);
    /* 差し戻し前の実装（参考のため残す）:
    // 旧: window = maneuver_len + corridor_hold（= 45m 固定）。
    // この窓の *最も狭い1点* が手前の全域の指令量を決めるため、コース幅の中央値が
    // 3.17m あるのに出せるオフセットの中央値は 0.62m まで潰れていた。必要な分離
    // 1.45m を出せる区間は全周の 15% しかなく、これが「追い越しは実行されるのに
    // 実クリアランスが 1.45m に届くのは 5%」の正体だった（実測 run 20260731-225447、
    // 416tick。指令追従は |ego_lat|/|applied| = 1.00 で問題なし）。
    //
    // 45m という長さは「大きなオフセットを抱えたまま狭所へ突入する事故」を防ぐため
    // だったが、その役割は ExecuteOvertakeAction 側の毎tick再クランプが引き継いだ。
    // 狭所が近づけば publish 値が下がり、指令はレート制限で自動的に縮む。
    // したがってここで保証すべきは「縮め切れるだけの距離が残っているか」だけ:
    //     退避距離 = 現在のオフセット上限 / offset_rate * 車速
    //     8m/s, offset_d=1.8m, offset_rate=1.5m/s なら 9.6m
    // これに反応余裕 kCorridorReactionM を足したものを窓とする。上限は従来値
    // （＝これ以上長く見る意味は無い）、下限は停止寸前でも近傍を見落とさない長さ。
    // 窓15mでの実測見積り: 出せるオフセット中央値 0.62m -> 1.80m、1.45m以上を
    // 出せる区間 15% -> 100%。壁マージン(corridor_margin=1.30)は一切削っていない。
    constexpr double kCorridorReactionM = 5.0;
    constexpr double kMinCorridorWindowM = 10.0;
    double offset_d = 1.8, offset_rate = 1.5, ego_speed_now = 0.0;
    blackboard_->get("param_offset_d", offset_d);
    blackboard_->get("param_offset_rate", offset_rate);
    blackboard_->get("ego_speed", ego_speed_now);
    const double retract_m = (offset_rate > 0.1)
      ? ego_speed_now * (offset_d / offset_rate)
      : maneuver_len;
    window_m = std::clamp(retract_m + kCorridorReactionM,
                          kMinCorridorWindowM,
                          maneuver_len + std::max(0.0, corridor_hold_m_));
    */

    double sustain_ub = std::numeric_limits<double>::max();
    double sustain_lb = std::numeric_limits<double>::max();
    // 【戻り切れる分だけ許す・2026-08-20 実測で追加】既定 0.0 ＝ 無効（挙動不変）。
    // 上の shape 走査は「マニューバはこの点から 0 で始まる」前提で room を shape で割る。
    // ところが**既に満オフセットまで出し切っている最中**に先が狭くなる場合、その前提は
    // 偽で、実際にできるのは「今の横位置から戻る」ことだけ。shape は手前ほど小さいので
    // 割ると許容が跳ね上がる（実測 s=119: 3.5m先の素の余裕 0.62m が shape=0.14 で
    // 割られて 4.4m として公開され、指令 1.80m が通っていた）。
    //
    // ここでは幾何ではなく**戻る速さ**で縛る:
    //     許容(d) <= room(d) + retreat_rate * d / max(v, 1.0)
    // ＝「d 先の狭い所に着くまでに戻り切れる量」しか出さない。
    //
    // ⚠️ retreat_rate は **offset_rate(0.7m/s) ではない**。指令はその速さで縮むが、
    //    車がついてこない。autoware(9) s=119 の実測: ego_lat 1.35→0.99 に 2.9秒
    //    ＝ **0.12m/s**（指令側の 1/6）。指令のレートを入れると効かない。
    // ⚠️ 「窓の中の素の最小値で切る」版にしてはいけない。それは 2026-07-31 に
    //    差し戻し済みで、指令中央値が 0.62m に潰れて追い越しが死ぬ（上のコメント）。
    //    今回の実測でも素の最小は 0.58-0.80m で、同じ数字が再現している。
    // 事前検算（autoware(9)(10)、追い越し 817tick、指令>0.3m のみ）:
    //     rate=0.20: 接触の場面で最大 **0.87m** カット / 中央カット **0.00m** p90 0.50m
    //     rate=0.35: 最大 0.61m / 中央 0.00m p90 0.39m
    //     rate=0.70: 最大 0.16m ＝ ほぼ無効
    //   接触5件の許容超過は +0.13〜+0.51m なので 0.20 で覆える。
    //   中央カットが 0.00m ＝ **通常の追い越しは縛らない**（差し戻し版との決定的な差）。
    double retreat_ub = std::numeric_limits<double>::max();
    double retreat_lb = std::numeric_limits<double>::max();
    // 【到達地点の許容・2026-08-21】マニューバ長ぶん先の素の余裕。着手の**側**を
    // 決めるのに使う（量は sustain が別に見ている）。詳細は ExecuteOvertakeAction。
    double arrival_ub = -1.0, arrival_lb = -1.0;
    double corridor_retreat_rate = 0.0;
    blackboard_->get("param_corridor_retreat_rate_mps", corridor_retreat_rate);
    double ego_speed_for_retreat = 0.0;
    blackboard_->get("ego_speed", ego_speed_for_retreat);
    // 【近傍は shape で割らない・2026-08-13 race118 で追加】
    // 下の shape 走査は「マニューバはこの点から 0 で始まる」という前提で room を
    // shape で割る。ところがこの関数は毎tick再評価されるので、1.8m 出し切った状態で
    // 再評価すると前提が偽になる。しかも shape<0.05 の点は判定から外れるため、
    // maneuver_len=30m では **前方 0.144*30 = 4.3m 以内が丸ごと無視される**。つまり
    // 「今まさに車が居る場所の道幅」が指令オフセットを一度も縛らない。
    // ★race118 t=143.5s、継ぎ目 s=2.9 の実測（ログの corridor_lb=-3.90 と一致を再現済み）:
    //     素の左余裕 -lb - margin = 1.94 - 1.30 = **0.64m**
    //     公開していた許容                       = **2.60m**  ← 4倍
    //   指令は s≈300 で 1.80m まで出て、コリドーが詰まってから 1.51→0.68 と縮んだが
    //   車の横位置は遅れて -1.83m まで伸び、6.77m/s のまま壁へ。復帰まで **30.0秒**。
    //   同じ地点で race97(2件33秒)/race115/race117 も落ちている。
    // ここでは近傍 corridor_near_window_m_ ぶんだけ shape を通さず素の余裕で縛る。
    // **公開値を下げる方向にしか動かない**（追い越し能力を増やす副作用は無い）。
    // ⚠️ 窓を長くしないこと。45m 窓が指令を 0.62m まで潰して追い越しが死んだ前科がある
    //    （上の 1615-1660 のコメント）。近傍＝「今の道幅」だけに限定するのが要点。
    double near_ub = std::numeric_limits<double>::max();
    double near_lb = std::numeric_limits<double>::max();
    double travelled = 0.0;
    for (size_t k = 0; k < corridor_.size(); ++k) {
      if (k > 0) {
        const size_t i = (best + k) % corridor_.size();        // コースは周回なので巻き戻す
        const size_t prev = (best + k - 1) % corridor_.size();
        travelled += std::hypot(corridor_[i].x - corridor_[prev].x,
                                corridor_[i].y - corridor_[prev].y);
        if (travelled > window_m) { break; }
      }
      const size_t i = (best + k) % corridor_.size();
      const double room_ub = std::max(0.0, corridor_[i].ub - margin);
      const double room_lb = std::max(0.0, -corridor_[i].lb - margin);
      if (arrival_ub < 0.0 && travelled >= maneuver_len) {
        arrival_ub = room_ub; arrival_lb = room_lb;   // 最初に届いた点を採る
      }
      if (travelled <= corridor_near_window_m_) {
        near_ub = std::min(near_ub, room_ub);
        near_lb = std::min(near_lb, room_lb);
      }
      // s=0 付近は shape≈0 で割ると発散する。そこは実際に横へ出ていないので、
      // 判定から外して差し支えない（下限で打ち切る）。
      const double shape = (travelled >= maneuver_len)
        ? 1.0
        : (1.0 - std::cos(M_PI * travelled / maneuver_len)) / 2.0;
      if (shape < 0.05) { continue; }
      sustain_ub = std::min(sustain_ub, room_ub / shape);
      sustain_lb = std::min(sustain_lb, room_lb / shape);
    }
    if (corridor_retreat_rate > 0.0) {
      // shape の走査とは別に、窓全体をもう一度なめて「戻り切れる量」で縛る。
      // shape<0.05 で continue した近傍の点も、こちらでは必ず見る（そこが一番厳しい）。
      double d2 = 0.0;
      for (size_t k = 0; k < corridor_.size(); ++k) {
        if (k > 0) {
          const size_t i = (best + k) % corridor_.size();
          const size_t prev = (best + k - 1) % corridor_.size();
          d2 += std::hypot(corridor_[i].x - corridor_[prev].x,
                           corridor_[i].y - corridor_[prev].y);
          if (d2 > window_m) { break; }
        }
        const size_t i = (best + k) % corridor_.size();
        const double budget =
          corridor_retreat_rate * d2 / std::max(1.0, ego_speed_for_retreat);
        retreat_ub = std::min(retreat_ub,
                              std::max(0.0, corridor_[i].ub - margin) + budget);
        retreat_lb = std::min(retreat_lb,
                              std::max(0.0, -corridor_[i].lb - margin) + budget);
      }
    }
    // 【sustain には混ぜない・2026-08-20】corridor_ub/lb は**清走の横目標**でもある
    // （[[lateral_target_is_corridor_center]]）。ここへ折り込むと清走の走行線が動く。
    // 実測: 折り込んだ版は eval の走行線が前回と 中央0.10m / p90 0.33m / 最大0.64m ずれ、
    // 幾何の計算でも中心のずれが v=8.5m/s で p90 0.225m・最大0.814m 出た（246.0秒 vs 243.9秒）。
    // [[walls_are_corner_tracking_error]] の「ego_room 頭打ちは清走の56%を絞るので不可」と
    // 同じ轍。よって**別の値として publish し、追い越しのオフセットだけが min を取る**。
    blackboard_->set("corridor_arrival_ub", arrival_ub);
    blackboard_->set("corridor_arrival_lb", arrival_lb);
    blackboard_->set("corridor_retreat_ub",
                     (retreat_ub == std::numeric_limits<double>::max()) ? -1.0 : retreat_ub);
    blackboard_->set("corridor_retreat_lb",
                     (retreat_lb == std::numeric_limits<double>::max()) ? -1.0 : retreat_lb);
    if (sustain_ub == std::numeric_limits<double>::max()) { sustain_ub = 0.0; }
    if (sustain_lb == std::numeric_limits<double>::max()) { sustain_lb = 0.0; }
    if (corridor_near_window_m_ > 0.0) {
      if (near_ub != std::numeric_limits<double>::max()) {
        sustain_ub = std::min(sustain_ub, near_ub);
      }
      if (near_lb != std::numeric_limits<double>::max()) {
        sustain_lb = std::min(sustain_lb, near_lb);
      }
    }

    // 【この先が直線かどうか】マニューバ区間の最大曲率を公開する。
    // 追い越しをコーナーで仕掛けると、より小さい半径を要求されて横加速度が足りず、
    // 膨らんで接触する。参照線の実測では |kappa| の中央値 0.079 / 最大 0.390 で、
    // 閾値 0.10 (R>=10m) なら 25m 以上の連続区間が1周に3箇所ある（追い越しポイントとして
    // 現実的な数）。ExecuteOvertakeAction はこの値がしきい値を超えていたら着手を見送り、
    // 直線区間まで車間追従で待つ。
    // 曲率は参照線そのものである corridor_ の (x,y) から3点で求める（menger curvature）。
    // 【直線判定は boost_supervisor と同じ考え方にする・2026-07-28】
    // 当初は「窓内の最大曲率」だけを見ていたが、それでは
    //   ・その直線がどこまで続くのか
    //   ・自車がその直線のどのあたりに居るのか
    // が分からない。実測では窓を40mにすると永遠に着手できず、12mに縮めると今度は
    // 直線の終わり際で着手してオフセットを抱えたままコーナーへ突入した。
    // boost_supervisor は同じ問題に対し straight_run_length と distance_into_straight で
    // 「18m以上続く直線の、入口から6m以内」を要求している（コメント曰く
    // "Boosting at the far end of a straight carries the extra speed into the following
    // corner"）。追い越しもまったく同じ性質なので、この2値を publish して流用する。
    {
      auto kappa_at = [&](size_t idx) {
        const size_t i0 = (idx + corridor_.size() - 1) % corridor_.size();
        const size_t i1 = idx % corridor_.size();
        const size_t i2 = (idx + 1) % corridor_.size();
        const double ax = corridor_[i0].x, ay = corridor_[i0].y;
        const double bx = corridor_[i1].x, by = corridor_[i1].y;
        const double cx = corridor_[i2].x, cy = corridor_[i2].y;
        const double area2 = std::abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
        const double d01 = std::hypot(bx - ax, by - ay);
        const double d12 = std::hypot(cx - bx, cy - by);
        const double d02 = std::hypot(cx - ax, cy - ay);
        const double denom = d01 * d12 * d02;
        return (denom > 1e-9) ? (2.0 * area2 / denom) : 0.0;
      };
      auto step_len = [&](size_t idx) {
        const size_t i0 = idx % corridor_.size();
        const size_t i1 = (idx + 1) % corridor_.size();
        return std::hypot(corridor_[i1].x - corridor_[i0].x,
                          corridor_[i1].y - corridor_[i0].y);
      };

      const double th = straight_kappa_threshold_;
      // ここから前方へ、曲率が閾値未満で連続する距離。
      double run = 0.0;
      for (size_t k = 0; k < corridor_.size(); ++k) {
        if (kappa_at(best + k) >= th) { break; }
        run += step_len(best + k);
        if (run > 200.0) { break; }
      }
      // 今いる直線の入口からどれだけ進んでしまっているか（入口なら0）。
      double entry = 0.0;
      for (size_t k = 1; k <= corridor_.size(); ++k) {
        const size_t idx = (best + corridor_.size() - k) % corridor_.size();
        if (kappa_at(idx) >= th) { break; }
        entry += step_len(idx);
        if (entry > 200.0) { break; }
      }
      blackboard_->set("straight_run_ahead_m", run);
      blackboard_->set("distance_into_straight_m", entry);

      // 【次の直線までの距離とその長さ・2026-07-31 追加】
      // 「直線の中に居るとき」しか着手を許さないと、原理的に抜けない。横に寄り切る
      // のに要る距離は 速度×3.5s（実測の横応答時間）で、7.8m/s なら 27m ある。
      // 一方この規模のコースの直線は 30m 前後しかないので、直線の入口で着手しても
      // 寄り切った時点で直線が終わっている。実測(run 20260731-223853)では見送り理由の
      // 全件が「この先の直線=0.0〜6.1m」で、追い越しは1回も成立しなかった。
      // 正しい仕掛けどころは直線そのものではなく「直線の手前のコーナー」。そこは
      // 速度が落ちるので必要距離も短く、寄せ終えた状態で直線に入れる。
      // ここでは前方をスキャンして「次にどこから直線が始まるか」と「その直線の長さ」を
      // publish し、ゲート側が『寄り切りが直線の始まりに間に合うか』で判断できるようにする。
      // コーナー中の横加速度は ExecuteOvertakeAction の v_safe（コース曲率を足した版）が
      // 押さえるので、ここは幾何の情報だけを出す。
      {
        double dist_to_straight = 0.0;
        double next_run = 0.0;
        if (run > 1e-3) {
          next_run = run;  // すでに直線の中：距離0
        } else {
          // 曲率が閾値以上のあいだ進み、直線の始まりを探す。
          size_t k = 0;
          for (; k < corridor_.size(); ++k) {
            if (kappa_at(best + k) < th) { break; }
            dist_to_straight += step_len(best + k);
            if (dist_to_straight > 200.0) { break; }
          }
          // 見つけた直線の長さ。
          for (size_t m = k; m < corridor_.size(); ++m) {
            if (kappa_at(best + m) >= th) { break; }
            next_run += step_len(best + m);
            if (next_run > 200.0) { break; }
          }
        }
        blackboard_->set("distance_to_next_straight_m", dist_to_straight);
        blackboard_->set("next_straight_run_m", next_run);
      }

      // 【低速追い越しの可否判定用】この先マニューバ長ぶんの最大曲率。
      // ExecuteOvertakeAction が「この曲率でも max_lateral_accel に収まる速度なら
      // 直線を待たずに抜いてよい」と判断するのに使う。
      double kappa_ahead_max = 0.0;
      double scanned = 0.0;
      for (size_t k = 0; k < corridor_.size() && scanned < corridor_lookahead_m_; ++k) {
        kappa_ahead_max = std::max(kappa_ahead_max, kappa_at(best + k));
        scanned += step_len(best + k);
      }
      blackboard_->set("kappa_ahead_max", kappa_ahead_max);
    }

    // 【ヨーによる車体の張り出しを差し引く・2026-08-12 race104 で追加】
    // コリドーは「車体中心が壁から WALL_CLEARANCE_FLOOR(=1.20m) まで寄ってよい」として
    // 作られており、実余裕は 1.20 - 半幅0.725 = **0.475m** しかない。ところが車体は
    // 進路に対してヨーが付くと横方向の張り出しが半幅を超える:
    //     張り出し(θ) = (W/2)cosθ + (L/2)sinθ      W=1.45m, L=2.064m
    // race97/98/104 の実測（横に0.5m以上出ている時のヨー誤差）:
    //     T7出口〜T8: 中央 4.8-8.9°  p90 11.0-14.4°  → 超過 **+0.18〜0.23m**
    //     T4        : 中央 5.6-6.3°  p90 13.3-26.4°  → 超過 **+0.22〜0.38m**
    //     直線      : 中央 1.2-2.0°  p90  5.3-11.3°  → 超過  +0.09〜0.19m
    // つまりコーナーでは 0.475m の実余裕のうち 0.18-0.38m をヨーが食い、残り0.1-0.3m。
    // **クランプは正常に効いていた**（適用値は常に room ぴったり）。危険なのは限界値そのもの。
    // race104 は T7→T8 の45mで 152.6秒＝レースの31% を失った。
    // 経緯: memory/start_boost_rams_the_car_ahead.md（T7/T8 節）
    //
    // ★ここで引くのは「幾何から出る超過ぶん」だけで、自由パラメータではない。
    //   直線では θ≈2° で超過 0.005m ＝ ほぼ無コスト。効くのはコーナーだけ。
    //   offset_yaw_margin_scale: 0 で無効化（切り戻し）。
    constexpr double kHalfW = 0.725;   // 車体半幅[m]
    constexpr double kHalfL = 1.032;   // 車体半長[m] (全長2.064)
    const double yaw_abs = std::abs(last_heading_err_);
    const double overhang = kHalfW * std::cos(yaw_abs) + kHalfL * std::sin(yaw_abs);
    const double yaw_excess = std::clamp(
      offset_yaw_margin_scale_ * (overhang - kHalfW), 0.0, offset_yaw_margin_max_m_);
    blackboard_->set("corridor_yaw_margin", yaw_excess);
    blackboard_->set("corridor_ub", std::max(0.0, sustain_ub - yaw_excess) + margin);
    blackboard_->set("corridor_lb", -(std::max(0.0, sustain_lb - yaw_excess) + margin));
    // 【拘束の出所を追えるようにする・2026-08-19】sustain は先の狭さを shape で
    // 割って評価しており（上の room/shape）、着手時点では実際より甘く出る疑いがある。
    // 生の room（自車位置の素の幅）と並べて出せるようにしておく。
    // debug_allowed_log を立てたときだけ ExecuteOvertakeAction が読む。
    blackboard_->set("corridor_sustain_ub", sustain_ub);
    blackboard_->set("corridor_sustain_lb", sustain_lb);
    {
      const size_t here = best % corridor_.size();
      blackboard_->set("corridor_room_ub_raw", std::max(0.0, corridor_[here].ub - margin));
      blackboard_->set("corridor_room_lb_raw", std::max(0.0, -corridor_[here].lb - margin));
    }

    // 【追い越し地点の事前選定・第2段階・2026-08-01】
    // 記録した相手のプロファイル（弧長ごとの速度と走行ライン）と、コリドー幅、
    // 自車の計画速度から「どこで抜くか」を先に決める。
    //
    // 【なぜ事前に決めるのか】2026-07-31〜08-01 に「今ここで抜けるか」を瞬間の幾何で
    // 判断する方式を何通りも試し、すべて悪化させた（16km/h でペナルティ 6→11→15件）。
    // 参照線からの横距離・自車姿勢基準の横成分・真横へのレイのどれもが別々の理由で
    // 汚染されており、判定を足すほど自由度が減ってスタックが増えた。
    // 地点を先に決めれば、瞬間値の精度に依存しない。
    // 前提は「相手の走りが再現する」ことで、クラウド実測ではコンピューター車の
    // 周回間ばらつきが 0.06m/s だった（対戦相手は 1.70m/s で予測不能だが、
    // 時間を失う原因になっているのは前者）。
    if (!rival_profile_.empty() && !corridor_.empty()) {
      double best_score = 0.0, best_s = -1.0, best_side = 0.0, best_gain = 0.0;
      // 前方 kPlanHorizonM 以内のビンを見る。
      constexpr double kPlanHorizonM = 200.0;
      for (const auto & [vid, bins] : rival_profile_) {
        (void)vid;
        for (size_t bi = 0; bi < bins.size(); ++bi) {
          if (bins[bi].count < 3) { continue; }
          const double s_bin = bi * profile_bin_m_;
          double ahead = s_bin - s_ego;
          if (ahead < 0.0) { ahead += profile_track_length_; }
          if (ahead > kPlanHorizonM || ahead < 5.0) { continue; }

          // 【側と幅は窓で見る・2026-08-01】5mビン1つで側を決めると、隣のビンで
          // 符号が反転する（実測 run 20260801-004912: s=280m は左、285m は右）。
          // 追い越しは「着手から抜き切るまで」で数十m使うので、その区間ぶんの
          // 平均で側を決め、幅もその区間の最小を採る。1点だけ広くても意味が無い。
          constexpr double kPassWindowM = 25.0;
          const int wbins = static_cast<int>(kPassWindowM / profile_bin_m_);
          double lat_sum = 0.0, v_sum = 0.0;
          int wcount = 0;
          for (int k = -wbins / 2; k <= wbins / 2; ++k) {
            const size_t j = (bi + bins.size() + k) % bins.size();
            if (bins[j].count < 2) { continue; }
            lat_sum += bins[j].lat_sum / bins[j].count;
            v_sum += bins[j].speed_sum / bins[j].count;
            ++wcount;
          }
          if (wcount < wbins / 2) { continue; }
          const double rival_v = v_sum / wcount;
          const double rival_lat = lat_sum / wcount;
          // 自車の計画速度（ベース軌道が持っている値）。
          const size_t ti = std::min(pts.size() - 1,
            static_cast<size_t>(std::lower_bound(s_dist.begin(), s_dist.end(), s_bin)
                                - s_dist.begin()));
          const double ego_plan_v = pts[ti].longitudinal_velocity_mps;
          const double gain = ego_plan_v - rival_v;
          if (gain <= 0.5) { continue; }   // 速度差が無い所では抜けない

          // 相手が寄っている側の反対から抜く。幅は追い越し区間の *最小* を採る。
          const double side = (rival_lat >= 0.0) ? -1.0 : 1.0;   // +1=左
          double room = 1e9;
          for (int k = -wbins / 2; k <= wbins / 2; ++k) {
            const double s_k = s_bin + k * profile_bin_m_;
            const size_t ci = static_cast<size_t>(std::min<double>(
              corridor_.size() - 1,
              std::fmod(s_k + profile_track_length_, profile_track_length_)
                / profile_track_length_ * corridor_.size()));
            room = std::min(room, (side > 0.0) ? (corridor_[ci].ub - margin)
                                               : (-corridor_[ci].lb - margin));
          }
          // 相手の横位置と自車のオフセットの間に、両車の半幅の和が要る。
          const double sep = std::abs(side * std::min(room, 1.8) - rival_lat);
          if (room < 0.1 || sep < 1.45) { continue; }

          // 【自車が速い場所を選ぶ・2026-08-01 実測で修正】
          // 得点を gain(=速度差) にすると、相手が最も遅い場所＝最もきついコーナーが
          // 選ばれる。そこは自車も遅く幅も狭い、追い越しに最悪の場所になる。
          // 実測(run 20260801-010036)では相手の最遅点 s=30m が選ばれ、ペナルティ10件・
          // 合計477秒（基準は5-7件・337-417秒）と悪化した。
          // 追い越しに要るのは「自車が速度を出せて、幅がある」ことなので、
          // 自車の計画速度そのものを重みにし、速度差は成立条件（gain>0.5）に留める。
          //
          // 【距離で割り引く】200m 先の理想的な地点に固定すると、その間の機会を
          // 全部見送って追従し続ける。手前の十分な地点を優先する。
          const double dist_discount = 1.0 / (1.0 + ahead / 60.0);
          // 【幅の寄与を頭打ちにしない・2026-08-04 実測】
          // ここは長らく std::min(room, 1.8) だった。1.8m は「実際に出すオフセットの
          // 上限」であって「その場所の良さ」ではない。必要な分離が 1.45m なので、
          // 1.8m 以上ある候補は **全部同点** になり、選定は実質 ego_plan_v と
          // 距離割引だけで決まっていた。
          // 実測（レース26、6周・追い越しモード285秒で成立した追い越しは1回だけ）:
          //   選ばれた地点  T5(s=205) 60回 / 直線(s=135) 57回 / T7(s=245) 16回
          //   使える横余地  T5 3.47m / 直線 3.53m / T7 4.37m / **T6 5.25m**
          //   → 最も広い T6 は **一度も選ばれず**、唯一成立した追い越しはその T6 だった
          // score 側の上限だけ広げる。上の sep（幾何的な成立条件）は 1.8 のまま。
          double room_cap = 1.8;   // bb_double はこの位置より後で定義されるので使えない
          blackboard_->get("param_pass_room_score_cap", room_cap);
          double score = ego_plan_v * std::min(room, room_cap) * dist_discount;
          // 【ヒステリシス】前回選んだ地点は 1.3 倍して評価する。得点が拮抗する
          // 隣接ビンの間で目標が揺れると、着手のたびに側が入れ替わって軌道が
          // 往復する（今夜この形の失敗を何度も観測した）。明確に良い候補が
          // 現れたときだけ乗り換える。
          if (planned_pass_s_ >= 0.0 && std::abs(s_bin - planned_pass_s_) < 1e-6) {
            score *= 1.3;
          }
          if (score > best_score) {
            best_score = score; best_s = s_bin; best_side = side; best_gain = gain;
          }
        }
      }
      planned_pass_s_ = best_s;
      blackboard_->set("plan_pass_s", best_s);
      blackboard_->set("plan_pass_side", best_side);
      blackboard_->set("plan_pass_dist", (best_s < 0.0) ? -1.0 :
        (best_s - s_ego < 0.0 ? best_s - s_ego + profile_track_length_ : best_s - s_ego));
      if (best_s >= 0.0) {
        static rclcpp::Clock plan_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(this->get_logger(), plan_clock, 3000,
                             "🎯 追い越し予定地点 s=%.0fm (%.0fm先, %s から, 速度差%.1fm/s)",
                             best_s,
                             (best_s - s_ego < 0.0 ? best_s - s_ego + profile_track_length_
                                                   : best_s - s_ego),
                             best_side > 0.0 ? "左" : "右", best_gain);
      }
    }
  }

  // 【自車位置から実際に測った左右の空き・2026-08-01】
  // 上の corridor_ub/lb は参照線からの幅なので、車が参照線から外れているぶんが
  // 織り込まれない。ここでは占有格子に自車の姿勢で左右へレイを飛ばし、
  // 「いま自分の左右に何m空いているか」を直接測る。ExecuteOvertakeAction は
  // 両者の小さい方でオフセットを丸める。参照線から外れている側は corridor 側が
  // 楽観的になり、外れていない側は逆になるので、両方見るのが正しい。
  if (occ_.valid) {
    const auto & q = current_odom_->pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    // 車体の左方向の単位ベクトル
    const double lx = -std::sin(yaw), ly = std::cos(yaw);
    constexpr double kRayLimitM = 8.0;
    const double room_left = ray_to_wall(ego_x, ego_y, lx, ly, kRayLimitM);
    const double room_right = ray_to_wall(ego_x, ego_y, -lx, -ly, kRayLimitM);
    blackboard_->set("ego_room_left", room_left);
    blackboard_->set("ego_room_right", room_right);
    static rclcpp::Clock room_clock(RCL_STEADY_TIME);
    RCLCPP_DEBUG_THROTTLE(this->get_logger(), room_clock, 1000,
                          "自車位置の空き: 左%.2fm 右%.2fm", room_left, room_right);
  }

}

// -----------------------------------------------------------------------------
// 追い越しが今この瞬間に成立しうるか（SafetyLayer を降ろす条件）
// -----------------------------------------------------------------------------
// 【なぜ要るか・2026-07-29 実測】遅い前走車に追いつくと、まず SafetyLayer の
// IsCollisionImminent が TTC=gap/closing で反応する。closing は「相手が遅いほど
// 大きい」ので、追い越したい場面ほど早く緊急停止に入る。ラッチは gap>release_gap
// でしか解けず、停止した自車の gap は相手が走り去るまで開かないため、
//   減速 -> 相手の1m後ろで HARD STOP -> そこで初めて追い越しに着手 ->
//   停止した車は横に動けない -> スタック脱出の後退と綱引き
// という詰み方をしていた（run 20260729-195249）。着手は「まだ動いているうち」に
// 済ませる必要があり、そのためには追い越しが成立する場面で SafetyLayer を
// 一段降ろすしかない。
//
// ただし降ろすのは次を全て満たすときだけ:
//   (1) 前走車が居る（封鎖＝複数台密集は除く。単独ずつ抜く前提が崩れるため）
//   (2) 広い側のコリドーで必要な中心線間分離が取れる
//   (3) 相手に到達するまでに横オフセットを作り切れる縦距離が残っている
//   (4) 追い越しを断念しても止まり切れる車間がまだある（最後の保険）
// (4) があるので、車間が詰まれば自動的に viable=false に落ち、SafetyLayer が
// 通常どおり最優先へ戻る。
namespace
{
// マニューバ長の下限[m]。これより短いレーンチェンジは進行方向に対する角度が
// 立ちすぎて実車の舵角上限に収まらない（offset 1.8m を 5m で寄せて約20度）。
constexpr double kMinManeuverLength = 5.0;
// これ以下の接近速度は「近づいていない」とみなす[m/s]。
constexpr double kNotClosingSpeed = 0.2;
// 相手の読めなさを測る窓（接近速度の履歴の本数）。
constexpr size_t kClosingHistN = 20;
// この先どれだけ見てコース幅を判断するか[m]（corridor は 1m 間隔）。
constexpr size_t kRoomLookaheadM = 40;
// この幅を超えたぶんだけ「広い」とみなす[m]。
constexpr double kRoomBaselineM = 5.0;
// 【抜けない時間に応じた要求分離の緩和】
// これ以下の速度で前走車の後ろに張り付いている時間を数える[m/s]。
constexpr double kSlackSpeedThreshold = 3.0;
// 緩め始めるまでの時間[s]と、緩める速さ[m/s]。
constexpr double kSepSlackStartSec = 5.0;
constexpr double kSepSlackRatePerSec = 0.05;
// 前走車が「いる」とみなす距離[m]。
constexpr double kSlackRivalRangeM = 30.0;
// 停止した相手を避けるときの幾何的な下限。これ以上は短くしない（舵角の上限で
// 物理的に作れない横移動を「作れる」と判断してしまうため）。
constexpr double kAbsMinManeuverLength = 2.5;
// タイヤの最大舵角[rad]。config.yaml の delta_max_deg=32 と揃える。
constexpr double kMaxTireAngleRad = 32.0 * M_PI / 180.0;
// ホイールベース[m]。launch が全ノードへ渡している vehicle_info と同じ値。
constexpr double kWheelBaseM = 1.087;

// 車が横オフセットに追従しきるのに必要な時間[s]。実測の階段応答から。
// マニューバ長 = 速度 * この時間 を下限にする。
constexpr double kLateralResponseSec = 3.5;

// action_nodes.cpp の同名ヘルパーと同じ役割（あちらは別TU内の内部リンケージ）。
double bb_double(const BT::Blackboard::Ptr & bb, const std::string & key, double fallback)
{
  double v = fallback;
  bb->get(key, v);
  return v;
}
}  // namespace

void BtNavigatorNode::update_overtake_viability()
{
  bool viable = false;
  double gap = 0.0, closing = 0.0, front_lat = 0.0;
  bool valid = false, blocked = false;
  blackboard_->get("front_vehicle_valid", valid);
  blackboard_->get("front_vehicle_gap", gap);
  blackboard_->get("front_vehicle_closing_speed", closing);
  blackboard_->get("front_vehicle_lateral", front_lat);
  blackboard_->get("path_blocked", blocked);

  double ego_speed = 0.0;
  blackboard_->get("ego_speed", ego_speed);

  if (valid && !blocked && gap > 0.0) {
    const double ub = bb_double(blackboard_, "corridor_ub", 99.0);
    const double lb = bb_double(blackboard_, "corridor_lb", -99.0);
    const double margin = bb_double(blackboard_, "param_corridor_margin", 0.8);
    const double offset_d = bb_double(blackboard_, "param_offset_d", 1.8);
    const double need_sep = bb_double(blackboard_, "param_min_overtake_clearance", 1.45);
    const double maneuver_length = bb_double(blackboard_, "param_maneuver_length", 25.0);

    // ExecuteOvertakeAction と同じ式で「広い側で見込める中心線間の分離」を出す。
    double room_left = std::max(0.0, ub - margin);
    double room_right = std::max(0.0, -lb - margin);

    // 【幅は「相手が居る地点」で見る・2026-08-13 race122/124/125 の実測で追加】
    // corridor_ub/lb は **自車の現在位置** を起点に、shape で割り・窓の最小を取り・
    // 近傍クランプを掛けた値。ところがここで判断したいのは「gap[m] 先の、相手が
    // 居る場所で横に並べるか」で、場所が違う。自車がいま狭いところに居るだけで、
    // 広い場所での追い越しまで断ってしまう。
    // ★実測（見送り理由の 78-83% が [分離不足]）:
    //     race122  124件  sep 中央1.23/p90 **1.43**  要求1.45 → 満たせたのは **3件**
    //     race124  122件  sep 中央1.29/p90 **1.43**  要求1.45 → **4件**
    //     race125   82件  sep 中央1.28/p90 **1.43**  要求1.45 → **0件**
    //   そのときの縦ギャップは中央 22-40m（67-91%が15m超）＝前は完全に空いている。
    //   要求 1.45m は作れる分離の p90 のわずか 2cm 上にあり、構造的にほぼ成立しない。
    //   結果、遅い d3 の真後ろ12m以内に 73-132秒 貼り付いていた（滞留先の第1位）。
    // ⚠️ 近傍クランプ(corridor_near_window, 2026-08-13) は全周の room を
    //    中央 1.40->1.10m に下げるので、**この欠陥を悪化させる方向**に効いていた。
    // ここでは素の走行可能幅（shape も窓も近傍クランプも通さない生の ub/lb）を
    // 相手の居る地点の前後 span で最小を取って使う。**安全性は落ちない**:
    // 実際に出せるオフセットは毎tick corridor_ub/lb で別にクランプされるので、
    // 現在地が狭ければそこでは出ない。ここは「着手してよいか」の判断だけ。
    // overtake_gate_pass_point_span_m を 0 にすれば従来動作。
    if (overtake_gate_pass_point_span_m_ > 0.0 && corridor_ego_idx_valid_ &&
        corridor_.size() > 2 && gap > 1.0)
    {
      const size_t n = corridor_.size();
      double travelled = 0.0;
      size_t k = corridor_ego_idx_;
      while (travelled < gap && travelled < 200.0) {
        const size_t nx = (k + 1) % n;
        travelled += std::hypot(corridor_[nx].x - corridor_[k].x,
                                corridor_[nx].y - corridor_[k].y);
        k = nx;
      }
      double pass_ub = std::numeric_limits<double>::max();
      double pass_lb = std::numeric_limits<double>::max();
      double span = 0.0;
      size_t j = k;
      // 相手の居る地点の前後 span[m] で最も狭いところを取る（点で見ると甘くなる）。
      const size_t back = static_cast<size_t>(overtake_gate_pass_point_span_m_);
      j = (k + n - std::min(back, n / 2)) % n;
      while (span < 2.0 * overtake_gate_pass_point_span_m_) {
        pass_ub = std::min(pass_ub, std::max(0.0, corridor_[j].ub - margin));
        pass_lb = std::min(pass_lb, std::max(0.0, -corridor_[j].lb - margin));
        const size_t nx = (j + 1) % n;
        span += std::hypot(corridor_[nx].x - corridor_[j].x,
                           corridor_[nx].y - corridor_[j].y);
        j = nx;
      }
      if (pass_ub != std::numeric_limits<double>::max()) {
        room_left = pass_ub;
        room_right = pass_lb;
      }
    }

    const double allowed_left = std::min(offset_d, room_left);
    const double allowed_right = std::min(offset_d, room_right);
    const double sep = std::max(std::abs(allowed_left - front_lat),
                                std::abs(-allowed_right - front_lat));

    // (3) 横オフセットは弧長基準で進むので、必要な縦距離は
    //     「実際に使うマニューバ長」×「自車が相手に対して詰める割合」になる。
    //     相手が止まっていれば closing/ego=1 でマニューバ長そのもの、
    //     相手が自車と同速なら 0（いくらでも時間がある）。
    //
    // 【マニューバ長は速度で決まる・2026-07-29】固定 15m で見ていたため、
    // 0.6m/s で這っている自車が「12.8m 先の停止車を抜けない」と判断していた
    // （実測 run 20260729-225046。左は完全に空いているのに24回スタックし続けた）。
    // マニューバ長を縛っているのは横加速度で、
    //   kappa_max = A*pi^2/(2L^2), ay = v^2*kappa_max <= max_lateral_accel
    //   => L >= v * sqrt(A*pi^2/(2*max_lateral_accel))
    // 低速ではいくらでも短くできる。下限 kMinManeuverLength は、短すぎる
    // マニューバが要求する進行方向に対する角度（≒atan(2A/L)）が実車の舵角上限を
    // 超えないための保険。
    const double max_lat_accel = bb_double(blackboard_, "param_max_lateral_accel", 5.0);
    // 【この l_eff が追い越し中の速度上限を決めている・2026-07-31 に実測で判明】
    // ExecuteOvertakeAction は着手時の l_eff を凍結し、そこから
    //   v_safe = sqrt(max_lat_accel / kappa_max),  kappa_max = offset_d*pi^2/(2*l_eff^2)
    // を計算して軌道速度をクランプする。l_response が効く領域では代入すると
    //   v_safe = kLateralResponseSec * v_commit * sqrt(2*max_lat_accel/(offset_d*pi^2))
    //          ≒ 2.49 * v_commit
    // つまり「着手した瞬間の速度の約2.5倍」が追い越し中の速度上限に固定される。
    // 着手は追従/EmergencyStop で減速し切った後（実測の着手速度 約2.0m/s）に起きるので、
    // 上限は約5m/sに張り付く。実測 run 20260731-000030 では speed_cap が v_safe 側で
    // 決まった割合が d3 100% / d2 90% / d1 50%、最小 3.56m/s（= l_eff が下限
    // kMinManeuverLength=5.0m に張り付いた値）。ExecuteOvertakeAction の target_speed を
    // 25->45km/h に上げてもこの経路では効かない。
    //
    // 【max(ego_speed, rival_speed) で置き換えて計測し、差し戻した・2026-07-31】
    // 「これから出す速度で寄り切れる長さ」を使えば v_safe が上がって抜けるはず、という
    // 仮説を overtake-ab（自車 + v_max=22km/h の前走車、制御周期 33-35Hz）で A/B した:
    //     baseline (ego_speed)              合計 295.0s / 295.7s   ペナルティ 0件 / 1件
    //     max(ego,rival) + target_speed=45  合計 313.1s / 298.4s   ペナルティ 5件 / 3件
    // 抜けること自体はある（1本目の5-6周目は 43.9s/43.1s と自分のペースに復帰、baseline は
    // 56.3s/57.4s で前走車のペースのまま）。しかし成功率が低く、失敗した周は壁に当たる
    // （1本目の4周目は 95.1s・壁5回）。平均で 10s 遅く、ペナルティは8倍。
    // RATE は順位で決まりペナルティは順位を落とすので、この取引は割に合わない。
    //
    // 【残っている本当の欠陥】失敗した回の中身は「追い越し後にオフセットを抱えたまま
    // コーナーへ入る」だった。実測（run 20260731-013906）では -1.80m のオフセットを
    // 11秒以上保持し、その後 s=210m 地点・6.7m/s で壁に接触。そのとき前走車は 21m 先で
    // 追い越しはとっくに完了していた。次に手を入れるならここ（抜き切ったあとの復帰）で、
    // v_safe ではない。
    // 横加速度から決まる下限。
    const double l_accel = ego_speed * std::sqrt(offset_d * M_PI * M_PI / (2.0 * max_lat_accel));
    // 【本当に効くのはこちら・2026-07-30 実測】車の横方向の応答時間。
    // ベース軌道を丸ごと1.5mずらす階段入力を与えて測ると、50%到達に3.56s(26.4m)、
    // 90%到達に3.79s(28.0m)かかった（run 20260730-030554, debug_force_offset）。
    // マニューバ長15mは 8m/s で約1.8秒ぶんしかなく、車が寄り切る前にランプが
    // 終わって相手に到達していた。これが「指令1.80mに対し実横移動0.25m
    // (比0.06)」の正体で、Q[e_psi] は無関係だった。
    // 【2026-08-17】この定数ひとつが着手ゲート全体を決めていることが分かったので
    // 外から動かせるようにする（既定 3.5 = 従来どおり）。
    // l_response が支配的な領域では need_room が次まで簡約される:
    //     need_room = l_eff*closing_ratio + need_sep
    //               = (ego*T)*(closing/ego) + need_sep
    //               = **T * closing + need_sep**          ← ego_speed が消える
    // 実測（現行ビルド42本）の見送り[寄り切り距離不足]・走行中 1269件で
    //     closing 中央 2.60 → 3.5*2.60 + 1.45 = **10.7m** = need_room 中央 10.70m と一致。
    // ⚠️ T=3.5 は「50%到達 3.50秒」の実測と一致しており、**ゲートの較正は正しい**。
    //    ただしその実測は指令自体が offset_d/T に律速された状態で取っているので、
    //    「車の限界」なのか「指令の設定」なのかは観測データでは分離できない
    //    （l_eff = ego*T なので l_eff と速度が構造的に完全交絡する）。走らせるしかない。
    const double lat_response_sec =
      bb_double(blackboard_, "param_lateral_response_sec", kLateralResponseSec);
    const double l_response = ego_speed * lat_response_sec;
    const double l_need = std::max(l_accel, l_response);
    // 【停止した相手には幾何的な下限まで下げる・2026-08-02 実測で追加】
    // kMinManeuverLength=5.0m は「横応答に要する時間」を距離へ換算した下限だが、
    // 速度0では過大になる。実測(run 20260802-174446)では自車も相手も停止し、
    //   着手見送り: [寄り切り距離不足] (gap=3.9m, need_room=6.5m, ego=0.0)
    // となって**永久に着手できないデッドロック**に陥った。相手が止まっている以上
    // 車間は自然には開かないので、この条件は二度と満たされない。
    // 相手が止まっているなら、必要なのは「時間」ではなく「舵で作れる横移動の幾何」。
    // 最小回転半径 R = wheel_base / tan(delta_max) = 1.087/tan(32°) = 1.74m。
    // 半分ずつ振るS字で横に d 出すのに要る縦距離は 2*sqrt(R*d)
    // （d=1.5m なら 3.2m）。3.9m の車間なら足りる。
    // 動いている相手には従来どおりの下限を使う（速度があれば時間の下限が正しい）。
    double min_len = kMinManeuverLength;
    {
      const double rival_speed_now = std::max(0.0, ego_speed - closing);
      const double stopped_th = bb_double(blackboard_, "param_stopped_rival_speed", 1.5);
      if (rival_speed_now <= stopped_th && ego_speed <= stopped_th) {
        const double r_min = kWheelBaseM / std::tan(kMaxTireAngleRad);
        const double l_geom = 2.0 * std::sqrt(std::max(1e-3, r_min * offset_d));
        min_len = std::min(kMinManeuverLength, std::max(kAbsMinManeuverLength, l_geom));
      }
    }
    double l_eff = std::clamp(l_need, min_len, std::max(min_len, maneuver_length));
    // 【諦めたら次はより手前から緩やかに・2026-08-02】ExecuteOvertakeAction が
    // 追い越しを打ち切るたびに倍率を上げる。同じ横オフセットをより長い距離で作れば
    // 要求曲率 kappa = offset_d*pi^2/(2*L^2) が下がり、コリドーからはみ出しにくい。
    // ⚠️ ここで掛けるのが要点。着手可否(need_room)の計算と実際に焼き込むマニューバは
    // 同じ長さでなければならない（違うと「抜けると判断して着手したのに指令が
    // 入らない長さ」になる）。アクション側で掛けるとこの不変条件が壊れる。
    // 上限 maneuver_length では抑えない（緩やかにする方向なので伸ばしてよい）。
    double retry_scale = 1.0;
    blackboard_->get("overtake_retry_scale", retry_scale);
    const double l_eff_unscaled = std::max(l_eff, min_len);
    l_eff = l_eff_unscaled * std::max(1.0, retry_scale);
    blackboard_->set("maneuver_length_effective", l_eff);

    // 【接近していないなら縦の余地は要らない・2026-08-02 実測で修正】
    // need_room は「相手に追いつくまでに横へ寄り切れるか」を見る量なので、
    // 接近速度が 0 なら本来ゼロでよい。しかし従来は自車が遅いときに
    // closing_ratio を **1.0（最悪値）** に倒しており、相手も自分も止まっている
    // 場面で最大の縦距離を要求していた。実測(run 20260802-190840):
    //   gap=4.98m に対し need_room=5.00m → **2cm 差で着手を拒否**
    // し、相手が止まっている以上その 2cm は永久に埋まらない。
    // 自車が遅くても、相手に近づいていないなら寄り切る時間は無限にある。
    //
    // 【両者停止では最悪値を使わない・2026-08-20 実測で追加】
    // 上の 2026-08-02 の修正は `closing <= kNotClosingSpeed(0.2)` の枝しか直して
    // いなかった。**止まっている車どうしの closing は 0 ちょうどにはならない**ので、
    // ジッタが 0.2 を超えた tick は下の else へ落ち、closing_ratio が最悪値 1.0 に
    // 倒れて need_room = l_eff + need_sep が要求される。
    // 実測 (autoware(8).log / 20260820-054314, 4.71周・停止106秒):
    //   停止 106秒のほぼ全部が s=275-279。d2 は真正面（横±0.4m）でバンパー間
    //   -0.4〜+0.2m ＝ **接触**。道幅は 6.0-9.7m あり左に 4.1-5.5m 空いている。
    //   停止中の着手見送り 21件で **横の分離は 21/21 が充足**（sep 1.80-2.71m 対
    //   要求 1.20m）。落ちているのは縦の gap だけで、うち 7件がこの枝:
    //     t=140.4 gap=1.9m need_room=5.4m (sep=2.38/1.20) ego=0.0 closing=+0.3
    //     t=353.2 gap=1.9m need_room=6.3m (sep=2.00/1.20) ego=0.0 closing=+0.4
    //     t=458.9 gap=1.8m need_room=4.7m (sep=2.29/1.20) ego=0.4 closing=+0.4
    //   相手が止まっている以上 gap は自然には開かないので**永久に成立しない**。
    //   3回の停止とも、自車が動き出すのは **d2 が動いた後**で、その間の自車の
    //   自発的な動きは全部後退だった。
    // 「遅いのに詰めている＝最悪を仮定」は *相手が走っている* ときの保守側の仮定で、
    // 相手も止まっているなら詰まる余地が無く、仮定の前提が成立していない。
    // 同型のデッドロックを潰すのはこれで4回目（closing_ratio / min_len / stop_dist）。
    //
    // ⚠️ **スタンディングスタートで発火させない**。グリッドでは全車が停止していて
    //    ego_speed=0・closing がジッタなので、無条件に外すと発進直後にいきなり
    //    追い越しへ入る（2026-08-08 に stop_dist を外したときと同じ罠。あちらも
    //    kSepSlackStartSec で塞いだ）。同じ slack_since_s_ を使い、低速のまま
    //    張り付いた時間が閾値を超えたときだけ外す。
    // ⚠️ slack_since_s_ の更新はこの関数の後半（sep_relief の直前）なので、ここで
    //    読むのは **1tick 前の値**。10-40Hz に対し閾値は秒オーダーなので影響しない。
    //    順序を入れ替えないこと（sep_relief 側が今tickの gap を前提にしている）。
    // ⚠️ rival_speed_est は max(0, ego_speed - closing) なので「こちらへ後退してくる
    //    相手」も 0 と出る。既に min_len が同じ推定を使っており、ここだけ別の
    //    推定器を作らない（母集団を揃える）。
    // ⚠️ ego_speed <= stopped_th の項はこの枝(ego_speed <= 0.5)では常に真で冗長だが、
    //    🅿️「両者停止」の緩和と**同じ条件式**であることを読み手に見せるため残す。
    //    片方の条件だけ後から動かすと、2つの緩和が別の瞬間に発火するようになる。
    const double both_stopped_sec =
      bb_double(blackboard_, "param_overtake_both_stopped_closing_sec", 0.0);
    bool both_stopped_waived = false;
    if (both_stopped_sec > 0.0) {
      const double rival_speed_pre = std::max(0.0, ego_speed - closing);
      const double stopped_th_pre = bb_double(blackboard_, "param_stopped_rival_speed", 1.5);
      both_stopped_waived =
        rival_speed_pre <= stopped_th_pre && ego_speed <= stopped_th_pre &&
        slack_since_s_ > 0.0 && (this->now().seconds() - slack_since_s_) > both_stopped_sec;
    }
    double closing_ratio;
    if (closing <= kNotClosingSpeed) {
      closing_ratio = 0.0;                       // 近づいていない
    } else if (ego_speed > 0.5) {
      closing_ratio = std::clamp(closing / ego_speed, 0.0, 1.0);
    } else if (both_stopped_waived) {
      closing_ratio = 0.0;                       // 両者停止＝詰まる余地が無い
      static rclcpp::Clock bs_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(this->get_logger(), bs_clock, 2000,
                           "🅿️ 両者停止(%.1f秒)。接近速度 %.2fm/s は"
                           "ジッタなので縦の要求を外す (gap=%.1fm, sep=%.2fm, ego=%.2fm/s)",
                           this->now().seconds() - slack_since_s_, closing, gap, sep, ego_speed);
    } else {
      closing_ratio = 1.0;                       // 遅いのに詰めている＝最悪を仮定
    }
    // 【接近していないときの need_sep を縦の要求から外せるようにする・2026-08-17】
    // need_sep は **横方向**の必要分離（min_overtake_clearance = 両車の半幅の和 + 余裕）
    // だが、それがそのまま **縦方向**の要求 need_room に足され、gap（縦距離）と
    // 比較されている。接近速度が 0 のとき closing_ratio=0 なので第1項が消え、
    //     need_room = need_sep
    // ＝ **横の量を縦の要求として課す**だけの式に退化する。横の要求は既に
    // (2) sep >= sep_required が見ており、二重かつ単位が違う。
    //
    // 実測（A/A 8走行、着手見送り 428件）:
    //     横の分離は足りている              342件 (80%)
    //     自車が停止(ego<0.5)               157件 (37%)
    //     **横は足りる・停止・縦が足りない  149件 (35%)**
    //       そのとき gap 中央 1.00m / need_room 中央 1.20m / **不足 0.20m**
    //       横の分離は 4.55m（要求 1.20m）で **3.8倍も余っている**
    // 停止しているので gap は自然には開かず、この条件は二度と満たされない。
    //
    // 同じ型のデッドロックは過去に3回、個別に潰されている:
    //   2026-08-02 closing_ratio を 1.0 に倒していた（gap=4.98 対 need_room=5.00、2cm差）
    //   2026-08-02 min_len が速度0で過大（gap=3.9 対 need_room=6.5）
    //   2026-08-08 stop_dist の 2.5m（gap=2.0、211.2秒停止）
    // **これはその最後の残り。**
    //
    // ⚠️ 既定 1.0 は従来どおり（need_sep を満額で足す）。0.0 で外す。
    //    外しても横の分離は (2) が担保するので、真横に並ぶ危険は増えない。
    const double not_closing_sep_scale =
      bb_double(blackboard_, "param_overtake_need_room_sep_scale_not_closing", 1.0);
    const double need_sep_room =
      (closing_ratio <= 0.0) ? need_sep * not_closing_sep_scale : need_sep;
    const double need_room = l_eff * closing_ratio + need_sep_room;

    // (4) 断念しても追突せずに済むか。bt_navigator は MPC の減速度を知らないので
    //     専用パラメータで持つ（MPC の a_min より必ず保守的に）。
    //
    // 【自車速度ではなく接近速度で見る・2026-08-01 実測で修正】
    // 以前は ego_speed^2/(2a) ＝「静止物の手前で止まり切る距離」を要求していた。
    // しかし前走車は止まっていない。追突を避けるのに要るのは相対速度を消す距離で、
    // closing^2/(2a) が正しい。実測(run 20260731-211814, 自車のレースログ)では
    //     自車8m/s   -> 要求 16.0m
    //     自車9.6m/s -> 要求 23.0m
    // だったのに対し、車間追従の目標は 9.0m。**追従に入った瞬間に着手条件を
    // 満たせなくなる**という構造で、前方ライバルの捕捉268回に対し着手はわずか12回
    // (4.5%)、そのうち抜き切れたのは更に一部だった。
    // 8m/s の自車が 6m/s の相手を追うなら、必要なのは 16m ではなく 1m。
    // 安全側の下限として車体長ぶん(kAbortMinGapM)は必ず要求する。
    //
    // 【止まる必要があるのは相手が動いているときだけ・2026-08-01】
    // 相手がほぼ停止しているなら、これは「速度差を作って抜く」追い越しではなく
    // 静止障害物の回避であり、断念したときの逃げ道は *止まること* ではなく
    // *避けて通ること*。避けられるかは上の (2) 分離 >= need_sep と
    // (3) gap >= need_room（マニューバ長ぶんの縦距離）で既に検証済みなので、
    // ここで停止距離まで要求するのは二重で、しかも最も詰まりやすいケースを塞ぐ。
    // 実測(クラウド run 20260730-213455)のライバル平均速度は 15.2 / 7.8 km/h で、
    // 遅い方はしばしばほぼ停止している。停止車に対して 8m/s で 18.5m の車間を
    // 要求すると、車間追従の目標 9.0m まで詰めた時点で永久に着手できない。
    // 停止車には車体長ぶんの下限だけを課す（避ける余地の検証は上の2条件が担う）。
    constexpr double kAbortMinGapM = 2.5;
    if (legacy_before_0801_) {
      // 旧式: ego_speed^2/(2a) ＝「静止物の手前で止まり切る距離」を要求する
      const double legacy_stop = (overtake_abort_decel_ > 0.1)
        ? ego_speed * ego_speed / (2.0 * overtake_abort_decel_) : 0.0;
      viable = (sep >= need_sep) && (gap >= need_room) && (gap >= legacy_stop);
      blackboard_->set("overtake_viable", viable);
      return;
    }
    double rival_speed_est = std::max(0.0, ego_speed - closing);
    double stopped_rival_speed = bb_double(blackboard_, "param_stopped_rival_speed", 1.5);

    // 【抜けない時間が続いたら要求を緩める・2026-08-02】
    // need_sep(=min_overtake_clearance 1.45m) は車両幅と同値で、2台がちょうど
    // 触れる距離。実測では「車間92mと余裕十分なのに分離 1.32m で 13cm 足りない」
    // という見送りが繰り返し起き、その間ずっと前走車の後ろで低速に張り付く。
    // 損失の大きさが釣り合っていない:
    //   接触(crash)ペナルティ  … 実測 10.2秒/件
    //   抜けずに張り付く       … 1周あたり 40〜50秒
    // 硬い制約ではなく「高い代償を払えば破れる制約」にする。低速のまま抜けない
    // 時間が延びるほど要求を下げ、min_overtake_clearance_floor で頭打ちにする。
    // ⚠️ 速度が出ている間は緩めない（高速の接触は代償が桁違いに大きい）。
    const double now_s_v = this->now().seconds();
    // 前走車が視界にいて、かつ低速のまま張り付いている時間を数える。
    if (ego_speed < kSlackSpeedThreshold && gap < kSlackRivalRangeM) {
      if (slack_since_s_ <= 0.0) { slack_since_s_ = now_s_v; }
    } else {
      slack_since_s_ = 0.0;
    }
    const double sep_floor = bb_double(blackboard_, "param_min_overtake_clearance_floor",
                                       kMinSepFloorDefaultM);
    double sep_relief = 0.0;
    if (slack_since_s_ > 0.0) {
      const double held = now_s_v - slack_since_s_;
      if (held > kSepSlackStartSec) {
        sep_relief = std::min((held - kSepSlackStartSec) * kSepSlackRatePerSec,
                              std::max(0.0, need_sep - sep_floor));
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "🪫 %.1f秒抜けられないので要求分離を緩める: %.2fm → %.2fm",
          held, need_sep, need_sep - sep_relief);
      }
    }
    const double need_sep_eff = need_sep - sep_relief;
    // 【緩めた要求を 🤝 にも配線する・2026-08-09 race64 の実測で追加】
    // この緩和は長らく「着手可否(viable)」の判定にしか使われておらず、
    // ExecuteOvertakeAction の 🤝「横に出切るまで詰めない」は生の
    // min_overtake_clearance(1.45m) を読み続けていた。
    // 実測(🤝 の true_clearance を全数集計):
    //     race60 n=22 中央0.69 / race61 n=31 中央0.92
    //     race63 n=56 中央0.50 / race64 n=59 中央0.62 最大1.37  **1.45m 到達 0%**
    // **一度も届いていない。**したがって他車6m以内では常に
    // speed_cap = 相手の速度 が有効で、縦速度が相手に固定される。これが
    //   ・target_speed を 25->35km/h にしても効かなかった（race63 で実証・否決）
    //   ・close_quarters_min_mps が「常時有効な cap の下の床」にしかならない
    //   ・0-6m の自車平均が 2.6m/s（上位 race62 は 4.75m/s）で止まる
    // のすべての原因。届かない理由も数字が合っている:
    //     コリドーが許す allowed 中央1.41m × MPC の実現率 0.51-0.74 ≒ 作れる分離 約1.0m
    // ＝ ゲートが系の物理的上限より上に置かれていた。
    // ⚠️ ここで配るのは緩和済みの値だけで、緩和の条件（低速で張り付いた秒数）も
    //    下限(min_overtake_clearance_floor=1.32m、車体が触れる1.30mより上)も
    //    既存のまま。新しい方針ではなく、既にある緩和を読ませる配線である。
    blackboard_->set("overtake_required_sep_eff", need_sep_eff);

    // (4) 断念しても追突せずに済むか。
    double stop_dist = kAbortMinGapM;
    bool abort_room_waived = false;
    if (rival_speed_est > stopped_rival_speed && overtake_abort_decel_ > 0.1) {
      // 動いている相手：相対速度を消せる距離があればよい（止まり切る距離ではない）。
      const double closing_for_abort = std::max(0.0, closing);
      stop_dist += closing_for_abort * closing_for_abort / (2.0 * overtake_abort_decel_);
    } else if (gap < kAbortMinGapM &&
               rival_speed_est <= stopped_rival_speed && ego_speed <= stopped_rival_speed &&
               slack_since_s_ > 0.0 && (now_s_v - slack_since_s_) > kSepSlackStartSec) {
      // 【両者停止なら縦の下限も外す・2026-08-08 実測で追加】
      // 上の 2026-08-01 のコメントは「停止車には車体長ぶんの下限だけを課す」で
      // 止まっていたが、その残った 2.5m がそのままデッドロックを作っていた。
      // race49(クラウド・敗戦) の実測: T8(s=279) で d2 が 190秒間 9.4m しか動かず、
      // 自車もその横で **211.2秒** 停止して1周しか回れなかった。その間の見送り理由は
      //     🔎 着手見送り: [断念余地不足]
      //        (gap=2.0m, sep=1.85m/1.45m, need_room=1.4m, stop=2.5m, ego=0.0, closing=0.0)
      // で、**分離も寄り切り距離も足りているのに縦の 2.5m だけが不足**していた。
      // 相手が駐まっている以上 gap は自然には開かないので、この条件は二度と満たされない。
      //
      // そもそも stop_dist は「追い越しを断念したときに追突せずに止まれるか」を見る量。
      // 相対速度が 0 なら追突は起こり得ないので、ここで縦距離を要求する根拠が無い。
      // 断念したときの逃げ道は *止まること* ではなく *元の横位置へ戻ること* で、
      // それが可能かは (2) sep >= need_sep_eff と (3) gap >= need_room が既に見ている。
      //
      // ⚠️ 発動を「5秒以上（kSepSlackStartSec）低速で張り付いたまま」に限る。
      //    スタンディングスタートでは全車が停止しているので、無条件に外すと
      //    スタート直後にいきなり追い越しへ入る。
      //
      // ⚠️ **gap < kAbortMinGapM を必ず課す**。slack_since_s_ は gap<30m で立つので、
      //    これが無いと相手が走り去っている場面でも発動する。ハーネス(race49再生)の
      //    実測では gap=5.9→28.6m と開いていく間ずっと「両者停止」を名乗って発火した。
      //    その領域では gap >= stop_dist が元から成立していて waive 自体は無害だが、
      //    下の abort_room_waived が sep の要求を 1.45m へ引き上げるため、
      //    **従来なら着手できた場面を塞ぐ**という逆向きの副作用が出る。
      //    デッドロックは「gap が abort の下限を割っていて、しかも開かない」ときだけ。
      stop_dist = 0.0;
      abort_room_waived = true;
      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "🅿️ 両者停止(%.1f秒)。断念余地の要求 %.1fm を外す (gap=%.1fm, sep=%.2fm)",
        now_s_v - slack_since_s_, kAbortMinGapM, gap, sep);
    }

    // 縦の余地を外したときは、横の分離は緩めない方を使う。sep_relief(🪫) は
    // 「車間は十分あるのに 13cm 足りない」見送りを崩すための緩和で、縦の余地まで
    // 同時に外すと **sep 1.32m(＝接触1.30mの2cm上) で真横に並ぶ** という、
    // これまで stop_dist が塞いでいて一度も起きたことのない組み合わせになる。
    const double sep_required = abort_room_waived ? need_sep : need_sep_eff;
    viable = (sep >= sep_required) && (gap >= need_room) && (gap >= stop_dist);

    // 【倍率が着手そのものを止めているなら戻す・2026-08-02 実測で追加】
    // 「諦めるたびに手前から緩やかに」(retry_scale) は、諦めが続くと上限に張り付き、
    // need_room を膨らませて **二度と着手できなく**する自己破壊的な仕組みだった。
    // 実測(run 20260802-194014): 見送り61回のうち58回が上限2.25倍、
    // 見送り理由の内訳は「寄り切り距離不足」101回で gap 中央6.9m に対し
    // need_room 中央9.4m。不足2.5m はほぼ倍率ぶんの水増しだった。
    // 倍率が無ければ着手できたのなら、その倍率は害でしかないので戻す。
    if (!viable && retry_scale > 1.0 && (sep >= need_sep) && (gap >= stop_dist)) {
      const double need_room_unscaled = l_eff_unscaled * closing_ratio + need_sep_room;
      if (gap >= need_room_unscaled) {
        blackboard_->set("overtake_retry_reset", true);
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "↩️ 緩やかさの倍率(%.2f)が着手を止めているため戻す "
          "(gap=%.1fm, 必要 %.1fm→%.1fm)",
          retry_scale, gap, need_room, need_room_unscaled);
      }
    }

    // 【なぜ着手しないのかを記録する・2026-08-01】実測(run 20260731-211814)では
    // 前方ライバルの捕捉268回に対し着手はわずか12回(4.5%)だった。3条件のどれが
    // 効いているのかが分からないままパラメータを触ると、原因の切り分けができない
    // （2026-07-31 に同種の推測で10方式を入れて全て撤回した）。どの条件で落ちたかを
    // そのまま出す。頻度が高いので2秒に1回に間引く。
    if (!viable) {
      static rclcpp::Clock why_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(this->get_logger(), why_clock, 2000,
                           "🔎 着手見送り: %s%s%s (gap=%.1fm, sep=%.2fm/%.2fm, "
                           "need_room=%.1fm, stop=%.1fm, ego=%.1f, closing=%.1f)",
                           (sep < sep_required) ? "[分離不足]" : "",
                           (gap < need_room) ? "[寄り切り距離不足]" : "",
                           (gap < stop_dist) ? "[断念余地不足]" : "",
                           gap, sep, sep_required, need_room, stop_dist, ego_speed, closing);
    }

    if (viable) {
      static rclcpp::Clock viable_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(this->get_logger(), viable_clock, 1000,
                           "🟢 追い越し可能: gap=%.1fm (必要%.1fm, 停止距離%.1fm), "
                           "分離%.2fm (必要%.2fm), ego=%.1fm/s closing=%.1fm/s",
                           gap, need_room, stop_dist, sep, need_sep, ego_speed, closing);
    }

    // 【ヘアピン追い越し禁止帯・2026-08-18】既定 -1 ＝ 無効（挙動不変）。
    // 帯内(s∈[min,max])では「動いている相手」への着手を禁止し、追従で通す。
    // 根拠(16レース・バッグ判定): 帯内マニューバ57件 = 成功7(12%)/接触14(25%)/中断36。
    // **成功の2倍の頻度でぶつけている**。帯内起点の大失点 ≈600m/レース。
    // ★死んだ相手の例外（必須）: 無条件に禁じると race96(132秒)/race188後半(381秒)の
    //   「死体の後ろで永眠」を制度化する。rival < 0.8m/s が 3.0秒続いたら「死んだ」
    //   とみなし禁止を解く（>1.2m/s で復活。0.8-1.2 はヒステリシス帯）。
    //   ⚠️ 1tickで判定しない: 座礁車は接触物理で 1.8-2.9m/s のジッタを出す（188のd3実測）。
    // 帯端にも ±1m のヒステリシス（s定義差±3mの実績があるため帯自体を余裕側に取ること）。
    if (overtake_forbid_s_min_ >= 0.0 && corridor_ego_idx_valid_ &&
        corridor_ego_idx_ < corridor_arc_.size())
    {
      const double s_now = corridor_arc_[corridor_ego_idx_];
      if (in_forbid_band_) {
        in_forbid_band_ = (s_now >= overtake_forbid_s_min_ - 1.0 &&
                           s_now <= overtake_forbid_s_max_ + 1.0);
      } else {
        in_forbid_band_ = (s_now >= overtake_forbid_s_min_ &&
                           s_now <= overtake_forbid_s_max_);
      }
      const double rival_v = std::max(0.0, ego_speed - closing);
      const double t_now = this->now().seconds();
      // 【復活側にも持続を要求する・2026-08-20 実測で追加】
      // 死亡側は「<0.8m/s が 3.0秒」と持続を課しているのに、復活側は
      // **1tick でも >1.2m/s を読めば即座に rival_dead_ と3秒クロックを両方潰す**。
      // 上の ⚠️「1tickで判定しない: 座礁車は接触物理で 1.8-2.9m/s のジッタを出す」が
      // 死亡側にしか適用されていない。rival_v = max(0, ego_speed - closing) は
      // gap の差分から作るので、接触してバンパー越しに押し合っている間は特にはねる。
      // 実測 (autoware(8).log / 20260820-054314, s=275-279 の停止3区間):
      //   t=130.8 のログは rival=1.86m/s だが、v2x で測った d2 の実速度は 0.86m/s。
      //   この1tickだけで復活し、また 3.0秒 数え直しになる。
      //   同じ推定器をバッグから再現して帯内の「着手できる時間の割合」を測ると
      //     現状(1tick)      70.6%
      //     0.5秒 / 1.0秒 / 2.0秒  いずれも 84.1%（**0.5秒で飽和する**）
      //   ＝ 0.5秒だけ持続を課せば +13.5ポイント。長くしても増えない。
      // ⚠️ これは「本当に止まっている相手をノイズで生きていると誤判定する」場合だけを
      //    直す。**動いている相手への着手は一切増えない**ので、帯を置いた根拠
      //    （帯内マニューバ 成功7(12%)/接触14(25%)）には触らない。
      // ⚠️ 死亡側の 3.0秒 は動かさない。ここで対称にしているのは「持続を課す」ことだけで、
      //    復活のほうが速くてよい（生き返った相手に突っ込む方が高くつく）。
      const double revive_sec = std::max(0.0, overtake_forbid_revive_sec_);
      if (rival_v < 0.8) {
        if (rival_slow_since_ < 0.0) { rival_slow_since_ = t_now; }
        if (t_now - rival_slow_since_ >= 3.0) { rival_dead_ = true; }
        rival_fast_since_ = -1.0;
      } else {
        if (!rival_dead_) { rival_slow_since_ = -1.0; }
        if (rival_v > 1.2) {
          if (rival_fast_since_ < 0.0) { rival_fast_since_ = t_now; }
          if (t_now - rival_fast_since_ >= revive_sec) {
            if (rival_dead_ && revive_sec > 0.0) {
              RCLCPP_INFO(this->get_logger(),
                          "💀 禁止帯: 相手が %.2fm/s を %.1f秒続けたので"
                          "「死んでいる」判定を解除する", rival_v, revive_sec);
            }
            rival_dead_ = false;
            rival_slow_since_ = -1.0;
            rival_fast_since_ = -1.0;
          } else if (rival_dead_) {
            static rclcpp::Clock rv_clock(RCL_STEADY_TIME);
            RCLCPP_INFO_THROTTLE(this->get_logger(), rv_clock, 2000,
                                 "💀 禁止帯: 相手 %.2fm/s は %.1f秒 続いていないので"
                                 "「死んでいる」判定を維持（%.2f/%.1f秒）",
                                 rival_v, revive_sec, t_now - rival_fast_since_, revive_sec);
          }
        } else {
          rival_fast_since_ = -1.0;
        }
      }
      if (in_forbid_band_ && !rival_dead_ && viable) {
        viable = false;
        static rclcpp::Clock forbid_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(this->get_logger(), forbid_clock, 2000,
                             "🔎 着手見送り: [禁止帯] (s=%.1fm, 帯[%.0f,%.0f], rival=%.2fm/s)",
                             s_now, overtake_forbid_s_min_, overtake_forbid_s_max_, rival_v);
      }
    }
  }

  blackboard_->set("overtake_viable", viable);
}

// -----------------------------------------------------------------------------
// タイマー駆動によるツリーの Tick 処理
// -----------------------------------------------------------------------------
// 【前方の車までの距離に比例して速度に上限をかける・2026-08-03】
// 勝っているチーム（autoware(19).log）の collision_guard_node と同じ考え方。
// 彼らは追い越しもスタック復帰も持たず、これ1つで6周441.79秒・ペナルティ0で
// 完走している（実測: 上限 ≒ 距離 × 0.865、325回発火）。
//
// こちらは減速の仕組みが層ごとにばらばらに存在する（緊急停止の段階減速、
// 車間追従の v_cmd、追い越しの v_safe、脱出の speed_cap）。それぞれが別の
// 条件で効くので、どれかが抜けると詰まるか当たるかのどちらかになる。
// 実際 2026-08-02 は「止める仕組みを足すたびに車が動かなくなる」を3回繰り返した。
// ここは**最終段で一律にかける1本の上限**で、層の抜けを塞ぐのが役目。
//
// ⚠️ 既定は無効。連勝中の提出構成を変えないため、環境変数で明示的に有効化する。
// -----------------------------------------------------------------------------
// 巡航の最低速度
//
// 【なぜ・2026-08-08】止まると復帰に10秒以上かかる（[[stopping_costs_15_seconds]]:
// 全開でも実加速 0.36〜0.58m/s²）。一方で減速の機構は層ごとに独立して4つあり、
// どれか1つでも0を出せば車は止まる。個々の層を直すたびに別の層が0を出す、という
// 直し方を何度も繰り返してきたので、**最後に一箇所で下限を入れる**方式へ変える。
//
// 実測の根拠（上位チーム race50 との比較）:
//     相手  opp項が生きている1745tick 平均 4.92m/s / v<0.5 は全体の 7.1%
//     自分  race49 EmergencyStop 164.7秒(30.1%)・平均 0.09m/s / v<0.5 が 69.4%
// 清走のラップは自分のほうが約9秒/周速く、差は全部ここで出ている。
//
// ⚠️ リカバリー中は適用しない。脱出は低速の前後動と後退そのものが手段なので、
//    下限を入れると切り返しが成立しない。traj_source が 🆘Escape 系のとき、
//    および後退要求が立っているときは素通しする。
//    【2026-08-09】ここに stuck_active を含めていたが、latch したままなので
//    Follow/Overtake を出している間も床が外れていた。下の in_recovery を参照。
// ⚠️ 上げる方向にしか触らない。既に下限より速い点はそのまま（減速のみを許す）。
void BtNavigatorNode::apply_min_cruise_speed(
  autoware_auto_planning_msgs::msg::Trajectory & traj)
{
  if (min_cruise_speed_mps_ <= 0.0 || traj.points.empty()) { return; }

  bool reverse_request = false;
  blackboard_->get("reverse_request", reverse_request);
  std::string src;
  blackboard_->get("traj_source", src);
  // 【stuck_active だけでは素通しにしない・2026-08-09 race65 の実測で修正】
  // 素通しの意図は「脱出の前後動と後退を邪魔しない」ことだが、stuck_active は
  // BT が Follow/Overtake を出している最中も latch したままなので、実際には
  // **「止まっている間だけ床が外れる」**という逆の動作になっていた。
  // 実測(race65, T2 に d2 が469秒停止。📤 の `v_traj=前→後` の後ろが床を通した値):
  //     t= 26.4 出所=🚗💨Follow  v_traj=0.00→0.00  実車速=0.35
  //     t=150.7 出所=🔄Overtake  v_traj=0.00→0.00  実車速=0.00
  //   最長36.2秒の区間で publish した v_traj の 47%、32.4秒の区間で 68% が 0.00。
  //   制御指令(mcap)も 52-62% が 0.00m/s で、close_quarters_min_mps(3.0) は **0%**。
  //   出所は Escape ではないのに床が効いていない＝ stuck_active による素通し。
  // 停止した他車がラインに居ると全ての下限が 0 になるので（下限はどれも
  // 「相手の速度」基準）、ここが最後の砦なのに一番必要な場面で外れていた。
  // 直近3本の敗因はすべてこの形: race57 T8 187s / race64 T8 155s / race65 T2 199.7s。
  //
  // 後退そのもの(reverse_request)と、Escape が軌道を持っている tick は従来どおり
  // 素通しするので、切り返しは壊れない。
  // ⚠️ 相手の近くでは close_quarters_cap が下でこの床を下げる。本当に楔になった
  //    場合は後段の apply_vehicle_pin_guard(1.0m/s) が効く。したがって最悪でも
  //    0 ではなく 1.0-3.0m/s の這いになる。
  // ⚠️ 退行したら stuck_active を下の式へ戻すだけで従来動作。
  const bool in_recovery =
    reverse_request || (src.find("Escape") != std::string::npos);
  if (in_recovery) { return; }

  // 【下限が上限を上書きしていた・2026-08-09 race57 で判明】
  // ExecuteOvertakeAction は「横に出切るまで詰めない」として out.points に
  // speed_cap（相手の速度）をかけるが、その直後にこの関数が全点を 4.17m/s まで
  // 引き上げるので、**cap は一度も車に届かない**。
  // 実測(autoware(57).log, t=1786193945、T8 進入):
  //     🤝 横に出切るまで詰めない: true_clearance=0.86m (必要1.45m),
  //        gap=5.10m < 限界6.00m (closing=4.93m/s) -> speed_cap=1.44m/s
  //     📤 出力: 出所=🔄Overtake v_traj=6.94→6.94m/s   ← cap が消えている
  //   その1秒後に gap 5.07→3.01→1.06→0.00m、縦加速度 12.7m/s² のスパイク（接触）。
  // 横幅が足りないまま縦だけ詰めた結果で、下限の趣旨（止まらない）とは無関係。
  // 上位2チームとの差もここに出ている（相手までの距離帯ごとの自車平均速度）:
  //     6-10m   うち 2.16m/s(横0.85m) / race56 2.40m/s(横1.82m)
  //   相手は 6-10m の時点で既に横へ 1.8m 出ており、こちらは 0.85m しか出ていない。
  //   「先に横へ出て、それから詰める」を成立させるには cap が効く必要がある。
  // 下限は cap を超えない範囲でだけ働かせる（cap が無いときは従来どおり）。
  // ⚠️ cap は「相手の速度」なので、相手が止まっていれば 0 になる。そのまま下限に
  // すると **止まっている相手の後ろで自分も止まる**＝[[rival_stopped_is_unhandled]]
  // と race49 の 69%停止が再発する。実測(race57 の T8)では cap の平均 0.97m/s・
  // 15件中10件が 1.16m/s 未満で、まさにその状況だった。
  // 下げてよいのは「全開で詰めるのをやめる」ところまでで、這う速度は必ず残す。
  // ここより遅くて動けなくなった場合は、挟まれ検知(apply_vehicle_pin_guard)の担当。
  double close_quarters_cap = std::numeric_limits<double>::max();
  blackboard_->get("close_quarters_cap", close_quarters_cap);
  double capped_floor =
    std::max(close_quarters_min_mps_, std::max(0.0, close_quarters_cap));

  // 【近接保護を「枝」ではなく「実測の車間」で決める・2026-08-09 race67 で追加】
  // 上の close_quarters_cap は ExecuteOvertakeAction の 🤝 枝でしか書かれず、しかも
  // 毎tick DBL_MAX にリセットされる。したがって BT が EmergencyStop や Follow に
  // 落ちた tick は **近接保護が一切無く、床は満額の min_cruise(4.17m/s)** になる。
  // forbid_emergency_stop=true で停止要求も出さないので、近接での制動権限がゼロだった。
  //
  // 実測(race67。4.17周 484.7秒で敗北、車同士の接触 11件 102.0秒＝レースの21%):
  //     📤 出力: 出所=🛑EmergencyStop v_traj=0.00→4.17m/s blocking_gap=1.98m
  //     「前方車が3m以内なのに床が持ち上げた」publish が 85件/965件。
  //     大半が 出所=🛑EmergencyStop・gap 1.93-2.12m で 0.00→4.17。
  //     🛑 EmergencyStop 101回のうち HARD STOP 39回・v_target=0 が 52回あったが、
  //     床がそれを全部上書きしていた。
  //     🚦 の内訳も 15.0km/h が Follow 33 + EmergencyStop 26 に対し、
  //     10.8km/h(=close_quarters) は Overtake 19 だけ。
  //
  // blocking_vehicle_gap は毎tick更新される「自分の進路上に居る車までの距離」。
  // これで床を決めれば、どの枝が走ったかに依存しない。
  // ⚠️ 床を全部外すのは不可（[[race57_58_stop_fix_verified]]: 床が無かった race49 は
  //    v<0.5 が 69.4%）。外すのは接触寸前だけにする。
  // ⚠️ blocking_gap は **base_link 間の縦距離**で車体長は引かれていない
  //    （上の `gap = std::max(0.0, s_rel)`）。vehicle_info.param.yaml より
  //    base_link から前端 = 1.087+0.467 = 1.554m、後端 = 0.510m なので、
  //    **自車の前端が相手の後端に触れるのは gap = 2.064m**。
  //    実測 85件の gap は 中央 2.02m でほぼ接触点そのものだった。閾値を 2.0m に
  //    すると「当たってから床を外す」ことにしかならないので 3.5m を既定にする。
  //    接触との因果: race67 の車接触 11件のうち 10件(91%) で直前3秒に
  //    「前方3m以内で床が持ち上げた」publish があった。
  // ⚠️ 横に並んでいる車では発動させない（blocking は横位置で絞った判定なので、
  //    真横の車は入らない）。楔になった場合は従来どおり pin の担当。
  // close_quarters_release_gap_m <= 0 で従来動作（枝任せ）に戻る。
  {
    double blocking_gap = std::numeric_limits<double>::max();
    blackboard_->get("blocking_vehicle_gap", blocking_gap);
    if (close_quarters_release_gap_m_ > 0.0 && blocking_gap >= 0.0) {
      // 【解除の車間を停止距離で伸ばす・2026-08-15】既定 0.0 で従来どおり固定値のみ。
      double release_gap = emergency_release_gap_m_;
      if (min_cruise_brake_release_decel_ > 0.0) {
        double cl = 0.0;
        blackboard_->get("blocking_vehicle_closing_speed", cl);
        if (cl > 0.0) {
          const double need = cl * cl / (2.0 * min_cruise_brake_release_decel_)
                              + min_cruise_brake_release_standoff_;
          release_gap = std::max(release_gap, need);
        }
      }
      if (blocking_gap < release_gap) {
        // 【床を「0」ではなく「前の車の速度」にする・2026-08-09 実測で訂正】
        // 単純に床を外すと、緊急停止の既知の欠陥がむき出しになる。EmergencyStop の
        // 目標速度は車間だけで決まっていて相手の速度を見ていない（だから
        // emergency_open_rate という下限が用意されているが、壁が 4->18件に増えたため
        // 既定 0.0 で無効）。床がそれを覆い隠していた。
        // この帯（gap < emergency_release_gap_m かつ 🛑 が ~0 を出している）の実測:
        //     race60 26件中 25件(96%) / race66 23件中 13件(57%) / race67 64件中 48件(75%)
        //     で **相手は 1m/s 超で走っている**（例: gap=2.00m v_target=0.00 相手=3.30m/s）。
        // 床を外すだけだと、走り去る相手の後ろで自分だけ止まる。停止1回の復帰は
        // 10秒超（[[stopping_costs_15_seconds]]）なので、接触を詰まりに置き換えるだけ。
        //
        // 正しい床は「前の車より速く走らない」。相手と同速なら車間は縮まないので
        // 追突の向きには働かず、相手が止まっていれば 0 になって緊急停止がそのまま
        // 車へ届く。[[approach_speed_fixes_overtake_cap]] の follow_hold_gap と同じ性質。
        double closing = 0.0;
        blackboard_->get("blocking_vehicle_closing_speed", closing);
        double ego_v = 0.0;
        blackboard_->get("ego_speed", ego_v);
        const double rival_v = std::max(0.0, ego_v - closing);
        capped_floor = std::min(capped_floor, rival_v);
        // 【穴B: 接触域では「相手と同速」も過大・2026-08-18】既定 0.0 ＝ 無効。
        // 上の rival_v 床は「相手が止まっていれば0」の設計だが、封鎖の実測で
        // 相手が 0.6-3.3m/s で**這っている**と、車体接触域(gap 1-2m。前端が触れるのは
        // 2.064m)でも「相手と同速で押し続けろ」になる:
        //     0.00→2.36 @gap1.99m / 0.00→3.46 @1.92m / 0.00→0.96 @0.98m
        //     （封鎖の接触8件の窓で ES出力31tick中29件=94%が持ち上げられていた）
        // 接触域では床を **0** にして ES をそのまま車へ届かせる。
        // ⚠️ 詰まりの再発はしない: Follow 自身の指令が相手速度基準なので、床0でも
        //     這いは Follow から出る。ES が 0 を出すのは切迫時だけで、相手が離れて
        //     gap が開けば従来の床に戻る。
        if (min_cruise_contact_zero_gap_m_ > 0.0 &&
            blocking_gap < min_cruise_contact_zero_gap_m_)
        {
          capped_floor = 0.0;
          static rclcpp::Clock cz_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(this->get_logger(), cz_clock, 1000,
                               "🧯 接触域 %.2fm（<%.2fm）: 床を0にする（緊急停止をそのまま通す）",
                               blocking_gap, min_cruise_contact_zero_gap_m_);
        }
        static rclcpp::Clock brake_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(this->get_logger(), brake_clock, 1000,
                             "🛑 前方 %.2fm（<%.2fm）なので床を前車の速度 %.2fm/s まで下げる"
                             "（相手が止まっていれば 0＝緊急停止がそのまま通る）",
                             blocking_gap, release_gap, rival_v);
      } else if (blocking_gap < close_quarters_release_gap_m_) {
        capped_floor = std::min(capped_floor, close_quarters_min_mps_);
        // 【3.00床の押し込み・2026-08-19】既定 0 ＝ 無効。B″実測で接触8件中4件が
        // 「v_traj=3.00 のまま gap3.8-5.1m の這う相手に低速追突」だった。
        // この帯は release式(a=2.5)だと停止距離 2.8m < gap で「床維持が正しい」と
        // 判定される穴。梯子の床値を **相手速度＋マージン** でクランプする
        // （相手より速く押し込まない。相手が走っていれば実質不変）。
        const double m = min_cruise_ladder_rival_margin_;
        if (m > 0.0) {
          double cl = 0.0;
          blackboard_->get("blocking_vehicle_closing_speed", cl);
          double ev = 0.0;
          blackboard_->get("ego_speed", ev);
          const double rv = std::max(0.0, ev - cl);
          if (rv + m < capped_floor) {
            capped_floor = rv + m;
            static rclcpp::Clock lm_clock(RCL_STEADY_TIME);
            RCLCPP_INFO_THROTTLE(this->get_logger(), lm_clock, 2000,
                                 "🪜 梯子の床を相手基準へ: %.2fm/s (相手%.2f+%.1f, gap=%.2fm)",
                                 rv + m, rv, m, blocking_gap);
          }
        }
      }
    }
  }

  // 【グリッドでは下限が接触を作る・2026-08-09 実測】
  // スタート直後は 3台が 4.5m 以内に並んでおり、前の車は 2m 先に居る。そこへ
  // 「必ず 4.17m/s 出す」を課すと、避ける余地が生まれる前に前車へ届いてしまう。
  // レース序盤(発進から40秒)のペナルティ巡航(1.388m/s に張り付いた時間)の割合:
  //     下限なし  race44 0.3% / race47 2.1% / race46 22.2% / race49 22.1% / race51 22.1%
  //     下限15    race53 49.2% / race54 50.6% / race57 49.3% / race58 48.8%
  //   下限を入れた4本は 49±1% と揃っており、入れる前の中央値 22.1% の倍。
  //   同区間で「指令が 4.17m/s ちょうど」の割合は 0.1-0.4% -> 65-75% に変わっている。
  //   つまり序盤の3分の2は、他のどの層でもなく **この下限が速度を決めていた**。
  // ⚠️ 一方で下限そのものは正しい（[[race57_58_stop_fix_verified]]: race58 は
  //   v<0.5 を 7.2% まで下げて過去最良）。効くのは隊列がばらけた後で、グリッドでは
  //   逆に働く。窓を持たせて序盤だけ別の値にする。
  // 窓を距離で測るのは、詰まって進めないときに時間だけ過ぎるのを避けるため。
  // 既存の in_start_window (60m) は t+28.7s で閉じるのに対し、序盤のペナルティは
  // t+39.7s (走行77m) まで続いていたので、専用に長めの窓を持つ。
  double start_floor_or_zero = min_cruise_speed_mps_;
  const bool in_min_cruise_start_window =
    (min_cruise_start_window_m_ > 0.0) && (travelled_m_ < min_cruise_start_window_m_);
  if (in_min_cruise_start_window) {
    start_floor_or_zero = min_cruise_start_mps_;
  } else if (!min_cruise_start_logged_ && min_cruise_start_window_m_ > 0.0) {
    min_cruise_start_logged_ = true;
    RCLCPP_INFO(this->get_logger(),
                "🚦 スタート窓を抜けた（%.0fm 走行）。最低速度 %.1fkm/h を適用開始",
                travelled_m_, min_cruise_speed_mps_ * 3.6);
  }

  const double effective_floor = std::min(start_floor_or_zero, capped_floor);
  const float floor_mps = static_cast<float>(effective_floor);
  int raised = 0;
  for (auto & p : traj.points) {
    if (p.longitudinal_velocity_mps < floor_mps) {
      p.longitudinal_velocity_mps = floor_mps;
      ++raised;
    }
  }
  if (capped_floor < start_floor_or_zero) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 1000,
      "🤝 横に出切るまで詰めないので下限を %.2f->%.2fm/s に下げた (出所=%s)",
      start_floor_or_zero, effective_floor, src.empty() ? "(既定)" : src.c_str());
  }
  if (raised > 0) {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "🚦 最低速度 %.1fkm/h を適用: %d/%zu 点を引き上げ (出所=%s)",
      effective_floor * 3.6, raised, traj.points.size(),
      src.empty() ? "(既定)" : src.c_str());
  }
}

// -----------------------------------------------------------------------------
// 他車に挟まれて動けないあいだ、前進指令をクリープまで落とす。
//
// 【なぜ・2026-08-09 race57】T8 で相手2台に挟まれた 186.8 秒のあいだ、
// control_cmd は speed 1.50〜9.17m/s・accel +1.37m/s²（フルスロットル）を出し続け、
// 車は正味 1.37m しか動かなかった。前へ押す力は一切役に立っておらず、
// 払っていたのは接触ペナルティと姿勢の悪化だけだった。
//
// リカバリー中は適用しない（脱出は自分で 10km/h の上限を持っている）。
// 「押しても動かない」ことは実測済みなので、これで失う速度は無い。
// -----------------------------------------------------------------------------
void BtNavigatorNode::apply_vehicle_pin_guard(
  autoware_auto_planning_msgs::msg::Trajectory & traj)
{
  if (!pin_active_ || pin_radius_m_ <= 0.0 || traj.points.empty()) { return; }

  bool reverse_request = false;
  blackboard_->get("reverse_request", reverse_request);
  std::string src;
  blackboard_->get("traj_source", src);
  // 【stuck_active では素通しにしない・2026-08-09】apply_min_cruise_speed と
  // 揃える。あちらから stuck_active を外したのにここへ残すと、
  // 「詰まっている間だけ床(3.0m/s)が効いて、楔の上限(1.0m/s)が外れる」という
  // 最悪の組み合わせになる。この関数は apply_min_cruise_speed の *後* に走るので、
  // 両方が生きていれば pin が勝ち、本当に楔のときは 1.0m/s まで落ちる。
  if (reverse_request || src.find("Escape") != std::string::npos) {
    return;
  }

  const float cap = static_cast<float>(std::max(0.0, pin_creep_speed_mps_));
  int capped = 0;
  for (auto & p : traj.points) {
    if (p.longitudinal_velocity_mps > cap) {
      p.longitudinal_velocity_mps = cap;
      ++capped;
    }
  }
  if (capped > 0) {
    double d = -1.0;
    blackboard_->get("vehicle_pin_dist", d);
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "🧲 挟まれているので前進を %.1fm/s に制限: %d/%zu 点 (最寄り %.2fm, 出所=%s)",
      pin_creep_speed_mps_, capped, traj.points.size(), d,
      src.empty() ? "(既定)" : src.c_str());
  }
}

void BtNavigatorNode::apply_collision_guard(
  autoware_auto_planning_msgs::msg::Trajectory & traj)
{
  if (collision_guard_gain_ <= 0.0 || traj.points.empty()) { return; }
  double gap = std::numeric_limits<double>::max();
  bool valid = false;
  blackboard_->get("front_vehicle_valid", valid);
  blackboard_->get("front_vehicle_gap", gap);
  if (!valid || !std::isfinite(gap)) { return; }
  // 上限 = 距離 × ゲイン。距離が縮むほど滑らかに絞る（段差を作らない）。
  const double cap = std::max(collision_guard_min_speed_, collision_guard_gain_ * gap);
  const float cap_f = static_cast<float>(cap);
  bool touched = false;
  for (auto & p : traj.points) {
    if (p.longitudinal_velocity_mps > cap_f) { p.longitudinal_velocity_mps = cap_f; touched = true; }
  }
  if (touched) {
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "🛡️ 速度上限 %.2fm/s（前方 %.2fm）", cap, gap);
  }
}

// 【コリドー違反の代償を決めて配る・2026-08-03】
// MPC のスラック（コリドー制約を「絶対禁止」から「高い代償」に変える仕組み）の
// 重みを、ここで決めて publish する。
//
// なぜ MPC 側で決めないか: 私たちの構成では MPC の V2X 障害物回避が有効でなく、
// 相手の情報は bt_navigator にしか無い（実測で MPC 側の V2X コールバックが
// 一度も走らないことを確認）。コリドー各点のデータもここにある。
//
// 式:  代償 = 基準 × (1 + a×相手の読めなさ) ÷ (1 + b×この先のコース幅)
//
//   ・相手が読めない（接近速度が安定しない）ほど高く   → 離れて走る
//   ・この先のコース幅が広いほど安く                   → 近づいてよい
//
// 後者は「次のコーナーの先が広ければ、多少読めない相手でも今のうちに接近して
// おく価値がある（そこで抜けるから）」という判断。逆に先が狭ければ近づいても
// 抜きどころが無いので離れていたほうがよい。
void BtNavigatorNode::publish_slack_weight(double ego_s, double closing)
{
  if (slack_base_weight_ <= 0.0) { return; }

  // 相手の読めなさ: 接近速度のばらつき（移動標準偏差）で測る。
  // 位置しか来ない V2X で「予測が当たっているか」を測る最も安い代理指標。
  closing_hist_.push_back(closing);
  if (closing_hist_.size() > kClosingHistN) { closing_hist_.pop_front(); }
  double unpredictability = 0.0;
  if (closing_hist_.size() >= 4) {
    double m = 0.0;
    for (double c : closing_hist_) { m += c; }
    m /= static_cast<double>(closing_hist_.size());
    double var = 0.0;
    for (double c : closing_hist_) { var += (c - m) * (c - m); }
    unpredictability = std::sqrt(var / static_cast<double>(closing_hist_.size()));
  }

  // この先のコース幅: 走行方向へ kRoomLookaheadM ぶんの (ub - lb) の中央値。
  // 一点の広さで判断すると、たまたま広い場所に釣られる。
  double room = 0.0;
  if (!corridor_.empty()) {
    const size_t n = corridor_.size();
    const size_t i0 = static_cast<size_t>(
      std::clamp(ego_s, 0.0, static_cast<double>(n - 1)));
    std::vector<double> w;
    for (size_t k = 0; k < kRoomLookaheadM && k < n; ++k) {
      const auto & cp = corridor_[(i0 + k) % n];
      w.push_back(cp.ub - cp.lb);
    }
    if (!w.empty()) {
      std::nth_element(w.begin(), w.begin() + w.size() / 2, w.end());
      room = w[w.size() / 2];
    }
  }

  // ⚠️ ここが配るのは **Q[e_y] の倍率（無次元）** であって絶対値ではない。
  // 絶対値を配っていた版は実測で破綻した（2026-08-03: base 100000 を配ったところ
  // 実効 61350 となり、Q[e_y]=1e6 に対する分岐点が 3cm。コリドーを常時 0.6m 破って
  // 壁に当たり続け、後退221回・脱出20サイクル・参照線から5.35m 外れてピットイン）。
  // bt_navigator は Q を知らないので、絶対値を決める資格がない。掛けるのは MPC 側。
  //   倍率 1 → 分岐点 0.50m / 倍率 4 → 2.0m / 倍率 10 → 事実上「解けないときだけ」
  const double q_scale = slack_base_weight_
    * (1.0 + slack_unpred_gain_ * unpredictability)
    / (1.0 + slack_room_gain_ * std::max(0.0, room - kRoomBaselineM));
  std_msgs::msg::Float32 msg;
  msg.data = static_cast<float>(q_scale);
  pub_slack_weight_->publish(msg);
  RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                       "🎲 違反の代償 Q[e_y]x%.2f（読めなさ %.2fm/s, この先の幅 %.1fm）",
                       q_scale, unpredictability, room);
}

void BtNavigatorNode::on_timer()
{
  // 【毎tick更新すること・2026-08-04 実測で移動】実測の空きは以前コリドー更新の
  // ブロック内で書いていたが、そこは毎tickは走らない。結果、同じ「前方3.94m」でも
  // 90回中3回しか値が届かず、残り87回は -1（使えない）として従来どおり待っていた。
  // 0.5秒以内に届いていなければ -1 を入れ、受け手が参照線基準へ落ちられるようにする。
  {
    const double fs_age = (this->now() - free_space_stamp_).seconds();
    const bool fs_ok = (free_space_stamp_.nanoseconds() > 0) && (fs_age < 0.5);
    blackboard_->set("free_space_left", fs_ok ? free_space_left_ : -1.0);
    blackboard_->set("free_space_right", fs_ok ? free_space_right_ : -1.0);
    blackboard_->set("free_space_min", fs_ok ? free_space_min_ : -1.0);
  }

  // 【速度依存の壁マージン・2026-08-20】0.0 ＝ 無効（既定）。
  // 利用者の指摘「低速では高速と挙動がかなり違う、その対応が入っていない」を検証した実測
  // （正常なカーブ走行・脱出±2秒と|ヨー|>20度を除外）:
  //     0.5-2m/s: 内側にいる割合 **95%** / 線から1.28m / **壁まで0.67m**（半幅0.65＝実質2cm）
  //     2-4m/s  : 77% / 1.18m / 0.81m      4-6m/s: 83% / 0.82m / 1.08m
  //     6-8m/s  : 78% / 0.53m / 1.30m      8-12m/s: 53% / 0.37m / **1.44m**
  // ⚠️方向はアンダーステア（外へ膨らむ）ではなく**内側へ切り込む**。
  //   したがって low_speed_corner_offset（外側へ押す）は実態と噛み合っていない。
  // `corridor_margin` は速度によらず一律1.30mでこの差を織り込んでいないので、
  // 低速でだけ上乗せする。目標「壁まで0.95m(半幅0.65+安全0.30)」からの逆算:
  //     v=1.0→+0.28 / v=3.0→+0.14 / v=5.0以上→0   近似 bonus*clamp(1-v/vmax,0,1)
  // 代償（ピアが全周で計算・live_allowed 側）: Δ=0.30 で 1.20m が片側で成立する地点は
  //     349/350 → **347/350（99%）**、きついカーブ内でも 214/215 → 213/215。**2地点だけ**。
  // ⚠️適用先は live_allowed と点ごと成形の両方（片方だけだと「振幅は絞ったが各点は
  //   壁寄りのまま」という不整合が残る）。⚠️`param_corridor_margin` 自体は書き換えない
  //   ——corridor_ub/lb は publish 時に margin を足し、消費時に引く設計なので、
  //   tick ごとに値が動くと足し引きがずれる。**別のボーナスとして配る**。
  {
    double bonus = 0.0;
    if (corridor_margin_low_speed_bonus_ > 0.0 && current_odom_) {
      const double v = std::hypot(current_odom_->twist.twist.linear.x,
                                  current_odom_->twist.twist.linear.y);
      const double vmax = std::max(0.1, corridor_margin_bonus_vmax_);
      bonus = corridor_margin_low_speed_bonus_ * std::clamp(1.0 - v / vmax, 0.0, 1.0);
    }
    blackboard_->set("param_corridor_margin_bonus", bonus);
  }

  // 【掃引ガード・2026-08-20】0.0 ＝ 無効（既定）。
  // 実戦5本の壁接触12件を占有格子で分類したところ **カーブ中100%** で、s=121(R=6m)の
  // 4件は「経路は0.62mに正しく絞られているのに実車が1.10-1.13mまで膨らみ、余裕0.64mで
  // 半幅0.65を割る」＝**コリドーの失敗ではなくコーナーの追従誤差**だった。
  // ⚠️瞬時値（ego_room_left/right）で頭打ちにする案は**原理的に不可**と実測で確定:
  //   清走の56%で0.5m以上絞る（縛る量 中央0.52m ＝ コーナーの膨らみと同じ桁）。
  //   ego_room が拾うのは「危険」ではなく「コーナーで内側の壁に近いこと」そのもので、
  //   車は線から2-3m外れて曲がる以上、正常な旋回と区別できない。2026-08-01 に
  //   これで ペナルティ6→15件・スタック64→155tick に悪化した記録がある。
  // ⚠️このブロックは on_timer() に置くこと。当初 update_front_vehicle()（V2Xコールバック）
  // に書いたため、**単独走行では他車のメッセージが来ず一度も実行されなかった**。
  // 陽性対照のログが0行だったので気づけた（発火数だけ見ていたら「0発火＝正常」で通していた）。
  // ⚠️同じ理由で ego_room_left/right も V2X 依存のままである（未修正）。
  // ここでは**今の姿勢と旋回を等曲率で外挿し、車体4隅がこの先どこまで壁に近づくか**を見る。
  // ピアの逆算（実戦5本・接触12件）で動作点を選定:
  //     地平線0.5s/閾値0.20m → リード中央 **0.70秒**・12件中10件を0.5秒以上前に検出・
  //     清走での誤警報 **2.8%**（ego_room の56%に対し20分の1）
  //     地平線を延ばすとリードは伸びるが誤警報が 0.8s:10.4% / 1.0s:17.5% / 1.5s:33.8% と急増
  //   取り逃す2件は s=78.2 と s=224.3 の高速時（v≈6.2）で、0.5秒では3-4mしか先を見ないため。
  // ⚠️これは**検出**の分析であって効果ではない。「警告できた」と「反応すれば当たらなかった」
  //   は別。オフセットを戻すのに offset_rate=1.5m/s で0.5m＝0.33秒要るので時間的には
  //   間に合う計算だが、**戻した結果どうなるかは走らせないと分からない**。
  if (occ_.valid && sweep_guard_horizon_s_ > 0.0 && current_odom_) {
    const auto & q = current_odom_->pose.pose.orientation;
    double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                            1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double v = current_odom_->twist.twist.linear.x;
    const double wz = current_odom_->twist.twist.angular.z;
    // 車体4隅（base_link 基準）。vehicle_info: 前1.554 / 後-0.510 / 半幅0.650。
    constexpr double kFront = 1.554, kRear = -0.510, kHalfW = 0.650;
    const double corners[4][2] = {
      {kFront, kHalfW}, {kFront, -kHalfW}, {kRear, kHalfW}, {kRear, -kHalfW}};
    double px = current_odom_->pose.pose.position.x;
    double py = current_odom_->pose.pose.position.y;
    double worst_left = std::numeric_limits<double>::max();
    double worst_right = std::numeric_limits<double>::max();
    constexpr double kDt = 0.1;
    for (double t = kDt; t <= sweep_guard_horizon_s_ + 1e-6; t += kDt) {
      px += v * std::cos(yaw) * kDt;
      py += v * std::sin(yaw) * kDt;
      yaw += wz * kDt;
      const double cy = std::cos(yaw), sy = std::sin(yaw);
      for (const auto & c : corners) {
        const double cx = px + c[0] * cy - c[1] * sy;
        const double cyy = py + c[0] * sy + c[1] * cy;
        // その隅から車体の左右へ短いレイを飛ばす。長さは閾値ではなく
        // max(閾値, 補正上限) まで伸ばす＝余裕を 0.20m 以上でも実測でき、
        // 「補正が要らない場面」と「ぎりぎりの場面」が区別できる。
        // 【レイ長を補正上限から切り離す・2026-08-20】
        // 従来 lim = max(clearance, max_correction) = 0.40m だったため、診断値
        // 「掃引余裕」が 0.40 で検閲され、**268標本の93-95%が上限に貼り付いて**
        // 「10m空き」と「0.41m」が区別できなかった。この機構のコメント自身が要求する
        // 陽性対照（値が上限に張り付かず幾何と整合するか）を満たしていない。
        // ★挙動は変わらない: 下の補正は `if (sw < thr)` の中でしか動かず、
        //   `cut = min(cut_max, thr - sw)` は **sw < thr のときの sw** しか使わない。
        //   ray_to_wall は壁に当たればそこで返すので、sw < thr の領域の値は
        //   limit を伸ばしても**一字一句同じ**。変わるのは thr を超える側＝ログだけ。
        // sweep_guard_probe_m <= 0 なら従来式（切り戻し用）。
        const double lim = (sweep_guard_probe_m_ > 0.0)
          ? sweep_guard_probe_m_
          : std::max(sweep_guard_clearance_m_, sweep_guard_max_correction_m_);
        const double dl = ray_to_wall(cx, cyy, -sy, cy, lim);
        const double dr = ray_to_wall(cx, cyy, sy, -cy, lim);
        worst_left = std::min(worst_left, dl);
        worst_right = std::min(worst_right, dr);
      }
    }
    blackboard_->set("sweep_guard_left", worst_left);
    blackboard_->set("sweep_guard_right", worst_right);
    // 【陽性対照・2026-08-20】閾値割れでなくても定期的に値そのものを出す。
    // ⚠️発火回数だけを見ると「生きているか」を判定できない。単独走行では相手が
    // 居ないので車は参照線の近くを走り、**発火0回が正常**であり得る。それを
    // 「機構が死んでいる」と読むのも「効いている」と読むのも誤り。
    // 今夜だけで「🧷が教科書的な場面で0発火（実はバグ）」「🪞が k=1 しか出ない
    // （実はハーネスが連鎖を作らない）」と、発火数だけでは分からない例が2件出た。
    // **機構の生死は内部量の観測で確かめる**——値が毎tick更新され、上限に張り付かず、
    // コーナーで小さくなり、幾何と整合するか。バッグから独立に再現して突き合わせられる。
    {
      static rclcpp::Clock sgv_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(this->get_logger(), sgv_clock, 2000,
                           "🧹 掃引余裕: 左%.2f 右%.2f (上限%.2f, v=%.2f w=%.2f)",
                           worst_left, worst_right,
                           (sweep_guard_probe_m_ > 0.0)
                             ? sweep_guard_probe_m_
                             : std::max(sweep_guard_clearance_m_,
                                        sweep_guard_max_correction_m_),
                           v, wz);
    }
    if (worst_left < sweep_guard_clearance_m_ - 1e-6 ||
        worst_right < sweep_guard_clearance_m_ - 1e-6)
    {
      static rclcpp::Clock sg_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(this->get_logger(), sg_clock, 1000,
                           "🧹 掃引ガード: %.1f秒先までに車体4隅が壁へ 左%.2fm 右%.2fm "
                           "(閾値%.2fm, v=%.1fm/s, ω=%.2frad/s)",
                           sweep_guard_horizon_s_, worst_left, worst_right,
                           sweep_guard_clearance_m_, v, wz);
    }
  } else {
    blackboard_->set("sweep_guard_left", std::numeric_limits<double>::max());
    blackboard_->set("sweep_guard_right", std::numeric_limits<double>::max());
  }

  // 【脱出は前が空いていれば後退しない・2026-08-20 実測で追加】
  // ExecuteEscapeAction は episode の開始で `in_reverse_phase_ = (reverse_sec > 0.0)`
  // と**無条件に後退から始める**。前方が通れるかを一度も見ていない。
  // 実測 (autoware(9)(10) = リリース 8464a140、脱出イベント全12件):
  //     前進で行ける距離 7.40 / 8.10m（8.10 は掃引の上限＝完全に空き）
  //     それでも 12/12 が REV から開始し、REV→FWD→REV→REV→FWD で毎回約10秒を捨てる
  // 利用者の目視「クリアランスがめちゃあるのに何度もバックする」と一致する。
  // ここで車体形状のまま直進で前へ掃いて、通れる距離を publish する。
  // ⚠️ 占有格子は**静的地図**なので他車は入っていない。単独でこの値を使うと
  //    前走車へ突っ込む。消費側で「前方の車までの距離」と **min を取ること**。
  // ⚠️ 舵は見ない（直進のみ）。「まっすぐ前が空いているか」だけを答える量にする。
  //    曲がって逃げられるかは別問題で、混ぜると何を測ったのか分からなくなる。
  if (occ_.valid && current_odom_) {
    const auto & q = current_odom_->pose.pose.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                  1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    double px = current_odom_->pose.pose.position.x;
    double py = current_odom_->pose.pose.position.y;
    constexpr double kFront = 1.554, kHalfW = 0.650;
    constexpr double kMaxScan = 6.0;
    // 前バンパーの左端・中央・右端から真っ直ぐ前へレイを飛ばし、最小を取る。
    // ray_to_wall は格子外も「そこで当たった」として返すので、コース外へは伸びない。
    double clear = kMaxScan;
    for (const double b : {-kHalfW, 0.0, kHalfW}) {
      const double sx = px + kFront * cy - b * sy;
      const double sy2 = py + kFront * sy + b * cy;
      clear = std::min(clear, ray_to_wall(sx, sy2, cy, sy, kMaxScan));
    }
    blackboard_->set("escape_forward_clear_m", clear);
    static rclcpp::Clock fc_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(this->get_logger(), fc_clock, 2000,
                         "🛣️ 前方の空き %.2fm (上限%.1fm, 直進・車体幅で掃引)",
                         clear, kMaxScan);
  } else {
    blackboard_->set("escape_forward_clear_m", -1.0);
  }

  // ツリー未構築（XML不正・登録漏れ等）なら何もしない（未構築ツリーの tick はクラッシュ要因）
  if (!bt_loaded_) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                          "Behavior Tree is not loaded. Skipping tick.");
    return;
  }

  // 自車の位置とベースの軌道が揃うまではツリーを回さない（安全策）
  if (!current_odom_ || !base_trajectory_) {
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Waiting for Odometry and Base Trajectory to be received...");
    return;
  }

  // EmergencyStopAction が実際にtickされたかどうかをこのtickぶんだけ判定するため、
  // 毎tick一旦falseに戻す（EmergencyStopAction::tick()内でtrueへ上書きされる）。
  //
  // 【1tick前の値を残す・2026-08-08】
  // ツリーは ReactiveFallback > ReactiveSequence[ Inverter(IsStuck), SafetyLayer ]
  // という並びで、**IsStuck は EmergencyStopAction より先に tick される**。
  // したがって IsStuck の中で emergency_stop_active を読むと、この行で false に
  // 戻された直後の値しか見えず、「自分で緊急停止中かどうか」を判定できない。
  // 直前の tick の値を別のキーに退避してから戻す。40Hz なら 25ms 前の値なので、
  // 「いま緊急停止しているか」の判定には十分新しい。
  bool prev_emergency_stop = false;
  blackboard_->get("emergency_stop_active", prev_emergency_stop);
  blackboard_->set("emergency_stop_active_prev", prev_emergency_stop);
  blackboard_->set("emergency_stop_active", false);

  // このツリーtickの識別子。IsStuck が二重に時間を進めないために使う。
  blackboard_->set("tick_seq", ++tick_seq_);

  // 追い越しの成立可能性。SafetyLayer を降ろしてよいかの判断と
  // ExecuteOvertakeAction の着手判定が同じ数字を見るよう、ここで一度だけ計算する。
  // 🤝 が読む「緩和済みの要求分離」を毎tick 生の値へ戻してから viability を回す。
  // update_overtake_viability() は前方車が居ない tick では早期に抜けるので、
  // 戻さないと緩めた値が居座り、相手が居なくなった後まで要求が下がったままになる。
  blackboard_->set("overtake_required_sep_eff",
                   bb_double(blackboard_, "param_min_overtake_clearance", 1.45));
  update_overtake_viability();

  // 後退要求も emergency_stop_active と同様、tick された枝だけが立てる一時フラグ。
  blackboard_->set("reverse_request", false);

  // 「横に出切るまで詰めない」の速度上限も同じ扱い。ExecuteOvertakeAction が
  // その枝を通った tick だけ値を書く。書かれなければ上限なし（＝従来動作）。
  blackboard_->set("close_quarters_cap", std::numeric_limits<double>::max());

  // 【切り分け経路・2026-07-29】debug_force_offset が立っているあいだは、ツリーを
  // 回さずベース軌道を丸ごと横へずらして publish する。追い越しの門番・ランプ・
  // 再構築のタイミングを全部外して、「MPCは横にずれた参照軌道に追従できるのか」
  // だけを見る。実測で、publish した軌道は指令どおり1.80mずれているのに車は0.25m
  // しか寄らない（比0.06、相関-0.26）という結果になっており、その切り分けに使う。
  if (std::abs(debug_force_offset_) > 1e-3) {
    autoware_auto_planning_msgs::msg::Trajectory shifted = *base_trajectory_;
    auto & pts = shifted.points;
    for (size_t i = 0; i < pts.size(); ++i) {
      const size_t j = (i + 1 < pts.size()) ? i + 1 : i;
      const size_t k = (i + 1 < pts.size()) ? i : (i > 0 ? i - 1 : i);
      const double dx = pts[j].pose.position.x - pts[k].pose.position.x;
      const double dy = pts[j].pose.position.y - pts[k].pose.position.y;
      const double len = std::hypot(dx, dy);
      if (len < 1e-3) { continue; }
      pts[i].pose.position.x += (-dy / len) * debug_force_offset_;
      pts[i].pose.position.y += (dx / len) * debug_force_offset_;
    }
    pub_mpc_trajectory_->publish(shifted);
    std_msgs::msg::Bool resume_msg;
    resume_msg.data = true;
    pub_control_mode_request_->publish(resume_msg);
    std_msgs::msg::Float32 off_msg;
    off_msg.data = static_cast<float>(debug_force_offset_);
    pub_applied_offset_->publish(off_msg);
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "🧪 debug_force_offset=%.2fm: ベース軌道を丸ごとずらして publish 中",
                         debug_force_offset_);
    return;
  }

  // 【状態格子の1本を手で作って渡す・2026-08-01】Path Planner にラティスを採用する
  // 前提として「**いまの状態から生やした経路**を MPC は追うのか」だけを切り分ける。
  //
  // debug_force_offset（上）との違いが本質。あちらは軌道を丸ごと平行移動するので、
  // 車は開始時点でいきなり 1.8m ずれた線を渡される＝ステップ入力になる。実測では
  // 50%到達に 3.56秒(26.4m) かかり、実現率は +0.06〜+0.23 だった。
  // Frenet 状態格子は候補を「いまの (s, d, ḋ, d̈)」から生やすので、
  //   d(0) = 現在の横偏差、d'(0) = 0、d(L) = 目標、d'(L) = d''(L) = 0
  // を満たす5次多項式になり、**車は常に自分が居る点から始まる経路を渡される**。
  // 今日 e_y_center_blend=0.0 が壊れた原因（現在の e_y を初期値に固定する制約と
  // コリドー境界の衝突）は、この形なら構成上起きない。
  //
  // 実現率が +0.9 付近まで上がるなら、ラティス + MPC の設計全体が成立する。
  // 上がらないなら追従器を Pure Pursuit へ替える判断ができる。
  if (std::abs(debug_lattice_offset_) > 1e-3 && base_trajectory_ &&
      !base_trajectory_->points.empty())
  {
    auto traj = *base_trajectory_;
    auto & pts = traj.points;
    const size_t n = pts.size();
    const double ego_x = current_odom_->pose.pose.position.x;
    const double ego_y = current_odom_->pose.pose.position.y;

    // 弧長と、自車に最も近い点
    std::vector<double> s(n, 0.0);
    for (size_t i = 1; i < n; ++i) {
      s[i] = s[i - 1] + std::hypot(
        pts[i].pose.position.x - pts[i - 1].pose.position.x,
        pts[i].pose.position.y - pts[i - 1].pose.position.y);
    }
    size_t ego_idx = 0;
    double best = std::numeric_limits<double>::max();
    for (size_t i = 0; i < n; ++i) {
      const double d2 = std::hypot(pts[i].pose.position.x - ego_x,
                                   pts[i].pose.position.y - ego_y);
      if (d2 < best) { best = d2; ego_idx = i; }
    }
    // 現在の横偏差（左を正）。これが5次多項式の始点になる。
    const double ego_lat = [&]() {
      const size_t j = (ego_idx + 1 < n) ? ego_idx + 1 : ego_idx;
      const size_t k = (ego_idx + 1 < n) ? ego_idx : (ego_idx > 0 ? ego_idx - 1 : ego_idx);
      const double tx = pts[j].pose.position.x - pts[k].pose.position.x;
      const double ty = pts[j].pose.position.y - pts[k].pose.position.y;
      const double tl = std::hypot(tx, ty);
      if (tl < 1e-6) { return 0.0; }
      const double rx = ego_x - pts[ego_idx].pose.position.x;
      const double ry = ego_y - pts[ego_idx].pose.position.y;
      return (-ty / tl) * rx + (tx / tl) * ry;   // 左が正
    }();

    const double L = std::max(5.0, debug_lattice_length_);
    const double d1 = debug_lattice_offset_;

    // 【候補は一度確定したら世界座標で保持する・2026-08-01】
    // 毎tick「いまの横位置」から生やし直すと、車は常に自分の経路の始点に居ることに
    // なり、**横方向の目標が永久に後退して car は横へ動く必要が生じない**。
    // 実測でそうなった（ego_lat が -1.5〜+2.7 と揺れるだけで目標1.80mへ寄らない）。
    // ラティスは「候補を選んだらその経路を追い切る」ものなので、確定した弧長起点と
    // 始点横偏差を保持し、以後は同じ world 座標の経路を出し続ける。
    // これは設計上の要請でもある: 再計画は状況が変わったときだけ行い、
    // 追従中の経路を毎tick引き直してはいけない。
    if (!lattice_committed_) {
      lattice_committed_ = true;
      lattice_anchor_s_ = s[ego_idx];
      lattice_d0_ = ego_lat;
      RCLCPP_WARN(this->get_logger(),
                  "🧪 状態格子を確定: 始点横偏差%.2fm → 目標%.2fm（長さ%.0fm）",
                  lattice_d0_, d1, L);
    }
    const double d0 = lattice_d0_;
    for (size_t i = 0; i < n; ++i) {
      double s_rel = s[i] - lattice_anchor_s_;
      if (s_rel < 0.0) { s_rel += s.back(); }   // 1周を閉じる
      double d;
      if (s_rel >= L) {
        d = d1;                                  // 到達後は保持（実現率を測るため）
      } else {
        // 5次多項式: d(0)=d0, d'(0)=d''(0)=0, d(L)=d1, d'(L)=d''(L)=0
        const double t = s_rel / L;
        const double h = 10 * t * t * t - 15 * t * t * t * t + 6 * t * t * t * t * t;
        d = d0 + (d1 - d0) * h;
      }
      const size_t j = (i + 1 < n) ? i + 1 : i;
      const size_t k = (i + 1 < n) ? i : (i > 0 ? i - 1 : i);
      const double dx = pts[j].pose.position.x - pts[k].pose.position.x;
      const double dy = pts[j].pose.position.y - pts[k].pose.position.y;
      const double len = std::hypot(dx, dy);
      if (len < 1e-3) { continue; }
      pts[i].pose.position.x += (-dy / len) * d;
      pts[i].pose.position.y += (dx / len) * d;
    }

    // 確定点からどれだけ進んだか。L を超えていれば目標に載っているはず。
    double travelled = s[ego_idx] - lattice_anchor_s_;
    if (travelled < 0.0) { travelled += s.back(); }

    pub_mpc_trajectory_->publish(traj);
    std_msgs::msg::Bool resume_msg;
    resume_msg.data = true;
    pub_control_mode_request_->publish(resume_msg);
    std_msgs::msg::Float32 off_msg;
    off_msg.data = static_cast<float>(debug_lattice_offset_);
    pub_applied_offset_->publish(off_msg);
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 500,
      "🧪 状態格子: 目標%.2fm 始点%.2fm 長さ%.0fm 進行%.0fm → 実現%.2fm (比%.2f)",
      d1, d0, L, travelled, ego_lat, (std::abs(d1) > 1e-3 ? ego_lat / d1 : 0.0));
    return;
  }

  // 【現在時刻を配る】アクションノードが「自分が連続して tick されている時間」を
  // 測れるようにする。追い越しの打ち切り（kMaxOvertakeSec）に使う。
  // ⚠️2026-08-02: P1 の差し戻しでこの行ごと消え、タイマーが常に0を読むため
  // 打ち切りが一度も発火しなかった。機能とその土台は同じコミットで扱うこと。
  {
    double ego_s_now = 0.0, closing_now = 0.0;
    blackboard_->get("ego_arc_s", ego_s_now);
    blackboard_->get("front_vehicle_closing_speed", closing_now);
    publish_slack_weight(ego_s_now, closing_now);
  }

  blackboard_->set("now_sec", this->now().seconds());

  // Behavior Tree を1ステップ実行
  BT::NodeStatus status = tree_.tickExactlyOnce();

  // ツリーの実行結果に応じて、最終的な軌道を出力
  if (status == BT::NodeStatus::SUCCESS || status == BT::NodeStatus::RUNNING) {
    autoware_auto_planning_msgs::msg::Trajectory output_traj;

    // アクションノード（ExecuteOvertakeAction等）が加工して出力した軌道をBlackboardから回収
    if (!blackboard_->get("output_trajectory", output_traj)) {
      output_traj = *base_trajectory_;
    }
    const float v_before = output_traj.points.empty() ? 0.0f
      : std::max_element(output_traj.points.begin(), output_traj.points.end(),
          [](const auto & a, const auto & b) {
            return a.longitudinal_velocity_mps < b.longitudinal_velocity_mps;
          })->longitudinal_velocity_mps;
    apply_collision_guard(output_traj);
    apply_min_cruise_speed(output_traj);
    // 下限のあとに掛ける。挟まれているあいだは下限より遅くてよい（というより、
    // 押しても物理的に動かないことが実測で分かっている）。
    apply_vehicle_pin_guard(output_traj);
    pub_mpc_trajectory_->publish(output_traj);

    // 【最終的に誰が速度を決めたのかを1行で出す・2026-08-07 追加】
    // output_trajectory を書くノードは9箇所あり、さらに apply_collision_guard が
    // その上から丸める。これまで「止める経路が3つあるうち1つを塞ぎ忘れていた」
    // 種類の欠陥を3回作っており（スタート窓の封鎖/TTC/target_gap、緊急停止の
    // ハードストップ、見送りの早期解除）、いずれも**どの経路が効いたかログから
    // 判らなかった**ことが発見を遅らせた。実際に publish した1本について、
    // 出所・丸める前後の速度・実車速を出す。挙動は変えない。
    const float v_after = output_traj.points.empty() ? 0.0f
      : std::max_element(output_traj.points.begin(), output_traj.points.end(),
          [](const auto & a, const auto & b) {
            return a.longitudinal_velocity_mps < b.longitudinal_velocity_mps;
          })->longitudinal_velocity_mps;
    std::string src = "(既定)";
    blackboard_->get("traj_source", src);
    double ego_v_now = 0.0;
    blackboard_->get("ego_speed", ego_v_now);
    double gap_now = std::numeric_limits<double>::max();
    blackboard_->get("blocking_vehicle_gap", gap_now);
    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 500,
      "📤 出力: 出所=%s v_traj=%.2f→%.2fm/s (collision_guard %s) 実車速=%.2fm/s "
      "blocking_gap=%.2fm",
      src.c_str(), v_before, v_after,
      (v_after < v_before - 0.01) ? "が丸めた" : "は素通し",
      ego_v_now, (gap_now > 900.0) ? -1.0 : gap_now);
  } else if (status == BT::NodeStatus::FAILURE) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Behavior Tree evaluation failed!");
    autoware_auto_planning_msgs::msg::Trajectory fallback = *base_trajectory_;
    apply_collision_guard(fallback);
    pub_mpc_trajectory_->publish(fallback);
  }

  // 【mpc_controllerへの実効速度指令】mpc_controllerはtrajectoryの速度フィールドを
  // 見ない設計のため、output_trajectoryの速度0(EmergencyStopAction)だけでは実車速が
  // 落ちない。mpc_controller既存の専用停止経路(_enable_control)を確実に駆動する。
  bool emergency_stop_active = false;
  blackboard_->get("emergency_stop_active", emergency_stop_active);
  // 【緊急停止を禁止する・2026-08-08】forbid_emergency_stop=true では、後退中も
  // 含めて **一度も** この停止要求を出さない。
  //
  // ⚠️ 止める経路は2つある。min_cruise_speed_kmh で軌道の速度に下限を入れても、
  // **この停止要求だけで実車は止まる**（mpc_controller の _enable_control を落とす
  // ため、軌道の速度は一切見られない）。片方だけ塞ぐと「速度指令は 4.2m/s なのに
  // 実車速 0.0m/s」になり、ログ上は正常に見えるのに動かない。両方塞ぐこと。
  //
  // 根拠: 上位チーム(race50)は相手が居る 1745tick で平均 4.92m/s を維持し、
  // v<0.5m/s は全体の 7.1% しかない。こちらは race49 で EmergencyStop が
  // 164.7秒(30.1%)・平均 0.09m/s、v<0.5 が 69.4% だった。止まらないことが差。
  if (emergency_stop_active && !forbid_emergency_stop_) {
    pub_stop_request_->publish(std_msgs::msg::Empty());
  } else {
    std_msgs::msg::Bool resume_msg;
    resume_msg.data = true;
    pub_control_mode_request_->publish(resume_msg);
  }

  // 【後退要求】EscapeManeuverAction の後退フェーズ。MPC は弧長パラメータ化のモデルで
  // 後退を表現できない（v_min=0固定）ため、mpc_controller に代行してもらう。こちらから
  // /control/command/control_cmd を直接叩くと、mpc_controller が control_rate で
  // 出し続ける指令と1周期に2つの矛盾した指令がぶつかるので、要求だけを送る。
  // 立っているときだけ publish する（mpc_controller 側は無受信 0.5s で自動的に止める）。
  bool reverse_request = false;
  blackboard_->get("reverse_request", reverse_request);
  if (reverse_request) {
    // 値は後退中に保持してほしい操舵角[rad]。コース中心線へ戻る向きを
    // EscapeManeuverAction が決めている（後退は操舵の効きが前進と逆）。
    double reverse_steer = 0.0;
    double escape_direction = -1.0;
    blackboard_->get("reverse_steer", reverse_steer);
    blackboard_->get("escape_direction", escape_direction);
    // [方向(+1=前進 / -1=後退), 操舵角[rad]]。脱出中は前進もMPCを迂回して直接操舵する
    // （MPCのsteer_rate_max=0.35rad/sでは切り返しの前進区間で舵が立ち上がりきらない）。
    std_msgs::msg::Float32MultiArray msg;
    msg.data = {static_cast<float>(escape_direction), static_cast<float>(reverse_steer)};
    pub_reverse_request_->publish(msg);
  }

  publish_boost_permission(emergency_stop_active);
  publish_applied_offset();
}

// -----------------------------------------------------------------------------
// 適用中の横オフセット量の発行
//
// このノードがオフセットを指令しても車がそこへ寄らない、という不具合の対策。
// 原因は MPC のコスト重みで、Q[e_psi]=1e8 が Q[e_y]=1e6 の100倍あるため
// 「方位さえ合っていれば横位置がずれていてもほぼ無罰」になり、MPC は
// 「ずらした基準線に平行、ただし離れたまま」で安定してしまう（追い越し中に限らず、
// 平常時の横追従誤差も中央値0.33m/p99 1.09mある）。
//
// 実測（3台走行の同一ラン内A/B、d1のみ Q[1]=1e6 化・d2は対照）:
//   d1: 指令オフセット0.5m以内 0.0%->25.8% / achieved/cmd 中央値 -0.09->+0.52 / ES 25->4
//   d2: 同時間帯に 7.6%->1.6% / +0.26->-0.13 / ES 17->156（対照は悪化）
// ただし常時下げると単独ペースが壊れる（6周 285.14s -> 1e7で318.58s / 1e6で350.99s）。
// そこでオフセットを出している間だけ下げる。判断材料をここから流す。
//
// Bool ではなく量を流すのは、mpc_controller 側で連続的に補間させるため。
// applied_offset 自体が ease-in で滑らかに立ち上がるので、重みも滑らかに動く。
// -----------------------------------------------------------------------------
void BtNavigatorNode::publish_applied_offset()
{
  double applied = 0.0;
  blackboard_->get("applied_offset", applied);

  std_msgs::msg::Float32 msg;
  msg.data = static_cast<float>(applied);
  pub_applied_offset_->publish(msg);

  // 【追い越し中だけ Pure Pursuit へ渡す・2026-08-01】
  // 清走は MPC が最も強い（クリーンラップ 42〜43秒台、壁の内側 0.01%）。一方
  // 横オフセットの実現率は MPC が +0.23 に対し PP は +0.95 で、実クリアランス
  // 1.45m を確保できた割合は 8% -> 56% になる（同一の経路を追わせた実測）。
  // 比較優位が正反対なので、横に出している間だけ PP に運転させる。
  // 信号の出所をここにするのは、「オフセットを出している = PP の出番」が
  // 定義そのものだから。判断を別の場所で作り直すと、今日 MPPI で踏んだ
  // 「同じ決定を2箇所が持つ」罠に戻る。
  const double now_s = this->now().seconds();
  double mag = std::abs(applied);

  // 【この区間では Pure Pursuit に渡さない・2026-08-02 実測で追加】
  // ハイブリッドの復帰 37回のうち **36回が s=304〜305m の1点**で起きていた。
  // 車は参照線の左 +5.75m（許される左の空きは 4.57m）まで飛び出して左壁に刺さる。
  // 直前の s=291m は「左 1.83m / 右 -4.99m」で左が狭く、s=304m で
  // 「左 4.57m / 右 -1.81m」と**左右の狭い側が反転する**。左が急に開くので
  // PP の注視点が一気に左へ飛び、そのまま飛び出す。
  // MPC はコリドー中央 (lb+ub)/2 を追うので、非対称が反転しても中点は連続に動き、
  // ここで破綻しない（今日12本以上すべて6周完走）。PP はコリドーを見ないので防げない。
  // そもそも左右が反転する狭いS字は追い越しに向かない場所なので、MPC に任せる。
  // ⚠️参照線を変えたら弧長も変わる。ラインを差し替えるときは必ず測り直すこと。
  if (pp_no_handover_end_ > pp_no_handover_start_) {
    double ego_s = 0.0;
    blackboard_->get("ego_arc_s", ego_s);
    if (ego_s >= pp_no_handover_start_ && ego_s <= pp_no_handover_end_) {
      mag = 0.0;                       // 渡さない（既に渡していれば戻す）
      pp_handover_since_ = 0.0;        // 最短保持を無効化して即座に戻せるようにする
    }
  }
  if (!pp_handover_active_) {
    if (mag >= kPurePursuitHandoverOffsetM) {
      pp_handover_active_ = true;
      pp_handover_since_ = now_s;
    }
  } else if (mag < kPurePursuitReleaseOffsetM &&
             now_s - pp_handover_since_ >= kPurePursuitMinHoldSec) {
    pp_handover_active_ = false;
  }
  std_msgs::msg::Bool ot_msg;
  ot_msg.data = pp_handover_active_;
  pub_overtake_active_->publish(ot_msg);
}

// -----------------------------------------------------------------------------
// ブースト許可の発行
//
// boost_supervisor（AWSIMのブーストアイテムを /awsim/cmd で撃つノード）は元々
// /v2x/vehicle_positions から「前方15mがクリアか」を自前で計算していたが、
//   ・このノードが既に持っている前方車情報の二重実装であり、
//   ・あちらは V2X 配列から自車を除外していないため自車自身との車間が常に0mになり、
//     クリアランス判定が恒真で偽（＝一度もブーストできない）だった
//   ・そもそも独立プロセスなので、こちらが緊急停止/スタック脱出を指令している最中でも
//     ブーストを撃ててしまう
// という3つの問題があった。判断はこちらが一元的に持ち、あちらは AWSIM の
// プロトコル（発火タイミング・パルス整形）だけを担当する分担にする。
// -----------------------------------------------------------------------------
void BtNavigatorNode::publish_boost_permission(bool emergency_stop_active)
{
  bool stuck_active = false;
  blackboard_->get("stuck_active", stuck_active);

  bool front_valid = false;
  double front_gap = std::numeric_limits<double>::max();
  blackboard_->get("front_vehicle_valid", front_valid);
  blackboard_->get("front_vehicle_gap", front_gap);

  // 【★ブースト判定は「同レーンの前方車」だけを見る・2026-09-05】
  // 前方車の選定（update_front_vehicle）は「経路上の候補が無ければ最至近の経路外の車」を
  // 選ぶフォールバックを持つ。P3 グリッドでは同レーン前方が空なので、**横 3.4 m の別レーンに
  // 静止している d4 が「前方 1.94 m の低速車」として選ばれ、発進ブーストが 5/5 で保留**されていた
  // （対 CUDA ゴーストベンチの実測・台帳 §63）。奇数グリッドの負けは発進 30 秒の −11〜−29 m で、
  // その処方であるはずのブーストが幻の前方車に封じられていた。
  // lateral_rel は自車姿勢基準の相対横位置（参照線を経由しない）。遠方でカーブ先だと巨大になる
  // 既知の罠があるが、ここで見る gap はブースト系の近距離（<=20 m）なので影響しない。
  // boost_front_lat_m = 0 で従来動作（横不問）。
  if (boost_front_lat_m_ > 1e-3 && front_valid) {
    double front_lat_rel = 0.0;
    blackboard_->get("front_vehicle_lateral_rel", front_lat_rel);
    if (std::abs(front_lat_rel) > boost_front_lat_m_) {
      front_valid = false;
      front_gap = std::numeric_limits<double>::max();
    }
  }

  // 【スタート窓では前方クリアランスを要求しない・2026-08-01】
  // boost_clearance_m_(15m) は「加速しても前に詰まらないか」を見る条件だが、
  // グリッドは車間3.7mなので絶対に成立しない。結果、最も価値のあるスタンディング
  // スタートでブーストが使えず、実測(run 20260731-211814)では1個目が1周目の109秒
  // 地点、3個中1個は最後まで未使用のまま終わった。
  // 最後尾から出るなら加速して前に出るのが正解で、詰まる危険は
  // IsCollisionImminent（窓の間は車間2.5mで発火）が別途見る。
  bool in_start = false;
  blackboard_->get("in_start_window", in_start);

  // 【免除するのは前が空いている番手だけ・2026-08-04】
  // 上の免除は「最後尾から出るなら加速して前に出るのが正解」という前提だったが、
  // 3番手スタートでは前と横の両方に車がいるので、加速しても行き場がない。
  // グリッド位置が start_boost_max_grid 以内のときだけ免除する。
  // grid_position_ == 0（未確定＝グリッドで他車を一度も見ていない）なら従来どおり。
  // 【スタート窓でも「前が空いていること」だけは要求する・2026-08-12 race104 で追加】
  // 上の免除は boost_clearance_m_(15m) がグリッドでは絶対に成立しないための措置だが、
  // **前方ギャップの判定を丸ごと迂回していた**ため、真正面 1.04m に車が居る状態で
  // 発火していた。実測(race104・敗/4.02周):
  //     t=6.5  Boost triggered at s=32m v=0.5m/s   ← 前車gap=1.04m・走行0.0m
  //     t=9.2  ⚠️衝突切迫 TTC=0.89s (gap=2.00m)
  //     t=9.7  🛑EmergencyStop 実車速=0.13m/s
  // 勝った race97/98 ではブーストは1度も発火していない。15m は要らないが 0 も誤り。
  // start_boost_min_gap_m: 0 で従来（完全迂回）へ切り戻し。
  const bool start_gap_ok =
    (start_boost_min_gap_m_ <= 1e-3) || !front_valid || (front_gap > start_boost_min_gap_m_);
  const bool start_boost_ok =
    in_start && start_gap_ok &&
    (grid_position_ == 0 || grid_position_ <= start_boost_max_grid_);

  // 【横に出切るまでブーストを待たせる・2026-08-10 race76 で追加】
  // 実測では発進ブーストが t+5.1 に出て、その 2.6秒後(t+8.7)に前方の低速 NPC へ
  // 追突して 10秒間 1.39m/s に固定されている。ブーストは「加速して前に出る」ための
  // ものなので、**まだ真正面に居るうちに撃つと燃料を捨てるだけ**になる。
  // スタートダッシュのオフセットが出切ってから撃つ。0 で従来どおり待たない。
  bool start_dash_pending = false;
  if (start_dash_boost_min_offset_m_ > 1e-3 && in_start) {
    double sd_amp = 0.0, applied = 0.0;
    blackboard_->get("param_start_dash_offset_m", sd_amp);
    blackboard_->get("applied_offset", applied);
    const int grid = static_cast<int>(bb_double(blackboard_, "grid_position", 0.0) + 0.5);
    const int min_grid =
      static_cast<int>(bb_double(blackboard_, "param_start_dash_min_grid", 2.0) + 0.5);
    // ⚠️【2026-08-12】ここで「実際に横へ出た量」も要求しようとしたが取り下げた。
    // applied_offset は指令であって実績ではない（race104 は 走行0.0m のまま指令だけ
    // -2.30m に達してこのゲートを通過した）のは事実だが、実績側の量として使える
    // ego_lateral_from_base は**コーナーで2-3mずれるのが正常**で、判定に使うなという
    // 実測済みの罠がある（下の ExecuteOvertakeAction のコメント参照）。
    // 代わりに上の start_boost_min_gap_m_（前方ギャップ）で塞いだ。そちらは幾何に
    // 依存せず、race104 の gap=1.04m を確実に落とす。
    if (sd_amp > 1e-3 && grid >= min_grid &&
        std::abs(applied) < start_dash_boost_min_offset_m_)
    {
      start_dash_pending = true;
    }
  }

  // 【前方に低速車が居るあいだは撃たない・2026-08-24 利用者の指示】
  // ブーストの是非ではなく**撃つ時機**の問題。実測（クラウド run50-55）:
  //     6/6 が s=32m・v=0.5m/s の**同一地点で発火**＝走行間の差を作っていない
  //     （[[boost_has_no_measured_effect]]: 56レース112発火で lap>=1 は基準率と一致）
  // その時点の前方は d3 が 4.01m（グリッド）で、`start_boost_min_gap_m`(3.0m) は
  // **通ってしまう**。距離は足りていても**相手が這っている**ので、加速しても行き場がなく
  // 追突するだけになる（race104: t=6.5 発火 → t=9.2 TTC=0.89s → t=9.7 緊急停止）。
  // ＝ 距離だけでなく**前車の速度**を見る。0 で無効（従来動作）。
  // 前車速度は closing の定義（`closing_speed = ego_speed - veh_tangential`）から復元する。
  bool front_slow = false;
  if (boost_front_slow_gap_m_ > 1e-3 && front_valid && front_gap <= boost_front_slow_gap_m_) {
    double closing = 0.0, ego_speed_now = 0.0;
    blackboard_->get("front_vehicle_closing_speed", closing);
    blackboard_->get("ego_speed", ego_speed_now);
    const double front_speed = ego_speed_now - closing;
    front_slow = (front_speed < boost_front_slow_speed_mps_);
    if (front_slow) {
      static rclcpp::Clock bs_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(this->get_logger(), bs_clock, 2000,
                           "🚀 ブーストを保留: 前方 %.2fm に %.2fm/s の低速車（<%.2f）",
                           front_gap, front_speed, boost_front_slow_speed_mps_);
    }
  }

  // 【★案 R: 発進窓では grid 上限の「迂回」を認めない・2026-09-14 §129.4-B】
  // 上の第 2・第 3 項（!front_valid / 15m 空き）は**窓の中でも grid 上限を迂回する**。
  // 実測（fl 48 レース）: d1 は P4 なので start_boost_ok は偽だが、BOOST_FRONT_LAT が
  // 幻の前方車を消して front_valid=false になった瞬間に許可が出て、**発進 +1.2 秒**で
  // 撃っていた（12/12）。横へ 2.3m 出ている最中なので壁側へ押し出され、発進 20 秒内の
  // wall が 15 件/64 台 対 1 件/63 台（14.8 倍・p=0.0008）。一方 d3(P2) は
  // start_boost_ok 側で撃っているので、迂回だけ塞げば利得（20m 到達 −3.2〜−3.8 秒）は残る。
  // 窓の外（走行 60m 以降）は一切変えない。
  const bool clear_bypass = (!front_valid || front_gap > boost_clearance_m_);
  const bool bypass_blocked = boost_start_require_grid_ && in_start && !start_boost_ok &&
                              clear_bypass;
  if (bypass_blocked) {
    static rclcpp::Clock rg_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(this->get_logger(), rg_clock, 2000,
                         "🚀 発進窓: grid 上限の迂回を封鎖（P%d > %d・走行%.0fm）",
                         grid_position_, start_boost_max_grid_, start_distance_m_);
  }

  std_msgs::msg::Bool msg;
  msg.data = !emergency_stop_active && !stuck_active && !start_dash_pending && !front_slow &&
             (start_boost_ok || (clear_bypass && !bypass_blocked));
  pub_boost_permitted_->publish(msg);
}

}  // namespace bt_navigator

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(bt_navigator::BtNavigatorNode)
