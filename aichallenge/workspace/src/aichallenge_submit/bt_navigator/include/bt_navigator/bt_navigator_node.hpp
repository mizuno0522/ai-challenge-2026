#ifndef BT_NAVIGATOR__BT_NAVIGATOR_NODE_HPP_
#define BT_NAVIGATOR__BT_NAVIGATOR_NODE_HPP_

#include <cstdint>
#include <deque>
#include "bt_navigator/bt_nodes/action_nodes.hpp"   // CorridorPoint
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "autoware_auto_planning_msgs/msg/trajectory.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
// 【前方車両検知】大会環境で実際に配信されている V2X 他車位置トピックを購読する。
//   （旧: autoware_auto_perception_msgs/TrackedObjects は発行元がワークスペース内に存在しないため撤去）
#include "v2x_msgs/msg/v2_x_vehicle_position_array.hpp"

// BehaviorTree.CPP v4 のインクルード
#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/bt_factory.h"

// 【Groot2連携】パブリッシャー前方宣言（ヘッダーを軽量に保つためポインタ用に宣言）
namespace BT {
class Groot2Publisher;
class StdCoutLogger;
}

namespace bt_navigator
{

class BtNavigatorNode : public rclcpp::Node
{
public:
  explicit BtNavigatorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  // 【スマートポインタ健全化】
  // unique_ptrで管理する前方宣言ノード（Groot2等）の破棄を実体側（.cpp）で行うため、
  // ここでのインライン呼出（= default）を廃止し、実装をcppへ移譲します。
  virtual ~BtNavigatorNode();

private:
  // -----------------------------------------------------------------------------
  // ROS 2 初期化関数
  // -----------------------------------------------------------------------------
  void init_ros_interfaces();
  void init_behavior_tree();

  // -----------------------------------------------------------------------------
  // コールバック関数
  // -----------------------------------------------------------------------------
  void on_odometry(const nav_msgs::msg::Odometry::SharedPtr msg);
  void on_base_trajectory(const autoware_auto_planning_msgs::msg::Trajectory::SharedPtr msg);

  // 【前方車両検知】V2X の他車位置配列を受信して、前方の追い越し対象を1台に絞り込む
  void on_rivals(const v2x_msgs::msg::V2XVehiclePositionArray::SharedPtr msg);

  // 定期周期でBehaviorTreeを更新するタイマーコールバック
  void on_timer();

  // 走行中にROSパラメータを変更したとき、Blackboard の {param_*} へ即時反映する。
  // これが無いと 31 個のパラメータは起動時に一度写されるだけで、ros2 param set しても
  // ツリーは古い値を使い続ける（＝シミュレータを動かしたままの探索ができない）。
  rcl_interfaces::msg::SetParametersResult on_parameters_set(
    const std::vector<rclcpp::Parameter> & params);

  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // ブースト許可（/bt_navigator/boost_permitted）を発行する。boost_supervisor が
  // 前方クリアランスを自前で再計算するのをやめ、この判断に従うようにするための出力。
  void publish_boost_permission(bool emergency_stop_active);

  // -----------------------------------------------------------------------------
  // 前方車両検知のヘルパー
  // -----------------------------------------------------------------------------
  // ベース軌道上へ他車位置を投影し、自車から見た縦距離(s)・横距離(d)・接近速度を算出して
  // Blackboard に書き込む（BTの条件ノードは Blackboard の値だけを見て判断する）。
  void update_front_vehicle(const v2x_msgs::msg::V2XVehiclePositionArray::SharedPtr & msg);

  // -----------------------------------------------------------------------------
  // ROS 2 通信インタフェース
  // -----------------------------------------------------------------------------
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<autoware_auto_planning_msgs::msg::Trajectory>::SharedPtr sub_base_trajectory_;
  rclcpp::Subscription<v2x_msgs::msg::V2XVehiclePositionArray>::SharedPtr sub_rivals_;
  // 【車体基準の空き・2026-08-04】mpc_controller が占有格子（他車を焼き込み済み）から
  // 放射状に測って配る値。0=前 / 90=左 / 180=後 / 270=右 の8方向[m]。
  // 従来の「左の空き/右の空き」は参照線基準で自車の向きを見ておらず、レース25の
  // 脱出中87件で物理的に広い側を当てられたのは47%だった。
  rclcpp::Subscription<std_msgs::msg::Float32MultiArray>::SharedPtr sub_free_space_;
  double free_space_left_ = -1.0;
  double free_space_right_ = -1.0;
  // 8方向レイの最小値。脱出の後退を壁の手前で止めるためだけに使う。
  double free_space_min_ = -1.0;
  // 真正面のレイ(data[0], 最大8m)。V2X に載らない NPC もここには映る。
  double free_space_front_ = -1.0;
  rclcpp::Time free_space_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<autoware_auto_planning_msgs::msg::Trajectory>::SharedPtr pub_mpc_trajectory_;

  // 【MPCへの実効速度指令】mpc_controller は追従対象トラジェクトリの
  // longitudinal_velocity_mps を一切見ておらず(waypoint位置だけを使い、速度は
  // 別途 ref_vel_configulator の区間固定テーブルで独自に決めている)、
  // EmergencyStopAction が output_trajectory に書き込む速度0は無視されてしまう
  // （実測: gate1でTTC切迫を検知しても実車速が落ちず衝突）。mpc_controller に
  // 既存の "/control/mpc/stop_request"(Empty)→_enable_control=false→a_min一定
  // 減速という、ref_vel_configulatorを経由しない専用の減速経路があるため、
  // それを使って確実に減速させる。解除は "control/control_mode_request_topic"
  // (Bool true) で行う（mpc_controller側の絶対パス指定に合わせ、こちらも
  // bt_navigator自身の名前空間を経由しない絶対トピック名で作成する）。
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr pub_stop_request_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_control_mode_request_;
  // ブースト許可。boost_supervisor が「前方がクリアか」を V2X から自前で再計算するのを
  // やめ、この判断に従うようにするための出力（詳細は on_timer 参照）。
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_boost_permitted_;
  double boost_clearance_m_ = 15.0;
  // 【前方に低速車が居るあいだはブーストを撃たない・2026-08-24】距離だけでは足りず
  // **相手の速度**が要る（グリッドは 4.01m 空いていても相手が這っている）。0 で無効。
  double boost_front_slow_gap_m_ = 15.0;
  double boost_front_slow_speed_mps_ = 3.0;
  double boost_front_lat_m_{0.0};  // ★§63: ブースト判定の横フィルタ（0=従来）
  // 【スタートのブーストはグリッド位置で決める・2026-08-04】
  // スタート窓では前方クリアランスを免除している（グリッドは車間3.7mなので絶対に
  // 成立しないため）。ただしその免除は「前が空いている」ときに意味があるもので、
  // 3番手スタートでは前と横に車がいるので加速しても行き場がない。
  // レース開始時に前方にいる台数からグリッド位置を1回だけ確定し、
  // start_boost_max_grid 以内のときだけ免除する。0 = まだ判っていない。
  int grid_position_ = 0;
  int start_boost_max_grid_ = 2;
  // 発進ブーストを横オフセットが出切るまで待たせる閾値[m]。0 で待たない。
  // ⚠️ 09-14 §129.4-A: この門は**素通し**（applied_offset は車が動く前に飽和する）。使わない。
  double start_dash_boost_min_offset_m_ = 0.0;
  // 【案 R・09-14 §129.4-B】発進窓の中では grid 上限の「迂回」を認めない。false で従来。
  bool boost_start_require_grid_ = false;
  // 現在ベース軌道へ適用している横オフセット量[m]（符号つき）。mpc_controller が
  // これを見て追従重み Q[e_psi] を一時的に下げる。オフセットを出しているのに車が
  // そこへ寄らないという不具合の対策で、詳細は publish_applied_offset() を参照。
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_applied_offset_;
  // 追い越し中フラグ。control_selector が MPC <-> Pure Pursuit の切替に使う。
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_overtake_active_;
  bool pp_handover_active_ = false;   // 切替のヒステリシス（点滅防止）
  // Pure Pursuit へ渡さない区間[m]。実測で復帰の36/37がこの1点に集中していた。
  double pp_no_handover_start_ = 285.0;
  double pp_no_handover_end_ = 320.0;
  double pp_handover_since_ = 0.0;
  void publish_applied_offset();
  // 追い越しが今この瞬間に成立しうるか（Blackboard "overtake_viable"）。
  // SafetyLayer をこの1tickだけ降ろしてよいかの判断と ExecuteOvertakeAction の
  // 着手判定が同じ数字を見るよう、毎tickここで一度だけ計算する。詳細は実装のコメント。
  void update_overtake_viability();
  // 追い越しを断念したときに見込む減速度[m/s^2]。SafetyLayer を降ろす条件のうち
  // 「止まり切れる車間がまだあるか」に使う。MPCの a_min より保守的にすること。
  double overtake_abort_decel_ = 2.0;
  // 【切り分け用】0以外でベース軌道を丸ごとこの量だけ横へずらして publish する。
  // レース走行では必ず0。詳細は on_timer の使用箇所のコメント。
  double debug_force_offset_ = 0.0;
  // 【状態格子の切り分け・2026-08-01】いまの横偏差から目標へ5次多項式で繋いだ経路を
  // publish して、MPC がそれを追うかだけを測る。詳細は bt_navigator_node.cpp の
  // "状態格子の1本を手で作って渡す" を参照。0 で無効。
  // 2026-08-01 の変更（スタート窓/封鎖の横位置/着手条件）を一括で無効化する。
  // 交互A/Bで測り直すため。詳細は cpp の宣言箇所のコメント。
  bool legacy_before_0801_ = false;
  // 巡航の最低速度[m/s]。0 で無効。リカバリー中は適用しない。
  double min_cruise_speed_mps_ = 0.0;
  // true なら停止要求(/control/mpc/stop_request 相当)を一度も出さない。後退中も含む。
  bool forbid_emergency_stop_ = false;
  // 【他車に挟まれて動けない状態(pin)の検知・2026-08-09】詳細は update_front_vehicle の
  // 「実距離で挟まれを見る」コメントと apply_vehicle_pin_guard を参照。0 で無効。
  double pin_radius_m_ = 0.0;
  double pin_ego_speed_mps_ = 0.3;
  double pin_duration_sec_ = 2.0;
  double pin_creep_speed_mps_ = 1.0;
  // 前方に車が居るときだけ pin を発動する（false で従来の全方位判定へ切り戻し）。
  bool pin_require_ahead_ = true;
  // スタート窓でブーストを許すのに必要な前方ギャップ[m]。0 で従来（迂回）。
  double start_boost_min_gap_m_ = 3.0;
  // pin を発動させる前方車の横成分の上限[m]。0 以下で横を見ない（第1版の挙動）。
  double pin_lateral_max_m_ = 1.5;
  // ヨーによる張り出し超過をコリドーから引く倍率。0 で無効。上限[m]。
  // 直近のヨー誤差[rad]。コリドー公開時に張り出しを引くのに使う。
  double last_heading_err_ = 0.0;
  double offset_yaw_margin_scale_ = 1.0;
  double offset_yaw_margin_max_m_ = 0.45;
  // 【掃引ガード・2026-08-20】現在の姿勢と旋回を等曲率で外挿し、車体4隅がこの先
  // 何m壁に近づくかを見る。0.0 で無効（既定）。動作点はピアの逆算（実戦12接触）で
  // 0.5秒 / 0.20m（リード中央0.70秒・10/12検出・誤警報2.8%）。
  double sweep_guard_horizon_s_ = 0.0;
  double sweep_guard_clearance_m_ = 0.20;
  // 【検出の感度と介入の強さを分ける・2026-08-20】閾値(clearance)を上げると誤警報が
  // 増え、補正を増やしたいだけなのに感度まで動いてしまう。補正の上限は別に持つ。
  // レイもこの長さまで伸ばして、余裕を 0.20m 以上でも実測できるようにする
  // （切っていると「補正が要らない場面」と「ぎりぎりの場面」が区別できない）。
  double sweep_guard_probe_m_ = 0.0;   // 診断レイの長さ[m]。0 で従来式（補正には無関係）
  double sweep_guard_max_correction_m_ = 0.20;  // 実効上限は clearance と同値（cpp のコメント参照）
  // 【速度依存の壁マージン・2026-08-20】低速ほど壁マージンを上乗せする。0.0 で無効。
  // 実測: 0.5-2m/s では95%の時間カーブ内側に張り付き壁まで0.67m（半幅0.65＝実質2cm）、
  // 8-12m/s では1.44m。corridor_margin は速度によらず一律1.30でこれを織り込んでいない。
  double corridor_margin_low_speed_bonus_ = 0.0;
  double corridor_margin_bonus_vmax_ = 5.0;
  // 「横に出切るまで詰めない」が最低速度の下限を下げてよい限界[m/s]。
  // 詳細は apply_min_cruise_speed の該当コメント。
  double close_quarters_min_mps_ = 1.0;
  // 近接保護を「BTのどの枝が走ったか」ではなく実測の車間で決めるための2つ。
  // 詳細は apply_min_cruise_speed() のコメント。0 で従来動作（枝任せ）。
  double close_quarters_release_gap_m_ = 0.0;   // これ以内なら床を close_quarters まで下げる
  double emergency_release_gap_m_ = 0.0;        // これ以内なら床を課さない（緊急停止を通す）
  // 【床の解除を停止距離で決める・2026-08-15】既定 0.0 で従来動作（固定の車間だけ）。
  // >0 なら「gap < closing^2/(2*これ) + standoff」も解除条件に足す（OR）。
  double min_cruise_brake_release_decel_ = 0.0;
  // 【接触域の床ゼロ・2026-08-18】既定 0.0 ＝ 無効。
  double min_cruise_contact_zero_gap_m_ = 0.0;
  double blocking_latch_close_m_ = 0.0;
  double blocking_prev_gap_ = std::numeric_limits<double>::max();
  double blocking_lost_at_s_ = -1.0;
  double min_cruise_ladder_rival_margin_ = 0.0;
  double min_cruise_brake_release_standoff_ = 2.0;
  // スタート直後だけ最低速度を別値にする窓[m]と、その窓での下限[m/s]。
  // 詳細は apply_min_cruise_speed の「グリッドでは下限が接触を作る」コメント。
  double min_cruise_start_window_m_ = 0.0;
  double min_cruise_start_mps_ = 0.0;
  bool min_cruise_start_logged_ = false;
  bool pin_active_ = false;
  bool pin_timing_ = false;          // 条件成立を計時中か
  rclcpp::Time pin_since_;           // 計時の開始時刻
  // 低速のまま前走車を抜けずにいる開始時刻[s]。0 は「張り付いていない」。
  // 続くほど要求分離を緩める（update_overtake_viability 参照）。
  double slack_since_s_ = 0.0;
  double debug_lattice_offset_ = 0.0;
  double debug_lattice_length_ = 25.0;
  bool lattice_committed_ = false;   // 候補を確定したか（毎tick引き直さない）
  double lattice_anchor_s_ = 0.0;    // 確定時の弧長
  double lattice_d0_ = 0.0;          // 確定時の横偏差
  // スタック脱出の後退要求。実行は mpc_controller 側（MPCは後退を表現できない）。
  // 値は後退中に保持する操舵角[rad]（符号=向き、0=直進）。メッセージが届くこと自体が
  // 要求を意味する（立っていないときは publish しない）。
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr pub_reverse_request_;

  rclcpp::TimerBase::SharedPtr timer_;

  // -----------------------------------------------------------------------------
  // BehaviorTree 関連メンバ
  // -----------------------------------------------------------------------------
  BT::BehaviorTreeFactory factory_;
  BT::Tree tree_;
  BT::Blackboard::Ptr blackboard_;
  bool bt_loaded_ = false;  // createTreeFromFile 成功時のみ true（未構築ツリーの tick を防ぐ）
  // ツリーtickの通し番号。1ツリーtickで複数回tickされうるノード（IsStuck）が
  // 経過時間を二重加算しないための識別子として Blackboard へ公開する。
  uint64_t tick_seq_ = 0;

  // -----------------------------------------------------------------------------
  // 【Groot2連携】通信ライフサイクルを管理するポインタの追加
  // -----------------------------------------------------------------------------
  std::unique_ptr<BT::Groot2Publisher> groot2_publisher_;
  std::unique_ptr<BT::StdCoutLogger> std_cout_logger_; // コンソール検証用

  // -----------------------------------------------------------------------------
  // 内部保持用のデータ（Blackboard経由で各BTノードへ安全に共有）
  // -----------------------------------------------------------------------------
  nav_msgs::msg::Odometry::SharedPtr current_odom_;
  autoware_auto_planning_msgs::msg::Trajectory::SharedPtr base_trajectory_;

  // 【コリドー（走行可能幅）】bt_navigator は本来まったく地図を見ない設計で、その結果
  // 回避オフセットがコース幅を無視して壁へ寄る問題があった。壁は動かないので、
  // 占有格子から実測した参照線まわりの上下限を静的CSVとして起動時に読み込み、
  // 「その地点で許される最大オフセット」を出せるようにする。
  std::vector<CorridorPoint> corridor_;

  // 【自車位置から実際に測る空き・2026-08-01】corridor_ は「参照線から壁まで」の幅で、
  // 車が参照線上に居ることを前提にしている。しかし実測では車はコーナーで参照線から
  // 2-3m 外れており（コース形状由来の自然なズレ）、その状態で corridor 基準の
  // オフセットを出すと足し算になって壁に当たる。公式判定でもペナルティ24件中21件が
  // wall だった（run 20260731-233508/234115/234927/235750）。
  // 占有格子を直接持ち、自車の姿勢で左右へレイを飛ばして「いま自分の左右に何m
  // 空いているか」を測る。参照線も弧長も経由しない。
  struct OccGrid {
    std::vector<uint8_t> data;   // 0=free, 1=occupied
    int width = 0, height = 0;
    double origin_x = 0.0, origin_y = 0.0, resolution = 0.1;
    bool valid = false;
  };
  OccGrid occ_;

  // 【スタート直後の判定緩和・2026-08-01 クラウド実測で追加】
  // グリッドスタートでは3台が4.5m以内に並ぶ。この密集を通常走行と同じ基準で見ると
  //   ・IsPathBlocked（隣接車の間隔 <= blockade_cluster_gap=5.0m）が成立し「封鎖」
  //   ・TTC 判定が「車間3.94m・接近1.23m/s」を切迫と見なす（加速が良いほど closing が
  //     大きくなるので、前に出ようとするほど止められる）
  //   ・boost_supervisor の「前方クリア」条件も成立しない
  // が同時に起き、加速するたびに指令速度が 9.60 -> 2.32m/s へ落とされていた。
  // 実測(run 20260731-211814): 動き出しは d3 5.02s / d2 5.22s / 自車 5.41s とほぼ同時
  // なのに、20秒時点で d3 に13m・60秒時点で d2 に46m離された。最終差は36mで、
  // スタートの遅れだけで敗北を説明できる。ブーストも1周目の109秒地点まで使えず、
  // 3個中1個は未使用のまま終わった。
  // レース開始からの走行距離がこの値に達するまでを「スタート窓」とし、密集を
  // 封鎖と見なさない。窓の間も、実際に接触しうる至近距離では通常どおり止まる。
  double start_distance_m_ = 0.0;   // 動き出してからの累積走行距離
  bool start_window_done_ = false;
  // レース開始からの累積走行距離。start_distance_m_ は窓が閉じると止まるが、
  // こちらは止まらない。最低速度の除外窓（min_cruise_start_window_m）に使う。
  double travelled_m_ = 0.0;
  double last_x_ = 0.0, last_y_ = 0.0;
  bool has_last_xy_ = false;
  // 【★シーン切替の検知・2026-09-07 §83】1 tick で scene_jump_m_ を超えて位置が跳んだら
  // （安全ゲート all のシナリオ間テレポート）epoch を進め、Blackboard "scene_epoch" で各ノードへ配る。
  // 各ノードは epoch が変わった最初の tick で自分の状態を初期値へ戻す。0.0 で無効（既定・従来）。
  double scene_jump_m_ = 0.0;
  uint64_t scene_epoch_ = 0;
  std::deque<std::pair<double, double>> speed_hist_;   // §84: (時刻, 速度) 0.3 s 窓の切替検知

  // 【ライバルの走行プロファイル・2026-08-01】弧長を等間隔のビンに割り、各車の
  // 速度と走行ライン（参照線からの横距離）を溜める。
  //
  // 【なぜ記録する価値があるか・実測】クラウド予選(run 20260730-213455)の V2X から
  // 各車の周回ごとの速度プロファイルを作って比べると:
  //     d3(コンピューター車): 周回間の速度ばらつき 0.06m/s ＝ 毎周まったく同じ走り。
  //                           場所による速度差は 1.21-3.03m/s と2.5倍ある。
  //     d2(対戦相手)        : ばらつき 1.70m/s ＝ 予測できない。
  // 引っかかって時間を失う相手（コンピューター車）ほど正確に予測できる。
  //
  // 【なぜ瞬間値の判定ではだめか・2026-08-01 の失敗】「今ここで抜けるか」を瞬間の
  // 幾何で判断する方式は、参照線からの横距離・自車姿勢基準の横成分・真横へのレイの
  // どれもが別々の理由で汚染されており、判定を足すたびに自由度が減ってスタックが
  // 増えた（16km/h でペナルティ 6 -> 11 -> 15件）。事前に地点を決める方式なら
  // 瞬間値の精度に依存しない。
  struct RivalBin {
    double speed_sum = 0.0;    // 指数移動平均ではなく単純平均（周回数が少ないため）
    double lat_sum = 0.0;
    int count = 0;
  };
  // vehicle_id -> ビン配列
  std::unordered_map<std::string, std::vector<RivalBin>> rival_profile_;
  double profile_bin_m_ = 5.0;
  double profile_track_length_ = 0.0;
  int profile_report_lap_ = -1;
  // 前回選んだ追い越し地点（ヒステリシス用）と、この機能を使うかの切り替え。
  // 【なぜ実行時パラメータか】A/B を対にして交互に測るため。ビルドし直さずに
  // 切り替えられないと、走行ごとの環境差と変更の効果が分離できない。
  double planned_pass_s_ = -1.0;
  bool use_planned_pass_ = false;
  // コリドー幅の先読み距離[m]。update_front_vehicle() がこの区間の最小幅を publish する。
  // 詳細はその実装のコメント参照（最近傍1点だけ見ると狭所へオフセットを持ち込む）。
  double corridor_lookahead_m_ = 25.0;
  // 自車に最も近いコリドー点の index。update_overtake_viability が「相手が居る地点」の
  // 素の走行可能幅を引くのに使う（詳細はそちらのコメント）。未確定なら false。
  size_t corridor_ego_idx_ = 0;
  bool corridor_ego_idx_valid_ = false;
  // 【禁止帯・2026-08-18】累積弧長と状態。既定 -1 ＝ 無効。
  std::vector<double> corridor_arc_;
  double overtake_forbid_s_min_ = -1.0;
  double overtake_forbid_s_max_ = -1.0;
  bool in_forbid_band_ = false;
  bool rival_dead_ = false;
  double rival_slow_since_ = -1.0;
  // 【復活側のヒステリシス・2026-08-20】rival_v > 1.2 が続き始めた時刻。-1 は未計測。
  // 死亡判定(3.0秒)と対称に、復活も持続を要求するために要る。
  double rival_fast_since_ = -1.0;
  double overtake_forbid_revive_sec_ = 0.0;   // 0 で従来（1tickで復活）
  // 追い越しの着手判定を「相手が居る地点」の幅で行う[m]。0 で従来（自車位置の幅）。
  double overtake_gate_pass_point_span_m_ = 6.0;
  // 前走車を選ぶとき「経路上（線からの横距離が rival_lateral_tolerance 以内）」の車を
  // 優先する。0 で従来（縦距離が最も近い1台を無条件に選ぶ）。詳細は
  // update_front_vehicle() の実装コメント。
  double front_vehicle_path_first_ = 1.0;
  // 前走車の「前方」判定を、この距離[m]より遠い車では弧長で行う（近い車は従来どおり
  // 自車の姿勢で判定し、真横の車を前走車にしない）。0 で従来（常に姿勢基準）。
  double front_vehicle_arc_ahead_range_ = 8.0;
  // 満オフセット到達後、前走車を抜き切ってレーンへ戻るまで横位置を保つ区間[m]。
  // コリドー判定の窓長は corridor_lookahead_m_ + これ。
  double corridor_hold_m_ = 15.0;
  // 自車位置から前方この距離[m]までは、コリドー幅を shape で割らずそのまま制約に使う。
  // 0 で無効（＝2026-08-13 以前の動作）。詳細は update_front_vehicle() の実装コメント。
  double corridor_near_window_m_ = 2.0;
  // 直線とみなす曲率のしきい値[1/m]。boost_supervisor と同じ考え方で
  // 「この先に続く直線の長さ」と「その直線に入ってからの距離」を publish する。
  double straight_kappa_threshold_ = 0.05;
  void load_corridor(const std::string & path);
  // 前方車までの距離に比例して軌道の速度に上限をかける（最終段の一律の絞り）。
  void apply_collision_guard(autoware_auto_planning_msgs::msg::Trajectory & traj);
  // 【止まらない・2026-08-08】軌道の速度に下限 min_cruise_speed_kmh を入れる。
  // リカバリー中（スタック脱出・後退）は除く。詳細は .cpp 側のコメント。
  void apply_min_cruise_speed(autoware_auto_planning_msgs::msg::Trajectory & traj);
  // 他車に挟まれて動けないあいだ、前進指令をクリープまで落とす。
  // apply_min_cruise_speed の後に呼ぶこと（下限より後でないと意味がない）。
  void apply_vehicle_pin_guard(autoware_auto_planning_msgs::msg::Trajectory & traj);
  double collision_guard_gain_ = 0.0;      // 0 で無効
  // MPC のスラックの重みを決めて配る（相手の読めなさ ÷ この先のコース幅）。
  void publish_slack_weight(double ego_s, double closing);
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr pub_slack_weight_;
  std::deque<double> closing_hist_;
  double slack_base_weight_ = 0.0;
  double slack_unpred_gain_ = 2.0;
  double slack_room_gain_ = 0.3;
  double collision_guard_min_speed_ = 1.0;
  /// occupancy_grid_map.yaml (+ 同名の .pgm) を読む。失敗しても走行は継続する。
  void load_occupancy_grid(const std::string & yaml_path);
  /// 自車位置から左右へレイを飛ばし、壁までの距離[m]を返す（見つからなければ limit）。
  double ray_to_wall(double x, double y, double dir_x, double dir_y, double limit) const;

  // 自車ID（V2X配列内の自分自身を除外するため。launch から ego_vehicle_id で注入）
  std::string ego_vehicle_id_;

  // V2X他車の接近速度を有限差分で推定するための直近サンプル（vehicle_id ごとに1つ前を保持）
  struct RivalSample
  {
    rclcpp::Time stamp;
    double x;
    double y;
  };
  std::unordered_map<std::string, RivalSample> rival_prev_samples_;

  // 【他車が止まり続けている時間・2026-08-06 本番敗北から追加】
  // 1tickの有限差分では「止まっている」を判定できない（V2Xの量子化と揺れで
  // 速度が0にならない）。基準点からの変位が閾値を超えたときだけ基準点を打ち直し、
  // 打ち直しからの経過時間を「止まり続けている時間」とする。
  struct RivalStillness
  {
    rclcpp::Time anchor_stamp;
    double anchor_x;
    double anchor_y;
  };
  std::unordered_map<std::string, RivalStillness> rival_stillness_;

  // 号砲後に一度でも走り出したか（グリッドの停止と、走行中の詰まりを区別する）
  bool race_moving_started_{false};

  // 前方車ロストのデバウンス用連続ミス回数。自車が横オフセットで動き出すと、
  // 生の中心線に対する最至近点探索が一時的にぶれ、s_rel の符号が1tickだけ
  // 反転して「前方車が消えた」ように見えることがある。これがそのまま
  // front_vehicle_valid=false に伝播すると、IsRivalAhead/IsCollisionImminent が
  // 揃って一瞬FAILUREになり、追い越し中の横オフセットが0へ引き戻されてしまう
  // （＝追い越しが何度も最初からやり直しになり、間に合わなくなる）。
  // 数tick連続でロストするまでは直前の検知結果を保持する。
  int front_vehicle_miss_streak_ = 0;

  // 「セーフティ上のブロッカー」(blocking_vehicle_*) 用の同様のデバウンス。
  // front_vehicle_* が「追い越し対象として追跡中の1台」を表すのに対し、
  // blocking_vehicle_* は「自車の現在の横位置と実際に重なっている、V2X配列内で
  // 最至近の1台」を表す（複数台の封鎖に対応するため front_vehicle_* とは独立に管理）。
  int blocking_vehicle_miss_streak_ = 0;
};

}  // namespace bt_navigator

#endif  // BT_NAVIGATOR__BT_NAVIGATOR_NODE_HPP_
