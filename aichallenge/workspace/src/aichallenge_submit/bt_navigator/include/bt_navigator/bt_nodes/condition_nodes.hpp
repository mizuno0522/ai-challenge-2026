#ifndef BT_NAVIGATOR__BT_NODES__CONDITION_NODES_HPP_
#define BT_NAVIGATOR__BT_NODES__CONDITION_NODES_HPP_

#include <string>
#include <memory>
#include <cmath>
#include "behaviortree_cpp/behavior_tree.h"
#include "behaviortree_cpp/condition_node.h"

namespace bt_navigator
{

/**
 * @brief 前方のライバル車が「追い越しを開始すべき距離」に入ったかを判定する条件ノード。
 *
 * 検知の重い処理（V2X→軌道投影→前方判定→接近速度推定）は BtNavigatorNode 側で行い、
 * その結果を Blackboard に集約している。本ノードは Blackboard の値としきい値だけを見る。
 * ヒステリシス（発動距離 > 解除距離）で閾値付近のチャタリングを抑制する。
 *
 * XML表記: <IsRivalAhead detection_distance="15.0"/>
 */
class IsRivalAhead : public BT::ConditionNode
{
public:
  IsRivalAhead(const std::string & name, const BT::NodeConfig & config);

  ~IsRivalAhead() override = default;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("detection_distance", 15.0, "Distance threshold to trigger overtake [m]"),
      BT::InputPort<double>("release_margin", 5.0, "Hysteresis margin added to release the overtake [m]"),
      BT::InputPort<double>("lateral_tolerance", 3.0, "Max |lateral| offset to regard rival as blocking [m]")
    };
  }

  BT::NodeStatus tick() override;

private:
  bool engaged_ = false;  // ヒステリシス用の内部状態（追い越し発動中か）
};

/**
 * @brief 前方車両との衝突が時間的に切迫しているか（TTC が閾値未満か）を判定する条件ノード。
 *
 * TTC = 前方ギャップ / 接近速度（接近速度が正のときのみ有効）。
 * 切迫していれば SUCCESS を返す。XMLでは Inverter 経由でセーフティ Fallback を駆動する。
 *
 * ヒステリシス（ラッチ）あり：一度切迫と判定したら、車間(gap)が release_gap まで
 * 回復するまで解除しない。停止に成功して接近速度が0近くまで落ちたことは「解決」で
 * はなく「今は止まれている」だけなので、それだけでは解除せず追い越しへ舞い戻らせない。
 *
 * XML表記: <IsCollisionImminent time_to_collision="1.5" release_gap="5.0"/>
 */
class IsCollisionImminent : public BT::ConditionNode
{
public:
  IsCollisionImminent(const std::string & name, const BT::NodeConfig & config);

  ~IsCollisionImminent() override = default;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("time_to_collision", 1.5, "TTC threshold to trigger emergency stop [s]"),
      BT::InputPort<double>("overtake_time_to_collision", 1.5,
        "Stricter (usually smaller) TTC threshold used instead of time_to_collision while an overtake "
        "maneuver is actively committed (applied_offset != 0) and lateral clearance isn't reached yet. "
        "Stopping doesn't shrink the gap that matters there -- it's lateral, and only forward progress "
        "grows it -- so gating on the same threshold as normal following freezes the vehicle mid-maneuver "
        "in a clearance it can never recover from (v=0 forever, since gap/lateral both stop changing)."),
      BT::InputPort<double>("brake_decel", 0.0,
        "制動減速度[m/s^2]。>0 なら固定TTCに加えて『停止距離ベース』の判定を OR で足す: "
        "gap < closing^2/(2*brake_decel) + brake_standoff なら切迫とみなす。0 で従来動作。"
        "固定TTCは接近速度に追随できず、実測では必要TTC 1.39秒に対し 0.89秒でしか発火して "
        "いなかった（追突16件中15件が物理的に間に合わない距離から制動開始）。"),
      BT::InputPort<double>("brake_standoff", 2.0,
        "停止距離ベース判定で確保する車間[m]。接触は縦gap 1.4-2.0m 付近で起きるのでその手前。"),
      BT::InputPort<double>("release_gap", 5.0, "Gap [m] the front object must recede past before releasing"),
      BT::InputPort<bool>("latch", true,
        "true: sticky emergency-latch semantics (SafetyLayer). false: plain stateless TTC check each tick "
        "(DrivingLayer's overtake-start gate) -- latching there locks OvertakeLayer out for the whole "
        "approach the moment TTC first dips below the gate threshold, instead of just gating entry.")
    };
  }

  BT::NodeStatus tick() override;

private:
  bool engaged_ = false;  // ヒステリシス用の内部状態（緊急停止が発動中か）
};

/**
 * @brief 自車が「動くべきなのに動けていない」状態（壁・障害物への衝突後の
 * スタック等）を検知する条件ノード。
 *
 * bt_navigatorは地図上の壁・境界を一切見ておらず、衝突検知トピックも購読していない
 * ため、壁に衝突して停止したこと自体を直接知る手段がない。唯一取得できる
 * ego_speed（オドメトリ由来）が「動こうとしているのに動けていない」ことの
 * 間接的な手がかりになる。stuck_duration秒以上連続でstuck_speed_threshold未満
 * が続いたらラッチしてSUCCESSを返す（EscapeManeuverActionを駆動する）。
 * release_speed_threshold まで回復したらラッチを解除する。
 *
 * レース開始直後の停止（発走待ち）を誤ってスタックと判定しないよう、
 * moving_threshold以上の速度を一度でも記録するまでは判定を無効化する
 * （＝「一度は正常に走り出した後に止まった」場合だけを対象にする）。
 *
 * XML表記: <IsStuck stuck_speed_threshold="0.3" stuck_duration="2.0"/>
 */
class IsStuck : public BT::ConditionNode
{
public:
  IsStuck(const std::string & name, const BT::NodeConfig & config);

  ~IsStuck() override = default;

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("stuck_speed_threshold", 0.3,
        "この速度[m/s]未満を「動けていない」とみなす"),
      BT::InputPort<double>("stuck_duration", 2.0,
        "stuck_speed_threshold未満がこの秒数続いたらスタックと判定する"),
      BT::InputPort<double>("release_speed_threshold", 1.0,
        "この速度[m/s]まで回復したらスタック判定を解除する"),
      BT::InputPort<double>("wrong_way_angle", 2.0,
        "進行方向のズレ[rad]がこれを超えた状態が続いたら逆走とみなし復帰動作に入る"),
      BT::InputPort<double>("wrong_way_duration", 1.0,
        "逆走と判定するまでの継続時間[s]"),
      BT::InputPort<double>("scrape_clearance", 0.0,
        "【★壁擦り検知・2026-08-29】自車の左右の空き−半幅がこれ未満の状態が "
        "scrape_duration 続いたら復帰へ。0.0 で無効（挙動不変）。"
        "⚠️ v>0.5 も条件なので既存の停止検知（v<0.3 が 2秒）とは排他。"),
      BT::InputPort<double>("scrape_duration", 1.5,
        "壁擦りとみなすまでの継続時間[s]。"),
      BT::InputPort<double>("moving_threshold", 2.0,
        "起動後に一度でもこの速度[m/s]を超えるまでは判定自体を無効化する"
        "（発走待ちの静止をスタック誤検知しないため）")
    };
  }

  BT::NodeStatus tick() override;

private:
  bool engaged_ = false;        // ヒステリシス用の内部状態（スタック判定中か）
  bool has_moved_ = false;      // 起動後に一度でもmoving_thresholdを超えたか
  double low_speed_elapsed_ = 0.0;
  // 前方車に詰まって停止している時間[s]。これが続けば本当に刺さっているとみなす。
  double blocked_elapsed_ = 0.0;
  // 前方車を理由に打ち切ったあと、再発動を抑える残り時間[s]。
  double suppress_remaining_ = 0.0;
  // 抑止が「前方車を理由にした打ち切り」由来か。由来が違えば早期解除の対象にしない
  // （脱出を諦めたときの抑止は前方車と無関係なので、最後まで効かせる）。
  bool suppress_from_front_ = false;
  // 前方車が窓の外に居続けた時間[s]。V2X 由来の gap がちらつくので即断しない。
  double suppress_clear_elapsed_ = 0.0;
  // 抑止中に自車が完全停止したまま経過した時間[s]。
  // 「通常走行へ返せば動く」という抑止の前提が崩れているかの判定に使う
  // （詳細は condition_nodes.cpp の早期解除ブロック）。
  double suppress_stopped_elapsed_ = 0.0;
  // 【脱出を諦める・2026-08-07 本番敗北で追加】
  // 脱出には打ち切りが無く、本番 race32 では T8(s=276-299) で 215秒 回り続けた
  // （3周完走以降の280秒の79%が同じコーナー、相手は中央8.16m先で塞がれてもいない）。
  // 一定時間つづき、かつ正味の前進が無ければ諦めて通常走行へ返す。
  double engaged_elapsed_ = 0.0;   // 脱出を続けている時間[s]
  // 解除条件（前進が続いている時間）。一瞬 release を超えただけで
  // 「抜けた」と誤判定しないための保持タイマー。
  double release_elapsed_ = 0.0;
  double engage_x_ = 0.0;          // 脱出を始めた位置
  double engage_y_ = 0.0;
  bool has_engage_pos_ = false;
  // 発動地点からのコース方向の進捗のうち、このエピソードで最も後退した値[m]。
  // 解除は「最後退地点からどれだけ戻せたか」で見る（後退では満たせない量にするため）。
  double min_progress_ = 0.0;
  // 諦めの連鎖を抑えるための状態（同じ場所で繰り返すほど抑止を延ばす）。
  double last_giveup_s_ = -1e9;
  double escape_giveup_chain_ = 0.0;   // 向きの階段の連鎖カウンタ（2026-08-19）
  double giveup_suppress_s_ = 8.0;
  // 逆走（進行方向のズレが大きい状態）の継続時間[s]
  double wrong_way_elapsed_ = 0.0;  // 低速が連続している経過時間[s]
  double scrape_elapsed_ = 0.0;     // ★壁を擦りながら動いている経過時間[s]
  double scrape_cooldown_ = 0.0;    // ★検知後の冷却の残り[s]（同じ壁で連続検知しない）
  // このノードは MainTree のゲート（Inverter配下）と RecoveryLayer の二箇所に現れ、
  // 1回のツリーtickで最大2回tickされる。経過時間を二重加算して stuck_duration の
  // 半分で誤検知しないよう、ツリーtick番号が変わったときだけ時間を進める。
  uint64_t last_tick_seq_ = 0;
  bool has_tick_seq_ = false;
  // 【線へ戻るまで解除しない・2026-08-01】前進で回復し始めてからの経過時間[s]。
  // 旧解除条件は「前進速度 > release_speed_threshold かつ 姿勢誤差 < 0.8rad」だけで、
  // *横位置を見ていなかった*。そのため参照線から3m外れたまま MPC へ制御が戻り、
  // MPC は横誤差3m・低速という最も苦手な条件を渡されて復帰できず、壁ペナルティを
  // 連発していた（実測 run 20260731-234927 の公式判定: 壁12件、ラップ2に5件・3に3件、
  // 指令オフセット0.49mに対し実横位置 -3.04m/+3.22m、QP緩和45回）。
  // 脱出の前進フェーズは「進捗があれば後退へ戻さない」設計なので、解除を遅らせても
  // 切り返しは再開しない。ただし戻り切れない地形もありうるので時間で打ち切る。
  double recover_elapsed_ = 0.0;
  // 【★シーン切替で初期化・§83】Blackboard "scene_epoch" が変わった最初の tick で全状態を初期値へ。
  uint64_t scene_epoch_seen_ = 0;
  void reset_scene_state();
};

/**
 * @brief 前方に密集した複数台（=道幅を跨いで避けようがない封鎖）がいるかを判定する条件ノード。
 *
 * IsCollisionImminent(TTCベース)は「今至近距離にいる1台」への接近を検知するが、
 * ExecuteOvertakeActionは「前方に検知した1台」を単純に追い越そうとするだけで、
 * その避け先に別の車がいる/避けきれる道幅があるかは一切見ていない（bt_navigatorは
 * 地図上の壁・境界を見ない設計のため）。前方の複数台が互いに近接して並んでいる
 * （＝1台をかわしても次がすぐそこにいる隊列/封鎖）場合、ExecuteOvertakeActionは
 * 壁やその隣の車へ突入するまでそれに気付けない。BtNavigatorNode::update_front_vehicle
 * が V2X配列全体から「隣接車間隔が cluster_gap 以下の組が存在するか」を判定し、
 * その結果を Blackboard の "path_blocked" に書き込む。本ノードはそれを読むだけ。
 *
 * XML表記: <IsPathBlocked/>
 */
class IsPathBlocked : public BT::ConditionNode
{
public:
  IsPathBlocked(const std::string & name, const BT::NodeConfig & config);

  ~IsPathBlocked() override = default;

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override;
};

// =====================================================================
// IsOvertakeViable
//   BtNavigatorNode::update_overtake_viability() が毎tick立てる
//   Blackboard "overtake_viable" をそのまま返すだけのゲート。
//   MainTree で SafetyLayer の前に Inverter と組んで使い、
//   「追い越しが成立する場面では緊急停止を優先しない」を構造で表す。
//   判定そのものをノード側に置いているのは、SafetyLayer を降ろすかどうかと
//   ExecuteOvertakeAction が着手するかどうかが必ず同じ数字で決まるようにするため。
// =====================================================================
class IsOvertakeViable : public BT::ConditionNode
{
public:
  IsOvertakeViable(const std::string & name, const BT::NodeConfig & config);

  ~IsOvertakeViable() override = default;

  static BT::PortsList providedPorts() { return {}; }

  BT::NodeStatus tick() override;
};

} // namespace bt_navigator

#endif // BT_NAVIGATOR__BT_NODES__CONDITION_NODES_HPP_
