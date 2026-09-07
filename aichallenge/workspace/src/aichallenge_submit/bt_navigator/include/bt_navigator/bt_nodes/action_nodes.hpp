#ifndef BT_NAVIGATOR__BT_NODES__ACTION_NODES_HPP_
#define BT_NAVIGATOR__BT_NODES__ACTION_NODES_HPP_

#include "behaviortree_cpp/action_node.h"
#include "autoware_auto_planning_msgs/msg/trajectory.hpp"
#include "nav_msgs/msg/odometry.hpp"

namespace bt_navigator
{

// 参照線の各点における左右の空き[m]（ub>0 が左、lb<0 が右）。corridor.csv 由来で
// 参照線と同じ点数・同じ順序。回避経路の生成で各点ごとに使い切るために要る。
struct CorridorPoint { double x, y, ub, lb; };


/**
 * @brief 緊急時に安全にカートを減速・停止させる軌道を出力するアクション
 * XML表記: <EmergencyStopAction/>
 */
class EmergencyStopAction : public BT::SyncActionNode
{
public:
  EmergencyStopAction(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("stop_slack_sec", 3.0,
        "完全停止のまま動けない時間がこれを超えたら低速で押す(s)。0で無効"),
      BT::InputPort<double>("creep_speed", 0.8,
        "押していくときの速度(m/s)。接触しても軽い程度に抑える"),
      BT::InputPort<double>("hard_stop_gap", 2.0,
        "この車間(m)を割ったときだけ完全停止する。これより広ければ brake_gain に従って"
        "速度を絞るだけに留める。無条件に速度0にすると、a_max=1.0m/s^2の鈍い再加速と"
        "組み合わさって接近→急停止→のろのろ再加速の発振になる（実測でラップ51s->70s）"),
      BT::InputPort<double>("brake_gain", 0.8,
        "車間[m]に対する許容速度[m/s]の傾き[1/s]。gap=hard_stop_gap で0、そこから"
        "線形に増える。小さいほど手前から強く減速する")
    };
  }

  BT::NodeStatus tick() override;

 private:
  // 完全停止のまま動けなくなった時刻[s]。0 は「動けている」。
  // 一定時間を超えたら低速で押す（緊急停止のスラック）。
  double frozen_since_s_ = 0.0;
  // クリープで押している最中か。押し始めると自車速も closing も上がるので、
  // これが無いと「動けている」と誤判定して frozen_since_s_ が 0 に戻り、
  // スラックの待ち時間を最初からやり直してしまう。
  bool creep_active_ = false;
  // 最後に tick された時刻[s]。間があいたら別の緊急停止エピソードとして状態を捨てる。
  double last_tick_s_ = 0.0;
  uint64_t scene_epoch_seen_ = 0;   // §83 シーン切替で初期化
  void reset_scene_state();
};


/**
 * @brief ベース軌道を横方向にスライドさせ、追い越し用の回避軌道を生成するアクション
 * XML表記: <ExecuteOvertakeAction offset_d="1.8" maneuver_length="25.0" target_speed="45.0"/>
 */
class ExecuteOvertakeAction : public BT::SyncActionNode
{
public:
  ExecuteOvertakeAction(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("offset_d", 1.8, "横方向へのオフセット量(m)"),
      BT::InputPort<double>("maneuver_length", 25.0, "レーンチェンジに要する縦方向の長さ(m)"),
      BT::InputPort<double>("target_speed", 45.0,
        "追い越し中に軌道へかける速度上限(km/h)。ライバルの巡航速度を必ず上回ること"),
      BT::InputPort<double>("offset_rate", 1.0, "横オフセットのせり出し速度(m/s)"),
      BT::InputPort<double>("rival_side_threshold", 0.2,
        "前方車の横オフセットがこれを超えたら「その側に居る」と判定し、反対側へ避ける(m)"),
      BT::InputPort<double>("default_pass_side", -1.0,
        "前方車がほぼ中央に居て判断できないときの既定の追い越し側（負=右、正=左）"),
      BT::InputPort<double>("overtake_safety_margin", 2.5,
        "着手直前のTTC安全マージン[s]。未着手時のみ判定し、着手後は再チェックしない"
        "（毎tick再評価するとTTC計測のノイズ/量子化で着手→中断を繰り返し、いつまでも避けきれない）"),
      BT::InputPort<double>("min_overtake_clearance", 1.45,
        "追い越しに必要な中心線間の横分離(m)。両車の半幅の和(実車1.45m)が下限。"
        "その地点のコリドー幅でこれを満たせないなら追い越しを見送り車間追従へ落とす"),
      BT::InputPort<double>("corridor_margin", 0.8,
        "コリドー端から残す余裕(m)。自車半幅+制御誤差ぶん"),
      BT::InputPort<double>("min_straight_margin", 10.0,
        "必要な直線長 = maneuver_length + この値[m]。マニューバ完了後に抜き切って"
        "レーンへ戻るぶんの余裕。直線の途中で終わるとオフセットのままコーナーへ入る"),
      BT::InputPort<double>("max_entry_m", 8.0,
        "その直線に入ってからこの距離[m]以内でのみ着手する。直線の終わり際で仕掛けると"
        "抜き切る前にコーナーへ到達する（boost_supervisor の max_entry_m と同じ考え方）"),
      BT::InputPort<double>("stopped_rival_speed", 1.5,
        "相手がこの速度[m/s]以下なら直線条件を課さない。停止車両の回避は速度差を作る"
        "追い越しではなく静止障害物の回避であり、横の余裕さえあればどこでもよい"),
      BT::InputPort<double>("low_speed_overtake_speed", 4.0,
        "自車と相手の両方がこの速度[m/s]以下なら直線条件を課さない。直線条件はコースの"
        "曲率にマニューバの要求曲率が上乗せされて横加速度の予算を超えることへの対策なので、"
        "その予算を使い切らない低速域では不要。実際の判定はこの値と、この先の実測曲率で"
        "max_lateral_accelに収まる速度の小さい方を使う"),
      BT::InputPort<double>("max_lateral_accel", 5.0,
        "この横方向オフセットマニューバが要求する横加速度の上限[m/s^2]（MPCのay_maxに対し"
        "安全マージンを見込んだ値）。offset_d/maneuver_lengthから要求曲率を逆算し、それを"
        "この上限内に収める速度まで、着手前にオフセット0のまま減速する。横方向オフセットの"
        "追従はベース軌道(x,y)への焼き込みが弧長（＝走った距離）基準であり時間基準ではないため、"
        "巡航速度のまま着手すると短い接近距離のうちに追従しきれない（gate2で実測確認）。")
    };
  }

  BT::NodeStatus tick() override;

private:
  // 追い越し方向（+1=左, -1=右）。マニューバ開始時に一度だけ決め、
  // 完了までブレない（毎tick前方車のlateralを見て符号が入れ替わると軌道が往復して危険）。
  double side_sign_ = 0.0;
  // レーンチェンジ区間の固定起点（マニューバ開始時の自車位置）。毎tick自車位置を
  // 使うと満オフセットに追いつけないため、開始時点で固定する。
  double anchor_x_ = 0.0;
  double anchor_y_ = 0.0;
  // build_offset_trajectory内のclosest_idx探索を前回値の近傍に限定するためのヒント。
  // 大きく横オフセットした状態でカーブを進むと、ベース軌道全体からの素朴な最近傍点
  // 探索（ユークリッド距離）が弧長順序を無視して誤ったインデックスを拾い、
  // オフセットが巻き戻る原因になっていたため導入。
  bool has_closest_idx_hint_ = false;
  size_t closest_idx_hint_ = 0;
  // 着手時に確定したマニューバ長[m]。速度から決まる実効値
  // (Blackboard "maneuver_length_effective") を着手の瞬間に固定する。
  // 途中で長さが変わると、既に焼き込んだイーズインカーブと食い違う。
  double committed_maneuver_length_ = 0.0;
  // 着手時にコリドーで丸めたオフセット量[m]。
  // 【なぜ要るか・2026-07-31 クラウド実測】offset_magnitude はこの tick 関数の
  // ローカル変数で、毎tick ポート(offset_d=1.8)から読み直される。コリドーによる
  // 丸め(offset_magnitude = allowed_for_side)は「未着手ブランチの中」でしか
  // 行われないため、着手した次のtickから丸めが消え、以後ずっと生の 1.8m が
  // 指令されていた。実測(run 20260730-213455)では コリドーが 1.48m しか許さない
  // 区間で -1.80m を指令し続け、壁まで1.00mまで寄って接触している。
  double committed_offset_magnitude_ = 0.0;
  // 【診断・2026-08-19】点ごとのコリドー成形まで通した後に、自車位置の点へ実際に
  // 載ったオフセット。スカラー拘束(live_allowed)と比べると「スカラー側が余分に
  // 削った量」が出る。debug_allowed_log でのみ読む（1tick前の値）。
  double shaped_at_ego_ = 0.0;
  // 【追い越しを有界にする・2026-08-02】現在のマニューバを開始した時刻[s]。0 なら未着手。
  // 実測では追い越しが169秒間途切れず続き、走行の63%を占めて車を横に振り続けていた。
  double maneuver_started_s_ = 0.0;

  // 【諦めた状態を保持する・2026-08-02 実測で追加】
  // DrivingLayer は Fallback(OvertakeLayer, FollowLayer, ...) なので、追い越しが
  // FAILURE を返せば自動的に FollowLayer（減速して相手のリアに追従）へ落ちる。
  // しかし「諦めた」という状態がどこにも残らないため、次の tick で IsRivalAhead が
  // まだ true → 新しいマニューバを開始し直す。実測(20260802-164904)では打ち切りが
  // 8回発火し、そのたびに再着手して車を横に振り、ペナルティは 24〜39件だった。
  // 打ち切ったら一定時間は着手しない。この間は FollowLayer が車間を保って追従する。
  double giveup_until_s_ = 0.0;
  // 再挑戦時は「より手前から緩やかに」避ける。諦めるたびに縦方向の長さを伸ばし、
  // 同じ横オフセットをより長い距離をかけて作る（＝必要な横加速度が下がる）。
  // 相手が変わるか追い越しに成功したら 1.0 に戻す。
  double retry_length_scale_ = 1.0;
  // 停止し始めた時刻[s]。0 は「止まっていない」。
  double stall_since_s_ = 0.0;
  // 【打ち切り由来の見送りかどうか・2026-08-07 本番実測で追加】
  // 「停止中で追い越し可能なら見送りを解除する(▶️)」は、相手も止まっていて待っても
  // 状況が変わらない場面のための脱出口だが、**打ち切り直後は必ず止まっている**ので
  // 常に成立してしまい、上の giveup_until_s_ を無効化していた。
  // 実測（race34/35）: 設計5.0秒に対し実際の見送りは中央1.0〜1.2秒（最短0.1秒）、
  // 打ち切り20回中13回で早期解除。着手24回中20回(83%)が15秒で打ち切られている。
  // 打ち切った地点から動いていないなら、同じ幾何をやり直しても結果は同じ。
  bool giveup_from_timeout_ = false;
  double giveup_x_ = 0.0;
  double giveup_y_ = 0.0;
  uint64_t scene_epoch_seen_ = 0;   // §83 シーン切替で初期化
  void reset_scene_state();
};


/**
 * @brief IsStuckがスタックを検知した際に、後退せず前進のみで横へ逃げることを試みるアクション。
 *
 * v_min=0固定（MPC側がバック走行に非対応）のため、後退は選択肢にない。
 * escape_side方向へ横オフセットをせり出しつつ、低速（escape_speed）で
 * 前進を試みる。ExecuteOvertakeActionと同様に、開始位置(anchor)を
 * 固定してそこからmaneuver_length走ったら満オフセットになるよう焼き込む。
 * 壁の位置情報を持たないため、脱出方向は固定パラメータ（既定）で決め打ちする。
 *
 * XML表記: <EscapeManeuverAction escape_offset="1.5" escape_side="-1.0"/>
 */
class EscapeManeuverAction : public BT::SyncActionNode
{
public:
  EscapeManeuverAction(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("escape_offset", 1.5, "脱出時の目標横オフセット量(m)"),
      BT::InputPort<double>("escape_side", 0.0,
        "脱出方向（負=右、正=左）。0=自動：自車がベース軌道のどちら側に外れているかを見て"
        "反対側（＝コース中心線へ戻る側）を選ぶ"),
      BT::InputPort<double>("reverse_steer_gain", 0.30,
        "後退中の操舵角[rad] / ベース軌道からの横ずれ[m]。中心線へ戻る向きに切る"),
      BT::InputPort<double>("reverse_steer_max", 0.45,
        "後退中の操舵角の上限[rad]（delta_max_deg=32deg=0.559rad より内側に取る）"),
      BT::InputPort<double>("heading_recover_steer_max", 0.45,
        "コース向きから60度以上ずれたときだけ使う操舵上限[rad]。"
        "使うのは前進フェーズで、後退の舵は reverse_steer_max のまま。"
        "reverse_steer_max と同値にすれば従来動作"),
      BT::InputPort<double>("offset_rate", 0.5, "横オフセットのせり出し速度(m/s)。低速で慎重に"),
      BT::InputPort<double>("maneuver_length", 8.0, "脱出マニューバの縦方向ブレンド長(m)"),
      BT::InputPort<double>("escape_speed", 8.0, "脱出中に許容する上限速度(km/h)。低く抑えて再衝突を防ぐ"),
      BT::InputPort<double>("reverse_sec", 1.5,
        "1サイクルあたり後退を要求する秒数。0で後退なし。"
        "実際の後退はmpc_controller側が実行する（MPCは弧長パラメータ化のため後退不可）"),
      BT::InputPort<double>("forward_sec", 2.5,
        "前進フェーズの評価間隔[s]。この時間で進めていなければ再び後退する（切り返し）"),
      BT::InputPort<double>("forward_progress_m", 0.5,
        "forward_sec の間にこれだけ進めていれば「脱出できている」とみなし、後退へ戻さず"
        "前進を続ける。進捗ではなく時間だけで後退へ戻すと、加速中の車を毎回引き戻して"
        "永久に切り返しを繰り返す")
    };
  }

  BT::NodeStatus tick() override;

private:
  double anchor_x_ = 0.0;
  double anchor_y_ = 0.0;
  bool has_closest_idx_hint_ = false;
  size_t closest_idx_hint_ = 0;
  // 切り返しの進捗。stuck_episode が変わったら後退フェーズからやり直す。
  uint64_t last_episode_ = 0;
  bool has_episode_ = false;
  bool in_reverse_phase_ = true;
  double phase_elapsed_ = 0.0;
  int reverse_cycles_ = 0;
  // このノードが最後に動いた時刻[s]。短時間で再発したかの判定に使う。
  double last_active_s_ = 0.0;
  // 脱出の型（0..4）。同じ場所で失敗するたびに切り替える。
  int escape_pattern_ = 0;
  // 前進フェーズ開始時の自車位置。実際に進めたかで後退へ戻すかを決める。
  double forward_start_x_ = 0.0;
  double forward_start_y_ = 0.0;
  // 後退フェーズ開始時のヨー角[rad]。1回の後退で回りすぎて逆走するのを防ぐ。
  double reverse_start_yaw_ = 0.0;
  bool has_reverse_start_yaw_ = false;
  // 直前の前進フェーズが forward_progress_m を稼げなかったか。
  // ヘディングガードが後退を打ち切ってよいのは「前進がまだ使える」ときだけ
  // （race114 のラッチ対策。詳細は action_nodes.cpp の heading_abort）。
  bool forward_was_blocked_ = false;
  // 直前の後退フェーズが実際に車を動かせなかったか。🧭打ち切りの抑止を
  // 角度ではなく「後退が効いているか」で決めるのに使う（action_nodes.cpp の
  // suppress_allowed を参照）。初回は「まだ試していない」ので false（＝抑止を許す）。
  bool reverse_was_blocked_ = false;
  double reverse_start_x_ = 0.0;
  double reverse_start_y_ = 0.0;
  // 【脱出方向の保持・2026-08-06 実測で追加】左右の選択は毎tick引き直していて、
  // 実測で判定61回中10回(17%)が反転し、最短1.0秒で左右が入れ替わっていた。
  // 一度決めた側を保持し、反対側が明確に広い状態が続いたときだけ乗り換える。
  double latched_side_ = 0.0;        // 0=未決定
  double side_switch_elapsed_ = 0.0; // 反対側が明確に広い状態が続いた時間[s]
  uint64_t scene_epoch_seen_ = 0;   // §83 シーン切替で初期化
  void reset_scene_state();
};

/**
 * @brief 前方車を今は抜けないとき、車間を保って追従し続けるアクション（車間追従）。
 *
 * これが無かった頃、ExecuteOvertakeActionが「この地点では分離が足りない」と見送ると
 * DrivingLayerのFallbackはFollowBaseTrajectoryActionへ落ちていた。これは横オフセットを
 * 0へ戻すだけで車間を一切見ないため、自車は巡航速度のまま前方車へ突っ込み、最後は
 * SafetyLayerのTTCラッチによる緊急停止で止まる、という二値の挙動になっていた。
 * 結果として「抜けないなら張り付いて機会を待つ」ができず、接近→急停止→再加速を
 * 繰り返して前方車に接触する（実測でcrashペナルティとして計上）。
 *
 * ここでは前方車の絶対速度に合わせた速度指令を出し、target_gap を保って追従する。
 * 前方車速度は blackboard から直接は取れないので ego_speed - closing_speed で復元する
 * （closing_speed は車間の縮まる速度なので、この差が前方車の対地速度になる）。
 * 速度はベース軌道の全点に上限として被せる（mpc_controller側は軌道の
 * longitudinal_velocity_mps の最大値を速度上限として解釈する）。
 *
 * 追い越しの可否判定は毎tick ExecuteOvertakeAction 側で行われ続けるので、
 * コリドーが開いた地点に来れば自動的に追い越しへ遷移する＝「空きを見つけて一気に抜く」。
 *
 * XML表記: <FollowVehicleAction target_gap="6.0" min_gap="3.0" gap_gain="0.6"/>
 */
class FollowVehicleAction : public BT::SyncActionNode
{
public:
  FollowVehicleAction(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("target_gap", 6.0,
        "維持したい車間(m)。ExecuteOvertakeActionのovertake_safety_margin(既定2.5s)より"
        "手前で張り付くと、着手可否のTTC判定が常にNGになって永久に抜けなくなるため、"
        "巡航速度域で gap/closing がその値を割らない距離を取る"),
      BT::InputPort<double>("min_gap", 3.0,
        "これ以下まで詰まったら速度指令を0にする最終防衛線(m)。"
        "SafetyLayerの緊急停止より手前で自発的に緩め、急停止を発生させない"),
      BT::InputPort<double>("gap_gain", 0.6,
        "車間誤差[m]に対する速度補正[m/s]のゲイン[1/s]。大きいほど車間追従は速いが、"
        "V2X由来のgapが粗く量子化されている(2.00/3.00/4.01m)ため上げすぎると速度が振動する"),
      BT::InputPort<double>("max_follow_speed", 45.0,
        "追従中に許す速度の上限(km/h)。前方車が速い場合にベース軌道の巡航速度を"
        "超えて追いかけないための蓋"),
      BT::InputPort<double>("open_rate", 1.5,
        "車間を開けるときに相手より遅くしてよい速度差[m/s]の上限。"
        "相手より遅ければ車間は必ず開くので、これ以上落として止まる必要はない。"
        "0以下でこの下限を無効化（従来どおり0まで落とす）"),
      BT::InputPort<double>("hold_gap", 6.0,
        "この車間(m)より外に居るあいだは相手の速度を下限にする＝車間を開けにいかない。"
        "target_gap を割った瞬間から常に相手より遅い指令が出て、追い越しへ移る時点の"
        "自車速度が 1-2m/s まで落ちるのを防ぐ（追い越し中の速度上限 v_safe は"
        "着手速度の約2.6倍に固定されるため、接近で捨てた速度がそのまま上限になる）。"
        "相手と同速なら車間は縮まないので追突の向きには働かない。0以下で無効"),
      BT::InputPort<double>("offset_rate", 1.0, "横オフセットを0へ戻す速度(m/s)"),
      BT::InputPort<double>("maneuver_length", 25.0, "復帰時の縦方向ブレンド長(m)")
    };
  }

  BT::NodeStatus tick() override;
};


/**
 * @brief 通常巡航。目標オフセット=0へレート制限で戻すことで、追い越し後のレーン復帰も担う。
 * XML表記: <FollowBaseTrajectoryAction offset_rate="1.0" maneuver_length="25.0"/>
 */
class FollowBaseTrajectoryAction : public BT::SyncActionNode
{
public:
  FollowBaseTrajectoryAction(const std::string & name, const BT::NodeConfig & config);

  static BT::PortsList providedPorts()
  {
    return {
      BT::InputPort<double>("offset_rate", 1.0, "レーン復帰時の横オフセット戻し速度(m/s)"),
      BT::InputPort<double>("maneuver_length", 25.0, "復帰時の縦方向ブレンド長(m)")
    };
  }

  BT::NodeStatus tick() override;
};

}  // namespace bt_navigator

#endif  // BT_NAVIGATOR__BT_NODES__ACTION_NODES_HPP_
