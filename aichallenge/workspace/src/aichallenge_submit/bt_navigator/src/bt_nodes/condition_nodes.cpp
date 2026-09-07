#include "bt_navigator/bt_nodes/condition_nodes.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace bt_navigator
{

// 【前方車に詰まっているだけの停止をスタックと区別するための閾値】
// 前方 kBlockedAheadM 以内・横 kBlockedLateralM 以内に車が居る間はスタックとしない。
// ただし kBlockedPatienceSec を超えたら（本当に刺さっている可能性があるので）通常判定へ。
constexpr double kBlockedAheadM = 6.0;
constexpr double kBlockedLateralM = 1.6;
// ⚠️2026-08-02: ここを 8→12 に上げたら、エピソードの間隔が脱出エスカレーションの
// 引き継ぎ時間(20s)を超えて **強化が一度も発動しなくなった**。詰まりの損失は
// 1回 40〜200秒なので、検知は速いほうがよい。5.0 に下げる。
constexpr double kBlockedPatienceSec = 5.0;
// 前方車を理由に脱出を打ち切ったあと、再発動を抑える時間[s]。
constexpr double kEscapeSuppressSec = 10.0;
// 脱出を諦める閾値。この時間つづいて正味の前進がこの距離未満なら通常走行へ返す。
// 2026-08-07 本番実測で追加（T8 で215秒回り続けた）。
constexpr double kEscapeGiveUpSec = 12.0;
constexpr double kEscapeGiveUpM = 5.0;
constexpr double kEscapeGiveUpSuppressSec = 8.0;
// 脱出エピソード全体の無条件の上限[s]。距離条件を問わずここで通常走行へ返す。
// 上位(84) の stuck_recovery は exit=cap を 18.0秒で出している。
constexpr double kEscapeHardCapSec = 18.0;
// 諦めが連鎖しているとみなす間隔[s]と、連鎖時に伸ばす抑止の上限[s]。
constexpr double kGiveUpChainSec = 25.0;
constexpr double kMaxGiveUpSuppressSec = 40.0;
// 抑止中に「完全に止まっている」とみなす速度[m/s]。実測では諦めた直後の停止は
// 0.00-0.01m/s で、這っている状態(1.39m/s ピン留め)とは明確に分かれる。
constexpr double kSuppressStoppedSpeed = 0.3;
// 前方車がこの時間以上その場から動いていないなら、待たずに脱出する[s]。
// 相手も詰まっているので「待てばどく」が成立しない。2026-08-06 実測で追加。
constexpr double kFrontStillNoWaitSec = 3.0;


namespace
{
// Blackboard から double を取得（無ければ既定値）。action_nodes.cpp の同名ヘルパーと
// 同じ役割だが、あちらは別TU。
double get_blackboard_double(const BT::Blackboard::Ptr & bb, const std::string & key,
                             double fallback)
{
  double v = fallback;
  bb->get(key, v);
  return v;
}
}  // namespace

// =====================================================================
// IsRivalAhead（前方ライバル検知：Blackboard集約値 + ヒステリシス判定）
// =====================================================================
IsRivalAhead::IsRivalAhead(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

BT::NodeStatus IsRivalAhead::tick()
{
  bool valid = false;
  double gap = std::numeric_limits<double>::max();
  double lateral = 0.0;

  // BtNavigatorNode が V2X から集約した前方車両情報を取得
  config().blackboard->get("front_vehicle_valid", valid);
  config().blackboard->get("front_vehicle_gap", gap);
  config().blackboard->get("front_vehicle_lateral", lateral);

  if (!valid) {
    engaged_ = false;
    return BT::NodeStatus::FAILURE;
  }

  double detection_distance = 15.0;
  double release_margin = 5.0;
  double lateral_tolerance = 3.0;
  getInput("detection_distance", detection_distance);
  getInput("release_margin", release_margin);
  getInput("lateral_tolerance", lateral_tolerance);

  // 横に大きく外れている車（別レーン/コース外）は追い越し対象にしない
  if (std::abs(lateral) > lateral_tolerance) {
    engaged_ = false;
    return BT::NodeStatus::FAILURE;
  }

  // ヒステリシス：未発動なら detection_distance で発動、発動中は解除距離まで維持
  const double engage_th = detection_distance;
  const double release_th = detection_distance + release_margin;

  if (!engaged_) {
    engaged_ = (gap < engage_th);
  } else {
    engaged_ = (gap < release_th);
  }

  if (engaged_) {
    // *rclcpp::Clock::make_shared() は毎tickの一時オブジェクトで、
    // THROTTLEマクロ内のラムダがそれをダングリング参照として捕捉しSIGSEGVするため、
    // 呼び出しを跨いで生存する static Clock を使う。
    static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"),
                         throttle_clock, 1000,
                         "🔥 前方 %.2fm のライバルを捕捉。追い越しロジックを許可します。", gap);
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// =====================================================================
// IsCollisionImminent（TTC ベースの衝突切迫判定）
// =====================================================================
IsCollisionImminent::IsCollisionImminent(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

BT::NodeStatus IsCollisionImminent::tick()
{
  bool valid = false;
  double gap = std::numeric_limits<double>::max();
  double closing_speed = 0.0;

  // 【複数台封鎖対応】front_vehicle_*（追い越し対象として追跡中の1台）ではなく
  // blocking_vehicle_* を見る。blocking_vehicle_* は BtNavigatorNode::update_front_vehicle
  // が V2X配列の全車を毎tick評価し、「自車の現在の横位置と実際に重なっている車の中で
  // 最至近の1台」として求めたもの（横方向の整合判定は選定側で既に済んでいる）。
  // front_vehicle_*（単一の最至近1台）だけを見ていた頃は、たまたま追跡中の1台から
  // 自車が横に離れた瞬間に「クリアした」と誤判定し、封鎖の残り（別の車）を
  // 見落として衝突していた（gate1で実測）。
  config().blackboard->get("blocking_vehicle_valid", valid);
  config().blackboard->get("blocking_vehicle_gap", gap);
  config().blackboard->get("blocking_vehicle_closing_speed", closing_speed);

  // 自車の現在の横位置と重なっているブロッカーが1台もいなければ切迫もラッチも解除する
  if (!valid) {
    engaged_ = false;
    return BT::NodeStatus::FAILURE;
  }

  double release_gap = 5.0;
  getInput("release_gap", release_gap);
  bool latch = true;
  getInput("latch", latch);

  // 【ラッチ】(latch=true, SafetyLayer用) 一度切迫と判定したら、車間(gap)が
  //   release_gap まで回復するか、横方向に十分クリアできるまで解除しない。
  //   closing_speed が0近くまで落ちる（＝停止できた／押し付けられて動けない）ことは
  //   「危険が去った」わけではないため、それだけで追い越し判断へ戻さない。
  //
  //   (latch=false, DrivingLayerの追い越しゲート用) ここは「今追い越しを
  //   始めて/続けていいか」を毎tick判定するだけの用途。ラッチさせると、
  //   TTCが一瞬でも閾値を割った瞬間に「切迫中」のまま張り付き、以後
  //   接近が続く限り(gapがrelease_gapまで開かない限り)ずっと追い越し
  //   自体がロックアウトされてしまう。追い越しゲートは毎tick素のTTCで
  //   再評価し、ラッチ状態を持たせない。
  if (latch && engaged_) {
    if (gap > release_gap) {
      engaged_ = false;
      return BT::NodeStatus::FAILURE;
    }
    static rclcpp::Clock continue_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                         continue_clock, 500,
                         "⚠️ 衝突回避を継続（blocking gap=%.2fm < release_gap=%.2fm）",
                         gap, release_gap);
    return BT::NodeStatus::SUCCESS;
  }

  // 離れていく（接近していない）なら、まだ切迫は発生していない
  if (closing_speed <= 0.01) {
    return BT::NodeStatus::FAILURE;
  }

  double ttc_threshold = 1.5;
  getInput("time_to_collision", ttc_threshold);

  // 追い越し中（ExecuteOvertakeActionが着手し、applied_offsetが有意）にここで
  // 通常走行と同じ time_to_collision で緊急停止すると、まだ横方向クリアランスを
  // 稼ぎきる前に速度ゼロで固まる。停止すれば前進が止まり、前進しない限り
  // gap（V2Xは静止物なら伸びない）も lateral_clearance も二度と変化しない
  // ため、release_gap にも lateral_clear_margin にも到達できない永久デッドロック
  // になり、未クリアのまま横に接触し続けたことにされる（実測: gate2でこの
  // パターンにより衝突判定）。追い越し中は本当に至近距離になるまでは
  // マニューバの完遂（＝前進によるクリアランス獲得）を優先し、より厳しい
  // （小さい）専用のTTC閾値だけを最終防波堤として使う。
  double applied_offset = 0.0;
  config().blackboard->get("applied_offset", applied_offset);
  if (std::abs(applied_offset) > 0.05) {
    getInput("overtake_time_to_collision", ttc_threshold);
  }

  // 【スタート窓では車間そのもので判断する・2026-08-01 クラウド実測で追加】
  // スタンディングスタートでは全車が同時に加速するため、車間が数mで closing が
  // 正になるのは正常な状態。しかも自車の加速が良いほど closing が大きくなるので、
  // TTC 判定は「前に出ようとするほど強く止める」向きに働く。実測
  // (run 20260731-211814) では車間3.94m・closing 1.23m/s で切迫と判定され、
  // 指令速度が 9.60 -> 1.56m/s に落とされていた。これがスタートのたびに繰り返され、
  // 60秒で d2 に46m離された（最終差36m）。
  // 窓の間は、実際に触れる距離まで詰まったときだけ止める。
  {
    bool in_start = false;
    config().blackboard->get("in_start_window", in_start);
    if (in_start) {
      constexpr double kStartContactGapM = 2.5;   // 車体長ぶん。これ以下は本当に危ない
      if (gap > kStartContactGapM) {
        return BT::NodeStatus::FAILURE;
      }
    }
  }

  const double ttc = gap / closing_speed;

  // 【固定TTCは接近速度に追随できない・2026-08-14 実測で追加】
  // 止まるのに要る時間は接近速度に比例する（closing/(2a)）のに、しきい値は定数なので
  // 速いほど足りなくなる。**追い越し中は overtake_time_to_collision=1.0秒**に切り替わり、
  // ここが実質の発火点になっている。
  // ★クラウド実戦の追突16件（race143-148、制動開始が特定できたもの）:
  //     制動開始時の縦gap   中央 **4.43m** (p25 4.01 / p75 4.98)
  //     必要な停止距離      中央 **6.95m** = closing^2/(2*2.5) + 2.0m
  //     不足                中央 **2.57m** ← **16件中15件で不足**
  //     接近速度            中央 4.97m/s
  //   TTC に直すと必要 `closing/(2a) + standoff/closing` ≒ **1.39秒**、実際の発火 0.89秒。
  //   ＝ **必要な時間の6割しかない。**
  // ★並行セッションが d3 ハーネス45件で再現（不足 2.91m / 96%）。ローカルで A/B 可能。
  // ★損失ランキング（race143-148）では **追突が48%・2648m・1件120m** で最大の失点源。
  // ここでは固定TTCに **OR** で停止距離判定を足す。**発火が早くなる方向にしか動かない**
  // ので、既存の挙動を後ろへずらすことはない。brake_decel=0 で完全に従来動作。
  // ⚠️ 早く発火すれば追い越しの中断も増える。それが 1.0秒という短い専用しきい値を
  //    置いた理由（横クリアランスを稼ぐ前に止まると永久デッドロックになる）なので、
  //    **中断が増えていないかを必ず併せて測ること**。
  double brake_decel = 0.0;
  double brake_standoff = 2.0;
  getInput("brake_decel", brake_decel);
  getInput("brake_standoff", brake_standoff);
  double stop_need = 0.0;
  bool dist_hit = false;
  if (brake_decel > 0.1) {
    stop_need = closing_speed * closing_speed / (2.0 * brake_decel) + brake_standoff;
    dist_hit = (gap < stop_need);
  }

  if (ttc < ttc_threshold || dist_hit) {
    if (latch) {
      engaged_ = true;
    }
    static rclcpp::Clock imminent_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                         imminent_clock, 500,
                         "⚠️ 衝突切迫！TTC=%.2fs/%.2fs (gap=%.2fm, closing=%.2fm/s%s)",
                         ttc, ttc_threshold, gap, closing_speed,
                         dist_hit ? (ttc < ttc_threshold ? ", 停止距離も不足" : ", **停止距離で発火**")
                                  : "");
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}

// =====================================================================
// IsStuck（動くべきなのに動けていない＝壁衝突後スタック等の検知）
// =====================================================================
IsStuck::IsStuck(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

void IsStuck::reset_scene_state()
{
  engaged_ = false;
  has_moved_ = false;
  low_speed_elapsed_ = 0.0;
  blocked_elapsed_ = 0.0;
  suppress_remaining_ = 0.0;
  suppress_from_front_ = false;
  suppress_clear_elapsed_ = 0.0;
  suppress_stopped_elapsed_ = 0.0;
  engaged_elapsed_ = 0.0;
  release_elapsed_ = 0.0;
  engage_x_ = 0.0;
  engage_y_ = 0.0;
  has_engage_pos_ = false;
  min_progress_ = 0.0;
  last_giveup_s_ = -1e9;
  escape_giveup_chain_ = 0.0;
  wrong_way_elapsed_ = 0.0;
  scrape_elapsed_ = 0.0;
  scrape_cooldown_ = 0.0;
  last_tick_seq_ = 0;
  has_tick_seq_ = false;
  recover_elapsed_ = 0.0;
  config().blackboard->set("stuck_active", false);
  config().blackboard->set("reverse_request", false);
  config().blackboard->set("escape_giveup_chain", 0.0);
}

BT::NodeStatus IsStuck::tick()
{
  {  // 【★シーン切替で初期化・2026-09-07 §83】
    uint64_t ep = 0;
    if (config().blackboard->get("scene_epoch", ep) && ep != scene_epoch_seen_) {
      scene_epoch_seen_ = ep;
      if (ep > 0) {
        reset_scene_state();
        RCLCPP_WARN(rclcpp::get_logger("bt_navigator"), "🔄 IsStuck: シーン切替 #%lu で状態を初期化",
                    static_cast<unsigned long>(ep));
      }
    }
  }
  // 【層を減らす A/B・2026-08-08】脱出層を丸ごと落とす。MainTree のゲート側でも
  // このノードが使われているので、ここで FAILURE を返すと
  //   ・RecoveryLayer が成立しない（＝後退も横逃げも起きない）
  //   ・MainTree の Inverter(IsStuck) が SUCCESS になり SafetyLayer が常に生きる
  // の両方が同時に成り立つ。上位チーム(race45)は escape_enable=false で後退0秒だった。
  {
    bool enable = true;
    config().blackboard->get("param_enable_stuck_recovery", enable);
    if (!enable) {
      low_speed_elapsed_ = 0.0;
      blocked_elapsed_ = 0.0;
      engaged_ = false;
      config().blackboard->set("stuck_active", false);
      return BT::NodeStatus::FAILURE;
    }
  }
  // 【復帰を独立ノードへ一本化する・2026-08-06】
  // stuck_recovery ノード（+ control_selector の「復帰は絶対優先」）を使うときは、
  // こちら側の脱出を完全に降ろす。復帰を2箇所に持つと競合して楔が悪化する
  // （reference.launch.xml のコメント: 1位が「スタック88秒ループの一因」と記録）。
  //
  // 独立ノード側は単体試験(scripts/recovery_isolated.py)で 5/5 成功・最長5.3秒。
  // 対してこちらの脱出は実レースで最長27秒・143秒抜けられない例があった。
  // ⚠️ use_external_recovery <= 0 なら従来どおり（既定）。
  if (get_blackboard_double(config().blackboard, "param_use_external_recovery", 0.0) > 0.5) {
    return BT::NodeStatus::FAILURE;
  }

  double ego_speed = 0.0;
  config().blackboard->get("ego_speed", ego_speed);
  // 解除判定にだけ使う符号付き前後速度。後退を「回復」と誤認しないため。
  // 詳細は BtNavigatorNode::on_odometry の ego_speed_signed のコメント参照。
  double ego_speed_signed = ego_speed;
  config().blackboard->get("ego_speed_signed", ego_speed_signed);

  double dt = 0.1;
  config().blackboard->get("tick_dt", dt);

  // このノードは1ツリーtickにつき最大2回tickされる（MainTreeのゲートとRecoveryLayer）。
  // 経過時間はツリーtickが進んだときだけ加算する。
  uint64_t tick_seq = 0;
  config().blackboard->get("tick_seq", tick_seq);
  const bool is_new_tree_tick = (!has_tick_seq_ || tick_seq != last_tick_seq_);
  last_tick_seq_ = tick_seq;
  has_tick_seq_ = true;

  double moving_threshold = 2.0;
  getInput("moving_threshold", moving_threshold);

  // 発走待ち等、一度も正常に走り出していない静止をスタックと誤認しない。
  if (!has_moved_) {
    if (ego_speed > moving_threshold) {
      has_moved_ = true;
    } else {
      config().blackboard->set("stuck_active", false);
      return BT::NodeStatus::FAILURE;
    }
  }

  // 前方車を理由に打ち切った直後は、しばらく再発動しない。
  // これが無いと「発動 → 即打ち切り → 数秒後にまた発動」を繰り返す。
  if (suppress_remaining_ > 0.0) {
    if (is_new_tree_tick) { suppress_remaining_ -= dt; }

    // 【原因の車が居なくなったら抑止を即解除する・2026-08-09 race59 の敗北で追加】
    // 打ち切りの根拠は「前に車が居るなら掘っても進めない、待てばどく」。ところが
    // **どいた後も抑止は残り続ける**ので、相手が走り去っても最大10秒は脱出を
    // 再武装できない。実測(autoware(59).log, T7入口 s=244m の最長停止15.7秒):
    //     t=165.0 🛑 前方 0.00m に車が居るので脱出を打ち切る。10秒は再発動しない
    //     t=166-176.5 相手は走り去り gap 1.02 -> 47.95m、追従は v_cmd=12.50m/s を計算
    //                 それでも実際の control_cmd は 93% が 0.00m/s
    //                 自車は線から -3.30m 外れ、コース向きから 65-66度ずれたまま
    //     t=176.5 🧱 スタックを検知（打ち切りから11.5秒後 ＝ ちょうど抑止明け）
    // race59 は同じ T7 入口で7回・計84.6秒（レースの17%）を空費して敗けている。
    // どの停止も単独で、最も近い他車は 4.1〜25.0m（中央値28〜31m）だった。
    //
    // 抑止の目的は「居る車を掘るのを止める」ことなので、その車が居なくなった
    // 時点で目的は消えている。オシレーション（発動→即打ち切り→再発動）は
    // **前方車が居ることが前提**なので、居なくなった状態で解除しても再発しない。
    // ⚠️ V2X の gap は 2.00/3.00/4.01m のように粗く量子化されていてちらつくので、
    //    1tick 消えただけでは解除せず release_sec のあいだ不在が続くことを求める。
    // ⚠️ 「脱出を諦めた」由来の抑止（kEscapeGiveUpSuppressSec）は前方車と無関係
    //    なので対象外。suppress_from_front_ で由来を見分ける。
    // param_escape_suppress_release_sec <= 0 で従来動作（最後まで抑止）に戻る。
    if (suppress_remaining_ > 0.0 && suppress_from_front_) {
      const double release_sec = get_blackboard_double(
        config().blackboard, "param_escape_suppress_release_sec", 0.0);
      if (release_sec > 0.0) {
        bool fv_valid = false;
        double fv_gap = std::numeric_limits<double>::max();
        double fv_lat = 0.0;
        config().blackboard->get("front_vehicle_valid", fv_valid);
        config().blackboard->get("front_vehicle_gap", fv_gap);
        config().blackboard->get("front_vehicle_lateral", fv_lat);
        const bool still_blocked =
          fv_valid && fv_gap >= 0.0 && fv_gap <= kBlockedAheadM &&
          std::abs(fv_lat) <= kBlockedLateralM;
        if (still_blocked) {
          suppress_clear_elapsed_ = 0.0;
        } else {
          if (is_new_tree_tick) { suppress_clear_elapsed_ += dt; }
          if (suppress_clear_elapsed_ >= release_sec) {
            RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                        "▶️ 打ち切りの原因だった前方車が %.1f秒 居ないので抑止を解除する"
                        "（残り %.1f秒 を破棄）", suppress_clear_elapsed_, suppress_remaining_);
            suppress_remaining_ = 0.0;
            suppress_from_front_ = false;
            suppress_clear_elapsed_ = 0.0;
          }
        }
      }
    }

    // 【止まったままなら抑止を打ち切る・2026-08-12 race114/116/117 の実測で追加】
    // 「諦め」由来の抑止の根拠は上の 400行目のコメントどおり
    //   「通常走行なら速度上限が外れ、MPCが素直に線へ戻せる可能性がある」。
    // ところが鼻先を壁に突っ込んだ状態では通常走行は何もできず、**指令 9.60m/s の
    // まま実車速 0.00m/s で抑止が明けるのをただ待つ**。前提が崩れているのに待つので、
    // その時間は丸ごと捨てになる。実測(諦め直後に停止したまま再検知を待った時間):
    //     race115(6周)   0回    0秒
    //     race116(5周)   2回   19秒
    //     race117(5周)   6回   63秒   ← s=277m で毎周
    //     race114(1周)  11回  116秒
    //   例(race117): t=132.6 諦め → offset 0.80m で凍結・実車速 0.00m/s のまま
    //                t=141.9 にようやく再検知（9.3秒、正味 0.00m）。
    // 完全に止まっているなら、動ける可能性があるのは後退＝脱出だけなので抑止を返す。
    // 上の「前方車が居なくなったら解除」と同じ構造で、根拠が消えたら解除するだけ。
    // ⚠️ 動けてさえいれば発動しない。race115(最良・6周)では該当0回＝挙動は不変。
    // escape_giveup_release_stopped_sec <= 0 で従来動作（最後まで抑止）。
    if (suppress_remaining_ > 0.0 && !suppress_from_front_) {
      const double stopped_sec = get_blackboard_double(
        config().blackboard, "param_escape_giveup_release_stopped_sec", 0.0);
      nav_msgs::msg::Odometry::SharedPtr odom_sup;
      config().blackboard->get("current_odom", odom_sup);
      if (stopped_sec > 0.0 && odom_sup != nullptr) {
        if (std::abs(odom_sup->twist.twist.linear.x) >= kSuppressStoppedSpeed) {
          suppress_stopped_elapsed_ = 0.0;
        } else {
          if (is_new_tree_tick) { suppress_stopped_elapsed_ += dt; }
          if (suppress_stopped_elapsed_ >= stopped_sec) {
            RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                        "▶️ 諦めて返したのに %.1f秒 完全に止まったままなので抑止を解除する"
                        "（残り %.1f秒 を破棄。通常走行では動けていない）",
                        suppress_stopped_elapsed_, suppress_remaining_);
            suppress_remaining_ = 0.0;
            suppress_stopped_elapsed_ = 0.0;
          }
        }
      }
    }

    if (suppress_remaining_ > 0.0) {
      config().blackboard->set("stuck_active", false);
      return BT::NodeStatus::FAILURE;
    }
  }
  suppress_from_front_ = false;
  suppress_clear_elapsed_ = 0.0;
  suppress_stopped_elapsed_ = 0.0;

  double stuck_speed_threshold = 0.3;
  double stuck_duration = 2.0;
  double release_speed_threshold = 1.0;
  getInput("stuck_speed_threshold", stuck_speed_threshold);
  getInput("stuck_duration", stuck_duration);
  getInput("release_speed_threshold", release_speed_threshold);

  // 【逆走もスタックとして扱う・2026-07-29】速度で見るだけでは、車が逆を向いて
  // 走り出してしまった場合を拾えない（速度は出ているのでスタック判定にならず、
  // MPCは弧長パラメータ化のモデルなので大きなヨー誤差からは復帰できない）。
  // 進行方向のズレが wrong_way_angle を超えた状態が続いたら復帰動作へ入る。
  // 解除は「前進で回復」に加えて「向きが戻っていること」も要求する。
  double wrong_way_angle = 2.0;      // rad (~115deg)
  double wrong_way_duration = 1.0;   // s
  getInput("wrong_way_angle", wrong_way_angle);
  getInput("wrong_way_duration", wrong_way_duration);
  const double heading_err = std::abs(get_blackboard_double(config().blackboard,
                                                            "ego_heading_error", 0.0));
  if (heading_err > wrong_way_angle) {
    if (is_new_tree_tick) { wrong_way_elapsed_ += dt; }
    if (!engaged_ && wrong_way_elapsed_ >= wrong_way_duration) {
      engaged_ = true;
      engaged_elapsed_ = 0.0;
      has_engage_pos_ = false;
      uint64_t episode = 0;
      config().blackboard->get("stuck_episode", episode);
      config().blackboard->set("stuck_episode", episode + 1);
      static rclcpp::Clock wrong_way_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), wrong_way_clock, 500,
                           "🔄 逆走を検知（進行方向のズレ=%.0f度 が %.1fs 継続）。復帰動作を開始します。",
                           heading_err * 180.0 / M_PI, wrong_way_elapsed_);
    }
  } else {
    wrong_way_elapsed_ = 0.0;
  }

  // 【★壁擦りもスタックとして扱う・2026-08-29】速度で見るだけでは、**壁に沿って
  // 擦りながら動いている**状態を拾えない（速度が出ているので v<0.3 に落ちない）。
  // 上位チーム（race107/108）の `STUCK #2-#4` はこの型で、7-10m 動きながら壁の中を
  // 3 秒過ごしたところで復帰に入っている。我々は永久に発火せず擦り続ける。
  // 逆走検知（上）と同じく「速度以外の条件で同じ engaged_ 経路へ入る」形にする。
  // ⚠️ **動いていること（v > kScrapeMinSpeed）を条件に含める**ので、既存の停止検知
  //    （v<0.3 が 2 秒）とは**排他**。ログ行で「擦り」と「停止」を区別して数える。
  // ⚠️ 既定 0.0 ＝ 無効（挙動不変）。
  // ⚠️ ポートの既定値は env から動かせない（wrong_way_* は yaml でも xml でも
  //    供給されておらず既定のまま）。この node で実績のある **blackboard の
  //    `param_*` 経由**にする（bt_navigator_node.cpp が declare_parameter して set）。
  const double scrape_clearance = get_blackboard_double(
    config().blackboard, "param_scrape_clearance", 0.0);
  const double scrape_duration = get_blackboard_double(
    config().blackboard, "param_scrape_duration", 1.5);
  // ⚠️【2026-08-29 実測で 0.5 → 2.0】0.5 では**罰速度の這い（1.39 m/s）を拾う**。
  //    壁の罰で 1.39 に固定された車を「動いている」と判定 → 脱出 → 3.5秒で解除 →
  //    同じ壁で再検知、の無限ループになり、12回発火した本が 331.0秒（base 288.5）。
  //    罰速度 1.39 の**上**に置くこと。冷却（scrape_cooldown）と両方要る。
  constexpr double kScrapeMinSpeed = 2.0;   // これ以下は「停止」「罰の這い」側の担当
  constexpr double kScrapeHalfWidth = 0.65; // 車体半幅
  // 【★検知の冷却・2026-08-29】同じ壁で連続検知して**脱出に何度も入る**のを防ぐ。
  // ⚠️ 初版は冷却が無く、混成8本で発火12回の本が 331.0秒（base 288.5）になった
  //    ＝ 擦りながら脱出を繰り返して悪化。検知そのものは正しく再現できていたので、
  //    問題は「入る回数」だった。
  const double scrape_cooldown_sec = get_blackboard_double(
    config().blackboard, "param_scrape_cooldown", 10.0);
  if (scrape_cooldown_ > 0.0 && is_new_tree_tick) {
    scrape_cooldown_ = std::max(0.0, scrape_cooldown_ - dt);
  }
  if (scrape_clearance > 0.0 && scrape_cooldown_ <= 0.0) {
    const double room_l = get_blackboard_double(config().blackboard,
                                                "ego_room_left", 9.0);
    const double room_r = get_blackboard_double(config().blackboard,
                                                "ego_room_right", 9.0);
    const double clr = std::min(room_l, room_r) - kScrapeHalfWidth;
    const double spd = get_blackboard_double(config().blackboard, "ego_speed", 0.0);
    if (clr < scrape_clearance && spd > kScrapeMinSpeed) {
      if (is_new_tree_tick) { scrape_elapsed_ += dt; }
      if (!engaged_ && scrape_elapsed_ >= scrape_duration) {
        engaged_ = true;
        engaged_elapsed_ = 0.0;
        has_engage_pos_ = false;
        uint64_t episode = 0;
        config().blackboard->get("stuck_episode", episode);
        config().blackboard->set("stuck_episode", episode + 1);
        static rclcpp::Clock scrape_clock(RCL_STEADY_TIME);
        scrape_cooldown_ = scrape_cooldown_sec;   // ★次の検知まで置く
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), scrape_clock, 500,
                             "🧱擦り検知（余裕=%.2f < %.2f が %.1fs・v=%.2f で"
                             "**動いている**）。復帰動作を開始します（冷却 %.1fs）。",
                             clr, scrape_clearance, scrape_elapsed_, spd,
                             scrape_cooldown_sec);
      }
    } else {
      scrape_elapsed_ = 0.0;
    }
  }

  // 【ラッチ】一度スタックと判定したら、release_speed_thresholdまで回復するまで解除しない。
  if (engaged_) {
    // 【脱出を諦める・2026-08-07 本番敗北で追加】
    // 脱出には打ち切りが無かった。解除条件は「前進速度が出たか」だけなので、
    // 脱出動作そのものが速度上限10km/hに縛られて条件を満たせないと、永久に回り続ける。
    // 実測(autoware(32).log, 提出版で敗北): 3周完走(t=205s)以降の280秒のうち
    // **79%(215秒)を T8(s=276-299) 一箇所**で過ごした。そのとき相手は中央8.16m先で
    // 塞がれてもおらず、壁までも3.00m あり、**単独で嵌まっていた**。
    // ログは「脱出を継続中」269回・「後退中」157回。その間に d2 は919m(2.5周)走った。
    // 一定時間つづき、かつ正味の前進が無ければ、脱出をやめて通常走行へ返す。
    // 通常走行なら速度上限が外れ、MPCが素直に線へ戻せる可能性がある。
    // 抑止時間を置くのは、返した直後にまた同じ判定で入り直すのを防ぐため。
    {
      nav_msgs::msg::Odometry::SharedPtr odom;
      config().blackboard->get("current_odom", odom);
      if (odom != nullptr) {
        const double ex = odom->pose.pose.position.x;
        const double ey = odom->pose.pose.position.y;
        if (!has_engage_pos_) {
          engage_x_ = ex; engage_y_ = ey; has_engage_pos_ = true;
          min_progress_ = 0.0;
        }
        if (is_new_tree_tick) { engaged_elapsed_ += dt; }
        const double moved = std::hypot(ex - engage_x_, ey - engage_y_);
        // 【エピソード全体に無条件の上限を置く・2026-08-10 上位(84) の実測から】
        // 既存の諦めは「12秒 かつ 移動5m未満」なので、**暴れて5m以上動いてしまうと
        // 永久に発動しない**。race80 は 29回検知・15回諦めで T4 に 390秒張り付いた。
        // 上位(84) は独立した stuck_recovery_controller を持ち、8回スタックしても
        // 合計55秒で済ませている（我々 race81 は4回で141秒遅い）。その出口:
        //     recovery end (2.3s, exit=push_early, disp=0.32, path=0.39)
        //     recovery end (18.0s, exit=cap,       disp=0.14, path=0.28)  ← 固定上限
        //     recovery end (2.4s, exit=stop_early, disp=0.33, path=0.41)
        //   大半が 2.2-2.4秒で抜け、最悪でも **18.0秒で無条件に打ち切られる**。
        // ＝ 回数ではなく1回の長さが効いている。距離条件の無い上限を足す。
        // ⚠️ 上位は判定量に path（経路長）を使い disp（変位）は使わないと
        //    パラメータで明示している（spin_exit_use_displacement=false）。
        //    こちらの解除条件を min_progress_ 基準にしたのと同じ結論。
        // 【諦めの距離閾値が、この相構成では構造的に届かない・2026-08-17 実測】
        // 実戦42本の『諦め』246件の正味移動は **二峰性**:
        //     0.0-0.5m  **30.5%**（本当に詰まっている）
        //     4.5-5.0m  **36.2%**（＝閾値 5.0m に 1-50cm 届かず打ち切られている）
        //     ★正味 4.5m 以上 動いていたのに諦めた件が **49.2%**
        // 相の実測は 後退 中央 2.03m / 前進 中央 0.21m ＝ 1サイクル(約6.5秒)の正味 約1.8m。
        // 12秒 ≒ 1.85サイクル ≒ 正味 **約3.3m** なので、**5.0m は12秒では構造的に届かない**。
        // ＝「進捗なし」の判定が、進捗の有無ではなく **ほぼ必ず成立する条件**になっている。
        // 諦めた後は 8秒の抑止に入り、そこは実車速 0.00m/s の死に時間
        // （[[giveup_cooldown_is_dead_time]]）。動けている脱出を切ってそこへ落としている。
        // ⚠️ 既定は 5.0（従来どおり）。下げると「本当に詰まっている 0.5m 未満」だけが
        //    諦めの対象になり、動けている脱出は 18秒の無条件上限まで続く。
        const double giveup_m =
          get_blackboard_double(config().blackboard, "param_escape_giveup_progress_m",
                                kEscapeGiveUpM);
        const bool hard_cap = engaged_elapsed_ >= kEscapeHardCapSec;
        if ((engaged_elapsed_ >= kEscapeGiveUpSec && moved < giveup_m) || hard_cap) {
          // 同じ場所で諦めを繰り返すほど抑止を延ばす（race80 は8秒抑止では足りず
          // 15回の諦めを繰り返して390秒張り付いた）。上限は kMaxGiveUpSuppressSec。
          static rclcpp::Clock giveup_clock(RCL_STEADY_TIME);
          const double now_s_gu = giveup_clock.now().seconds();
          if (now_s_gu - last_giveup_s_ < kGiveUpChainSec) {
            giveup_suppress_s_ = std::min(giveup_suppress_s_ * 1.8, kMaxGiveUpSuppressSec);
          } else {
            giveup_suppress_s_ = kEscapeGiveUpSuppressSec;
          }
          // 【向きの階段の連鎖カウンタ・2026-08-19】正味2.0m以上動けた諦めは
          // 「別の場所へ進んだ」とみなし 0 へ（＝弧長+2.0mリセットの実装）。
          // 連鎖（kGiveUpChainSec 以内の再諦め）なら +1、途切れたら 1 から。
          if (moved >= 2.0) {
            escape_giveup_chain_ = 0.0;
          } else if (now_s_gu - last_giveup_s_ < kGiveUpChainSec) {
            escape_giveup_chain_ += 1.0;
          } else {
            escape_giveup_chain_ = 1.0;
          }
          config().blackboard->set("escape_giveup_chain", escape_giveup_chain_);
          last_giveup_s_ = now_s_gu;
          RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                      "🏳️ 脱出を諦める(%s): %.0f秒かけて正味 %.2fm しか動けていない"
                      "（上限%.0f秒/%.1fm、無条件上限%.0f秒）。通常走行へ返し、%.0f秒は再発動しない",
                      hard_cap ? "上限" : "進捗なし",
                      engaged_elapsed_, moved, kEscapeGiveUpSec, giveup_m,
                      kEscapeHardCapSec, giveup_suppress_s_);
          engaged_ = false;
          engaged_elapsed_ = 0.0;
          has_engage_pos_ = false;
          low_speed_elapsed_ = 0.0;
          wrong_way_elapsed_ = 0.0;
          blocked_elapsed_ = 0.0;
          suppress_remaining_ = giveup_suppress_s_;
          suppress_from_front_ = false;   // 前方車とは無関係な抑止。早期解除しない
          suppress_clear_elapsed_ = 0.0;
          config().blackboard->set("stuck_active", false);
          return BT::NodeStatus::FAILURE;
        }
      }
    }
    // 【符号付きで見る】ここで絶対値の ego_speed を使うと、脱出のための後退そのものが
    // 解除条件を満たしてしまい、後退が始まった瞬間に脱出が打ち切られる（実測で毎回
    // 0.7m しか下がれず、同じ壁に20秒張り付いた）。前進で回復したときだけ解除する。
    // 【横位置を解除条件に足すのは実測で差し戻した・2026-08-01】
    //   解除に |ego_lateral_from_base| < 1.5m を要求し、3秒でタイムアウトさせる版を
    //   16km/h で3本測ると 12/15/5件（中央値12・幅10）。基準は 5/6/7（中央値6・幅2）で
    //   *悪化*。スタック脱出 tick も 39-64 -> 88-126 に増えた。
    //   ログ上「脱出を解除」は2-3回しか出ず、大半がタイムアウト解除だった。つまり
    //   **脱出動作そのものが線へ戻せていない**（前進フェーズの直接操舵
    //   kHeadingRecoverGain*e_psi - reverse_steer_gain*ego_lat が効いていない）。
    //   「脱出後に戻れない」のではなく「脱出中に戻せない」が正しい問題設定。
    //   解除を遅らせると速度上限10km/hの脱出動作に長く縛られるぶん悪化する。
    //   直すなら解除条件ではなく EscapeStuckAction の前進フェーズの操舵則。
    // 【前方に車が居るだけなら脱出を打ち切る・2026-08-03 本番実測で追加】
    // 解除条件は「前進速度が出たか」だけを見ていた。混戦では前に車が居るので
    // 前進速度が出ず、**この条件を構造的に満たせない**。脱出が終わらないまま
    // 切り返しを繰り返し、そのたびに周囲との関係が変わってまた詰まる。
    // 実測(autoware(22).log): 後退715回、1周目に239.8秒を空費して3周で敗北。
    // 勝ったレース(21)は後退19回。同じバイナリで、混戦かどうかだけが違う。
    //
    // 前に車が居るなら、そこを掘っても進めない。脱出ではなく待つのが正しい。
    // ⚠️ 前方車が居るまま本当に壁へ刺さる場合もあるので、抑止は有限時間で切れる
    // （下の suppress_remaining_）。抑止が切れれば通常どおり脱出できる。
    {
      bool fv_valid = false;
      double fv_gap = std::numeric_limits<double>::max();
      double fv_lat = 0.0;
      config().blackboard->get("front_vehicle_valid", fv_valid);
      config().blackboard->get("front_vehicle_gap", fv_gap);
      config().blackboard->get("front_vehicle_lateral", fv_lat);
      // 【避けて通れるなら打ち切らない・2026-08-04 実測で追加】
      // 下の打ち切りは「前に車が居るなら掘っても進めないので待つ」という判断だが、
      // 待つのが正しいのは *避ける余地が無い* ときだけ。ブロックハーネスで打ち切りが
      // 出た41件を占有格子で測ったところ、**全件で車体の左右に7.8m前後の空きがあり、
      // |e_psi| が90度を超えた例は0件**（中央62.2度）だった。一度も箱詰めになって
      // おらず、毎回よけて通れる幾何だった。相手が動き出さない場合、待つ判断は
      // そのまま敗北になる（ハーネスでは3試行とも未突破）。
      //
      // free_space_* は mpc_controller が占有格子（他車を焼き込み済み）から車体基準で
      // 測って配る値。相手の居る側は自動的に狭くなるので、広い側の余地だけを見る。
      // escape_blocked_min_room <= 0 なら従来どおり（挙動不変）。
      double room_side = -1.0;
      {
        const double fs_l = get_blackboard_double(config().blackboard, "free_space_left", -1.0);
        const double fs_r = get_blackboard_double(config().blackboard, "free_space_right", -1.0);
        if (fs_l >= 0.0 && fs_r >= 0.0) { room_side = std::max(fs_l, fs_r); }
      }
      const double need_room =
        get_blackboard_double(config().blackboard, "param_escape_blocked_min_room", 0.0);
      const bool can_go_around = (need_room > 0.0) && (room_side >= need_room);

      // 【止まっている車を理由に待ってはいけない・2026-08-06 本番敗北で追加】
      // 打ち切りの根拠は「前の車が居るならそこを掘っても進めない、待てばどく」
      // だったが、**どくかどうかを確かめていなかった**。相手も止まっていれば
      // 待っても永遠にどかない。
      // 実測(autoware(29).log, 20時提出版で敗北): 打ち切り14回、そのうち前方車距離が
      // 0.91m×3回・1.82m×3回・2.85m×2回と**完全に同じ値**＝相手も自分も固まっていた。
      // s=74m(T2)で 100秒 と 142秒 その場に留まり、合計242秒を空費。その間に
      // d3は231m、d2は666m走っており、詰まっていたのはこちらだけだった。
      // 後退は129回指令したが完了16回・中央値0.54mで、3m下がりきった回は0。
      // 相手が動いているなら待つ、止まっているなら掘る。
      // ⚠️ グリッドは除外する。号砲まで全車が止まっているので、ここを素通しすると
      // 「前の車が動いていない」が必ず成立し、**発進直後に後退**する（2026-08-02 に
      // 直したのと同じ失敗）。並んでいるだけの停止は詰まりではない。
      // ⚠️ ここで in_start_window を使ってはいけない。あの窓は *走行距離* 60m で
      // 閉じるので、序盤で詰まると閉じない。実測(autoware(29).log)では窓が閉じたのは
      // t=355秒で、142秒と100秒の停止は走行 44.7m / 38.0m と両方とも窓の中だった。
      // つまり窓で条件を切ると、**この修正が要る場面でだけ無効**になる。
      bool moving_started = false;
      config().blackboard->get("race_moving_started", moving_started);
      const double fv_still =
        get_blackboard_double(config().blackboard, "front_vehicle_still_sec", 0.0);
      const bool front_is_stuck_too = (fv_still >= kFrontStillNoWaitSec) && moving_started;

      if (fv_valid && fv_gap >= 0.0 && fv_gap <= kBlockedAheadM &&
          std::abs(fv_lat) <= kBlockedLateralM && !can_go_around && !front_is_stuck_too)
      {
        RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                    "🛑 前方 %.2fm に車が居るので脱出を打ち切る（掘っても進めない）。"
                    "%.0f秒は再発動しない", fv_gap, kEscapeSuppressSec);
        engaged_ = false;
        low_speed_elapsed_ = 0.0;
        wrong_way_elapsed_ = 0.0;
        blocked_elapsed_ = 0.0;
        suppress_remaining_ = kEscapeSuppressSec;
        suppress_from_front_ = true;    // 原因が居なくなったら上の分岐で早期解除する
        suppress_clear_elapsed_ = 0.0;
        config().blackboard->set("stuck_active", false);
        return BT::NodeStatus::FAILURE;
      }
      if (fv_valid && fv_gap >= 0.0 && fv_gap <= kBlockedAheadM &&
          std::abs(fv_lat) <= kBlockedLateralM && front_is_stuck_too)
      {
        static rclcpp::Clock stuck_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), stuck_clock, 2000,
                    "⛏️ 前方 %.2fm の車も %.1f秒 動いていない。待っても どかないので脱出する",
                    fv_gap, fv_still);
      } else if (fv_valid && fv_gap >= 0.0 && fv_gap <= kBlockedAheadM &&
          std::abs(fv_lat) <= kBlockedLateralM && can_go_around)
      {
        static rclcpp::Clock around_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), around_clock, 2000,
                    "↔️ 前方 %.2fm に車が居るが %s に %.2fm 空いているので避けて通る",
                    fv_gap,
                    (get_blackboard_double(config().blackboard, "free_space_left", -1.0) >=
                     get_blackboard_double(config().blackboard, "free_space_right", -1.0)) ? "左" : "右",
                    room_side);
      }
    }
    // 【解除は「一瞬動いた」ではなく「本当に抜けた」で判定する・2026-08-08 実測で修正】
    // 旧: ego_speed_signed が1tickでも release を超えたら即解除。
    // 脱出の前進フェーズでは必ず一瞬これを超えるので、**線から外れて壁の脇に居る
    // ままでも「抜けた」と判定して通常走行へ戻していた**。当然また刺さる。
    // 実測(リプレイ run 20260808-064756): スタック検知17回、解除らしきログ19回、
    // 連続する検知の間隔は中央値 11.1秒（最小1.0秒、10秒以内の再発3回）。
    // 同じ場所で「脱出→抜けたつもり→また刺さる」を延々と繰り返している。
    //
    // 抜けた条件を2つにする:
    //   (1) release を超える前進が kReleaseHoldSec 続いていること（一瞬を弾く）
    //   (2) 発動地点から正味 kReleaseProgressM 動いていること（その場での揺れを弾く）
    // (2) の engage_x_/engage_y_ は既に「諦め」判定のために記録してある値をそのまま使う。
    //
    // ⚠️【(2) を「コース方向への進捗」に変えるのは失敗済み・2026-08-10 race71 で実測】
    // (2) は向きを持たない直線距離なので、脱出の後退(4秒で約5m)だけで必ず 3.0m を
    // 通過してしまう。実測(race70)では脱出6回すべてがコース上で **後退した状態**
    // (-3.07〜-7.79m) で「脱出完了」を宣言していた。そこで `103ad78` で
    // 変位をコース方向へ射影して正味進捗にしたところ、**大退行した**:
    //
    //     指標          race70(この版)  race71(コース方向へ)
    //     周回          5.96周          2.69周
    //     v<0.5         12.2%           47.8%
    //     最長停滞      41.1秒          108.4秒
    //     スタック検知  10回            16回
    //     脱出完了      6回             **2回**
    //     検知→完了     中央20.2秒      中央66.7秒 / 最大131.9秒
    //
    // 理由は閾値ではなく **基準点**。engage 基準だと、後退で -5m まで下げた分を
    // 取り返してから更に +3m 前進しないと解除されない。脱出は前進/後退を交互に
    // やるので net はいつまでも負のまま。実測(race71 t=154〜252、98秒間)の
    // 発動地点からの進捗は **-3.43m 〜 +0.91m を往復するだけで +3.0m に一度も
    // 届かなかった**。したがって kReleaseProgressM を 3.0->1.5 に下げても解決しない
    // （このトレースは +0.91m が上限）。
    //
    // 【採用した形・2026-08-10】基準点を「エピソード中で最も後退した地点」にする:
    //   進捗 = コース方向の正味変位 - そのエピソードでの最小値(min_progress_)
    // 後退している間は min_progress_ も一緒に下がるので進捗は増えず、後退だけでは
    // 解除できない（直線距離版の欠陥を塞ぐ）。一方 engage 基準と違い、後退した分を
    // 取り返す義務が無いので「いつまでも解除されない」退行にもならない。
    // その場での揺れ(±0.3m)では閾値に届かないので、元の意図も保たれる。
    // 上の race71 のトレースなら -3.43m から +0.91m へ戻った時点で 4.34m となり解除。
    constexpr double kReleaseHoldSec = 0.6;
    // 【解除に要る前進量をパラメータ化・2026-08-20】既定 3.0 ＝ 挙動不変。
    // 3.0 のままだと **後退した分を全部走り直してから更に進む**まで解除されない。
    // 脱出中は速度が escape_speed(10km/h) に制限されるので走り直しが遅く、
    // 前進相(2.5秒)の中で 3.0m に届かず後退へ戻る＝「1回で足りるのに2回バックする」。
    // 実測（autoware(5)(7)(8)(9)(10)(11)、脱出21エピソード）:
    //   スタック検知→実車速5m/s回復 の損失は「うまくいった」回でも **111-141m**
    //   （経過17.6-29.1秒に対しコース上の進行は9.7-16.7mしかない。6.9m/s基準）。
    //   病的な回（後退8-10回）は 277-895m。
    // 閾値だけを下げたときに解除がどれだけ早まるかを全21件で再現した結果:
    //   3.0m(現行) 13.7/14.1/13.7/13.8/13.9秒 → 1.0m 5.5/5.5/5.4/5.4/5.5秒
    //   短縮合計 **117秒/21件**（1.5m なら66秒、2.0m なら29秒）。1走行あたり約20秒。
    // ⚠️ 基準点は触らない。engage 基準は解除不能、直線距離基準は後退だけで成立して
    //    しまう（上の 2026-08-10 のコメント）。ここで変えるのは**閾値だけ**。
    // ⚠️ この見積りは「解除条件を最初に満たす時刻」であって、**解除後に再スタック
    //    しないことは示していない**（[[t8_is_the_escape_relock_loop]]）。
    //    ただし当時の欠陥は直線距離基準で、今は「最後退地点からのコース方向の前進
    //    ＋0.60m/s が0.6秒継続＋ずれ角<0.8rad」なので、1.0m でも実際に前へ走っている
    //    ことは担保される。再スタックの有無は走行で見ること。
    const double kReleaseProgressM =
      get_blackboard_double(config().blackboard, "param_escape_release_progress_m", 3.0);
    double moved_from_engage = 0.0;
    {
      nav_msgs::msg::Odometry::SharedPtr odom;
      config().blackboard->get("current_odom", odom);
      if (odom != nullptr && has_engage_pos_) {
        const double dx = odom->pose.pose.position.x - engage_x_;
        const double dy = odom->pose.pose.position.y - engage_y_;
        const auto & q = odom->pose.pose.orientation;
        const double ego_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        const double course_yaw =
          ego_yaw + get_blackboard_double(config().blackboard, "ego_heading_error", 0.0);
        const double progress = dx * std::cos(course_yaw) + dy * std::sin(course_yaw);
        min_progress_ = std::min(min_progress_, progress);
        moved_from_engage = progress - min_progress_;
      }
    }
    const bool moving_out = (ego_speed_signed > release_speed_threshold) && (heading_err < 0.8);
    if (moving_out && is_new_tree_tick) {
      release_elapsed_ += dt;
    } else if (!moving_out) {
      release_elapsed_ = 0.0;
    }
    if (moving_out && release_elapsed_ >= kReleaseHoldSec &&
        moved_from_engage >= kReleaseProgressM)
    {
      RCLCPP_INFO(rclcpp::get_logger("bt_navigator"),
                  "✅ 脱出完了（前進%.2fm/s が%.1f秒継続、最後退地点から%.2fm）",
                  ego_speed_signed, release_elapsed_, moved_from_engage);
      engaged_ = false;
      low_speed_elapsed_ = 0.0;
      wrong_way_elapsed_ = 0.0;
      release_elapsed_ = 0.0;
      engaged_elapsed_ = 0.0;
      has_engage_pos_ = false;
    } else {
      static rclcpp::Clock continue_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                           continue_clock, 500,
                           "🧱 スタック脱出を継続中（前後速度=%.2fm/s / release=%.2fm/s, "
                           "継続%.1f/%.1fs, 移動%.2f/%.1fm）",
                           ego_speed_signed, release_speed_threshold,
                           release_elapsed_, kReleaseHoldSec,
                           moved_from_engage, kReleaseProgressM);
    }
  } else if (ego_speed < stuck_speed_threshold) {
    // 【前方車に詰まっているだけなら後退しない・2026-08-02 実測で追加】
    // スタック検知は「壁に楔のように刺さった」ことを見たいが、速度だけでは
    // 「前の車が止まっているので自分も止まっている」と区別できない。
    // 実測: スタート隊列(全車1-4m間隔)で車間追従が v_cmd=0 を出し、1.5秒後に
    // ここが発火して**発進直後に後退**していた。
    // ⚠️ 同じガードを独立ノード(stuck_recovery.py)には入れていたのに、
    // 提出構成で動いているこちらへ移植し忘れていた。**同じ決定が2箇所にある**。
    // ただし前方車が居るまま本当に刺さる場合もあるので、無限には待たない
    // （kBlockedPatienceSec を超えたら通常どおり検知する）。
    //
    // 【gap==0 でガードが外れる穴・2026-08-08 race44 で実測】
    // 条件が fv_gap > 0.0 だったため、**相手が密着して gap がちょうど 0.00 に
    // なった瞬間にこのガードが無効になっていた**。0.1〜6m 先の相手からは守るのに、
    // 真正面で接している一番きわどい場面で守らない。race44 のスタック検知10回のうち
    // 2回がこれで、どちらも「自分で緊急停止 → その停止時間をスタックとして計上 →
    // 後退」だった（t=46.5 は ego_speed=0.05m/s が **6.1秒** 継続と報告している。
    // 閾値は1.5秒なので、緊急停止で自分が止めていた時間をまるごと数えている）。
    // gap は max(0, s_rel) なので負にはならず、>= 0.0 で「前方に居る」を素直に表す。
    bool fv_valid = false;
    double fv_gap = std::numeric_limits<double>::max();
    double fv_lat = 0.0;
    config().blackboard->get("front_vehicle_valid", fv_valid);
    config().blackboard->get("front_vehicle_gap", fv_gap);
    config().blackboard->get("front_vehicle_lateral", fv_lat);
    // 【自分が意図して止めている間はスタックではない・2026-08-08】
    // 緊急停止は「接触を避けるために自分で0を指令している」状態で、動けないことは
    // 異常ではなく設計どおり。その時間を刺さった時間として数えると、緊急停止の
    // 終わりに必ず後退が出る。前方車ガードと同じ我慢時間の予算に載せて、
    // 本当に抜け出せないときだけ従来どおり検知する。
    // ⚠️ 読むのは emergency_stop_active **_prev**。このノードは同じツリーtickの中で
    // EmergencyStopAction より先に tick されるので、_prev でない方はこの時点で
    // 必ず false に戻っている（bt_navigator_node.cpp の該当箇所を参照）。
    bool emergency_stop_active = false;
    config().blackboard->get("emergency_stop_active_prev", emergency_stop_active);
    const bool blocked_by_rival =
      (fv_valid && fv_gap >= 0.0 && fv_gap <= kBlockedAheadM &&
       std::abs(fv_lat) <= kBlockedLateralM) ||
      emergency_stop_active;
    // 【我慢時間は速度で切る。gap で切ってはいけない・2026-08-08 実測で修正】
    // 以前は blocked_by_rival が一瞬でも切れると blocked_elapsed_ を 0 に戻していた。
    // 前走車は 6m の窓(kBlockedAheadM)を出入りするので、**猶予が永久に切れないまま
    // ガードがスタック計時をゼロに戻し続ける**飢餓ループになる。
    // 実測: race53 で 🚧 が 120回発火し、blocked_elapsed_ は最大 4.4秒・
    // 5.0秒に到達した割合 0%。一方で最長停止は 19.3秒(42回)まで伸びていた
    // （race51 は 🚧 68回 / 最長 10.0秒(18回)）。
    // ここは「低速のまま抜け出せない時間」を測りたいので、低速が続く間は保持する。
    // 低速を脱したときだけ 0 に戻す（そのときは本当に詰まっていない）。
    // このブロック自体が ego_speed < stuck_speed_threshold の分岐内なので、
    // 低速を脱したときのリセットは下の else 節（low_speed_elapsed_ と同じ場所）が担う。
    if (is_new_tree_tick && blocked_by_rival) {
      blocked_elapsed_ += dt;
    }
    if (blocked_by_rival && blocked_elapsed_ < kBlockedPatienceSec) {
      static rclcpp::Clock blocked_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), blocked_clock, 2000,
                           "🚧 %s のため停止中（スタックとは判定しない, %.1fs/%.1fs）",
                           emergency_stop_active ? "自分で緊急停止中" : "前方に車が居る",
                           blocked_elapsed_, kBlockedPatienceSec);
      // 【ゼロに戻さない・2026-08-08】ここで low_speed_elapsed_ = 0 にしていたため、
      // 猶予が切れた瞬間から更に stuck_duration ぶん数え直すことになり、検知が
      // 二重に遅れていた。ガードの役目は「まだ検知しない」であって「忘れる」では
      // ないので、抑止だけにして計時は進めたままにする。
      config().blackboard->set("stuck_active", false);
      return BT::NodeStatus::FAILURE;
    }
    if (is_new_tree_tick) {
      low_speed_elapsed_ += dt;
    }
    if (low_speed_elapsed_ >= stuck_duration) {
      engaged_ = true;
      engaged_elapsed_ = 0.0;
      has_engage_pos_ = false;
      // 新しいスタック episode の開始を通し番号で知らせる。EscapeManeuverAction は
      // これを見て「後退フェーズをやり直すべき新しい episode か」を判定する
      // （applied_offset の値では、後退中は0のままなので区別できない）。
      uint64_t episode = 0;
      config().blackboard->get("stuck_episode", episode);
      config().blackboard->set("stuck_episode", episode + 1);
      static rclcpp::Clock imminent_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                           imminent_clock, 500,
                           "🧱 スタックを検知（ego_speed=%.2fm/s が %.1fs 継続）。脱出動作を開始します。",
                           ego_speed, low_speed_elapsed_);
    }
  } else {
    low_speed_elapsed_ = 0.0;
    blocked_elapsed_ = 0.0;
  }

  // このノードは MainTree のゲートとして毎tick評価されるので、ここが「スタックしているか」の
  // 唯一の情報源になる。BtNavigatorNode がブースト許可の判断に使うため公開する。
  config().blackboard->set("stuck_active", engaged_);
  return engaged_ ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

// =====================================================================
// IsPathBlocked（前方に密集した複数台＝封鎖がいるかの判定）
// =====================================================================
IsPathBlocked::IsPathBlocked(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

BT::NodeStatus IsPathBlocked::tick()
{
  bool blocked = false;
  config().blackboard->get("path_blocked", blocked);

  if (blocked) {
    static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                         throttle_clock, 500,
                         "🚧 前方封鎖を検知（複数台が密集）。追い越しを試みず緊急停止します。");
    return BT::NodeStatus::SUCCESS;
  }
  return BT::NodeStatus::FAILURE;
}


// =====================================================================
// IsOvertakeViable（追い越しが成立しうる場面かのゲート）
// =====================================================================
IsOvertakeViable::IsOvertakeViable(const std::string & name, const BT::NodeConfig & config)
  : BT::ConditionNode(name, config) {}

BT::NodeStatus IsOvertakeViable::tick()
{
  bool viable = false;
  config().blackboard->get("overtake_viable", viable);
  return viable ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
}

} // namespace bt_navigator
