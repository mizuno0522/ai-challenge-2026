#include "bt_navigator/bt_nodes/action_nodes.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include "rclcpp/rclcpp.hpp"

namespace bt_navigator
{

// =====================================================================
// 共有ヘルパー（追い越し／巡航／緊急停止で横オフセット処理を一元化）
//
// 設計の要点:
//   横オフセット量 applied_offset を Blackboard の「永続状態」として持つ。
//   各アクションは自分の目標値（追い越し=offset_d / 巡航=0）に向けて
//   applied_offset を毎tickレート制限で近づけるだけ。これにより
//     ・追い越し発動時のせり出し
//     ・追い越し後のレーン復帰
//     ・緊急停止との遷移
//   がすべて時間的に連続になり、横方向のリファレンス不連続（急ステア）を防ぐ。
//   ※MPC側の障害物回避(use_obstacle_avoidance)はOFF運用のため、この横オフセットが
//     唯一の回避手段。連続性の担保は安全上クリティカル。
// =====================================================================
namespace
{

using Trajectory = autoware_auto_planning_msgs::msg::Trajectory;

// current を target へ最大 max_delta だけ近づける（レート制限）
double rate_limit(double current, double target, double max_delta)
{
  const double diff = target - current;
  if (std::abs(diff) <= max_delta) return target;
  return current + (diff > 0.0 ? max_delta : -max_delta);
}

// 脱出時に「向きのズレ」を舵へ変換するゲイン[rad/rad]。1.0 なら 26度ズレていれば
// reverse_steer_max(0.45rad=26度)に飽和する。逆向き(180度)からの復帰では常に飽和し、
// 後退と前進の繰り返しがそのまま切り返しになる。
constexpr double kHeadingRecoverGain = 1.0;

// 1回の追い越しに許す最大時間[s]。これを超えたら打ち切って車間追従へ落とす。
// 寄り切りに要るのは maneuver_length(30m) を速度で割った時間で、8m/s なら約4秒。
// 15秒かけて抜けていないなら、その追い越しは成立していない。
constexpr double kMaxOvertakeSec = 15.0;
// 車間追従の車頭時間[s]と、速度に依らない絶対下限[m]。
// 停止時に 4m の車間を要求するとスタートで発進できない（グリッドは 1-4m 間隔）。
constexpr double kFollowHeadwaySec = 0.8;
constexpr double kAbsMinGapM = 1.0;
// 打ち切った後、再び着手を許すまでの時間[s]。この間は FollowLayer が
// 相手のリアに車間を保って追従する（＝諦めて後ろにつく）。
constexpr double kGiveupCooldownSec = 5.0;
// 打ち切り由来の見送りを「停止中だから」で早期解除してよくなるまでに、
// 打ち切った地点から動くべき距離[m]の既定値。ほぼ車体長ぶん。
// 動いていなければ幾何は同じなので、やり直しても同じ15秒を捨てるだけ。
// 実測（race34/35 の打ち切り20回）では早期解除までの移動は1m未満だった。
// racing.yaml の overtake_retry_move_m で上書きでき、0 で従来動作に戻る。
constexpr double kRetryMoveMDefault = 3.0;
// 後退フェーズの上限[s]。AWSIM の後退は 1.39m/s で頭打ちなので、4.0s ≒ 5.6m。
// これ以上下がると後方の車や壁に当たる危険が上回る。
constexpr double kMaxReverseSec = 4.0;
// AWSIM が後退に課す速度上限[m/s]（実測値）。ログの距離換算に使う。
constexpr double kAwsimReverseSpeedCap = 1.39;
// 脱出の失敗を引き継ぐ時間[s]。これ以内に再発したら「前回の続き」とみなす。
// 脱出の失敗を引き継ぐ時間[s]。検知間隔より確実に長く取る（短いと強化が発動しない）。
constexpr double kEscalationMemorySec = 60.0;
// 【参照線へ繋ぐ経路】この横ずれ[m]を超えたら、いまの姿勢から線へ繋ぐ経路を出す。
// 車体半径0.906m を超えて外れていれば、線の上を追えと言っても無理がある。
constexpr double kReturnPathLatThreshold = 1.0;
// 繋ぐ距離は横ずれに比例（急に戻すと曲率が立ち、MPC が追えない）。
constexpr double kReturnPathLenPerM = 6.0;
constexpr double kReturnPathMinLen = 6.0;
constexpr double kReturnPathMaxLen = 20.0;
// 回避経路を各点で成形するときの壁マージン[m]。
// 車体半幅 0.725m + 追従誤差ぶん。corridor_margin(0.8) では足りない。
constexpr double kShapingWallMarginM = 1.15;
// 脱出の型の数。同じ操作の繰り返しでは抜けられないので、失敗のたびに型を変える。
constexpr int kEscapePatternCount = 5;

// 脱出の型。同じ場所で失敗を重ねるたびに切り替える。
//   0 通常   : 中心線へ戻す向きに切って下がる（従来の挙動）
//   1 逆向き : 舵を反転。後退後の車首が逆を向くので別の抜け道になる
//   2 直進   : 舵を当てずにまっすぐ下がる。左右どちらも壁のときはこれしか抜けない
//   3 深く   : 逆向き＋長く下がる
//   4 最大   : 直進で目一杯下がる（最後の手段）
struct EscapePattern { double steer_scale; double length_scale; };
constexpr EscapePattern kEscapePatterns[kEscapePatternCount] = {
  { 1.0, 1.0}, {-1.0, 1.3}, {0.0, 1.6}, {-1.0, 2.0}, {0.0, 2.5},
};
inline const char * escape_pattern_name(int i)
{
  switch (i) {
    case 0: return "通常";
    case 1: return "逆向き";
    case 2: return "直進";
    case 3: return "逆向き深く";
    default: return "直進最大";
  }
}
// 再挑戦のたびに縦方向の長さを 1.5 倍していくが、この倍率で頭打ちにする。
// 伸ばしすぎると着手できる直線区間が無くなって一度も抜けなくなる。
constexpr double kMaxRetryLengthScale = 1.44;
// 見送り期間の終了からこの時間ぶん追い越しを諦めずに済んだら、倍率を1.0へ戻す。
constexpr double kRetryDecaySec = 30.0;
// 「止まっている」とみなす速度[m/s]と、その状態が続いたら打ち切るまでの時間[s]。
// 15秒(kMaxOvertakeSec)を待つと、相手が停止している場面ではその15秒が丸ごと無駄になる。
constexpr double kStallSpeedThreshold = 0.3;
constexpr double kStallGiveupSec = 3.0;

// 1回の後退フェーズで許す最大の回頭量[rad]。Δψ = s*tan(delta)/L なので、
// 舵0.45rad・後退4mだと無制限なら約102度回ってしまい逆走の原因になる。
// 40度あれば壁に対する角度は十分変えられる。
constexpr double kMaxReverseYaw = 0.7;
// 【コース向きに対する絶対的な歯止め・2026-08-06 実測で追加】
// kMaxReverseYaw は *1回の後退フェーズ内* の回頭量しか見ておらず、episode が
// 変わるたびに基準がリセットされる。40度×複数回で車体は逆を向ける。
// これを超えたら、型（逆向きに切る）より向きの復帰を優先する。
constexpr double kHeadingRecoverLimit = 1.05;   // 60度
// 前進フェーズで「進めている」と数えてよい向きのずれの上限[rad]（100度）。
constexpr double kWrongWayHeading = 1.75;

// 【脱出の前進フェーズを経路追従にする・2026-08-04】
// 前進の舵は長らく e_psi と ego_lat の2項ヒューリスティックだった。ブロックハーネスで
// 「避けて通る」を有効にしたところ、停止した前走車を **突破できるようにはなった**が
// 68.6秒かかり、43m走って正味5.6m（正味/走行=0.13）と、避けた後の走り方が下手だった。
// いまの姿勢から回避側へずらした経路へ繋ぐ曲線を作り、その上の注視点を追う。
// escape_use_return_path <= 0 なら従来の2項式のまま（挙動不変）。
constexpr double kEscapeLookaheadM = 3.0;   // 脱出速度10km/h に対する注視距離
constexpr double kEscapeWheelBaseM = 1.087; // AWSIM の vehicle パラメータと同値

// 脱出方向を決めるときに「前方車が居る」とみなす距離[m]と、その車のために
// 空けておく幅[m]（両車の半幅の和 1.45m に少し足したもの）。
// 満オフセットを保持する距離[m]と、その先で0へ戻すまでの距離[m]。
// 参照線を1周のどこでも連続に保つために要る（詳細は build_offset_trajectory）。
// 【後退が「効いた」とみなす実効距離[m]・2026-08-13】これ未満なら reverse_was_blocked_。
// memory/escape_reverse_must_not_fix_heading の実測: 初回の後退が 2m 動けば 16秒で回復、
// 0.5m 以下なら 99-218秒。その中間を取る。
constexpr double kReverseProgressM = 1.0;
constexpr double kOffsetHoldLength = 30.0;
constexpr double kOffsetTaperLength = 20.0;

constexpr double kEscapeRivalRange = 10.0;
constexpr double kEscapeRivalWidth = 1.6;

// 追い越し中、実クリアランスが足りないまま詰めてよい車間の「速度に依らない下限」[m]。
// 実際の限界はこれに停止距離 closing^2/(2*abort_decel) を足したもの（ExecuteOvertakeAction）。
// 車体長(約2m)ぶんは接近速度がゼロでも空けておく必要がある。
//
// 【固定6.0mから変更した理由・2026-07-31】旧値は SafetyLayer の release_gap と同じ
// 6.0m 固定だったが、これは「直線手前のコーナーで相手の直後まで詰める」という
// 追い越しに唯一有効な準備動作を禁止していた。直線長は30-44mしかなく、6m空けたまま
// 直線へ入ると速度差0.84m/sでは詰めるだけで終わる（実測 run 20260731-232249：
// 規則が52回発火し、前走車に張り付いたまま1度も抜けずスタック192tickへ）。
constexpr double kNoCloseGapM = 6.0;

// 壁までこれ以下しか無いなら、追い越しではなく復帰を優先する[m]。
// 車体の外接円半径は 0.906m なので、1.20m は実マージン約0.3m の「もう寄れない」状態。
// この判定は占有格子への実測レイ（ego_room_*）で行う。参照線からの横距離で
// 判定してはいけない（コーナーでは2-3mずれるのが正常）。

// これより遅い車は「レースの相手」ではなく「動く障害物」として扱う[m/s]。
// クラウド予選の3台構成は 自車 + 対戦相手 + 遅いコンピューター車 で、後者は
// 競争相手ではなく進路を塞ぐギミック。実測(run 20260730-213455 の V2X):
//   d3 = 平均 2.18m/s、周回間の速度ばらつき 0.06m/s（毎周まったく同じ走り）
//   d2 = 平均 4.23m/s、ばらつき 1.70m/s（対戦相手なので毎周違う）
// 自車のクリーンなペースは 8-9.5m/s。5.0m/s(18km/h) を境にすると、
// overtake-ab の 22km/h(=6.1m/s) だけが「相手」、16/12/8km/h は「障害物」になり、
// 合否が割れた境界と一致する。

// 反応時間[s]。自車速度に比例した余裕（限界車間の第2項）を作る。
// 制御周期は実測 32-33Hz、MPC の1ステップと合わせて指令が効き始めるまで 0.1-0.2s
// 相当の遅れがある。前走車が自分の都合で減速しても対応できる最低限として 0.3s。

// Blackboardから double を取得（無ければ既定値）
double get_bb_double(const BT::Blackboard::Ptr & bb, const std::string & key, double fallback)
{
  double v = fallback;
  bb->get(key, v);
  return v;
}

// ベース軌道の最至近点インデックス（全区間探索）
size_t nearest_index(const Trajectory & traj, double px, double py)
{
  size_t idx = 0;
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i < traj.points.size(); ++i) {
    const double d = std::hypot(traj.points[i].pose.position.x - px,
                                traj.points[i].pose.position.y - py);
    if (d < best) { best = d; idx = i; }
  }
  return idx;
}

// 自車位置に対する最至近点探索（前回インデックス近傍限定版）。
// 【重要】大きく横オフセットした状態でカーブを進むと、全区間からの素朴な
// ユークリッド最近傍探索は弧長の前後関係を無視して誤ったインデックスへ
// 飛ぶことがある（横に3〜4mずれた自車位置に対し、実際は数十m先/後ろの
// カーブ区間の方が直線距離で近く見えてしまうケース）。これがオフセットの
// 「巻き戻り」の原因になっていた（gate2で2台目以降の駐車カートに接触する
// 症状として実測）。前回の探索結果の近傍だけを探すことで、弧長順序に
// 反した飛躍を防ぐ。ヒントが無い（マニューバ開始直後）場合のみ全区間探索。
size_t nearest_index_windowed(
  const Trajectory & traj, double px, double py,
  bool has_hint, size_t hint, size_t window = 30)
{
  if (!has_hint || traj.points.empty()) {
    return nearest_index(traj, px, py);
  }
  const size_t lo = (hint > window) ? hint - window : 0;
  const size_t hi = std::min(traj.points.size() - 1, hint + window);
  size_t idx = lo;
  double best = std::numeric_limits<double>::max();
  for (size_t i = lo; i <= hi; ++i) {
    const double d = std::hypot(traj.points[i].pose.position.x - px,
                                traj.points[i].pose.position.y - py);
    if (d < best) { best = d; idx = i; }
  }
  return idx;
}

// ベース軌道を、anchor(x,y) を起点に plateau[m] まで滑らかに横スライドさせた軌道を生成する。
//   anchor直近(s_rel=0)では0、maneuver_length先で plateau に到達するコサインブレンド。
//   自車(ego_x,ego_y)より後方の点は変形しない（進んできた軌跡を歪めない）。
//
//   【anchorを毎tick自車位置にすると何が起きるか】
//   自車の"今の位置"を起点に取ると、毎tick「ここでオフセット0、この先で全開」が
//   引き直され続け、自車は常にランプの立ち上がり直後（オフセットほぼ0）を
//   見せられ続ける。前方車に著しく接近するまで実際の横移動がほとんど進まず、
//   最後の数mでようやく曲がろうとして間に合わない（＝検知していないように見える）。
//   マニューバ開始時の自車位置に一度だけ固定したanchorを使うことで、
//   「そこからmaneuver_length走ったら満オフセット、以降は満オフセット維持」という
//   固定されたレーンチェンジ区間になり、自車が前進するにつれて確実にオフセットへ
//   追いつける。
// 【現在の姿勢から参照線へ繋ぐ・2026-08-02 追加】
// 脱出の前進フェーズで「クリアランスはあるのに軌道から外れすぎていて前進できない」
// 状態が実測で繰り返し起きた。空間MPC は弧長パラメータ化なので、横偏差と方位誤差が
// 大きい状態からは目標へ寄る解を作れない（コード内の既存コメントでも自認済み:
// 「脱出動作そのものが線へ戻せていない」）。
// 操舵則をいじるのではなく、**いま居る場所と向きから参照線へ滑らかに繋ぐ経路**を
// 作って渡す。追従器はそれを素直に追うだけでよい。
//
// 5次エルミート（位置と接線を両端で合わせる）で繋ぐ。始点は自車の位置・方位、
// 終点は blend_len だけ先の参照点とその接線。曲率が両端で連続になるので、
// MPC の e_psi が跳ねない。
Trajectory build_return_trajectory(
  const Trajectory & base, double ego_x, double ego_y, double ego_yaw,
  double blend_len, double start_tangent_scale = 1.0)
{
  Trajectory out = base;
  if (out.points.size() < 3 || blend_len <= 1e-3) return out;

  const size_t n = out.points.size();
  const size_t start_idx = nearest_index(out, ego_x, ego_y);

  // blend_len 先の点を終端にする（点間隔は約1m）。
  const size_t span = std::max<size_t>(3, static_cast<size_t>(blend_len));
  const size_t end_idx = (start_idx + span) % n;
  const auto & pe = out.points[end_idx].pose.position;
  const auto & pe_next = out.points[(end_idx + 1) % n].pose.position;
  const double yaw_e = std::atan2(pe_next.y - pe.y, pe_next.x - pe.x);

  // 接線の大きさは区間長に比例させる（小さすぎると角が立ち、大きすぎると膨らむ）。
  const double d = std::hypot(pe.x - ego_x, pe.y - ego_y);
  const double tan_scale = std::max(1.0, d);
  // 【始点接線を縮められるようにする・2026-08-11 race89 の実測で追加】
  // 3次エルミートは始点で接線を一致させるので、**車がいま向いている方向へまず出発する**
  // 経路になる。車が壁を向いたまま放り出された場合、繋ぎ経路そのものが壁へ向かって
  // 出発し、追従器はそれを忠実に追う。実測(race89, 繋ぎ経路の独立発火15回):
  //     |方位誤差|>60度 で繋ぎ始めたのが 4/15回。その3秒後の方位は
  //       -60.8° -> -56.0°（v=-1.22 後退）/ -66.1° -> -62.6°（v=0.00 停止）
  //     ＝ 3秒かけて 4〜5度しか戻らない。方位が小さいケースは全部きれいに復帰している。
  // 始点接線を縮めると曲線は即座に終端方向を向く（＝古い姿勢に引っ張られない）。
  // ⚠️ 高速で使ってはならない。[[offset_kink_bug_20260730]] で「車の下に60度のキンクを
  //    残して e_y の符号が反転」した前科がある。呼び出し側で低速ゲートを掛けること。
  const double t0s = tan_scale * std::clamp(start_tangent_scale, 0.05, 1.0);
  const double t0x = std::cos(ego_yaw) * t0s, t0y = std::sin(ego_yaw) * t0s;
  const double t1x = std::cos(yaw_e) * tan_scale,  t1y = std::sin(yaw_e) * tan_scale;

  for (size_t k = 0; k <= span; ++k) {
    const double u = static_cast<double>(k) / static_cast<double>(span);
    const double u2 = u * u, u3 = u2 * u;
    // 3次エルミート基底（位置と接線を両端で一致させる）
    const double h00 =  2.0 * u3 - 3.0 * u2 + 1.0;
    const double h10 =        u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 =        u3 -       u2;
    auto & p = out.points[(start_idx + k) % n].pose.position;
    p.x = h00 * ego_x + h10 * t0x + h01 * pe.x + h11 * t1x;
    p.y = h00 * ego_y + h10 * t0y + h01 * pe.y + h11 * t1y;
  }
  return out;
}

// 各点のコリドーで回避量を成形する。詳細は shape_offset_by_corridor を参照。
struct CorridorShaping {
  std::shared_ptr<std::vector<CorridorPoint>> pts;   // 参照線と1:1
  double margin = 0.8;      // 壁からの余裕[m]
  double max_slope = 0.25;  // 横方向の傾き上限[m/m]。曲率＝追従可能性を担保する
  // 【速度依存の上乗せ・2026-08-20】低速でだけ壁マージンを増やす分。0.0 で無効。
  double margin_bonus = 0.0;
};

// 【低速時にコーナーの外側へ寄せる・2026-08-06 実測で追加】
//
// なぜ要るか（実測）: 占有格子で壁までの距離を測ると、壁0.9m未満のサンプル1008件の
// うち **1007件が v<2m/s** で、高速では0件だった。速度を出しているときは当たらない。
// 地点も偏っていて T2右(s=63-89) が747件、なかでも s=74〜78 に集中する。
// そこでの自車は参照線から **右へ1.31m**（99%が右）＝右コーナーの内側で、壁まで
// 中央0.63m・最小0.28m。ログ再生（本番の他車をそのまま流した走行）では、この
// 近接の **94%が脱出中ではない通常の低速走行** だった。
// 参照線自体は全周で壁から1.70m以上あり、コリドーも実測の空きと±0.1m以内で正しい。
// s=76 のコリドーは右へ1.83m、安全マージン0.8mを引くと使えるのは約1.03m なので、
// 右へ1.31m出ている時点で **枠の外**。低速でMPCが枠内に保てていない。
//
// ⚠️ 以前 MPC 側で同じ狙いの low_speed_widen を入れて eval 0周・壁ペナルティ596秒に
// した（xr[e_y] に直接バイアスを足す方式で、全コーナーへ一律に効いた）。ここでは
// **通常走行の目標オフセットを動かすだけ** にして、既存のレート制限とコリドークランプを
// 通す。追い越しと脱出の経路には触れない（それらは自分でオフセットを決めている）。
//
// 0 で無効（既定）。挙動を変えるのは low_speed_corner_offset > 0 のときだけ。
// 【スタートダッシュで前の遅い車を右から外す・2026-08-10】
// グリッドは3チームのログで完全に同一（自車 s=31.9 lat-0.11 / d3 が +4.0m 真正面
// lat-0.31 / d2 が +1.0m 右端 lat-3.54）。**自車の真正面には低速の NPC が居る**
// （利用者の目視報告。V2X には載らないので bt_navigator からは原理的に見えない。
//  [[awsim-scenario-and-npc-facts]]）。線上に留まるとこれに追突する:
//     race76 t=8.0 実車速3.56m/s -> t=10 実車速1.39m/s へ落ち、以後10.0秒 1.39m/s
//     その間の指令は 3.75m/s・加速+1.37 のままで、実加速度は 0.125m/s²
//     （接触すると +1.39m/s に10秒固定される。[[cloud-vs-local-race-env-20260730]]）
// t≈9-10 のこの1件は race68/70/71/76 の **全レースで発生**している。
// ラップ1は 91.7秒（上位74 は 49.7秒 / NS-G 51.7秒）で、総合差42秒はここが全部。
//
// 上位2チームは線から右へ出るだけでこれを回避している（lat は左が正）:
//     NS-G  +2s -0.26 -> +4s -0.96 -> +6s -1.53 -> +8s -1.82 で前を抜き +10s に戻す
//           速度は 0.91 -> 5.92m/s と一度も落ちない
//     上位74 +5s -1.43 -> +8s -2.34 で同じ。+12s には 10.4m 前
//
// ⚠️ **「前に車が見えたら寄る」ではいけない。** 当たる相手は NPC で V2X に載らず、
//    front_vehicle_* には現れない。グリッドの配置は毎レース同一で危険も毎回同じ
//    なので、窓の間は **無条件に** 右へ出す。
// ⚠️ 側を「コリドーが広いほう」で選ぶ実装にしていたが、それは結果的に右で正しかった
//    ものの理由が誤り。一度 d2 の横位置(-1.91)と重なるので危険と判断して無効化したが、
//    **その判断は誤り**だった: d2 がその横位置に来る時点で縦は +3.0m 先にあり、
//    接触距離 2.064m の外にある。横だけを見て縦を見ていなかった。側は右に固定する。
// ⚠️ 通常走行の目標オフセットを動かすだけにして、既存のレート制限(1.5m/s)と
//    コリドークランプを必ず通す（low_speed_corner_target と同じ流儀。MPC 側に直接
//    バイアスを足して eval 0周にした前科があるため）。追い越しと脱出には触れない。
// ⚠️ in_start_window は走行距離60mで閉じるが序盤で詰まると閉じない
//    （bt_navigator_node.cpp の警告）。start_distance_m で更に短く切る。
// 0 で無効。
double start_dash_target(const BT::Blackboard::Ptr & bb)
{
  const double amp = get_bb_double(bb, "param_start_dash_offset_m", 0.0);
  if (amp <= 1e-3) { return 0.0; }
  bool in_start = false;
  bb->get("in_start_window", in_start);
  if (!in_start) { return 0.0; }
  const double end_m = get_bb_double(bb, "param_start_dash_end_m", 30.0);
  if (get_bb_double(bb, "start_distance_m", 0.0) > end_m) { return 0.0; }
  // 【番手で分ける・2026-08-10】前に誰も居ない（P1）なら避ける相手が居ないので
  // 線のまま出るのが速い。0 は未確定（グリッドで他車を一度も見ていない）なので
  // 従来どおり寄らない。実測ではこちらは毎回 P3（前方に2台）。
  const int grid = static_cast<int>(get_bb_double(bb, "grid_position", 0.0) + 0.5);
  const int min_grid = static_cast<int>(get_bb_double(bb, "param_start_dash_min_grid", 2.0) + 0.5);
  if (grid < min_grid) { return 0.0; }
  // 【ゲートは外す・2026-08-10 race80 で確定】
  // 「前が塞がっているか」をレイで見る方式は成立しない。クラウドの診断ログでも
  // グリッドで **前方レイ=8.00m（最大＝空き）** を返し続け、真正面の NPC を一度も
  // 捉えなかった（同時に V2X は gap=1.04m を報告している）。3本の扇にすると今度は
  // 斜めのレイが壁を拾って空いている場面でも誤判定する。
  // グリッドの配置は毎レース同一で、前に車が居ることは番手(grid_position)で分かる。
  // 窓は走行30mで閉じるので、ここは番手と距離だけで決める。
  // 根拠（両チームとも発進4-8秒で 2.0-2.5m まで出し、速度は一度も落ちない。lat 左が正）:
  //     相手(79) +2s -1.03(2.47m/s) -> +4s **-2.54**(3.14) -> +8s -2.11(5.08)
  //     上位(74) +4s -0.63(3.86)    -> +6s **-1.98**(4.37) -> +8s **-2.34**(4.59)
  //     こちら   +4s -0.59(3.95)    -> +6s -0.55(**0.74**) ＝ ここで失速して追突
  // 右が負。side は +1 で左、-1 で右。既定は右（グリッド直後の直線 s=26-63 は
  // 右3.50m/左1.75m で、上位2チームが出ているのも右）。
  const double side = get_bb_double(bb, "param_start_dash_side", -1.0);
  return (side >= 0.0 ? 1.0 : -1.0) * amp;
}

// 【③ 寄せ先に真横の相手が居るあいだは寄せを育てない・2026-08-24】
//
// `start_dash_target` は側と振幅の**定数を返すだけ**で他車を一切入力に取らない。
// 上の註釈は「d2 がその横位置に来る時点で縦は +3.0m 先で接触距離 2.064m の外」と
// 書いているが、**13走行の実測がこれを反証する**（ピアの解析・run50-55 + 過去7本）:
//     t=5..16s の d2 最接近が接触域(<2.064m)に入った走行 **9/13**（1.27-1.94m）
//     最接近時の縦gap **0.55-0.69m ＝ 真横**、横差 1.63-1.72m
// グリッドは毎回同一（自車 lat-0.12 / d3 +4.01m 真正面 / d2 +1.04m 右 lat-3.54）で、
// **自車が -2.30m へ動くあいだに d2 自身が -3.54 → -2.37 と左へ寄ってくる**
// （相手がラインへ合流する）。相手が動くので、固定の幾何では守れない。
// run51/52/55 はこれで s≈40 に 10.0秒の罰速度（1.39ピンの37%が s=20-40 帯）。
//
// 処置は「**側も振幅も変えず、育てる速度だけ止める**」: 寄せ先の側の箱
// （|縦| と |横| が hold_box[m] 以内）に V2X 車が居るあいだ applied_offset を**据え置き**、
// 外れたら通常のレート制限で満額まで伸ばす。
// ⚠️ 0 へ戻すのではない（戻すと相手の居ない側の壁へ振れる）。**いまの値を保つ**。
// ⚠️ ここは「寄せを殺す」方向に働きうる。合格条件は**機構量2つの同時達成**で見ること:
//    ①t=5..16s の d2 最接近 > 2.2m ②発進窓の横位置ピーク |>=1.8m|（改修前は 6/6 で 1.93-4.19m）。
//    ①だけ改善して②が潰れていたら、それは寄せを殺しただけ
//    （[[overlap_hold_holds_a_zero_target]] と同じ「無処置で合格」型）。
// ⚠️ NPC は V2X に載らないので**この判定には現れない**。だから側と振幅は触らない
//    （真正面の NPC を外すという本来の目的は無条件の寄せが担う）。
bool start_dash_side_blocked(const BT::Blackboard::Ptr & bb, double sd)
{
  bool left = false, right = false;
  bb->get("start_dash_block_left", left);
  bb->get("start_dash_block_right", right);
  return sd >= 0.0 ? left : right;
}

bool start_dash_side_held(const BT::Blackboard::Ptr & bb, double sd)
{
  // 箱の判定そのものは常時走っている（node 側・計測）。ここで param を見るのは
  // **指令を変えるか**の一点だけ。0 の腕でも下の影計測の行は出るので、被覆率が取れる。
  if (get_bb_double(bb, "param_start_dash_hold_box_m", 0.0) <= 1e-3) { return false; }
  return start_dash_side_blocked(bb, sd);
}

double low_speed_corner_target(
  const BT::Blackboard::Ptr & bb, const Trajectory & traj,
  double ego_x, double ego_y, double ego_speed)
{
  const double amp = get_bb_double(bb, "param_low_speed_corner_offset", 0.0);
  if (amp <= 1e-3 || traj.points.size() < 12) { return 0.0; }
  const double vmax = get_bb_double(bb, "param_low_speed_corner_vmax", 3.0);
  if (ego_speed >= vmax) { return 0.0; }

  // 先読み区間の符号つき曲率で「どちらが内側か」を決める。CSVの kappa 列は絶対値
  // なので使えない（2026-08-04 に判明）。ここは軌道の幾何から直接求める。
  const size_t i0 = nearest_index(traj, ego_x, ego_y);
  const size_t n = traj.points.size();
  double cross_sum = 0.0;
  constexpr size_t kLookPts = 10;
  for (size_t k = 0; k + 2 < kLookPts; ++k) {
    const auto & a = traj.points[(i0 + k) % n].pose.position;
    const auto & b = traj.points[(i0 + k + 1) % n].pose.position;
    const auto & c = traj.points[(i0 + k + 2) % n].pose.position;
    cross_sum += (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
  }
  const double kth = get_bb_double(bb, "param_low_speed_corner_kappa", 0.02);
  // cross_sum を弧長で正規化して曲率の代用にする（点間隔はほぼ一定）。
  const auto & p0 = traj.points[i0].pose.position;
  const auto & p1 = traj.points[(i0 + 1) % n].pose.position;
  const double step = std::max(1e-3, std::hypot(p1.x - p0.x, p1.y - p0.y));
  const double kappa = cross_sum / (step * step * step * static_cast<double>(kLookPts - 2));
  if (std::abs(kappa) < kth) { return 0.0; }   // 直線では寄せない

  // 外側 = 曲がる向きの逆。cross>0 は左旋回なので、外側は右（負）。
  const double side = (kappa > 0.0) ? -1.0 : 1.0;
  // 速度でランプ（止まっているときに最大、vmax で 0）。
  const double ramp = std::clamp(1.0 - ego_speed / vmax, 0.0, 1.0);
  double target = side * amp * ramp;

  // コリドー内に収める。ここを飛ばすと壁の向こうを目標にしうる。
  const double ub = get_bb_double(bb, "corridor_ub", 99.0);
  const double lb = get_bb_double(bb, "corridor_lb", -99.0);
  const double margin = get_bb_double(bb, "param_corridor_margin", 0.8);
  return std::clamp(target, lb + margin, ub - margin);
}

Trajectory build_offset_trajectory(
  const Trajectory & base, double ego_x, double ego_y,
  double plateau, double maneuver_length,
  double anchor_x, double anchor_y,
  bool has_closest_idx_hint = false, size_t closest_idx_hint = 0,
  size_t * out_closest_idx = nullptr,
  const CorridorShaping * shaping = nullptr,
  double * out_shaped_at_ego = nullptr)
{
  Trajectory out = base;
  if (out.points.empty() || maneuver_length <= 1e-3) return out;

  const size_t closest_idx = nearest_index_windowed(
    out, ego_x, ego_y, has_closest_idx_hint, closest_idx_hint);
  const size_t anchor_idx = nearest_index(out, anchor_x, anchor_y);
  if (out_closest_idx != nullptr) { *out_closest_idx = closest_idx; }

  std::vector<double> s(out.points.size(), 0.0);
  std::vector<double> offs(out.points.size(), 0.0);
  for (size_t i = 1; i < out.points.size(); ++i) {
    const double dx = out.points[i].pose.position.x - out.points[i - 1].pose.position.x;
    const double dy = out.points[i].pose.position.y - out.points[i - 1].pose.position.y;
    s[i] = s[i - 1] + std::hypot(dx, dy);
  }
  const double s_anchor = s[anchor_idx];

  // 【弧長を周回で巡回させる・2026-08-13 race122 の実測で追加】
  // s[] は配列の先頭から積む **非巡回** の弧長なので、アンカーより配列上で手前の点は
  // s_rel<=0 ＝ オフセット0 に落ちる。オフセットを載せたまま配列の折り返し
  // （＝スタートライン s=342.6→0）を跨ぐと、そこだけオフセットが 0 へ落ちて
  // **横の段差**が立つ。しかも参照線の末尾点は先頭点の **0.085m** 手前にあるため、
  // その段差は 90度前後の折れになる。オフラインでの検算（純幾何・シミュレータ不要）:
  //     アンカー300m plateau1.80 → 段差 **1.71m** / 折れ 90°   （修正後 0.20m / 23°）
  //     アンカー300m plateau0.66 → 段差   0.57m  / 折れ 91°   （修正後 0.10m / 52°）
  //     アンカー320m plateau0.66 → 段差   0.32m  / 折れ 93°   （修正後 0.09m / 65°）
  // ★実走での被害（race122 t=144.9s、race118 t=143.5s と同一）:
  //   指令オフセットは 0.66m しか出していないのに、MPC が継ぎ目で自分から
  //   **舵 -0.343rad(-20°)** を切り、車は lat -0.41→-1.80m・ヨー誤差 0→-21.6° と
  //   流れて 6.89m/s のまま停止。復帰まで20-30秒。race97 の2件33秒も同じ地点。
  //   近傍クランプ(corridor_near_window)で指令は 2.60→0.64m へ絞れたが、
  //   **指令は原因ではなかった**ので止まらなかった。
  // 折り返しの先を「周回で前方」として扱えば、profile は1周を通して連続になる。
  // ⚠️ 閉じた周回軌道のときだけ。窓を切って publish される軌道では巡回してはいけない。
  // 切り戻すときはこの s_total と下の s_rel の1行を消す。
  const double s_close = std::hypot(
    out.points.front().pose.position.x - out.points.back().pose.position.x,
    out.points.front().pose.position.y - out.points.back().pose.position.y);
  const bool is_closed_loop = (out.points.size() > 50) && (s_close < 3.0);
  const double s_total = s.back() + s_close;

  for (size_t i = 0; i < out.points.size(); ++i) {
    // 【自車位置で切らない・2026-07-30】以前はここで i < closest_idx を skip して
    // 「自車より後方は変形しない」としていた。しかしオフセットはアンカー起点の
    // 弧長で決まるため、自車がアンカーから数m進んだ時点で「自車の1つ手前の点は
    // 未変形、自車の点は最大1.8mずれ」という段差が、点間隔1mの参照線の上に
    // できる（＝自車の真下に約60度のキンク）。mpc_controller はこの軌道を
    // resolution 0.6m で引き直して参照経路にするので、キンクの直上で
    // get_current_waypoint() が拾う進行方向が壊れ、e_y の符号ごと狂う。
    // 実測でも「publish 軌道は指令どおり1.80mずれているのに、車は逆側へ動く
    // （追従比 -0.16〜-0.41、相関 -0.26）」という結果になっていた。
    // アンカーより後方は s_rel<=0 でオフセット0なので、skip しなければ
    // 段差は生じない。

    double s_rel = s[i] - s_anchor;
    if (is_closed_loop && s_rel < 0.0) { s_rel += s_total; }   // ↑の巡回（切り戻しはこの行）
    double offset = 0.0;
    if (s_rel <= 0.0) {
      offset = 0.0;
    } else if (s_rel >= maneuver_length) {
      // 【終端も0へ戻す】平坦部をラップ終端まで伸ばすと、1周を閉じたところ
      // （s が最大の点と s=0 の点の境目）で同じ段差ができる。オフセットを
      // 保持する区間の先でなだらかに0へ戻し、参照線をどこでも連続にする。
      const double s_hold_end = maneuver_length + kOffsetHoldLength;
      if (s_rel <= s_hold_end) {
        offset = plateau;
      } else if (s_rel < s_hold_end + kOffsetTaperLength) {
        const double nt = (s_rel - s_hold_end) / kOffsetTaperLength;
        offset = plateau * std::cos(0.5 * M_PI * nt);
      } else {
        offset = 0.0;
      }
    } else {
      const double ns = s_rel / maneuver_length;
      // 【重要】以前は対称な生コサインブレンド 0.5*(1-cos(pi*ns)) を使っていた。
      // これは s_rel=0 と s_rel=maneuver_length の両方で傾き(=進行方向に対する
      // 横方向レート、ほぼ操舵角に対応)が0になるS字カーブで、前半は目標側へ
      // 切り込み、後半は「進行方向を基準線と平行に戻す」ためにわざわざ逆方向へ
      // 切り戻す（曲率の符号が反転する）。gate2の接近距離が短い場面ではこの
      // 後半の切り戻しがまだ終わらないうちに前方車へ到達してしまい、切り戻し分
      // だけ実際の横方向クリアランスを損していた（実測: offset_d/maneuver_length/
      // Q重み/steer_rate_max/gainをどれだけ変えても毎回寸分違わず同じ地点
      // (gap≈1.97m)で頭打ちになる不変性の真因。目視確認でも「ステアリングを
      // ずっと同じ側に切り続ければ普通に避けられる」ことが確認された）。
      // 傾きが常に同符号（切り戻しなし）の1/4サインカーブへ変更する。
      // s_rel=0では傾き0（現在の進行方向と滑らかに接続）、s_rel=maneuver_length
      // に近づくにつれ傾きが最大（＝そこで基準線に対して斜めのまま）になるが、
      // maneuver_length到達前に前方車へ到達する接近区間ではこちらが優位になる。
      offset = plateau * (1.0 - std::cos(0.5 * M_PI * ns));  // 単調（切り戻しなし）のイーズインカーブ
    }

    offs[i] = offset;
  }

  // 【各点のコリドーで成形する・2026-08-02 追加】
  // 従来はスカラー1個のオフセットをそのまま焼き込んでいた。着手地点で許された量に
  // 律速されるので、**先でコリドーが広がっても使い切れない**。実測ではこれで分離が
  // 1.32m に留まり、必要な 1.45m（=車両幅=2台が触れる距離、下げられない）に
  // 13cm 届かない見送りが繰り返された。各点で出せるところまで出す。
  //
  // そのままだとオフセットが点ごとに跳ねて曲率が発散するので、弧長に対する傾きを
  // max_slope で制限する（前向き・後ろ向きの2パス）。これが「回避ラインの連続性」
  // にあたる。傾き 0.25 は 8m/s で横速度 2m/s、maneuver 20m で 5m 寄れる量。
  if (shaping && shaping->pts && shaping->pts->size() == out.points.size()) {
    const auto & cp = *shaping->pts;
    for (size_t i = 0; i < out.points.size(); ++i) {
      if (std::abs(offs[i]) < 1e-6) { continue; }
      // 【壁マージンは成形専用の値を使う・2026-08-02 実測で修正】
      // corridor_margin(0.8m) は「着手時に一点で丸める」ための値で、
      // **全点で限界まで寄せる**この用途には小さすぎた。車体半幅 0.725m を
      // 引くと余裕が 7.5cm しか残らず、追従誤差で壁に当たる（実測で多発）。
      // 半幅 + 追従誤差ぶんを確保する。
      // ⚠️速度依存の上乗せは live_allowed と**両方**に効かせる。片方だけだと
      //    「振幅は絞ったが各点は壁寄りのまま」という不整合が残る。
      const double wall_margin =
        std::max(shaping->margin, kShapingWallMarginM) + shaping->margin_bonus;
      const double hi = std::max(0.0, cp[i].ub - wall_margin);
      const double lo = std::min(0.0, cp[i].lb + wall_margin);
      // 出したい向きへ、その点で許される限界まで出す（従来は着手時の値で頭打ち）。
      offs[i] = (offs[i] > 0.0) ? std::min(std::max(offs[i], 0.0), hi)
                                : std::max(std::min(offs[i], 0.0), lo);
    }
    // 傾きの制限。ds は上で積んだ弧長。
    // 【clamp から min へ・2026-08-19】clamp は下限側（隣 - lim）でも縛るので、
    // 上のクランプで room まで下げた点を**隣の大きい値へ引き戻す**。つまり
    // 「各点で壁から wall_margin 以上」という保証が、この平滑化で壊れていた。
    // 地図で検算（plateau=1.80 を一様に載せて実装どおり3パス）:
    //     clamp: corridor 違反 **20/350点・最大 +0.38m**（s=222.5 で成形後1.10 > room0.72）
    //            → 参照線が壁から 0.92m まで寄る。車体半幅0.725を引くと残り0.195m
    //     min  : 違反 **0点**、実効最大傾きは同じ 0.250 m/m、出せる量は中央1.80→1.78
    // 「隣 + lim を超えない」だけにすれば、増加は前向きパス・減少は後ろ向きパスが
    // 縛るので |Δoffs| <= lim は両方向で成立し、かつ値を引き上げない。
    // ⚠️道幅が 0.25m/m より速く狭まる辺は全698辺中91箇所あり、特異点ではない。
    // 現在は scalar 拘束(live_allowed)が plateau を 0.6-1.2 に抑えているため違反は
    // 休眠しているが、corridor_hold を開けると顕在化する。
    // ⚠️ 右側へ出すとき offs は**負**なので、素の min では逆向き（壁側）へ広がる。
    // 符号を保ったまま**大きさ**に対して包絡を取る。
    auto shrink_to = [](double v, double limit_abs) {
      const double a = std::abs(v);
      if (a <= limit_abs) { return v; }
      return (v >= 0.0 ? 1.0 : -1.0) * limit_abs;
    };
    for (size_t i = 1; i < offs.size(); ++i) {
      const double ds = std::max(1e-3, s[i] - s[i - 1]);
      const double lim = shaping->max_slope * ds;
      offs[i] = shrink_to(offs[i], std::abs(offs[i - 1]) + lim);
    }
    for (size_t i = offs.size() - 1; i > 0; --i) {
      const double ds = std::max(1e-3, s[i] - s[i - 1]);
      const double lim = shaping->max_slope * ds;
      offs[i - 1] = shrink_to(offs[i - 1], std::abs(offs[i]) + lim);
    }
  }

  // 【診断・2026-08-19】自車位置の点で、点ごと成形まで通した後に実際に載った
  // オフセット。スカラー拘束(live_allowed)が無かった場合に足元へ出ていたはずの値と
  // 比べるために出す。壁防御は上の成形（wall_margin=1.30・傾き0.25）が各点で
  // 独立に行っており、スカラー側と同じマージンなので、両者の差はそのまま
  // 「スカラー拘束が余分に削った量」になる。
  if (out_shaped_at_ego != nullptr) {
    *out_shaped_at_ego = (closest_idx < offs.size()) ? offs[closest_idx] : 0.0;
  }

  // 法線は **元の** 幾何から求める（ずらした後の点から求めると自己参照になる）。
  for (size_t i = 0; i < out.points.size(); ++i) {
    if (std::abs(offs[i]) < 1e-9) { continue; }
    double nx = 0.0, ny = 0.0;
    if (i + 1 < base.points.size()) {
      const double dx = base.points[i + 1].pose.position.x - base.points[i].pose.position.x;
      const double dy = base.points[i + 1].pose.position.y - base.points[i].pose.position.y;
      const double len = std::hypot(dx, dy);
      if (len > 1e-3) { nx = -dy / len; ny = dx / len; }
    } else if (i > 0) {
      const double dx = base.points[i].pose.position.x - base.points[i - 1].pose.position.x;
      const double dy = base.points[i].pose.position.y - base.points[i - 1].pose.position.y;
      const double len = std::hypot(dx, dy);
      if (len > 1e-3) { nx = -dy / len; ny = dx / len; }
    }
    out.points[i].pose.position.x += nx * offs[i];
    out.points[i].pose.position.y += ny * offs[i];
  }
  return out;
}

}  // anonymous namespace

// =====================================================================
// EmergencyStopAction (緊急減速：現在の横オフセットは保持しつつ速度をゼロ化)
// =====================================================================
EmergencyStopAction::EmergencyStopAction(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

void EmergencyStopAction::reset_scene_state()
{
  frozen_since_s_ = 0.0;
  creep_active_ = false;
  last_tick_s_ = 0.0;
}

BT::NodeStatus EmergencyStopAction::tick()
{
  {  // 【★シーン切替で初期化・2026-09-07 §83】
    uint64_t ep = 0;
    if (config().blackboard->get("scene_epoch", ep) && ep != scene_epoch_seen_) {
      scene_epoch_seen_ = ep;
      if (ep > 0) {
        reset_scene_state();
        RCLCPP_WARN(rclcpp::get_logger("bt_navigator"), "🔄 EmergencyStop: シーン切替 #%lu で状態を初期化",
                    static_cast<unsigned long>(ep));
      }
    }
  }
  std::shared_ptr<Trajectory> base_traj_ptr;
  std::shared_ptr<nav_msgs::msg::Odometry> ego_odom_ptr;
  if (!config().blackboard->get("base_trajectory", base_traj_ptr) || !base_traj_ptr ||
      base_traj_ptr->points.empty() ||
      !config().blackboard->get("current_odom", ego_odom_ptr) || !ego_odom_ptr)
  {
    return BT::NodeStatus::FAILURE;
  }

  // 緊急停止中は横オフセットを急に戻さず「今のライン」を保持したまま減速する。
  const double applied_offset = get_bb_double(config().blackboard, "applied_offset", 0.0);
  const double maneuver_length = get_bb_double(config().blackboard, "param_maneuver_length", 25.0);

  Trajectory stop_traj = build_offset_trajectory(
    *base_traj_ptr,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
    applied_offset, maneuver_length,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y);

  // 【段階的減速に変更・2026-07-28】以前はここで無条件に速度0を焼き込み、さらに
  // emergency_stop_active を必ず立てて mpc_controller の専用停止経路
  // (/control/mpc/stop_request → _enable_control=false → a_min一定減速) を駆動していた。
  // これは車間がどれだけ残っていても必ず完全停止させる挙動で、a_max=1.0m/s^2 という
  // 極めて鈍い再加速と組み合わさって「接近→急停止→のろのろ再加速→また接近」の
  // 発振を生み、追い越しどころか前走車に張り付いたままラップが51s→70sへ落ちた。
  //
  // 車間に応じて目標速度を絞り、hard_stop_gap を割ったときだけ本当に止める。
  // 速度は軌道の全点に焼き込む。mpc_controller は軌道の
  // longitudinal_velocity_mps の最大値を速度上限として解釈するので、この経路だけで
  // 実車速が落ちる（かつては速度フィールドが無視されていたため停止経路が必須だったが、
  // _trajectory_speed_cap の導入で軌道側の速度指令が効くようになっている）。
  double hard_stop_gap = 2.0;
  double brake_gain = 0.8;
  getInput("hard_stop_gap", hard_stop_gap);
  getInput("brake_gain", brake_gain);

  double gap = std::numeric_limits<double>::max();
  config().blackboard->get("blocking_vehicle_gap", gap);

  double v_target = (gap <= hard_stop_gap)
    ? 0.0
    : std::max(0.0, brake_gain * (gap - hard_stop_gap));

  // 【相手が走っているなら止まらない・2026-08-07 本番実測で追加】
  // 上の式は車間だけで目標速度を決めており、**相手の速度を一切見ていない**。
  // 相手と同じ速度で走れば車間は縮まないので、相手の速度を下回る必要はどこにもない。
  // 実測（🛑 の発火 race34 13行 / race35 36行）:
  //   race34: 8/13行 が相手より0.5m/s以上遅い指令。捨てた速度 中央3.51m/s
  //           （自車4.01 → 指令0.79）
  //   race35: 16/36行。最悪の例は gap=1.79m 自車0.00m/s **相手6.63m/s** で HARD STOP
  //           ＝相手はもう6.6m/sで走り去っているのに、こちらは制御ごと切って停止
  // 止めた代償は [[stopping_costs_15_seconds]] のとおり 0→5m/s に10秒超。
  // 上位チームは離散的な緊急停止を持たず、障害物距離に比例して速度を絞る1ノードだけで
  // 6周441.79秒・ペナルティ0を出している（[[opponent_collision_guard]]）。
  //
  // 相手より emergency_open_rate だけ遅い速度を下限にする。
  // ⚠️ この下限は必ず相手の速度**未満**なので、車間が縮む向きには一切働かない。
  //    ＝「緊急停止を緩める」のではなく「止まる必要がない場面で止まらない」。
  // ⚠️ 相手が止まっている（rival≈0）なら下限も0になり、従来どおり止まる。
  // ⚠️ 2026-08-07 に否決した緩和は「後方の車をブロッカーから外す」ことで、
  //    危険な相手を見なくする変更だった（壁1→10件）。これは別物で、
  //    見る対象も判定も変えず、目標速度の下限だけを足している。
  const double emergency_open_rate =
    get_bb_double(config().blackboard, "param_emergency_open_rate", 1.5);
  double blk_closing = 0.0;
  config().blackboard->get("blocking_vehicle_closing_speed", blk_closing);
  const double ego_v_now = std::hypot(
    ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);
  const double blk_rival_speed = std::max(0.0, ego_v_now - blk_closing);
  double emergency_floor = 0.0;
  if (emergency_open_rate > 0.0) {
    emergency_floor = std::max(0.0, blk_rival_speed - emergency_open_rate);
    v_target = std::max(v_target, emergency_floor);
  }
  // 【穴1: 線形ランプは遠方で無拘束・2026-08-19】既定 0.0 ＝ 無効。
  // 上の v_target = brake_gain*(gap-hard_stop_gap) は**線形**（0.8×距離）なので、
  // gap 17.27m で v_target=12.22m/s ＝ 現速6.95より高く**何も起きない**。
  // 噛み始めるのは gap < ego/0.8+2 ≈ 10.7m から（封鎖実測: t_react=1.2秒の正体）。
  // ここに**一定減速の制動包絡線** v = rival + sqrt(2a(gap-hard_stop)) を min で重ねる。
  // a=1.2（実測の実効減速）なら gap17.27 で env=6.06 < 現速 → **発火した瞬間から効く**。
  // ⚠️ emergency_floor（相手より open_rate 遅い下限）は env より常に低いので順序は安全。
  {
    const double env_a = get_bb_double(
      config().blackboard, "param_emergency_brake_envelope_decel", 0.0);
    if (env_a > 0.05 && gap > hard_stop_gap && gap < 1.0e5) {
      const double env = blk_rival_speed
        + std::sqrt(2.0 * env_a * std::max(0.0, gap - hard_stop_gap));
      if (env < v_target) {
        v_target = env;
        static rclcpp::Clock env_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), env_clock, 1000,
                             "🪂 制動包絡線: v_target=%.2f (gap=%.2fm, rival=%.2f, a=%.2f)",
                             env, gap, blk_rival_speed, env_a);
      }
    }
  }

  // 【完全停止にスラックを入れる・2026-08-02 実測で追加】
  // hard_stop_gap の内側では無条件に 0 を焼き込むので、**前走車が止まっていると
  // 車間は永久に開かず、こちらも永久に止まったまま**になる。緊急停止は
  // 「接触を絶対に避ける」ことを最優先しているが、損失の大きさが釣り合っていない:
  //   接触(crash)ペナルティ  … 実測 10.2秒/件
  //   詰まって脱出を繰り返す … 実測 40〜200秒
  // 接触のほうが1桁安い。硬い制約ではなく「高い代償を払えば破れる制約」にする。
  //
  // 一定時間まったく動けず、かつ前走車も止まっている（＝待っても解決しない）なら、
  // 低速で押していく。0.8m/s なら当たっても軽く、相手を押し出せれば前へ進める。
  // ⚠️ 接近中（相手が動いている）には効かせない。そちらは待てば開く。
  bool creep_engaged = false;
  double creep_speed = 0.8;
  {
    double stop_slack_sec = 3.0;
    getInput("stop_slack_sec", stop_slack_sec);
    getInput("creep_speed", creep_speed);
    const double now_s = get_bb_double(config().blackboard, "now_sec", 0.0);
    const double ego_v = std::hypot(
      ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);
    const double closing = get_bb_double(config().blackboard, "front_vehicle_closing_speed", 0.0);
    // このノードは緊急停止の場面でしか tick されないので、間があいたら別のエピソード。
    // 状態を持ち越すと、次の緊急停止でいきなりクリープが出てしまう。
    if (last_tick_s_ > 0.0 && now_s - last_tick_s_ > 0.5) {
      frozen_since_s_ = 0.0;
      creep_active_ = false;
    }
    last_tick_s_ = now_s;
    // 【frozen の判定にクリープ中の自分を含めない・2026-08-08】
    // クリープが効くと v_target=0.8 / ego_v が 0.3 を超え / closing が 0.3 を超えるので、
    // 次の tick で frozen が false になり frozen_since_s_ が 0 に落ちる。すると
    // またスラックの3秒待ちからやり直しになり、押し切る前に毎回リセットされる。
    // 押している最中は「押し続けている」と見なして計測を保持する。
    // ただしクリープ速度を明確に超えて走れているなら、それは本当に抜けた状態なので解除する。
    const bool frozen = (v_target < 0.05) && (ego_v < 0.3) && (closing < 0.3);
    const bool escaped = ego_v > creep_speed + 0.3;
    const bool holding = !escaped && (frozen || creep_active_);
    if (!holding || now_s <= 0.0) {
      frozen_since_s_ = 0.0;
      creep_active_ = false;
    } else if (frozen_since_s_ <= 0.0) {
      frozen_since_s_ = now_s;
    } else if (stop_slack_sec > 0.0 && now_s - frozen_since_s_ > stop_slack_sec) {
      v_target = creep_speed;
      creep_engaged = true;
      creep_active_ = true;
      static rclcpp::Clock creep_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), creep_clock, 2000,
                           "🐌 緊急停止のスラック: %.1f秒動けないので %.1fm/s で押す "
                           "(gap=%.2fm, 待っても開かない状況)",
                           now_s - frozen_since_s_, creep_speed, gap);
    }
  }

  // 完全停止が要るときだけ mpc_controller の専用停止経路を叩く。ここを常時立てると
  // 上の段階的な速度指令が意味を失い（_enable_control=false は軌道を無視して
  // a_min で止めきる）、元の急停止に戻ってしまう。
  // ⚠️ 判定は軌道へ速度を焼き込む **前** に行うこと。後ろに置くと
  // need_hard_stop で v_target を 0 に戻しても軌道には反映されない。
  // 【下限が持ち上げたならハードストップも踏まない・2026-08-07】
  // このフラグは mpc_controller の _enable_control=false（軌道を無視して a_min で
  // 止め切る）経路を叩くので、立てた瞬間に上の v_target は意味を失う。
  // 相手が走っていて下限が効いている場面でここを立てると、下限を足した意味が消える。
  //
  // 【ただし車間が縮んでいる間は必ず止める・2026-08-07 ローカル実測で追加】
  // 下限だけでは足りない場面をログで見つけた（run 20260807-074037）:
  //     gap=0.00m -> v_target=3.47m/s (相手=4.97m/s)
  // gap は max(0, s_rel) なので 0.00m は「真横に並んでいる」。そこで下限が
  // 3.47m/s を通していた。相手の速度推定は V2X の位置差分由来で、同じログに
  // 相手=10.88m/s（プラントの上限8.2m/s超）という明らかな異常値も出ている。
  // 推定が外れたときに至近距離で加速するのは割に合わない。
  // **車間が実際に縮んでいる(closing>0)なら、下限に関係なく従来どおり止める。**
  // 逆に「相手が走り去っている」場面（closing<=0）では下限がそのまま効く。
  // これで狙い（gap=1.79m 自車0.00 相手6.63m/s で止まっていた例）は残り、
  // 至近で加速する経路だけが閉じる。
  // 【クリープが作った接近でクリープを殺さない・2026-08-08 race44 で実測】
  // blk_closing は上で blk_rival_speed = max(0, ego_v_now - blk_closing) と使って
  // いるとおり **自車速 - 相手速** そのもので、「車間が縮む速さ」を表す。つまり
  // 止まっている相手へ 0.8m/s で押し出せば、その瞬間 blk_closing も 0.8 になり
  // closing_in が立って need_hard_stop が v_target を 0 に戻す。**クリープが作った
  // 接近でクリープ自身が禁止される**自己打ち消しのループになっていた。
  // 実測(autoware(44).log, t=27.9 からの18.5秒):
  //     43.6 🐌 スラック: 0.8m/s で押す
  //     43.9 v_traj=0.80 実車速=0.02
  //     44.5 v_traj=0.00 実車速=0.18   ← 動き出した瞬間に切られる
  //     45.1 v_traj=0.80 / 45.7 v_traj=0.00 / 46.3 v_traj=0.80 ...
  //   0<->0.8 の反転が7回、EmergencyStop 出力82件の43%が HARD STOP。車は
  //   0.02〜0.18m/s を往復するだけで一度も脱出できず、そのまま下の②③へ落ちた。
  // クリープ速度は「当たっても軽い」ように選んだ値（0.8m/s）なので、自分がその
  // 速度で詰めているぶんは危険ではない。**相手がこちらへ近づいてくる分だけ**を
  // ハードストップの根拠にする。相手が突っ込んでくれば blk_closing は
  // creep_speed を超えるので、従来どおり止まる。
  const double closing_threshold = creep_engaged ? (creep_speed + 0.1) : 0.1;
  const bool closing_in = (blk_closing > closing_threshold);
  const bool need_hard_stop =
    (gap <= hard_stop_gap) && (closing_in || v_target < 0.05);
  if (need_hard_stop) { v_target = 0.0; }
  config().blackboard->set("emergency_stop_active", need_hard_stop);

  const float v_target_f = static_cast<float>(v_target);
  for (auto & p : stop_traj.points) {
    if (p.longitudinal_velocity_mps > v_target_f) {
      p.longitudinal_velocity_mps = v_target_f;
    }
    p.acceleration_mps2 = 0.0f;
  }
  config().blackboard->set("traj_source", std::string("🛑EmergencyStop"));
  config().blackboard->set("output_trajectory", stop_traj);

  // THROTTLEマクロに渡すClockは呼び出しを跨いで生存させる必要がある。
  // *rclcpp::Clock::make_shared() のような毎tick生成の一時オブジェクトは、
  // マクロ内部のラムダがダングリング参照を捕捉しSIGSEGVを引き起こすため厳禁。
  static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
  RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                       throttle_clock, 500,
                       "🛑 EmergencyStop: gap=%.2fm -> v_target=%.2fm/s%s "
                       "(相手=%.2fm/s 開放下限=%.2fm/s, holding lateral offset %.2fm).",
                       gap, v_target, need_hard_stop ? " [HARD STOP]" : "",
                       blk_rival_speed, emergency_floor, applied_offset);
  return BT::NodeStatus::SUCCESS;
}

// =====================================================================
// EscapeManeuverAction (スタック脱出：後退なし、横オフセット+低速前進のみ)
// =====================================================================
EscapeManeuverAction::EscapeManeuverAction(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

// 【着手後は追従へ落とさない・2026-08-05 実測で追加】
// DrivingLayer は Fallback で、ExecuteOvertakeAction が FAILURE を返した tick だけ
// FollowLayer（＝相手のリアに速度を合わせる）へ落ちる。実測ではこれが tick 単位で
// 交互に起き、追い越しモード中の指令速度が **相手より遅く** なっていた:
//   race24 指令1.75 対 相手2.93 / race26 1.91 対 2.18 / race27 0.65 対 1.73 m/s
// （追い越しログと追従ログが同じ秒に出る割合 14〜22%）
// 横へ出ようとしながら縦で遅い指令を出せば、構造的に並べない。
// 一度着手できたら、明確な打ち切り（時間切れ・失速）まで追従へ落とさない。
// overtake_no_yield <= 0 で従来どおり（既定は racing.yaml で有効）。
static bool overtake_committed(const BT::Blackboard::Ptr & bb, double committed_mag)
{
  if (get_bb_double(bb, "param_overtake_no_yield", 0.0) <= 0.5) { return false; }
  const double commit_min = get_bb_double(bb, "param_overtake_commit_min", 1.0);
  return committed_mag >= commit_min;
}

void EscapeManeuverAction::reset_scene_state()
{
  anchor_x_ = 0.0;
  anchor_y_ = 0.0;
  has_closest_idx_hint_ = false;
  closest_idx_hint_ = 0;
  last_episode_ = 0;
  has_episode_ = false;
  in_reverse_phase_ = true;
  phase_elapsed_ = 0.0;
  reverse_cycles_ = 0;
  last_active_s_ = 0.0;
  escape_pattern_ = 0;
  forward_start_x_ = 0.0;
  forward_start_y_ = 0.0;
  reverse_start_yaw_ = 0.0;
  has_reverse_start_yaw_ = false;
  forward_was_blocked_ = false;
  reverse_was_blocked_ = false;
  reverse_start_x_ = 0.0;
  reverse_start_y_ = 0.0;
  latched_side_ = 0.0;
  side_switch_elapsed_ = 0.0;
}

BT::NodeStatus EscapeManeuverAction::tick()
{
  {  // 【★シーン切替で初期化・2026-09-07 §83】
    uint64_t ep = 0;
    if (config().blackboard->get("scene_epoch", ep) && ep != scene_epoch_seen_) {
      scene_epoch_seen_ = ep;
      if (ep > 0) {
        reset_scene_state();
        RCLCPP_WARN(rclcpp::get_logger("bt_navigator"), "🔄 EscapeManeuver: シーン切替 #%lu で状態を初期化",
                    static_cast<unsigned long>(ep));
      }
    }
  }
  std::shared_ptr<Trajectory> base_traj_ptr;
  std::shared_ptr<nav_msgs::msg::Odometry> ego_odom_ptr;
  if (!config().blackboard->get("base_trajectory", base_traj_ptr) || !base_traj_ptr ||
      base_traj_ptr->points.empty() ||
      !config().blackboard->get("current_odom", ego_odom_ptr) || !ego_odom_ptr)
  {
    return BT::NodeStatus::FAILURE;
  }

  double escape_offset = 1.5;
  double escape_side = -1.0;
  double offset_rate = 0.5;
  double maneuver_length = 8.0;
  double escape_speed_kmh = 8.0;
  double reverse_sec = 1.5;
  double forward_sec = 2.5;
  double forward_progress_m = 0.5;
  double reverse_steer_gain = 0.30;
  double reverse_steer_max = 0.45;
  // 向きが kHeadingRecoverLimit(60度) 以上崩れたときだけ使う舵の上限[rad]。
  // reverse_steer_max と同じ値にすれば従来動作（開かない）。
  double heading_recover_steer_max = 0.45;
  getInput("forward_sec", forward_sec);
  getInput("forward_progress_m", forward_progress_m);
  getInput("escape_offset", escape_offset);
  getInput("escape_side", escape_side);
  getInput("offset_rate", offset_rate);
  getInput("maneuver_length", maneuver_length);
  getInput("escape_speed", escape_speed_kmh);
  getInput("reverse_sec", reverse_sec);
  getInput("reverse_steer_gain", reverse_steer_gain);
  getInput("reverse_steer_max", reverse_steer_max);
  getInput("heading_recover_steer_max", heading_recover_steer_max);
  const double dt = get_bb_double(config().blackboard, "tick_dt", 0.1);

  // ベース軌道からの符号付き横ずれ（正=左）。壁に当たるのはコース中心線から
  // 外れた結果なので、脱出の向きはこれを基準に決める（固定方向だと、外れている
  // のと同じ側へさらに寄せてしまい、下がってはまた同じ壁へ突っ込む）。
  const double ego_lat = get_bb_double(config().blackboard, "ego_lateral_from_base", 0.0);

  // 【後退フェーズ】壁に鼻から刺さると、横オフセットを付けた「前進」だけでは前方に
  // 逃げ場がなく抜けられない。まず少し下がって隙間を作ってから横へ逃げる。
  // MPCは弧長パラメータ化のモデルで後退を表現できない（v_min=0固定）ため、実際の
  // 後退指令は mpc_controller が /control/mpc/reverse_request を受けて代行する。
  // ここは「後退したい」という意思表示だけを行う。
  uint64_t episode = 0;
  config().blackboard->get("stuck_episode", episode);
  const double now_s_esc = get_bb_double(config().blackboard, "now_sec", 0.0);

  // 【後方で後退を止める条件は撤去した・2026-08-08】
  // 「後方6.5m以内に車が居れば後退しない」を一度入れたが、脱出の自由度を1つ削るだけで
  // 詰まりは解けなかった（実測 run 20260808-130245: 🚫 が発火した状態で117秒以上停止）。
  // 後退を封じても横へ逃げられるとは限らないので、判断材料を増やさず素直に後退させる。
  if (!has_episode_ || episode != last_episode_) {
    // 【失敗の記憶をエピソードをまたいで引き継ぐ・2026-08-02 実測で修正】
    // ここで無条件に reverse_cycles_ = 0 に戻していたため、**エスカレーション
    // （後退距離・操舵・横オフセットの3つ）が一度も発動していなかった**。
    // 実測(run 20260802-210512): 後退64回すべて cycle=0、後退距離は初期値のまま。
    // 脱出 → 解除 → すぐまた詰まる、を繰り返すと毎回「1回目の弱い脱出」に戻る。
    // 同じ場所で短時間に再発したなら、それは前回の続きなので引き継いで強める。
    const bool recurring =
      (last_active_s_ > 0.0) && (now_s_esc - last_active_s_ < kEscalationMemorySec);
    last_episode_ = episode;
    has_episode_ = true;
    // 【前が空いているなら後退から始めない・2026-08-20 実測で追加】
    // ここは `in_reverse_phase_ = (reverse_sec > 0.0)` と**無条件に後退から始めて**いた。
    // 前方が通れるかを一度も見ていない。実測 (autoware(9)(10) = リリース 8464a140、
    // 脱出イベント全12件): 前進で行ける距離は 7.40 / 8.10m（8.10 は掃引の上限＝
    // 完全に空き）なのに **12/12 が REV から開始**し、REV→FWD→REV→REV→FWD と
    // 毎回およそ10秒を捨てていた。利用者の目視
    // 「クリアランスがめちゃあるのに何度もバックする」と一致する。
    // 既定 0.0 ＝ 挙動不変（従来どおり必ず後退から）。正の値[m] を入れると、
    // まっすぐ前がその距離ぶん空いていて、かつ前走車もそれより遠いときだけ前進から始める。
    // ⚠️ escape_forward_clear_m は**静的地図だけ**の値（他車は入っていない）。
    //    front_vehicle_gap と必ず min を取ること。片方だけだと前走車へ突っ込む。
    // ⚠️ 後退そのものは殺していない。前進で進めなければ従来どおり
    //    forward_sec / 進捗判定で後退相へ落ちる（[[reverse_abort_caused_the_wedge]]
    //    の「後退を削ると楔になる」を再演しないため、経路は残す）。
    {
      const double need =
        get_bb_double(config().blackboard, "param_escape_forward_first_clear_m", 0.0);
      double fwd_clear = -1.0, front_gap = 1e9;
      config().blackboard->get("escape_forward_clear_m", fwd_clear);
      config().blackboard->get("front_vehicle_gap", front_gap);
      if (front_gap <= 0.0) { front_gap = 1e9; }   // 未捕捉は「居ない」扱い
      const double usable = std::min(fwd_clear, front_gap);
      const bool forward_first = (need > 0.0) && (fwd_clear >= 0.0) && (usable >= need);
      in_reverse_phase_ = (reverse_sec > 0.0) && !forward_first;
      if (forward_first) {
        RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                    "🛣️ 前が %.2fm 空いている（壁まで%.2f / 前走車まで%.2f, 必要%.2f）ので"
                    "後退せず前進から始める",
                    usable, fwd_clear, front_gap, need);
      }
    }
    phase_elapsed_ = 0.0;
    // 新しい episode では脱出方向の保持を解く（同じ episode の中だけ固定する）。
    latched_side_ = 0.0;
    side_switch_elapsed_ = 0.0;
    if (recurring) {
      ++reverse_cycles_;
      // 【型を変える】舵は reverse_steer_max で飽和しているので、ゲインを上げても
      // 操作は一切変わらない。2種の交互では組み合わせが足りないので5種を回す。
      escape_pattern_ = (escape_pattern_ + 1) % kEscapePatternCount;
      RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                  "🔁 同じ場所で再発（%.1f秒ぶり）。脱出を変える: cycle=%d, 型=%d(%s)",
                  now_s_esc - last_active_s_, reverse_cycles_, escape_pattern_,
                  escape_pattern_name(escape_pattern_));
    } else {
      reverse_cycles_ = 0;
      escape_pattern_ = 0;
      // 別の場所での新しい詰まりなら、前の場所で前進が塞がっていた記憶は捨てる
      // （recurring のときは同じ詰まりの続きなので引き継ぐ。race114 は 9.6秒ぶりの
      //   再発が延々と続き、そのたびに前進が塞がったままだった）。
      forward_was_blocked_ = false;
    }
  }
  last_active_s_ = now_s_esc;

  // 【切り返し】後退 -> 横オフセット前進 -> まだ抜けられなければまた後退、と交互に繰り返す。
  // 以前は「エピソードにつき後退1回」だったため、1回(1.5秒/最大2m)で抜けられないと
  // 以後ずっと前進フェーズに居続け、車速がstuck解除閾値に届かないので新しいエピソードも
  // 発生せず、二度と後退しないまま永久に固まっていた（3台走行のd1で160秒間、周回・
  // スタック検知・後退要求の全カウンタが停止するのを実測）。
  const double ego_x = ego_odom_ptr->pose.pose.position.x;
  const double ego_y = ego_odom_ptr->pose.pose.position.y;

  // 現在のヨー角（後退中の回りすぎを抑えるために使う）
  const double ego_yaw = [&]() {
    const auto & q = ego_odom_ptr->pose.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }();
  if (in_reverse_phase_ && !has_reverse_start_yaw_) {
    reverse_start_yaw_ = ego_yaw;
    has_reverse_start_yaw_ = true;
    reverse_start_x_ = ego_x;      // このフェーズで実際に下がれた距離を測る起点
    reverse_start_y_ = ego_y;
  }

  // 今回の後退フェーズで下がる時間[s]。型と失敗回数の両方で伸ばす。
  // AWSIM の後退は 1.39m/s 頭打ちなので距離だけが利く（速度を上げても無意味）。
  const double reverse_sec_eff = std::min(
    reverse_sec * kEscapePatterns[escape_pattern_].length_scale *
      std::min(1.0 + 0.5 * static_cast<double>(reverse_cycles_), 2.5),
    kMaxReverseSec);

  phase_elapsed_ += dt;
  if (in_reverse_phase_) {
    // 【失敗を重ねるほど大きく下がる・2026-08-02 実測で追加】
    // 操舵と横オフセットにはエスカレーションが入っていたが、**後退の距離だけ
    // 固定**だった（1.5秒＝約2.1m）。AWSIM は後退速度を 1.39m/s で頭打ちにするので
    // （[[reverse-time-floor-20260730]]）、速度を上げても脱出は速くならない。
    // 距離だけが利く。同じ 2.1m を何度繰り返しても同じ場所へ戻るので、
    // 回数に応じて下がる距離を伸ばす。上限 kMaxReverseSec は後方の安全のため。
    // 【壁に触れる前に後退をやめる・2026-08-09 race68 の壁接触で追加】
    // 壁への接触は 7件中6件が直前速度 1.11-1.21m/s ＝ リカバリーの這いで起きており、
    // 壁余裕の最小は 0.00m、1.0m 未満の滞在は 34.2秒（うち 27.8秒が v<1.5）と
    // いずれも過去最悪だった。実測(T1、ego_lat=-1.80m):
    //     t=145.8 後退開始 -> t=147.4 壁余裕 0.00m で接触
    //     t=149.7 🧭 脱出方向=右 (左の空き5.40m / 右の空き6.70m)
    //   **壁に触れているのに 5-6m 空いていると自己申告していた。**
    // 原因は bt_navigator が /localization/free_space の 8本のうち左(2)と右(6)しか
    // 読んでいなかったこと。「真横は空いているが斜め前後が壁」が見えない。
    // 8本の最小＝どの向きであれ一番近い障害物までの距離。これを下回ったら後退を
    // 打ち切って前進フェーズへ渡す（脱出そのものは止めない）。
    // ⚠️ 側の選択(2026-08-01 に真横のレイを上限に使って悪化)とは量も用途も別。
    //    ここは「これ以上下がるな」だけに使う。
    // ⚠️ free_space が届いていない間は -1 が入るので発動しない（従来動作）。
    // escape_wall_abort_clearance_m <= 0 で無効。
    const double wall_abort =
      get_bb_double(config().blackboard, "param_escape_wall_abort_clearance_m", 0.0);
    const double fs_min = get_bb_double(config().blackboard, "free_space_min", -1.0);
    const bool wall_too_close =
      (wall_abort > 0.0) && (fs_min >= 0.0) && (fs_min < wall_abort);
    if (wall_too_close) {
      RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                  "🧱 後退をやめる: 最寄りの障害物が %.2fm（<%.2fm）。前進へ切り替える",
                  fs_min, wall_abort);
    }
    // 【回頭できたら時間を待たずに前進へ・2026-08-11 追加】
    // 後退の目的は「鼻先を壁から離す＝向きを変える」ことなので、達成したかは
    // 時間ではなく回頭量で判る。時間で切ると、足りていないのに前へ出て再び刺さるか、
    // 足りているのに下がり続けて後方を余計に消費する。
    // 単体試験(scratchpad/escape_shapes.py、壁をコースと平行に置き判定を
    // 「宣言後2秒前進して壁に触れず方位45度以内・速度2.0m/s以上」にした版):
    //     現行(時間で終了)     5/5 平均 2.53秒
    //     Yaw 20度で終了       5/5 平均 2.26秒
    //     Yaw 35度で終了       5/5 平均 **1.83秒**  ← 最速
    //     Yaw 50度で終了       5/5 平均 2.42秒
    // ⚠️ この試験は実機の失敗（14秒かけて正味4.8m）を再現できていないので証拠は弱い。
    //    2台ハーネスの「12秒で稼げた正味距離」で必ず確認すること。
    // escape_reverse_yaw_target <= 0 で無効（既定＝挙動不変）。
    bool yaw_reached = false;
    {
      const double yaw_target =
        get_bb_double(config().blackboard, "param_escape_reverse_yaw_target", 0.0);
      if (yaw_target > 0.0 && has_reverse_start_yaw_) {
        double swept = ego_yaw - reverse_start_yaw_;
        while (swept > M_PI) { swept -= 2.0 * M_PI; }
        while (swept < -M_PI) { swept += 2.0 * M_PI; }
        if (std::abs(swept) >= yaw_target) {
          yaw_reached = true;
          static rclcpp::Clock yaw_clock(RCL_STEADY_TIME);
          RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), yaw_clock, 1000,
                               "🔄 後退で%.0f度回頭したので前進へ（目標%.0f度、%.1f秒経過）",
                               std::abs(swept) * 180.0 / M_PI,
                               yaw_target * 180.0 / M_PI, phase_elapsed_);
        }
      }
    }
    // 【向きが崩れたら後退をやめる・2026-08-12 race113 の実測で追加】
    // 既存の yaw_reached は「このフェーズ内で何度回ったか」の相対量しか見ないので、
    // エピソードをまたいで少しずつ回ると際限なく悪化する。実測(race113/T8):
    //   検知#1 Δψ=-3.4度 → #3 -44.3 → #9 -73.3 → #10 -88.2 → #12 **-110.2度**
    //   その間 x は0.1m、y は0.8m しか動いていない（＝並進せず回るだけ）。
    // コース向きからの**絶対**のずれが閾値を超えたら、後退は打ち切って前進へ渡す。
    // 向きの修正は前進で行うほうが速い（後退のヨーレートは前進と逆符号で、しかも
    // 実効回頭は自転車モデルの約1/3しかない＝実測 予測-21.2度に対し実測-4.1度）。
    // Gemini助言「Δθ>90度で脱出動作を中断し姿勢制御へ遷移」「向きの修正は前進で行う」と同旨。
    // escape_heading_abort_deg <= 0 で無効（従来動作）。
    //
    // 【前進が塞がっているときは打ち切ってはいけない・2026-08-12 race114 の実測で追加】
    // このガードは「向きの修正は前進でやるほうが速い」が前提だが、**前進が壁で
    // 塞がっていると前提が成立しない**。塞がっている状態で後退を打ち切ると:
    //   検知 → heading_abort → 後退フェーズ0tick → 前進 → 進めない → 後退へ戻す
    //   → 次tickでも向きは直っていないので again heading_abort → …（無限）
    // 前進は並進できず**その場で回るだけ**なので、ずれ角はむしろ拡大し、
    // ガードが自分の引き金を強化する正帰還になる。実測(race114, T7/T8 s=276m):
    //   t=294 が最後の後退(移動1.42m)。以降 **226秒で🧭43回・後退0回**。
    //   その間ずれ角 -31度 → -78 → -103 → **-117度**、s座標は 268m→267m（1m）。
    //   結果 **1周**（同一コースの他2戦は 6周 / 5周）。
    // 前進が使えないなら、唯一動ける方向は後退なので後退させる。
    // 逆に前進が進めているうちは従来どおり打ち切ってよい（race115/116 の🧭は
    // どれも短いバーストで、打ち切っても移動3.02m/3.43mで脱出できている）。
    bool heading_abort = false;
    {
      const double abort_deg =
        get_bb_double(config().blackboard, "param_escape_heading_abort_deg", 0.0);
      // e_psi の宣言はこの下（舵の計算部）なので、ここでは直接読む。
      const double e_psi_now =
        get_bb_double(config().blackboard, "ego_heading_error", 0.0);
      // 【抑制には上限を付ける・2026-08-13 race119 の実測で追加】
      // 上の抑制は「前進が塞がっているなら動けるのは後退だけ」で正しいが、**無制限**
      // だった。race119（4.88周・敗）では s=269-274 の楔で13回発火し、抑制されている
      // あいだ ずれ角が単調に悪化した:
      //     1回目 52 → 52 → 58 → 59度
      //     3回目 51 → 50 → 56 → **70** → 68 → 66 → **70** → 64度
      // 後退自体はしている（実車速 -1.38m/s）ので race114 の「後退0回で固まる」は
      // 直っているが、11秒で弧長は 270.4→269.4m しか動いておらず、
      // memory/escape_reverse_must_not_fix_heading の「横向きの後退はコース外へ出て
      // 戻るだけ」の形になっている。50度の打ち切りが止めていたものを丸ごと解放していた。
      // ここから上は前進が塞がっていようと後退を続けさせない（従来動作へ戻す）。
      // suppress_max <= abort_deg で抑制を無効化＝race118 相当の挙動。
      // 【角度ではなく後退の実効距離で切る・2026-08-13 第2版】
      // 第1版は上限65度で切ったが、**抑止が要る場面はまさにずれ角が既に崩れた場面**
      // なので「必要のないときだけ効き、必要なときに切れる」ゲートになっていた。
      // 2台ハーネスの実測(output/20260813-085519): ずれ角が最初のスタック検知の時点で
      // 既に88度→抑止は一度も発火せず、🧭打ち切り **221回**・後退した時間は **0.3%**。
      //   ⚠️ ただしこの回は d2 が crash 罰524秒で中央2.77mに張り付いた「相手ごと楔」で、
      //      上限65度の単独効果は分離できていない。採用理由は結果ではなく機構のほう。
      // 分かれ目は角度ではなく**後退が実際に動くか**（memory の実測: 初回の後退が
      // 2m動けば16秒で回復、0.5m以下なら99-218秒）。前進が塞がっていて、かつ
      // 後退が効いているあいだだけ打ち切りを抑止する。両方塞がっているなら
      // 抑止しても意味がないので従来どおり打ち切らせる（＝ラッチしない）。
      // suppress_max_deg > 0 なら従来の角度上限も併用（切り戻し用）。
      const double suppress_max_deg =
        get_bb_double(config().blackboard, "param_escape_heading_suppress_max_deg", 0.0);
      const bool suppress_allowed =
        forward_was_blocked_ && !reverse_was_blocked_ &&
        (suppress_max_deg <= 0.0 ||
         std::abs(e_psi_now) <= suppress_max_deg * M_PI / 180.0);
      // 【打ち切りは「前進が出せる」ときだけ・2026-08-24 ピアの解析 run50-55】
      // 🧭打ち切り（後退をやめて前進で向きを直す）と 🚧前進ゲート（前方が空いていない
      // ので前進の速度を 0 にする）が**同一tickで両方立つ**と、後退は🧭に、前進は🚧に
      // 禁じられて**動ける方向がゼロ**になる。run53 は同一タイムスタンプ
      // 1787531531.691 に両方が出て、t=10〜24s に v=0.00 で **14秒凍結**した。
      // このとき最寄り他車は 20〜31m 先、ego_lat -4.07m はコリドー下限 -5.36m の内側＝
      // **物理的には塞がっていない**。
      // ⚠️ 上の `suppress_allowed` は同じ事故を狙った既存の抑止だが、
      //    `forward_was_blocked_` がエピソード**初回tickでは false** なので構造的に
      //    効かない（実測 打ち切り1回/抑止4回＝通るのは最初の1回、その1回が14秒を作る）。
      //    だから履歴ではなく**いまの前方の空き**で判定する。
      // ⚠️ 前が本当に塞がっている楔では、打ち切らずに後退を続けるのが正しい
      //    （[[escape_reverse_must_not_fix_heading]]: 動かない後退の反復で向きが崩れる
      //     のが問題であって、後退そのものは唯一動ける方向）。
      const double abort_fwd_gate =
        get_bb_double(config().blackboard, "param_escape_forward_clear_gate_m", 0.0);
      const double abort_fwd_clear =
        get_bb_double(config().blackboard, "escape_forward_clear_m", 99.0);
      const bool forward_usable =
        (abort_fwd_gate <= 0.0) || (abort_fwd_clear >= abort_fwd_gate);
      if (abort_deg > 0.0 && std::abs(e_psi_now) > abort_deg * M_PI / 180.0) {
        if (suppress_allowed) {
          static rclcpp::Clock hb_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), hb_clock, 1000,
                               "🧭 コース向きから%.0f度ずれているが、直前の前進が塞がっていたので"
                               "後退は打ち切らない（前進で向きは直せない、上限%.0f度）",
                               std::abs(e_psi_now) * 180.0 / M_PI, suppress_max_deg);
        } else if (!forward_usable) {
          static rclcpp::Clock hf_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), hf_clock, 1000,
                               "🧭🚧 向きは%.0f度ずれているが前方 %.2fm (<%.2fm) で前進も出せない。"
                               "打ち切ると動ける方向が無くなるので後退を続ける",
                               std::abs(e_psi_now) * 180.0 / M_PI, abort_fwd_clear, abort_fwd_gate);
        } else {
          heading_abort = true;
          static rclcpp::Clock ha_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), ha_clock, 1000,
                               "🧭 コース向きから%.0f度ずれ（上限%.0f度）。後退を打ち切り前進で向きを直す",
                               std::abs(e_psi_now) * 180.0 / M_PI, abort_deg);
        }
      }
    }
    if (phase_elapsed_ >= reverse_sec_eff || wall_too_close || yaw_reached || heading_abort) {
      // 【この後退が効いたかを覚える】次の後退で 🧭 打ち切りを抑止してよいかの判定に使う。
      // 分かれ目は角度ではなく実効距離（memory/escape_reverse_must_not_fix_heading:
      // 初回の後退が2m動けば16秒で回復、0.5m以下なら99-218秒）。
      const double rev_moved = std::hypot(ego_x - reverse_start_x_, ego_y - reverse_start_y_);
      // 【打ち切られた後退を「塞がっていた」と数えない・2026-08-23】既定 0 ＝従来動作。
      // ⚠️ 自己強化ループ: `heading_abort` が後退を短く終わらせる → その短い距離で
      //    `reverse_was_blocked_=true` になる → 次回の抑止（suppress_allowed）が
      //    自分で無効化される → また打ち切る。実測（クラウド run32）の後退到達距離は
      //    **0.35 / 0.47 / 1.01 / 1.02m** で、kReverseProgressM=1.0 の前後に張り付いていた。
      //    打ち切られた距離は「後退の能力」の測定になっていない。
      // memory: escape_heading_abort_truncates_the_reverse（MPC 構成で記録した機構が
      //         MPPI 構成でも生きていることを run32 で確認）
      const bool skip_on_abort =
        get_bb_double(config().blackboard,
                      "param_escape_reverse_blocked_skip_on_abort", 0.0) > 0.5;
      if (!(heading_abort && skip_on_abort)) {
        reverse_was_blocked_ = (rev_moved < kReverseProgressM);
      }
      in_reverse_phase_ = false;
      has_reverse_start_yaw_ = false;
      phase_elapsed_ = 0.0;
      forward_start_x_ = ego_x;
      forward_start_y_ = ego_y;
    }
  } else if (phase_elapsed_ >= forward_sec && reverse_sec > 0.0) {
    // 【進捗で判定する】前進できているなら後退へ戻さない。時間だけで戻していた頃は、
    // 前進脱出が毎回停止状態から10km/h上限で加速するため forward_sec 内に
    // stuck解除速度(1.0m/s)へ届かず、進んでいる最中に引き戻されて延々と切り返しを
    // 繰り返していた（前方が空いていても発生する。3台走行で22サイクルを実測）。
    // 【逆走を「進捗」と数えない・2026-08-06 実測で追加】
    // moved は変位の *大きさ* だけで向きを見ていない。コース向きから 90度以上
    // ずれたまま走っても「進めている」と判定され、前進が continue され続ける。
    // 実測(ブロックハーネス 20260806-224429): 脱出中の車体向きはコース向きから
    // 中央 120度ずれ、55%の時間で90度超のまま、弧長で 66m→23m と **63m 逆走**した。
    // 向きが壊れているなら、それは進捗ではなく切り返しをやり直すべき状態。
    const double moved = std::hypot(ego_x - forward_start_x_, ego_y - forward_start_y_);
    const double e_psi_fwd = get_bb_double(config().blackboard, "ego_heading_error", 0.0);
    const bool wrong_way = std::abs(e_psi_fwd) > kWrongWayHeading;
    if (wrong_way) {
      static rclcpp::Clock ww_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), ww_clock, 1000,
                           "🔄 コース向きから%.0f度ずれている。前進%.1fmは進捗と見なさず切り返す",
                           std::abs(e_psi_fwd) * 180.0 / M_PI, moved);
    }
    phase_elapsed_ = 0.0;
    // 【この前進が塞がっていたかを覚える】次に後退へ入ったとき、heading_abort に
    // 打ち切らせてよいかの判定に使う（詳細は上の heading_abort のコメント）。
    // wrong_way（進めてはいるが逆向き）は「前進が使える」状態なので塞がりには数えない。
    forward_was_blocked_ = (moved < forward_progress_m);
    if (moved < forward_progress_m || wrong_way) {
      in_reverse_phase_ = true;
      has_reverse_start_yaw_ = false;
      ++reverse_cycles_;
    } else {
      // 進めているので前進を継続し、次の区間をあらためて評価する。
      forward_start_x_ = ego_x;
      forward_start_y_ = ego_y;
    }
  }

  if (in_reverse_phase_) {
    // 【後退中の操舵】まっすぐ下がると車体の向きが変わらないので、前進を再開した
    // 瞬間に同じ壁・同じ車へ戻ってしまう（実測でこのループを確認）。コース中心線へ
    // 戻る向きへ切る。後退時は操舵の効きが前進と逆で、左に切ると車首は右を向く
    // （ヨーレート = v*tan(delta)/L, 後退で v<0 のため符号が反転する）。中心線より
    // 左(ego_lat>0)にいるなら車首を右へ向けたいので左に切る＝符号は ego_lat と同じ。
    // 失敗を重ねるほど深く切る。ego_lat が小さい（＝中心線付近で他車に閊えている）と
    // 比例項だけではほぼ直進後退になり、向きが変わらないまま同じ場所へ戻ってしまう。
    const double escalate = std::min(1.0 + 0.5 * static_cast<double>(reverse_cycles_), 2.5);
    // 【向きを最優先で戻す・2026-07-29】横ずれ(ego_lat)だけで舵を決めていたため、
    // 車が逆を向いた状態からは復帰できなかった（横ずれが小さいと舵もほぼ0で、
    // 切り返しても向きが変わらない。実測 run 20260729-223911 で25回スタック）。
    // 進行方向のズレ e_psi があるときはそちらを主項にする。前進で e_psi>0（左へ
    // 向き直すべき）なら左に切る＝正。後退は効きが逆なので符号を反転する
    // （ヨーレート = v*tan(delta)/L, v<0）。|e_psi|>90度なら舵は飽和し、
    // 後退＋前進の繰り返しが自然と切り返し（3点ターン）になる。
    const double e_psi = get_bb_double(config().blackboard, "ego_heading_error", 0.0);
    const double fwd_equiv = kHeadingRecoverGain * e_psi - reverse_steer_gain * ego_lat * escalate;
    // 【向きを変えて試す】舵は reverse_steer_max(0.45rad) で飽和するので、
    // ゲインを上げても操作は一切変わらない。同じ場所で失敗を繰り返しているなら
    // **逆へ切る**のが唯一の実質的な変化で、後退後の車首の向きが変わる。
    const double flip = kEscapePatterns[escape_pattern_].steer_scale;
    double steer = std::clamp(-fwd_equiv * flip, -reverse_steer_max, reverse_steer_max);

    // 【後退で回りすぎない】後退中のヨー変化は Δψ = s*tan(delta)/L で、
    // ホイールベース1.087mだと 舵0.45rad のまま4m下がるだけで約102度回る。
    // 後退距離を2->4mへ倍にした結果、1回の後退で車体が真横〜逆向きまで
    // 回ってしまい、そのまま逆走→復帰不能になっていた（利用者の目視報告と一致）。
    // このフェーズで既に振れたヨー角が上限に達したら、以降は舵を戻して
    // まっすぐ下がる（下がる距離は稼ぎつつ、向きは壊さない）。
    const double swept = std::abs(std::remainder(ego_yaw - reverse_start_yaw_, 2.0 * M_PI));
    if (swept >= kMaxReverseYaw) {
      steer = 0.0;
      static rclcpp::Clock swept_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), swept_clock, 1000,
                           "↪️ 後退の回頭を打ち切り: 既に%.0f度回った(上限%.0f度)ので直進で下がる",
                           swept * 180.0 / M_PI, kMaxReverseYaw * 180.0 / M_PI);
    }
    // 【向きが壊れたら型より復帰を優先する・2026-08-06 実測で追加】
    // 上の swept はフェーズ内の回頭量なので、episode をまたぐと基準ごと消える。
    // 型1/3 は舵を反転させる（flip=-1）ため、コース向きから外れる方向へ回し続ける
    // ことがある。実測で車体向きが中央120度ずれて63m逆走した。
    // コース向きからのずれが大きいときは、型を無視して向きを戻す向きに切る。
    // 後退のヨーレートは前進と逆符号なので、前進相当 kHeadingRecoverGain*e_psi の
    // 符号を反転したものが「向きを戻す舵」になる。
    if (std::abs(e_psi) > kHeadingRecoverLimit) {
      // 【向き戻しのときだけ舵の上限を開く・2026-08-12 race109 の実測で追加】
      // reverse_steer_max は 2026-08-05 に 0.45 -> 0.15rad へ絞られた（後退中の据え切りで
      // 回りすぎ、前進再開時に別方向を向いて逆走する事象への対策）。その判断は
      // 「向きがまだ概ね合っている」場面では正しいが、**既に大きく崩れた場面では
      // 逆に復帰を不可能にしていた**。
      // race109(敗/4.72周) の実測: T4 で車体がコース向きから **-74度** ずれたまま
      //   t=143.0-147.7 v=0.00 off=+0.93  （5秒間そのまま）
      //   t=148.2-151.8 後退     off +0.96 -> **+4.92**（横へ4m出るだけ）
      //   t=152.3-155.9 前進     off +4.83 -> +0.67（元へ戻るだけ）
      // s は 177.9 -> 177.0 -> 177.9 で正味ゼロ。これを 141秒 繰り返した。
      // このとき本分岐は動いており steer は 0.15rad に**飽和**していた。足りないのは
      // 判断ではなく舵の権限。
      // ★後退中の実効回頭は自転車モデルの約1/3（実測: 予測-21.2度に対し実測-4.1度、
      //   相関 +0.92）。0.15rad では 3.4m 下がっても実測 4度 しか回らず、74度を戻すには
      //   60m 以上の後退が要る。0.45rad なら 1フェーズ約23度で、3回で戻せる。
      // ⚠️ 過回転は上の swept >= kMaxReverseYaw(40度) が引き続き打ち切るので、
      //    2026-08-05 の事象（1回の後退で真横〜逆向きまで回る）は再発しない。
      // ⚠️ この上限は |e_psi| > 60度 のときにしか使われない。通常の後退は 0.15 のまま。
      // heading_recover_steer_max を reverse_steer_max と同じ値にすれば従来動作へ戻る。
      // ★2026-08-12 第2版: ここで舵を開くのは**誤り**だった。
      //   第1版は |e_psi|>60度 のとき上限を 0.15->0.45 に開いたが、2台ハーネスの
      //   1ペア目で 40度安全弁が 0->24回、スタック検知が 1->13回 に増えた。
      //   race113 の実測がその理由を示している: T8 で同じ場所（x が0.1m、y が0.8mしか
      //   動かない）に留まったまま、スタック検知20回のあいだに車体の向きだけが
      //     -3.4度 -> -44.3 -> -73.3 -> -88.2 -> **-110.2度**
      //   と進行した。**脱出そのものが、動けない車をその場で回している。**
      //   回りすぎている機構に舵の権限を足せば悪化するのは必然だった。
      //   → 舵は絞ったまま（Gemini助言「後退は直進〜微小角(10-15度)に留め、
      //     向きの修正は前進で行う」とも一致。現状 0.15rad=8.6度 は既にその範囲）。
      steer = std::clamp(-kHeadingRecoverGain * e_psi, -reverse_steer_max, reverse_steer_max);
      static rclcpp::Clock hr_clock(RCL_STEADY_TIME);
      RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), hr_clock, 1000,
                           "↩️ コース向きから%.0f度ずれ。型%dを無視して向きを戻す舵 %.2frad で下がる",
                           std::abs(e_psi) * 180.0 / M_PI, escape_pattern_, steer);
    }
    if (reverse_cycles_ >= 2 && std::abs(steer) < 0.15) {
      // 何度も失敗していて、なお操舵がほぼ0なら向きを変えられていない。
      // 中心線側（ego_lat の符号）へ最低限の切れ角を与える。
      steer = (ego_lat >= 0.0 ? 1.0 : -1.0) * 0.25;
    }
    // 【深い楔では後退の舵を殺す・2026-08-18】既定 1.0 ＝ 挙動不変。0.0 で有効。
    // cloud162（0.15周・465秒の楔）の解剖: |e_psi|>60度 の楔では上の「向きを戻す舵」
    // 分岐が**毎回**上書きするため、5種の型（直進・逆向き）は計算されるだけで
    // **一度も車輪に届かない**（実測: 型は39回回ったのに舵の符号は58回連続同一、
    // 後方6.15m空きで物理閉塞なし、Δ|e_psi| +14.6度/回・悪化率100%）。
    // 「後退で向きを直そうとする」こと自体が回転の駆動源＝リミットサイクルの発生器。
    // [[escape_reverse_must_not_fix_heading]]「向きの修正は前進で行う」と、
    // race178 の他チーム（復帰24/24が Δ|e_psi| +0.7度＝**回さずに**下がって2.8秒で完了）
    // に整合する。幾何の単体試験でも cloud162 の実姿勢12点すべてで舵0の後退が
    // 5m 完走（Δyaw 0）を確認済み（wedge_escape_sim.py）。
    // ⚠️ スケール対象はこの「深い楔」のときだけ。|e_psi|<=60度 の通常の後退
    // （型・中心線側の最低舵）は従来どおり。
    // ⚠️ 上の cycles>=2 の±0.25 フォールバックも楔では同符号源になるので一緒に殺す。
    {
      const double rev_hr_scale =
        get_bb_double(config().blackboard, "param_escape_reverse_heading_scale", 1.0);
      if (std::abs(e_psi) > kHeadingRecoverLimit && rev_hr_scale < 1.0) {
        steer *= rev_hr_scale;
      }
    }
    config().blackboard->set("reverse_request", true);
    config().blackboard->set("reverse_steer", steer);
    config().blackboard->set("escape_direction", -1.0);
    // 後退中の軌道は使われない（mpc_controllerがMPCごと迂回する）が、下流が空の
    // トピックを見ないようベース軌道をそのまま流しておく。
    config().blackboard->set("traj_source", std::string("🆘Escape(制動)"));
    config().blackboard->set("output_trajectory", *base_traj_ptr);
    static rclcpp::Clock reverse_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                         reverse_clock, 500,
                         "🔙 スタック脱出: 後退中 (%.1f/%.1fs≒%.1fm, cycle=%d, "
                         "ego_lat=%.2fm, steer=%.3frad)",
                         phase_elapsed_,
                         reverse_sec_eff,
                         reverse_sec_eff * kAwsimReverseSpeedCap,
                         reverse_cycles_, ego_lat, steer);
    return BT::NodeStatus::SUCCESS;
  }

  double applied = get_bb_double(config().blackboard, "applied_offset", 0.0);

  // 新規のスタック episode 開始（直前までオフセット0=通常走行だった）ならアンカーを固定する。
  if (std::abs(applied) < 1e-3) {
    anchor_x_ = ego_odom_ptr->pose.pose.position.x;
    anchor_y_ = ego_odom_ptr->pose.pose.position.y;
    has_closest_idx_hint_ = false;
  }

  // 【エスカレーション】同じ強さの切り返しを繰り返しても抜けられない場面が実測で多く
  // （最大227秒＝50サイクル以上を空費）、失敗するたびに横オフセットを強める。人間が
  // 「もっと大きく切り返す」のと同じで、反復回数ではなく1回の実効量を増やす方が効く。
  const double escalation = std::min(1.0 + 0.5 * static_cast<double>(reverse_cycles_), 2.5);
  escape_offset *= escalation;

  // 【脱出方向】escape_side=0 は自動。参照経路を「自車が外れている側と逆」へずらすと、
  // MPCの目標が壁から離れる方向へ動き、自車は中心線へ引き戻される。固定で常に右へ
  // ずらしていた頃は、右の壁に当たったときにさらに右へ寄せてしまっていた。
  double side = escape_side;
  // 相手が脱出の邪魔になる位置に居るか。居なければ下で参照線を目標にする。
  bool rival_near_for_escape = false;
  if (std::abs(side) < 1e-3) {
    // 【空いている側へ逃げる・2026-07-29】以前は「自車が外れている側の逆」＝常に
    // 中心線へ戻る向きだった。コリドーは左右非対称（実測 ub 最大4.0m / lb 最小-2.4m）
    // なので、中心線側が狭い場合はわざわざ狭い方へ突っ込むことになる。前方車が
    // 居ればなおさらで、実際に「空いている方向に進まない」症状として観測された。
    // 自車位置から左右それぞれに実際に残っている幅を出し、広い方を選ぶ。
    // 前方が近い相手が居る側はその幅から差し引く（相手の居る側へは逃げない）。
    const double ub = get_bb_double(config().blackboard, "corridor_ub", 99.0);
    const double lb = get_bb_double(config().blackboard, "corridor_lb", -99.0);
    const double margin = get_bb_double(config().blackboard, "param_corridor_margin", 0.8);
    double room_left = (ub - margin) - ego_lat;
    double room_right = ego_lat - (lb + margin);

    // 【車体基準の実測に差し替える・2026-08-04】
    // 上の2行は参照線を基準にした量で、先読み窓の最小値から固定マージンを引き、
    // **自車の向きを一切見ていない**。脱出中はまさに車がラインから外れて向きも
    // 狂っている場面なので、この投影が最も当てにならない。
    // レース25の脱出中87件を占有格子の実測と突き合わせた結果:
    //   信じた値 左 -0.19m / 右 1.56m   実測 左 8.00m(上限) / 右 5.60m
    //   物理的に広い側を当てられたのは **47%(41/87)** ＝コイン投げと同じ
    // mpc_controller が占有格子（他車も焼き込み済み）から車体基準で測った値が
    // 届いていればそちらを使う。届いていなければ -1 が入るので従来のまま。
    const double fs_l = get_bb_double(config().blackboard, "free_space_left", -1.0);
    const double fs_r = get_bb_double(config().blackboard, "free_space_right", -1.0);
    const bool use_measured =
      get_bb_double(config().blackboard, "param_use_measured_free_space", 0.0) > 0.5;
    if (use_measured && fs_l >= 0.0 && fs_r >= 0.0) {
      room_left = fs_l - margin;
      room_right = fs_r - margin;
    }

    bool rival_valid = false;
    double rival_gap = std::numeric_limits<double>::max();
    double rival_lat = 0.0;
    config().blackboard->get("front_vehicle_valid", rival_valid);
    config().blackboard->get("front_vehicle_gap", rival_gap);
    config().blackboard->get("front_vehicle_lateral", rival_lat);
    rival_near_for_escape = (rival_valid && rival_gap < kEscapeRivalRange);
    if (rival_valid && rival_gap < kEscapeRivalRange) {
      if (rival_lat > ego_lat) {
        room_left = std::min(room_left, rival_lat - ego_lat - kEscapeRivalWidth);
      } else {
        room_right = std::min(room_right, ego_lat - rival_lat - kEscapeRivalWidth);
      }
    }
    // 【一度決めた側を保持する・2026-08-06 実測で追加】
    // ここは長らく毎tickの単純比較だった。左右の空きは1tickの投影値なので細かく
    // 揺れ、実測では判定61回中10回(17%)で左右が反転し、最短 1.0秒 で逆へ切り替えて
    // いた（本番 autoware(29).log / ブロックハーネスとも同じ割合）。しかも判定の
    // 12〜21% は **左右とも空きがマイナス**＝どちらも通れない状態で、その大小を
    // 比べているだけだった。1秒ごとに逆へ舵を切れば車は左右に振れて前へ出ない。
    // 側は episode ごとに固定し、反対側が kSideSwitchMarginM 以上広い状態が
    // kSideSwitchHoldSec 続いたときだけ乗り換える。
    // 【1.0m/1.0秒では足りなかった・2026-08-09 race66 の実測で強化】
    // 壁への接触を1件ずつ分類したところ、**全部がリカバリー中の這い速度**だった:
    //     race66 の壁接触4件 直前速度 1.14 / 1.10 / 1.17 / 1.20 m/s
    //     いずれも T8 の s=277-280、10〜20秒おきに同じ場所で再発
    //     （他車との接触は 6.5m/s で起きており、速度域がはっきり分かれている）
    // 原因は脱出方向の反転。race66 の T8 で:
    //     t=298.8 🧭 脱出方向=右 (左の空き3.65m / 右の空き6.60m)
    //     t=304.0 🧭 脱出方向を 左 へ変更（反対側が 2.40m 広い状態が 1.1秒続いた）
    //     t=304.2 🧭 脱出方向=左 (左の空き4.30m / 右の空き1.90m)  ← 右が5秒で 6.60->1.90m
    //     t=306.4 前進フェーズは 3.1秒で 0.01m しか進まず -> 諦め
    // **車はほとんど動いていないのに右の空きが 4.7m 変わっている**＝実際の空間ではなく
    // 測定のノイズ。free_space_* は車体の真横へレイを飛ばして測るので、コーナーでは
    // 走行可能な方向ではなく内側の壁を返す（この弱点は 2026-08-01 に記録済みで、
    // これを上限に使ったときはペナルティ 6->15件に悪化して差し戻している）。
    // その値で 1秒ごとに舵を反転させれば、車は左右に振られて（実測 ego_lat が
    // -1.18 -> +1.02 -> -1.21m）そのたびに壁へ寄る。
    //
    // 上位チーム(race62)は壁から 1.12m より近づいた瞬間が一度も無く、壁接触0件。
    // こちらは最小 0.10-0.72m。
    //
    // マージンと保持時間を上げ、さらに「乗り換え先に実際に空きがあること」を要求する。
    // 後者は元のコメントが記録している「判定の12〜21%は左右とも空きがマイナス＝
    // どちらも通れないのに大小を比べているだけ」への直接の対処。
    // 2.0/3.0 に戻せば従来動作（1.0/1.0）へは param で戻せる。
    const double kSideSwitchMarginM =
      get_bb_double(config().blackboard, "param_escape_side_switch_margin_m", 1.0);
    const double kSideSwitchHoldSec =
      get_bb_double(config().blackboard, "param_escape_side_switch_hold_sec", 1.0);
    const double raw_side = (room_left >= room_right) ? 1.0 : -1.0;
    if (std::abs(latched_side_) < 1e-3) {
      latched_side_ = raw_side;
      side_switch_elapsed_ = 0.0;
    } else if (raw_side != latched_side_) {
      const double better =
        (raw_side > 0.0) ? (room_left - room_right) : (room_right - room_left);
      const double room_target = (raw_side > 0.0) ? room_left : room_right;
      if (better >= kSideSwitchMarginM && room_target > 0.0) {
        side_switch_elapsed_ += dt;
        if (side_switch_elapsed_ >= kSideSwitchHoldSec) {
          RCLCPP_WARN(rclcpp::get_logger("bt_navigator"),
                      "🧭 脱出方向を %s へ変更（反対側が %.2fm 広い状態が %.1f秒続いた"
                      "／要求 %.2fm・%.1f秒, 乗り換え先の空き %.2fm）",
                      raw_side >= 0.0 ? "左" : "右", better, side_switch_elapsed_,
                      kSideSwitchMarginM, kSideSwitchHoldSec, room_target);
          latched_side_ = raw_side;
          side_switch_elapsed_ = 0.0;
        }
      } else {
        side_switch_elapsed_ = 0.0;
      }
    } else {
      side_switch_elapsed_ = 0.0;
    }
    side = latched_side_;
    static rclcpp::Clock side_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), side_clock, 1000,
                         "🧭 脱出方向=%s (左の空き%.2fm / 右の空き%.2fm, ego_lat=%.2fm)",
                         side >= 0.0 ? "左" : "右", room_left, room_right, ego_lat);
  }
  // 【周りに車が居ないなら参照線へ戻る・2026-08-08 実測で追加】
  // 参照線は設計上どこでも壁から最低 1.79m（T4/T8 は 2.15〜2.30m）空いており、
  // **周囲に車が居ないときは定義により最も安全な逃げ場**。ところがここは相手の
  // 有無に関わらず必ず ±escape_offset だけ横へ振っていたので、せっかく余裕の
  // 保証がある線を捨てて、脇へ寄る動きになっていた。
  //
  // race46 の脱出14件で「いま居る場所の壁余裕」と「参照線上に戻った場合」を
  // 占有格子で比較した実測:
  //     本当に詰まっている場面(現在<1.6m) 4件 … +1.21 / +1.77 / +2.57 / +2.85m
  //     余裕がある場面(現在>2.0m)        10件 … -0.20 〜 +0.72m（ほぼ横ばい）
  //   壁まで 0.45〜0.73m で刺さっていた t=388〜390 で、参照線は 3.30m 空いていた。
  //   **危ないときほど利得が大きい**という、狙いどおりの形をしている。
  //
  // 低速で参照線を正確になぞるとイン壁に寄る問題（config.yaml の low_speed_widen
  // 参照）とは別で、あちらは「線の上を走ると壁に寄る」、こちらは「線から外れて
  // 刺さったときにどこを目指すか」。刺さった位置より線の上のほうが広い。
  // 相手が近くに居るときは従来どおり、その相手を避ける側へ振る。
  double target_offset = (side >= 0.0 ? 1.0 : -1.0) * std::abs(escape_offset);
  if (!rival_near_for_escape) {
    target_offset = 0.0;
    static rclcpp::Clock ref_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), ref_clock, 1000,
                         "🧭 周りに車が居ないので参照線へ戻る（ego_lat=%.2fm）", ego_lat);
  }
  {
    const double ub = get_bb_double(config().blackboard, "corridor_ub", 99.0);
    const double lb = get_bb_double(config().blackboard, "corridor_lb", -99.0);
    const double margin = get_bb_double(config().blackboard, "param_corridor_margin", 0.8);
    target_offset = std::clamp(target_offset, lb + margin, ub - margin);
  }
  applied = rate_limit(applied, target_offset, offset_rate * dt);
  config().blackboard->set("applied_offset", applied);

  size_t new_closest_idx = 0;
  Trajectory out = build_offset_trajectory(
    *base_traj_ptr,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
    applied, maneuver_length,
    anchor_x_, anchor_y_,
    has_closest_idx_hint_, closest_idx_hint_, &new_closest_idx);
  closest_idx_hint_ = new_closest_idx;
  has_closest_idx_hint_ = true;

  // 【前進フェーズもMPCを迂回して直接操舵する】参照線をずらしてMPCに追従させる方式では、
  // steer_rate_max=0.35rad/s の制約で脱出用の舵角に達するまで約1.3秒かかり、
  // 切り返しの前進区間がほぼ舵の立ち上がりだけで終わってしまう。さらにQPが
  // infeasible化しやすい姿勢（壁際・大きな横ずれ）でこそ脱出が必要なのに、
  // その状況が一番MPCの苦手な条件になる。脱出中は後退と同じく直接指令に切り替える。
  // 前進時は操舵の効きが後退と逆なので、中心線へ戻すには ego_lat と逆符号に切る。
  {
    // 後退フェーズと同じ「前進換算の舵」を使う（あちらは符号を反転して使う）。
    // 向きのズレ e_psi を主項にしないと逆向きから復帰できない。上のコメント参照。
    const double e_psi = get_bb_double(config().blackboard, "ego_heading_error", 0.0);
    // 【向きを直すのは前進側・2026-08-12】後退の舵は壁から離れるためだけに使い（微小角）、
    // 姿勢の回復は前進で行う（Gemini助言と同旨、かつ後退の実効回頭が1/3しかない実測にも合う）。
    // |e_psi| が大きいときだけ上限を開く。小さいときは従来どおり reverse_steer_max。
    // 【閾値を60度から下げる・2026-08-13 race124/125 の実測で追加】
    // ここは「向きを直すのは前進側」という設計の中心なのに、上限を開く条件が
    // kHeadingRecoverLimit(60度) に固定されていた。60度未満では上限が
    // reverse_steer_max(=0.15rad=**8.6度**) のままで、欲しい舵 kHeadingRecoverGain*e_psi
    // に全く届かない。実測（race125、脱出の前進フェーズ75件。後退相の混入は13%）:
    //     ヨー誤差 10-20度 (22件): |舵指令| 中央 **0.150rad**  実車速 中央 -0.03
    //     ヨー誤差 20-45度 (24件): |舵指令| 中央 **0.150rad**  実車速 中央 +0.03
    //     ヨー誤差 45-90度 (20件): |舵指令| 中央  0.148rad     実車速 中央 +0.22
    //   ＝ 9〜60度のあいだ、ずれ角にかかわらず 8.6度で飽和している。30度ずれていれば
    //     0.52rad 欲しいところを 0.15rad しか出せない（3.5倍不足）。
    //   利用者の目視報告「バックした後ステアリングを切れば復帰できるのに、
    //   再度まっすぐ壁に追突する」と一致する。60度に達する頃には既に楔になっている。
    // ⚠️ 2026-08-12 に否決されたのは **後退の舵** を開く案（後退は実効回頭が1/3で
    //    回しすぎる）。ここは前進なので別物。後退側(上の分岐)は 0.15 のまま触らない。
    // escape_forward_steer_open_deg を 60 に戻せば従来動作。
    const double fwd_open_deg = get_bb_double(
      config().blackboard, "param_escape_forward_steer_open_deg", 60.0);
    const double fwd_open_rad = (fwd_open_deg > 0.0)
      ? fwd_open_deg * M_PI / 180.0 : kHeadingRecoverLimit;
    const double fwd_max =
      (std::abs(e_psi) > fwd_open_rad)
        ? std::max(reverse_steer_max, heading_recover_steer_max)
        : reverse_steer_max;
    // 【向きの階段・2026-08-19】既定 0 ＝ 無効。連続諦め k 回目の前進相は
    // 目標向きを step[deg] の倍数だけずらす。振幅は 1,2,3,4 を巡回させて有界にする。
    // 根拠: race197 = s=70 で468秒の諦めサイクル。試行36回の正味変位/経路比
    // 中央0.10・78%が<0.3 ＝ **毎回同じ往復で正味ゼロ**（実測で確認済み）。
    // [[bounded_escape_becomes_limit_cycle]]「効くのは試行のたびに何かを変える設計」の、
    // 変える対象を「量」でなく**「向き」**にした版（streak距離延長の反証を踏まえる）。
    // ⚠️ k は青天井にしてはいけない: リセット条件 moved>=2.0 は楔では正味変位が
    // 中央0.13m のため約2%しか成立せず、k は中央24・最大49 まで育つ（ピア実測）。
    // k×step をそのまま足すと偏差が中央245度・最大490度となり、舵がクランプに
    // 張り付いて片側全開の円運動＝[[wedge_reverse_spins_with_full_steer]]を前進相で
    // 再演する。振幅を 4 で巡回させ、上限を 4×step（step=15度なら60度＝fwd_open_deg
    // と同じ土俵）に抑える。
    // ⚠️ 後退相は触らない（revsteer=直進後退を維持）。前進相の狙い先だけ変える。
    double e_psi_eff = e_psi;
    {
      const double step_deg = get_bb_double(
        config().blackboard, "param_escape_attempt_heading_step_deg", 0.0);
      double chain = 0.0;
      config().blackboard->get("escape_giveup_chain", chain);
      const int k = static_cast<int>(chain);
      if (step_deg > 0.0 && k > 0) {
        const int m = ((k - 1) % 4) + 1;  // 1,2,3,4,1,2,3,4,... で有界
        const double off = ((k % 2) ? -1.0 : 1.0) * m * step_deg * M_PI / 180.0;
        e_psi_eff = e_psi + off;
        static rclcpp::Clock stair_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), stair_clock, 1000,
                             "🪞 向きの階段: k=%d m=%d offset=%+.0f度（e_psi %.0f→%.0f度）",
                             k, m, off * 180.0 / M_PI,
                             e_psi * 180.0 / M_PI, e_psi_eff * 180.0 / M_PI);
      }
    }
    double fwd_steer = std::clamp(
      kHeadingRecoverGain * e_psi_eff - reverse_steer_gain * ego_lat * escalation,
      -fwd_max, fwd_max);

    // 【前進相にもログを出す・2026-08-19】後退相には `🔙 スタック脱出: 後退中`
    // (下の 1289 行) があるのに前進相には対応する行が無く、**grep で相を数えると
    // 「前進0行」という誤った像が出る**。実際 race197 の解析で「340秒ずっと後退」と
    // 誤読され、そこから「出荷中の revsteer が効いていない」という重い仮説まで
    // 立った（どちらも後にコードで棄却）。舵 0.450rad の正体は
    // heading_recover_steer_max で、|e_psi| > escape_forward_steer_open_deg のとき
    // だけ開く**前進相の設計値**だった。後から相を判定できるよう、e_psi と fwd_max を
    // 必ず含める（20度の閾値をまたいだかが読める）。後退側と対称に既定で出す。
    {
      static rclcpp::Clock fwd_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), fwd_clock, 1000,
                           "🔜 スタック脱出: 前進中 (e_psi=%.0f度, fwd_max=%.2frad, "
                           "舵=%.3frad, ego_lat=%.2fm)",
                           e_psi * 180.0 / M_PI, fwd_max, fwd_steer, ego_lat);
    }

    // 【経路追従に差し替える】out は既に「避ける側」へずらした経路なので、そこへ
    // 繋ぐ曲線の上を追えば、避ける向きと戻る向きが1本で表せる。
    if (get_bb_double(config().blackboard, "param_escape_use_return_path", 0.0) > 0.5) {
      const auto & q = ego_odom_ptr->pose.pose.orientation;
      const double ego_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      const double blend = std::clamp(std::abs(ego_lat) * kReturnPathLenPerM,
                                      kReturnPathMinLen, kReturnPathMaxLen);
      const Trajectory ret = build_return_trajectory(out, ego_x, ego_y, ego_yaw, blend);
      // 注視点: 自車から kEscapeLookaheadM 以上離れた最初の点。無ければ末尾。
      const size_t i0 = nearest_index(ret, ego_x, ego_y);
      const size_t n = ret.points.size();
      size_t li = i0;
      for (size_t k = 1; k <= n; ++k) {
        const auto & pk = ret.points[(i0 + k) % n].pose.position;
        if (std::hypot(pk.x - ego_x, pk.y - ego_y) >= kEscapeLookaheadM) {
          li = (i0 + k) % n;
          break;
        }
      }
      const auto & lp = ret.points[li].pose.position;
      const double dx = lp.x - ego_x, dy = lp.y - ego_y;
      // 車体座標へ（左が正）。Pure Pursuit: delta = atan2(2*L*y, d^2)
      const double yl = -std::sin(ego_yaw) * dx + std::cos(ego_yaw) * dy;
      const double d2 = dx * dx + dy * dy;
      if (d2 > 1e-3) {
        fwd_steer = std::clamp(std::atan2(2.0 * kEscapeWheelBaseM * yl, d2),
                               -reverse_steer_max, reverse_steer_max);
      }
    }
    config().blackboard->set("reverse_request", true);   // = 脱出指令が出ている
    config().blackboard->set("reverse_steer", fwd_steer);
    config().blackboard->set("escape_direction", 1.0);
  }

  // 再衝突を避けるため低速に制限する。後退はMPC側がv_min=0固定のため非対応。
  // 【前方が塞がっているなら前進の速度を出さない・2026-08-23】
  // ⚠️【2026-08-24 訂正】「既定 0 ＝無効」と書いてあったが**事実と違う**。
  //    reference.launch.xml:264 が `$(env ESCAPE_FWD_GATE 2.0)` を無条件に渡すので
  //    **既定 2.0m で有効**。この註釈を信じて「死んでいる」と誤読していた。
  // 【2.0 → 0.9 へ・ピアの解析 run50-55】6走行17発火の前方空きは
  //    0.00 0.00 0.00 0.15 0.50 0.55 0.85 | 1.05 1.35 1.45 1.60 1.60 1.65 1.65 1.90 1.95 1.95
  //    ＝ **10件(59%) は 1.0m 以上空いているのに 0指令**。前バンパー基準なので
  //    1.9m あれば前進できる。本当に詰まっている 0.0-0.85m だけを止める。
  // ⚠️ 実測（クラウド run32・219秒の復帰）: `🛣️ 前方の空き 0.60m` を**自分で測って
  //    publish している**のに、前進相は指令 +2.000m/s・舵 -0.450rad を出し続けていた
  //    （実速は 0.000〜0.003）。壁へ全開で押し付けるだけの時間になっていた。
  //    後方には 2.56m 空いていた。
  // `escape_forward_clear_m` は bt_navigator_node.cpp:3564 で**既に publish 済み**。
  // 新しい測定は要らず、既にある値を条件に足すだけ。
  // ⚠️ 相を飛ばすのではなく**速度だけ止める**。相の状態機械を触らないので
  //    「両方塞がって出られない」を作らない（相はタイムアウトで後退へ戻る）。
  float speed_cap_mps = static_cast<float>(escape_speed_kmh / 3.6);
  if (!in_reverse_phase_) {
    const double fwd_gate =
      get_bb_double(config().blackboard, "param_escape_forward_clear_gate_m", 0.0);
    if (fwd_gate > 0.0) {
      const double fwd_clear =
        get_bb_double(config().blackboard, "escape_forward_clear_m", 99.0);
      if (fwd_clear < fwd_gate) {
        speed_cap_mps = 0.0f;
        static rclcpp::Clock fg_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), fg_clock, 1000,
                             "🚧 前方 %.2fm (<%.2fm) なので前進の速度を出さない",
                             fwd_clear, fwd_gate);
      }
    }
  }
  for (auto & p : out.points) {
    if (p.longitudinal_velocity_mps > speed_cap_mps) {
      p.longitudinal_velocity_mps = speed_cap_mps;
    }
  }
  config().blackboard->set("traj_source", std::string("🆘Escape"));
  config().blackboard->set("output_trajectory", out);

  static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
  RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                       throttle_clock, 500,
                       "🆘 スタック脱出中: offset %.2f/%.2fm, speed_cap=%.1fkm/h",
                       applied, target_offset, escape_speed_kmh);
  return BT::NodeStatus::SUCCESS;
}

// =====================================================================
// FollowBaseTrajectoryAction (通常巡航 + レーン復帰)
//   目標オフセット=0へレート制限で戻す。追い越し直後はここが復帰動作を担う。
// =====================================================================
FollowBaseTrajectoryAction::FollowBaseTrajectoryAction(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

BT::NodeStatus FollowBaseTrajectoryAction::tick()
{
  std::shared_ptr<Trajectory> base_traj_ptr;
  std::shared_ptr<nav_msgs::msg::Odometry> ego_odom_ptr;
  if (!config().blackboard->get("base_trajectory", base_traj_ptr) || !base_traj_ptr ||
      base_traj_ptr->points.empty() ||
      !config().blackboard->get("current_odom", ego_odom_ptr) || !ego_odom_ptr)
  {
    return BT::NodeStatus::FAILURE;
  }

  double offset_rate = 1.0;
  double maneuver_length = 25.0;
  getInput("offset_rate", offset_rate);
  getInput("maneuver_length", maneuver_length);
  const double dt = get_bb_double(config().blackboard, "tick_dt", 0.1);

  // 現在の横オフセットを目標へ向けてレート制限で戻す（＝滑らかなレーン復帰）。
  // 目標は通常0だが、低速でコーナーに居るときだけ外側へ寄せる（既定は無効）。
  // 詳細は low_speed_corner_target のコメント。
  double ls_target = low_speed_corner_target(
    config().blackboard, *base_traj_ptr,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
    get_bb_double(config().blackboard, "ego_speed", 0.0));
  // スタートダッシュの横オフセット（詳細は start_dash_target のコメント）。
  // ⚠️ Lane と Follow の両方に入れる。グリッド直後は Lane(素通し) -> Follow と
  //    移るので、片方だけだと切り替わった瞬間に目標が 0 に戻って寄せが解ける。
  {
    const double sd = start_dash_target(config().blackboard);
    if (std::abs(sd) > std::abs(ls_target)) {
      ls_target = sd;
      if (start_dash_side_held(config().blackboard, sd)) {
        // 寄せ先に真横の相手が居る。**いまの値を保つ**（0 へ戻さない）。
        ls_target = get_bb_double(config().blackboard, "applied_offset", 0.0);
        static rclcpp::Clock sh_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), sh_clock, 1000,
                             "🅿️ 発進の寄せを据え置き: 寄せ先(%s)に相手 "
                             "(縦%+.2fm 横%+.2fm)。いまの %.2fm を保つ",
                             sd >= 0.0 ? "左" : "右",
                             get_bb_double(config().blackboard, "start_dash_block_long", 0.0),
                             get_bb_double(config().blackboard, "start_dash_block_lat", 0.0),
                             ls_target);
      } else {
        // 影計測: 処置が OFF でも「据え置きが効くはずだった」秒を数えられるようにする。
        // ⚠️ 指令は一切変えない。被覆率（＝希釈率）の分母を両腕で同じ定義で取るため。
        if (start_dash_side_blocked(config().blackboard, sd)) {
          static rclcpp::Clock ss_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), ss_clock, 1000,
                               "📏影 発進の寄せ先(%s)に相手 (縦%+.2fm 横%+.2fm)。"
                               "据え置きは OFF なのでこのまま育てる",
                               sd >= 0.0 ? "左" : "右",
                               get_bb_double(config().blackboard, "start_dash_block_long", 0.0),
                               get_bb_double(config().blackboard, "start_dash_block_lat", 0.0));
        }
        static rclcpp::Clock sd_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), sd_clock, 1000,
                             "🏁 スタートダッシュ: 横へ %.2fm 出して前車を外す"
                             "（走行%.1fm, 前車gap=%.2fm）",
                             sd, get_bb_double(config().blackboard, "start_distance_m", 0.0),
                             get_bb_double(config().blackboard, "front_vehicle_gap", -1.0));
      }
    }
  }
  double applied = get_bb_double(config().blackboard, "applied_offset", 0.0);
  applied = rate_limit(applied, ls_target, offset_rate * dt);

  // 【復帰中もコリドーで頭打ちにする・2026-07-31 実測で追加】
  // ここは追い越し完了後にオフセットを 0 へ戻す唯一の経路だが、コリドーを一度も
  // 見ていなかった。offset_rate=1.5m/s に対し車速は 9m/s あるので、戻り切る前に
  // 数十m進む。クラウド実測(run 20260730-213455 t=292)では -0.90m を抱えたまま
  // 巡航速度(指令9.17m/s)で s=281m へ入り、壁まで1.33mまで寄って接触している。
  // その区間のコリドーは片側 1.95m しかなく、0.90m のオフセットは最初から入らない。
  // 戻る方向にしか動かないので、ここで縮める分には相手へ寄ることはない。
  {
    const double ub = get_bb_double(config().blackboard, "corridor_ub", 99.0);
    const double lb = get_bb_double(config().blackboard, "corridor_lb", -99.0);
    const double margin = get_bb_double(config().blackboard, "param_corridor_margin", 0.8);
    double bound_left = std::max(0.0, ub - margin);
    double bound_right = std::max(0.0, -lb - margin);
    // 【スタートダッシュ中だけ実測の真横レイで縛る・2026-08-10】
    // マップ由来のコリドーはグリッド直後の直線で右 2.0m しか申告せず、margin 0.8 を
    // 引いて 1.2m で頭打ちになる（実測では 0.85m しか出ていない）。course_map では
    // 右壁は 3.50m 先で、両チームが使う 2.5m は物理的に安全。
    // ⚠️ **前方**レイ(data[0]) は NPC を捉えないが、**真横**レイ(data[2]/[6]) は機能する
    //    （脱出のログで 右の空き -0.00m 〜 5.35m と壁を正しく報告している）。
    // ⚠️ 使うのはスタートダッシュが有効な30mの間だけ。通常走行のコリドーには触れない
    //    （2026-08-01 に真横レイを全区間の上限に使ってペナルティ 6->15件に悪化させた）。
    if (std::abs(start_dash_target(config().blackboard)) > 1e-3) {
      const double keep = get_bb_double(config().blackboard, "param_start_dash_wall_keep_m", 0.5);
      constexpr double kHalfWidth = 0.65;
      const double fs_l = get_bb_double(config().blackboard, "free_space_left", -1.0);
      const double fs_r = get_bb_double(config().blackboard, "free_space_right", -1.0);
      if (fs_l >= 0.0) { bound_left = std::max(bound_left, fs_l - kHalfWidth - keep); }
      if (fs_r >= 0.0) { bound_right = std::max(bound_right, fs_r - kHalfWidth - keep); }
    }
    applied = std::clamp(applied, -std::max(0.0, bound_right), std::max(0.0, bound_left));
  }
  config().blackboard->set("applied_offset", applied);

  // 【線から外れていたら繋ぎ経路を出す・2026-08-02 実測で追加】
  // 脱出が解除された直後、車は参照線から大きく外れた位置・向きで放り出される。
  // 空間MPC は弧長パラメータ化なので、横偏差と方位誤差が大きい状態からは
  // 目標へ寄る解を作れず、「クリアランスはあるのに前へ進まない」状態になる
  // （既存コメントでも「脱出動作そのものが線へ戻せていない」と自認済み）。
  // ベース軌道をそのまま渡すと車の居ない場所を追えと言うことになるので、
  // **いまの位置と向きから参照線へ滑らかに繋ぐ経路**を作って渡す。
  // 追従器はそれを素直に追うだけでよい。
  const double ego_lat_now = get_bb_double(config().blackboard, "ego_lateral_from_base", 0.0);
  if (std::abs(ego_lat_now) > kReturnPathLatThreshold) {
    const auto & q = ego_odom_ptr->pose.pose.orientation;
    const double ego_yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    // 繋ぐ距離は横ずれに比例させる（急に戻すと曲率が立ちすぎる）。
    const double blend = std::clamp(std::abs(ego_lat_now) * kReturnPathLenPerM,
                                    kReturnPathMinLen, kReturnPathMaxLen);
    // 【方位が壊れているときだけ始点接線を縮める・2026-08-11】
    // 低速かつ方位誤差が大きいときに限る。param_return_tangent_min <= 0 で従来動作。
    // 根拠と危険性は build_return_trajectory のコメントを参照。
    double tangent_scale = 1.0;
    {
      const double tmin =
        get_bb_double(config().blackboard, "param_return_tangent_min", 0.0);
      const double vmax =
        get_bb_double(config().blackboard, "param_return_tangent_max_speed", 2.0);
      if (tmin > 0.0) {
        const double ego_v = std::hypot(ego_odom_ptr->twist.twist.linear.x,
                                        ego_odom_ptr->twist.twist.linear.y);
        const double e_psi = get_bb_double(config().blackboard, "ego_heading_error", 0.0);
        if (ego_v <= vmax) {
          tangent_scale = std::clamp(std::cos(e_psi), tmin, 1.0);
          if (tangent_scale < 0.999) {
            static rclcpp::Clock tan_clock(RCL_STEADY_TIME);
            RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), tan_clock, 1000,
                                 "🧵 方位が%.0f度ずれ・%.1fm/s なので繋ぎ始めの接線を"
                                 "%.2f倍に縮める（古い姿勢に引っ張られない）",
                                 std::abs(e_psi) * 180.0 / M_PI, ego_v, tangent_scale);
          }
        }
      }
    }
    Trajectory ret = build_return_trajectory(
      *base_traj_ptr,
      ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
      ego_yaw, blend, tangent_scale);
    config().blackboard->set("traj_source", std::string("↩️Lane(復帰済)"));
    config().blackboard->set("output_trajectory", ret);
    static rclcpp::Clock ret_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), ret_clock, 1000,
                         "🧵 線から %.2fm 外れているので %.1fm かけて繋ぐ経路を出す",
                         ego_lat_now, blend);
    return BT::NodeStatus::SUCCESS;
  }

  if (std::abs(applied) < 1e-3) {
    // 完全に復帰済み：ベース軌道をそのまま出力（通常レーン走行）
    config().blackboard->set("traj_source", std::string("↩️Lane(素通し)"));
    config().blackboard->set("output_trajectory", *base_traj_ptr);
    return BT::NodeStatus::SUCCESS;
  }

  // まだ戻り途中：減衰していくオフセットで軌道を生成し、徐々にレーンへ戻す
  Trajectory out = build_offset_trajectory(
    *base_traj_ptr,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
    applied, maneuver_length,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y);
  config().blackboard->set("traj_source", std::string("↩️Lane(オフセット)"));
  config().blackboard->set("output_trajectory", out);

  static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
  RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"),
                       throttle_clock, 500,
                       "↩️ Returning to lane. Current offset: %.2fm", applied);
  return BT::NodeStatus::SUCCESS;
}

// =====================================================================
// FollowVehicleAction (車間追従：抜けない間は前方車に速度を合わせて張り付く)
// =====================================================================
FollowVehicleAction::FollowVehicleAction(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

BT::NodeStatus FollowVehicleAction::tick()
{
  std::shared_ptr<Trajectory> base_traj_ptr;
  std::shared_ptr<nav_msgs::msg::Odometry> ego_odom_ptr;
  if (!config().blackboard->get("base_trajectory", base_traj_ptr) || !base_traj_ptr ||
      base_traj_ptr->points.empty() ||
      !config().blackboard->get("current_odom", ego_odom_ptr) || !ego_odom_ptr)
  {
    return BT::NodeStatus::FAILURE;
  }

  // 追従対象が居ないなら何もしない。DrivingLayerのFallbackが通常巡航へ落とす。
  bool front_valid = false;
  config().blackboard->get("front_vehicle_valid", front_valid);
  if (!front_valid) {
    return BT::NodeStatus::FAILURE;
  }

  double target_gap = 6.0;
  double min_gap = 3.0;
  double gap_gain = 0.6;
  double max_follow_speed_kmh = 45.0;
  double open_rate = 1.5;
  double follow_hold_gap = kNoCloseGapM;
  double offset_rate = 1.0;
  double maneuver_length = 25.0;
  getInput("target_gap", target_gap);

  getInput("min_gap", min_gap);
  getInput("gap_gain", gap_gain);
  getInput("max_follow_speed", max_follow_speed_kmh);
  getInput("open_rate", open_rate);
  getInput("hold_gap", follow_hold_gap);
  getInput("offset_rate", offset_rate);
  getInput("maneuver_length", maneuver_length);

  // 【スタート窓では車間を開けにいかない・2026-08-01 本番実測で追加】
  // グリッドは全車が 1-4m で並ぶので、target_gap(9m) を保とうとすると
  // 発進直後に指令速度がゼロになる。実測(run 20260801-000646):
  //   9.7s 車間追従: gap=4.00m (target=9.00m) ego=3.26m/s -> v_cmd=0.00m/s
  // ブーストがスタート窓の免除で 8.5s に発火した直後にこれが入り、加速を自分で
  // 打ち消していた（0->8m/s に 151.8秒）。封鎖判定と TTC はスタート窓で緩めたのに、
  // 止める経路が3つあるうちの *この1つを塞ぎ忘れていた*。
  // 窓の間は詰まっているのが当然なので、開けにいかず現在の車間を目標にする
  // （＝相手より遅くはならない）。実際に触れる距離は min_gap が別途守る。
  {
    bool in_start = false;
    config().blackboard->get("in_start_window", in_start);
    if (in_start) {
      double gap_now = target_gap;
      config().blackboard->get("front_vehicle_gap", gap_now);
      target_gap = std::min(target_gap, gap_now);   // 下限は下の min_gap_eff で課す
    }
  }
  const double dt = get_bb_double(config().blackboard, "tick_dt", 0.1);

  double gap = std::numeric_limits<double>::max();
  double closing_speed = 0.0;
  config().blackboard->get("front_vehicle_gap", gap);
  config().blackboard->get("front_vehicle_closing_speed", closing_speed);

  const double ego_speed = std::hypot(
    ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);
  // closing_speed は車間が縮まる速さ。負なら前方車のほうが速く離れていく。
  const double rival_speed = std::max(0.0, ego_speed - closing_speed);

  // 前方車の速度に、車間誤差ぶんの補正を足したものを目標速度にする。
  // gap > target_gap なら少し速く（詰める）、gap < target_gap なら遅く（開ける）。
  // 【車間の下限は速度依存にする・2026-08-02 実測で修正】
  // min_gap(4.0m) を静的なハードストップにしていたため、**スタート隊列で必ず
  // この条件に入り、相手が4m先へ走り去るまで一切動けなかった**。
  // 実測(run 20260802-130951 ほか5本): 発進まで 0.5m/s 到達 5.3秒、2m/s 到達 7.2秒。
  // 他車は先に加速するので、その差がそのまま失点になる。
  // 上のスタート窓の対策は target_gap を縮めるだけで、この min_gap を通していた
  // （止める経路が3つあるうちの、まだ塞ぎ忘れていた1つ）。
  //
  // 停止中に 4m もの車間が要る理由は無い。要るのは「詰まったときに止まれること」で、
  // それは速度に比例する。車頭時間で決める: min_gap_eff = headway * v。
  // 停止時は kAbsMinGapM(1.0m)、5m/s で 4.0m と従来同等になる。
  const double min_gap_eff = std::max(
    kAbsMinGapM, std::min(min_gap, kFollowHeadwaySec * ego_speed));
  // 目標車間も同じ下限に合わせる。そうしないと gap < target_gap の項が
  // 相手の速度を打ち消し、止まらないまでも相手より遅くなり続ける。
  target_gap = std::max(min_gap_eff, target_gap);

  double v_cmd = rival_speed + gap_gain * (gap - target_gap);

  // 【相手より遅く走れば車間は開く。止まる必要はない・2026-08-07 本番実測で追加】
  // 上の式は車間誤差ぶんを相手の速度から引くだけなので、target_gap を 9->15m に
  // 上げた時点で「gap が 10m を切ると補正項が相手の速度を食い潰して指令が 0」に
  // なっていた。早く緩く減速させるつもりの変更が、**近づいた側では逆に強く**
  // 効いていた（gap=6m なら 旧 0.6*(6-9)=-1.8 に対し 新 0.35*(6-15)=-3.15）。
  // race34 の実測では 41サンプル中7回、相手が 1.7〜5.1m/s で走り去っている最中に
  // 指令 0 を出していた:
  //     gap=6.05m 自車4.39m/s 相手2.15m/s -> v_cmd=0.00
  //     gap=3.03m 自車0.03m/s 相手3.65m/s -> v_cmd=0.00
  // 車間を開けるのに要るのは「相手より遅いこと」だけで、止まることではない。
  // 止めた代償はこのコースでは極端に大きい:
  //   ・全開でも実測 0.36〜0.58m/s^2 しか出ない（race34、指令加速度は 1.37 固定）ので
  //     0 -> 5m/s の回復だけで 10秒以上、2 -> 7m/s なら 17秒かかる
  //   ・0.3m/s を 1.5秒 下回ると 🧱 スタック検知が立ち、後退＋10km/h上限の脱出に入る
  // race34 の遅延 8件 189.6秒（レースの45%）のうち、他車が絡む6件156秒がこの形。
  // 相手より open_rate だけ遅い速度を下限にする。相手より遅い限り車間は必ず開く
  // 向きなので、追突の危険は増えない（＝[[deceleration_layers]] の「足すのではなく
  // 外す」に当たる変更）。
  // ⚠️ min_gap_eff の内側での完全停止（最終防衛線）はこの下限より優先させるので、
  // 本当に触れる距離まで詰まったときの挙動は変えていない。
  if (open_rate > 0.0) {
    v_cmd = std::max(v_cmd, std::max(0.0, rival_speed - open_rate));
  }

  // 【車間が安全なうちは相手より遅く走らない・2026-08-09 race57/58 の実測で追加】
  // 上の open_rate は「どこまで遅くしてよいか」の下限でしかなく、target_gap(15m)を
  // 割った瞬間から *常に* 相手より遅い指令が出る。実測(race58, throttle 1s のログを
  // 車間の帯ごとに集計。指令が相手の速度を下回ったサンプルの割合):
  //     車間 20-30m  指令6.08 / 相手3.28   下回り  0%
  //     車間 15-20m  指令3.63 / 相手3.17   下回り  0%
  //     車間 10-15m  指令1.96 / 相手2.84   下回り 90%
  //     車間  6-10m  指令0.98 / 相手2.20   下回り 94%
  //     車間  0- 6m  指令0.46 / 相手1.59   下回り 86%
  // つまり **15m まで詰めたら、そこから先は必ず後ろへ下がる**。しかもこの帯の
  // 指令は open_rate の下限(相手-1.5)に張り付いており、比例項はもっと下を要求して
  // いる。結果として追い越しへ移る瞬間の自車速度が 1〜2m/s まで落ちる。
  //
  // これが効く理由は追い越し側の速度上限が着手速度で決まるため:
  //     v_safe = sqrt(max_lateral_accel/kappa_max),  kappa_max = offset_d*pi^2/(2*l_eff^2)
  //     l_eff  = clamp(3.5*v_commit, 5.0, 30.0)   => v_safe = clamp(2.63*v_commit, 3.75, 22.5)
  // 実測でも race57 は着手速度 平均1.88m/s -> v_safe 平均4.49m/s で、追い越し中の
  // 77% が下限 3.75m/s に張り付いていた（race58 は着手4.06 -> v_safe 12.98）。
  // **接近で速度を捨てること自体が、その後の追い越しの上限を固定している。**
  //
  // 車間が「詰めてはいけない距離」(kNoCloseGapM=6.0m、🤝 の判定と同じ値)より
  // 外に居るあいだは、相手と同じ速度を下限にする。
  // ⚠️ 相手と同速なら車間は縮まない（開きも閉じもしない）ので、この下限だけでは
  //    追突の向きに一切働かない。open_rate と同じ性質の安全側の変更である。
  // ⚠️ hold_gap の内側では従来どおり open_rate まで落ちる。min_gap_eff の内側での
  //    完全停止も下の行でこの下限より優先される。
  // 0.0 で従来動作に戻る。
  if (follow_hold_gap > 0.0 && gap > std::max(min_gap_eff, follow_hold_gap)) {
    v_cmd = std::max(v_cmd, rival_speed);
  }

  if (gap < min_gap_eff) {
    // 最終防衛線。SafetyLayerの緊急停止に至る前に自分から止まる。
    v_cmd = 0.0;
  }
  v_cmd = std::clamp(v_cmd, 0.0, max_follow_speed_kmh / 3.6);

  // 追従中はレーシングラインへ戻る（横オフセットを0へ）。追い越しに使える横の空きは
  // ExecuteOvertakeAction がコリドーを見て判断するので、ここで勝手に寄せない。
  // ただし低速でコーナーに居るときだけは外側へ寄せる（既定は無効）。
  // 詳細は low_speed_corner_target のコメント。
  double ls_target = low_speed_corner_target(
    config().blackboard, *base_traj_ptr,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
    get_bb_double(config().blackboard, "ego_speed", 0.0));
  // スタートダッシュの横オフセット（詳細は start_dash_target のコメント）。
  // ⚠️ Lane と Follow の両方に入れる。グリッド直後は Lane(素通し) -> Follow と
  //    移るので、片方だけだと切り替わった瞬間に目標が 0 に戻って寄せが解ける。
  {
    const double sd = start_dash_target(config().blackboard);
    if (std::abs(sd) > std::abs(ls_target)) {
      ls_target = sd;
      if (start_dash_side_held(config().blackboard, sd)) {
        // 寄せ先に真横の相手が居る。**いまの値を保つ**（0 へ戻さない）。
        ls_target = get_bb_double(config().blackboard, "applied_offset", 0.0);
        static rclcpp::Clock sh_clock(RCL_STEADY_TIME);
        RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), sh_clock, 1000,
                             "🅿️ 発進の寄せを据え置き: 寄せ先(%s)に相手 "
                             "(縦%+.2fm 横%+.2fm)。いまの %.2fm を保つ",
                             sd >= 0.0 ? "左" : "右",
                             get_bb_double(config().blackboard, "start_dash_block_long", 0.0),
                             get_bb_double(config().blackboard, "start_dash_block_lat", 0.0),
                             ls_target);
      } else {
        // 影計測: 処置が OFF でも「据え置きが効くはずだった」秒を数えられるようにする。
        // ⚠️ 指令は一切変えない。被覆率（＝希釈率）の分母を両腕で同じ定義で取るため。
        if (start_dash_side_blocked(config().blackboard, sd)) {
          static rclcpp::Clock ss_clock(RCL_STEADY_TIME);
          RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"), ss_clock, 1000,
                               "📏影 発進の寄せ先(%s)に相手 (縦%+.2fm 横%+.2fm)。"
                               "据え置きは OFF なのでこのまま育てる",
                               sd >= 0.0 ? "左" : "右",
                               get_bb_double(config().blackboard, "start_dash_block_long", 0.0),
                               get_bb_double(config().blackboard, "start_dash_block_lat", 0.0));
        }
        static rclcpp::Clock sd_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), sd_clock, 1000,
                             "🏁 スタートダッシュ: 横へ %.2fm 出して前車を外す"
                             "（走行%.1fm, 前車gap=%.2fm）",
                             sd, get_bb_double(config().blackboard, "start_distance_m", 0.0),
                             get_bb_double(config().blackboard, "front_vehicle_gap", -1.0));
      }
    }
  }
  double applied = get_bb_double(config().blackboard, "applied_offset", 0.0);
  applied = rate_limit(applied, ls_target, offset_rate * dt);
  config().blackboard->set("applied_offset", applied);

  Trajectory out = (std::abs(applied) < 1e-3)
    ? *base_traj_ptr
    : build_offset_trajectory(
        *base_traj_ptr,
        ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
        applied, maneuver_length,
        ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y);

  const float v_cmd_f = static_cast<float>(v_cmd);
  for (auto & p : out.points) {
    if (p.longitudinal_velocity_mps > v_cmd_f) {
      p.longitudinal_velocity_mps = v_cmd_f;
    }
  }
  config().blackboard->set("traj_source", std::string("🚗💨Follow"));
  config().blackboard->set("output_trajectory", out);

  static rclcpp::Clock follow_clock(RCL_STEADY_TIME);
  RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), follow_clock, 1000,
                       "🚗💨 車間追従: gap=%.2fm (target=%.2fm) ego=%.2fm/s "
                       "rival=%.2fm/s -> v_cmd=%.2fm/s (開放下限=%.2fm/s%s)",
                       gap, target_gap, ego_speed, rival_speed, v_cmd,
                       std::max(0.0, rival_speed - open_rate),
                       (gap < min_gap_eff) ? ", 最終防衛線で停止" : "");
  return BT::NodeStatus::SUCCESS;
}

// =====================================================================
// ExecuteOvertakeAction (追い越し：目標オフセットへレート制限でせり出す)
// =====================================================================
ExecuteOvertakeAction::ExecuteOvertakeAction(const std::string & name, const BT::NodeConfig & config)
  : BT::SyncActionNode(name, config) {}

void ExecuteOvertakeAction::reset_scene_state()
{
  side_sign_ = 0.0;
  anchor_x_ = 0.0;
  anchor_y_ = 0.0;
  has_closest_idx_hint_ = false;
  closest_idx_hint_ = 0;
  committed_maneuver_length_ = 0.0;
  committed_offset_magnitude_ = 0.0;
  shaped_at_ego_ = 0.0;
  maneuver_started_s_ = 0.0;
  giveup_until_s_ = 0.0;
  retry_length_scale_ = 1.0;
  stall_since_s_ = 0.0;
  giveup_from_timeout_ = false;
  giveup_x_ = 0.0;
  giveup_y_ = 0.0;
}

BT::NodeStatus ExecuteOvertakeAction::tick()
{
  {  // 【★シーン切替で初期化・2026-09-07 §83】
    uint64_t ep = 0;
    if (config().blackboard->get("scene_epoch", ep) && ep != scene_epoch_seen_) {
      scene_epoch_seen_ = ep;
      if (ep > 0) {
        reset_scene_state();
        RCLCPP_WARN(rclcpp::get_logger("bt_navigator"), "🔄 ExecuteOvertake: シーン切替 #%lu で状態を初期化",
                    static_cast<unsigned long>(ep));
      }
    }
  }
  // 【層を減らす A/B・2026-08-08】追い越し層を落とす。ここで FAILURE を返すと
  // OvertakeLayer の Sequence が失敗し、DrivingLayer の Fallback が
  // FollowLayer（前方車へ速度を合わせる）へ落ちる。他車検知も車間追従も
  // 緊急停止も生きたままなので、use_bt_navigator=false とは別物。
  {
    bool enable = true;
    config().blackboard->get("param_enable_overtake", enable);
    if (!enable) { return BT::NodeStatus::FAILURE; }
  }
  std::shared_ptr<Trajectory> base_traj_ptr;
  std::shared_ptr<nav_msgs::msg::Odometry> ego_odom_ptr;
  if (!config().blackboard->get("base_trajectory", base_traj_ptr) || !base_traj_ptr ||
      base_traj_ptr->points.empty() ||
      !config().blackboard->get("current_odom", ego_odom_ptr) || !ego_odom_ptr)
  {
    static rclcpp::Clock missing_input_clock(RCL_STEADY_TIME);
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("bt_navigator"),
                         missing_input_clock, 1000,
                         "ExecuteOvertakeAction: Missing required inputs from Blackboard.");
    return BT::NodeStatus::FAILURE;
  }

  double offset_magnitude = 1.8;
  double maneuver_length = 25.0;
  double offset_rate = 1.0;
  double rival_side_threshold = 0.2;
  double default_pass_side = -1.0;
  double overtake_safety_margin = 2.5;
  // 【45.0・2026-07-30】旧既定25.0はライバルの巡航(30-32km/h)を下回っており、
  // 追い越しに着手した瞬間に相手より遅くなっていた。詳細は BtNavigatorNode の
  // target_speed 宣言箇所のコメント参照。
  double target_speed_kmh = 45.0;
  double max_lateral_accel = 5.0;
  double min_overtake_clearance = 1.45;
  double corridor_margin = 0.8;
  double min_straight_margin = 10.0;
  double max_entry_m = 8.0;
  double stopped_rival_speed = 1.5;
  double low_speed_overtake_speed = 4.0;
  getInput("low_speed_overtake_speed", low_speed_overtake_speed);
  getInput("min_overtake_clearance", min_overtake_clearance);
  getInput("min_straight_margin", min_straight_margin);
  getInput("max_entry_m", max_entry_m);
  getInput("stopped_rival_speed", stopped_rival_speed);
  getInput("corridor_margin", corridor_margin);
  getInput("offset_d", offset_magnitude);
  getInput("maneuver_length", maneuver_length);
  getInput("offset_rate", offset_rate);
  getInput("rival_side_threshold", rival_side_threshold);
  getInput("default_pass_side", default_pass_side);
  getInput("overtake_safety_margin", overtake_safety_margin);
  getInput("target_speed", target_speed_kmh);
  getInput("max_lateral_accel", max_lateral_accel);
  const double dt = get_bb_double(config().blackboard, "tick_dt", 0.1);
  const double now_s = get_bb_double(config().blackboard, "now_sec", 0.0);

  // 【諦めた状態を保持する・2026-08-02 実測で追加】
  // DrivingLayer は Fallback(OvertakeLayer, FollowLayer, ...) なので、ここで FAILURE を
  // 返せば FollowLayer（FollowVehicleAction: 相手のリアに車間9mで追従し、オフセットを
  // 0へ戻す）が引き取る。＝「追い越しを諦めて後ろにつく」。
  // これが無いと、打ち切った次の tick で IsRivalAhead がまだ true なので新しい
  // マニューバを開始し直す。実測(20260802-164904)では打ち切りが8回発火し、そのたびに
  // 再着手して車を横に振り、ペナルティ 24〜39件になった。
  if (giveup_until_s_ > 0.0 && now_s > 0.0) {
    // 【止まっていて、しかも行けるなら待たない・2026-08-02 実測で追加】
    // 見送り期間の目的は「走行中に追い越しが空回りするのを止める」こと。
    // 停止していて可否判定が「可能」と言っているなら、待っても状況は変わらない。
    // 実測(run 20260802-204421)ではここで自分の仕組み3つが噛み合って詰んでいた:
    //   🟢 追い越し可能: gap=3.9m (必要1.4m), 分離1.53m   ← 判定は行ける
    //   🅿️ 追い越しを見送り中: 残り7.9秒                  ← ここが禁じる
    //   🚗💨 車間追従: rival=0.00m/s -> v_cmd=0.00m/s      ← 相手が止まり0指令
    //   🧱 スタックを検知 → 🔙 後退                        ← 抑止8秒が切れて後退
    // 見送り(8s)と後退抑止(8s)を同じ値にしたことも重なりを確実にしていた。
    bool viable_now = false;
    config().blackboard->get("overtake_viable", viable_now);
    const double ego_v_gate = std::hypot(
      ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);

    // 【打ち切り直後は「止まっている」だけでは解除しない・2026-08-07 本番実測で追加】
    // 上の脱出口は「相手も止まっていて待っても変わらない」場面のためのものだが、
    // **15秒の打ち切り直後は必ず止まっている**（止まったから抜けなかった）ので
    // 常に成立し、直前の行で立てたばかりの giveup_until_s_(5秒) をその場で消していた。
    // 実測（race34/race35 の打ち切り20回）: 設計5.0秒に対し実際の見送りは
    // 中央 1.0〜1.2秒・最短 0.1秒で、13回が早期解除。次の着手はその 0.5〜2.4秒後。
    // その結果 T4 では「着手→15秒失敗→打ち切り→1秒で解除→同じ場所で再着手」を
    // 3周し、1回の詰まりが 52.4秒になっていた（race35 の遅延251.8秒のうち
    // T4 が103.7秒）。着手24回中20回(83%)が15秒で打ち切られている。
    //
    // 打ち切った地点から動いていなければ、同じ幾何をやり直しても結果は同じ。
    // 「実際に状況が変わった」＝その地点から kRetryMoveM 動いたことを条件に足す。
    // ⚠️ 打ち切り由来でない見送りには従来どおり無条件で効かせる（相手が止まって
    // いるだけの本来の場面。[[rival_stopped_is_unhandled]] の脱出口を塞がない）。
    // ⚠️ 5秒経てば下のブロックが解除するので、これは「早期解除の抑止」であって
    // 追い越しを禁止するものではない。
    const double retry_move_m = get_bb_double(
      config().blackboard, "param_overtake_retry_move_m", kRetryMoveMDefault);
    const double moved_m = std::hypot(
      ego_odom_ptr->pose.pose.position.x - giveup_x_,
      ego_odom_ptr->pose.pose.position.y - giveup_y_);
    const bool moved_enough =
      !giveup_from_timeout_ || retry_move_m <= 0.0 || (moved_m >= retry_move_m);

    if (viable_now && ego_v_gate < kStallSpeedThreshold && moved_enough) {
      static rclcpp::Clock cancel_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), cancel_clock, 2000,
                           "▶️ 停止中で追い越し可能なので見送りを解除する%s",
                           giveup_from_timeout_ ? "（打ち切り地点から移動済み）" : "");
      giveup_until_s_ = 0.0;
      giveup_from_timeout_ = false;
    } else if (viable_now && ego_v_gate < kStallSpeedThreshold) {
      static rclcpp::Clock hold_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), hold_clock, 2000,
                           "⏸️ 打ち切った地点から %.1fm しか動いていないので見送りを続ける"
                           "（必要%.1fm, 残り%.1f秒）",
                           moved_m, retry_move_m, giveup_until_s_ - now_s);
    }
  }
  if (giveup_until_s_ > 0.0 && now_s > 0.0) {
    if (now_s < giveup_until_s_) {
      static rclcpp::Clock cool_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), cool_clock, 2000,
                           "🅿️ 追い越しを見送り中: 残り%.1f秒（次は%.2f倍の長さで手前から）",
                           giveup_until_s_ - now_s, retry_length_scale_);
      return BT::NodeStatus::FAILURE;
    }
    // 見送り期間のあと十分に間が空いたら、緩やかさの倍率を戻す。
    // 戻さないと一度諦めただけでレースの残り全部が鈍い追い越しになる。
    if (now_s > giveup_until_s_ + kRetryDecaySec) {
      giveup_until_s_ = 0.0;
      giveup_from_timeout_ = false;
      retry_length_scale_ = 1.0;
    }
  }
  // 可否判定側が「この倍率が着手を止めている」と判断したら戻す。
  {
    bool reset_scale = false;
    if (config().blackboard->get("overtake_retry_reset", reset_scale) && reset_scale) {
      retry_length_scale_ = 1.0;
      config().blackboard->set("overtake_retry_reset", false);
    }
  }
  config().blackboard->set("overtake_retry_scale", retry_length_scale_);

  // build_offset_trajectory はオフセットをベース軌道の(x,y)へ弧長（＝アンカーからの
  // 走行距離）基準で焼き込む。つまりこのマニューバの横方向追従は"時間"ではなく
  // "距離"で進む。offset_d/maneuver_lengthから、このコサインブレンド曲線が要求する
  // 最大曲率 kappa_max = offset_d * pi^2 / (2 * maneuver_length^2) を逆算し、
  // 横加速度 ay = v^2 * kappa が max_lateral_accel を超えない速度 v_safe を求める。
  // 巡航速度のまま着手すると、接近距離が短い場面（gate2のvehicle2など）では
  // 実際に追従しきる前に前方車へ到達し、未クリアランスのまま接触する
  // （offset_d/maneuver_length/Q[e_y]をどれだけ調整しても解消しなかった実測結果）。
  // 【実効マニューバ長】BtNavigatorNode::update_overtake_viability() が速度から
  // 決めた値を使う。着手可否の計算と実際に焼き込むマニューバが同じ長さでないと、
  // 「抜けると判断して着手したのに、指令は入らない長さ」になる。低速では短く
  // なるので、停止車の手前12mからでも回り込める（実測 run 20260729-225046 の
  // 失敗ケース）。着手済みのあいだは着手時の値を保持する（途中で長さが変わると
  // 焼き込み済みの曲線と食い違う）。
  double maneuver_length_eff =
    get_bb_double(config().blackboard, "maneuver_length_effective", maneuver_length);
  {
    const double applied_now = get_bb_double(config().blackboard, "applied_offset", 0.0);
    if (std::abs(applied_now) < 1e-3) {
      committed_maneuver_length_ = maneuver_length_eff;  // 着手のたびに確定
    } else if (committed_maneuver_length_ > 1e-3) {
      maneuver_length_eff = committed_maneuver_length_;  // 実行中は固定
    }
  }
  const double kappa_max = std::abs(offset_magnitude) * M_PI * M_PI /
                            (2.0 * maneuver_length_eff * maneuver_length_eff);
  // 【コース曲率をここに足してはいけない・2026-07-31 実測で撤回】
  // setup_in_corner でコーナー内からの着手を許した際、横加速度の予算はコースと
  // マニューバの和で取るべきだと考えて kappa_ahead_max を足したが、これは誤り。
  // max_lateral_accel(5.0) は「直線でマニューバ単体が使う予算」として調整された値で、
  // コース自体は MPC が ay_max=18 で走っている。同じ 5.0 の枠に両方を入れると
  // コーナーでの v_safe が 4.8m/s まで落ち、着手しても下の「まず減速してから曲がる」
  // 分岐から出られない。実測(run 20260731-224902)では着手2回とも実行0tickで終わり、
  // 4周目が 57.5s（比較対象の 47.4s から +10s）に悪化した。
  // コーナーで膨らむリスクは、オフセットをコリドーで丸める側（壁まで0.39m確保）で
  // 押さえる。MPC 自身の横加速度制約もその上に乗る。
  const double v_safe = (kappa_max > 1e-6)
    ? std::sqrt(max_lateral_accel / kappa_max)
    : std::numeric_limits<double>::max();

  double applied = get_bb_double(config().blackboard, "applied_offset", 0.0);

  // 【参照線から大きく外れている間は追い越しをやめる・2026-08-01】
  // スタック脱出は「前進速度 0.6m/s かつ姿勢誤差 < 0.8rad」で解除され、*横位置を
  // 見ていない*。そのため参照線から 3m 外れたまま MPC へ制御が戻り、MPC は
  // 横誤差3m・低速という最も苦手な条件を渡される。実測(run 20260731-234927、公式判定)
  // では壁ペナルティ12件すべてがこの状態で、指令オフセット 0.49m に対し実際の横位置は
  // -3.04m / +3.22m。追い越し中の 11% の時間で 2m 以上外れており、コリドー半幅の
  // 最小は 1.79m しかない。ペナルティはラップ2に5件・3に3件と連鎖し、1周目と
  // 5-6周目はゼロ＝一度崩れると数周引きずる。
  // ここで追い越しを降りると FollowBaseTrajectoryAction へ落ち、オフセットは0へ、
  // 速度はベース軌道の値に戻る。MPC の仕事を「線へ戻る」ことだけに絞る。
  //
  // 判定には ego_lateral_from_base を使ってはいけない。あれは参照線からの横距離で、
  // コーナーでは 2-3m ずれるのが正常（2026-07-29 の実測「ego_lateral=+2.45m は
  // 左カーブで自然に生じるもので安全を意味しない」）。正常な旋回中の追い越しまで
  // 中断してしまう。占有格子へ自車の姿勢でレイを飛ばした実測の空き（ego_room_*）で
  // 判定すれば、コーナリング由来のズレに汚染されない。
  // 【この中断も実測で差し戻した・2026-08-01】上のコリドー頭打ちと同じ ego_room_* を
  // 使っており、同じ理由（真横へのレイがコーナーで狭く出る）で誤発火する。
  // 壁際で追い越しを降ろすと、その場に留まってスタックへ落ちる経路が増えた。
  // 「一度崩れると参照線に戻れない」という破綻自体は実在する（run 20260731-234927:
  // 壁ペナルティ12件、ラップ2に5件・3に3件、指令0.49mに対し実横位置-3.04m）。
  // ただし直し方はここではない。スタック脱出の解除条件が
  //     ego_speed_signed > 0.6 && heading_err < 0.8
  // で *横位置を見ていない* ことが起点なので、脱出後に線へ戻すフェーズを
  // 別に設けるのが筋（condition_nodes.cpp の IsStuck 解除部を参照）。

  // マニューバ未開始（レーン復帰済み/初回）なら、着手してよいかとその方向をここで一度だけ決める。
  if (std::abs(applied) < 1e-3) {
    // 【着手可否のTTCチェックは未着手時の一度きり】
    // これを毎tick再評価する別ゲート(旧: DrivingLayer側のInverter+IsCollisionImminent)に
    // していた頃は、TTC=gap/closing_speedのgapがV2X由来で2.00m/3.00m/4.01mのように
    // 粗く量子化されているせいでTTCが閾値をまたいでチラつき、着手→中断(0へ巻き戻し)を
    // 繰り返して間に合わなくなっていた。未着手のときだけ判定し、一度着手したら
    // （毎tick再チェックせず）最後までやり切る。安全上の最終停止はSafetyLayer
    // （独立してラッチするIsCollisionImminent）が担う。
    // 【TTCではなく幾何で判定する・2026-07-29】旧実装は
    //   gap / closing_speed < overtake_safety_margin なら見送り
    // だったが、closing_speed は「相手が遅いほど大きい」ので、追い越したい場面
    // ほど着手を拒否する。実測(run 20260729-195249)では gap=19.5m/closing=8.19m/s
    // で TTC=2.4s < 3.0s となり毎回見送られ、そのまま緊急停止で相手の1m後ろに
    // 停止してから着手＝横に動けない、という詰み方をしていた。
    // 正しい問いは「相手に到達するまでに横オフセットを作り切れるか」であり、
    // それは BtNavigatorNode::update_overtake_viability() が
    //   必要分離が取れる && gap >= maneuver_length*(closing/ego) + 分離
    //   && gap >= 断念しても止まれる距離
    // として毎tick計算している。SafetyLayer を降ろす条件と同一の数字を使うことで、
    // 「セーフティは譲ったのに着手はしない」という宙ぶらりんを構造的に防ぐ。
    bool viable = false;
    config().blackboard->get("overtake_viable", viable);
    if (!viable) {
      // 着手そのものが危険（止まるべき状況）：今回は見送り、次tickで再判定する。
      return BT::NodeStatus::FAILURE;
    }
    (void)overtake_safety_margin;

    // 【避ける側を先に決める】コリドー判定は「どちら側へ何m出せるか」を見るので、
    // side_sign_ が決まっていないと成立しない。以前はこの決定がコリドー判定の後に
    // あり、初回は side_sign_=0 のまま評価されて分離が常に |front_lat| に潰れ、
    // ほぼ全ての追い越しを誤って見送っていた（実測ログで確認）。
    // 【直線の入口でだけ抜く・boost_supervisor と同じ判定】
    // 走行中のライバルを抜くには
    //   ・十分な長さの直線が「この先に続いている」こと（マニューバ+抜き切りが収まる）
    //   ・自分がその直線の「入口付近」に居ること
    // の両方が要る。窓内の最大曲率だけを見ていた頃は、直線の終わり際で着手して
    // オフセットを抱えたままコーナーへ突入し接触した（実測）。boost_supervisor が
    // "Boosting at the far end of a straight carries the extra speed into the following
    // corner" として同じ対策を取っているのと同型の問題。
    //
    // 【例外：止まっている相手】相手がほぼ停止しているなら、これは速度差を作る
    // 追い越しではなく静止障害物の回避であり、直線を待つ必要はない。横の余裕さえ
    // あればどこでも回避してよい（Safety Gate scenario2 がまさにこの状況）。
    {
      double front_gap_dbg = 0.0, front_closing = 0.0;
      config().blackboard->get("front_vehicle_gap", front_gap_dbg);
      config().blackboard->get("front_vehicle_closing_speed", front_closing);
      const double ego_v = std::hypot(
        ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);
      const double rival_speed = std::max(0.0, ego_v - front_closing);

      // 【低速なら直線を待たない・2026-07-29】直線条件の根拠は「コースの曲率に
      // マニューバの要求曲率が上乗せされ、横加速度の予算を超えて膨らむ」ことなので、
      // その予算を使い切らない速度域では課す理由が無い。実測(run 20260729-195249)では
      // 4m/s の相手に追いついた自車が「直線待ち」で見送り続け、車間が潰れて
      // 相手の真後ろ1mで停止 -> 停止した車は横移動できず -> スタック脱出の
      // 後退と追い越しのオフセット指令が噛み合わない、という詰み方をしていた。
      // 許可速度は「この先の実測曲率で ay が max_lateral_accel に収まる速度」と
      // low_speed_overtake_speed の小さい方。前者だけだと直線では無限大になって
      // 直線条件そのものが消え、後者だけだとヘアピンで横加速度の予算を超える。
      const double kappa_ahead =
        std::max(get_bb_double(config().blackboard, "kappa_ahead_max", 0.39), 1e-3);
      const double low_speed_pass =
        std::min(low_speed_overtake_speed, std::sqrt(max_lateral_accel / kappa_ahead));
      const bool both_slow = ego_v <= low_speed_pass && rival_speed <= low_speed_pass;

      // 【記録から選んだ地点で抜く・2026-08-01】有効なら直線ゲートを置き換える。
      // 「今ここで抜けるか」を瞬間の幾何で判断する方式は 07-31〜08-01 に何通りも
      // 試してすべて悪化させた（16km/h でペナルティ 6→11→15件）。指標が
      // 参照線基準・自車姿勢基準・真横レイのいずれも別々の理由で汚染されるため。
      // 地点を先に決めれば瞬間値の精度に依存しない。選定は bt_navigator_node 側で
      // 「(自車の計画速度 - 相手の記録速度) × 相手の反対側に取れる幅」を最大化して行う。
      bool planned = false;
      config().blackboard->get("use_planned_pass", planned);
      if (planned) {
        const double pass_dist = get_bb_double(config().blackboard, "plan_pass_dist", -1.0);
        // 寄り切りに要る距離ぶん手前まで来たら着手する。それより遠ければまだ待つ。
        if (pass_dist < 0.0 || pass_dist > maneuver_length_eff + min_straight_margin) {
          static rclcpp::Clock plan_wait_clock(RCL_STEADY_TIME);
          RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), plan_wait_clock, 2000,
                               "🚫 追い越し見送り: 予定地点まで%.0fm (着手は%.0fm手前から)",
                               pass_dist, maneuver_length_eff + min_straight_margin);
          return BT::NodeStatus::FAILURE;
        }
      }
      // 【動く障害物は直線を待たない・2026-07-31】直線条件の根拠は「速度差を作って
      // 抜く」ことにあるが、相手が自車の半分以下の速度しか出していないなら、それは
      // 競争ではなく障害物の回避であり、速度差は最初から十分にある。待つほど
      // 車間が潰れ、緊急停止からスタックへ落ちる。既存の stopped_rival_speed(1.5m/s)
      // は静止物しか拾えず、クラウドのコンピューター車(2.18m/s)が漏れていた。
      // 横の余裕はコリドー丸めと min_overtake_clearance が別途保証する。
      if (!planned && rival_speed > stopped_rival_speed && !both_slow) {
        const double run =
          get_bb_double(config().blackboard, "straight_run_ahead_m", 0.0);
        const double entry =
          get_bb_double(config().blackboard, "distance_into_straight_m", 0.0);
        const double need_run = maneuver_length_eff + min_straight_margin;
        // (a) 従来どおり「いま直線の入口付近に居る」
        const bool in_straight_entry = (run >= need_run) && (entry <= max_entry_m);

        // (b) 【手前のコーナーで寄せ始める・2026-07-31 追加】
        // 横に寄り切るのに要る距離は maneuver_length_eff（≒速度×3.5s）で、
        // このコースの直線長とほぼ同じ。直線に入ってから着手すると、寄り切った
        // 時点で直線が終わっている（実測 run 20260731-223853：見送り理由の全件が
        // 「この先の直線=0.0〜6.1m」、追い越し成立0回、5-6周目が56.7s）。
        // 手前のコーナーで寄せ始めれば、直線に入る時点で既に横に出た状態を作れる。
        // 条件は「寄り切りが直線の始まりに間に合う」＝ 直線までの距離 <= 寄り切り距離。
        // ただしコーナー中は寄せるぶんの曲率がコースの曲率に上乗せされるので、
        // v_safe 側でコース曲率を足して速度を抑える（下の kappa_total を参照）。
        const double dist_to_straight =
          get_bb_double(config().blackboard, "distance_to_next_straight_m", 0.0);
        const double next_run =
          get_bb_double(config().blackboard, "next_straight_run_m", 0.0);
        const bool setup_in_corner =
          (next_run >= need_run) && (dist_to_straight <= maneuver_length_eff);

        if (!in_straight_entry && !setup_in_corner) {
          static rclcpp::Clock straight_clock(RCL_STEADY_TIME);
          RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), straight_clock, 2000,
                               "🚫 追い越し見送り: 直線待ち "
                               "(この先の直線=%.1fm 必要%.1fm, 入口から%.1fm 上限%.1fm, "
                               "次の直線まで%.1fm(長さ%.1fm) 寄り切り%.1fm, "
                               "自車=%.1fm/s 相手速度=%.1fm/s, 低速許可は両方%.1fm/s以下 "
                               "[kappa_ahead=%.3f])",
                               run, need_run, entry, max_entry_m,
                               dist_to_straight, next_run, maneuver_length_eff,
                               ego_v, rival_speed, low_speed_pass, kappa_ahead);
          if (!overtake_committed(config().blackboard, committed_offset_magnitude_)) {
            return BT::NodeStatus::FAILURE;
          }
        }
        if (!in_straight_entry) {
          static rclcpp::Clock setup_clock(RCL_STEADY_TIME);
          RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), setup_clock, 1000,
                               "🏁 手前のコーナーで仕掛ける: 次の直線まで%.1fm(長さ%.1fm), "
                               "寄り切り%.1fm, 自車=%.1fm/s",
                               dist_to_straight, next_run, maneuver_length_eff, ego_v);
        }
      }
    }
    //
    // 【鉄則：クリアランスが大きい側から抜く・2026-07-28 に修正】
    // 以前はここで前方車の横位置だけを見て側を決め、判断がつかなければ
    // default_pass_side（右）に倒していた。コース上のどちら側に余裕があるかを
    // 一切見ていないため、余裕の無い側＝コーナーのイン側へ突っ込んで接触していた。
    // インを差すとより小さい半径を要求され、横加速度が足りずに膨らむ。
    //
    // 両側について「満オフセット到達時に得られる中心線間の分離」を実際に計算し、
    // 大きい方を採る。separation の式には front_lat が入るので、
    //   ・その側にどれだけ余裕があるか（room）
    //   ・前方車が反対側に寄っているか
    // の両方が自動的に織り込まれる。旧ロジックの意図（前走車の反対側を抜く）は
    // この式に含まれており、別途の分岐は不要。
    double allowed_for_side = 0.0;
    {
      double front_lat = 0.0;
      config().blackboard->get("front_vehicle_lateral", front_lat);
      const double ub = get_bb_double(config().blackboard, "corridor_ub", 99.0);
      const double lb = get_bb_double(config().blackboard, "corridor_lb", -99.0);

      // 各側で実際に出せるオフセット量（コリドーで頭打ち）。
      const double allowed_left  = std::min(std::abs(offset_magnitude),
                                            std::max(0.0, ub - corridor_margin));
      const double allowed_right = std::min(std::abs(offset_magnitude),
                                            std::max(0.0, -lb - corridor_margin));
      // それぞれで見込める中心線間の分離。
      const double sep_left  = std::abs(  allowed_left  - front_lat);
      const double sep_right = std::abs(-allowed_right - front_lat);

      // 【自車が既に居る側を優先する・2026-07-29】分離の大小だけで決めると、
      // 自車が反対側に寄っているときに前走車の真横を横切る経路になる。実測
      // (run 20260729-223448 の2回目)では ego_lat=+1.31m の状態で右(-1.80m)へ
      // 振る判断になり、横切る途中で TRUE_rival_clearance が 0.02m まで詰まって
      // 追い越しが崩れた。両側とも必要分離を満たすなら、横移動量が小さい側を採る。
      // 片側しか満たさないならそちらしか選べないので従来どおり分離で決める。
      // 予定地点方式なら、側は選定時に決めた値で固定する。maneuver 中に
      // 前方車の見かけの横位置が反転して側が入れ替わる問題を構造的に避ける。
      double planned_side = 0.0;
      bool use_plan_side = false;
      config().blackboard->get("use_planned_pass", use_plan_side);
      if (use_plan_side) {
        planned_side = get_bb_double(config().blackboard, "plan_pass_side", 0.0);
      }
      const double ego_lat_now = get_bb_double(config().blackboard, "ego_lateral_from_base", 0.0);
      const bool left_ok = sep_left >= min_overtake_clearance;
      const bool right_ok = sep_right >= min_overtake_clearance;
      if (use_plan_side && std::abs(planned_side) > 0.5) {
        side_sign_ = (planned_side >= 0.0) ? 1.0 : -1.0;
        allowed_for_side = (side_sign_ >= 0.0) ? allowed_left : allowed_right;
      } else if (left_ok && right_ok) {
        // 【側は到達地点の広さで選ぶ・2026-08-21 実測で追加】既定 0.0 ＝ 挙動不変。
        // 両側とも必要分離を満たすとき、従来は「横移動が小さい側」＝**今どちらが
        // 広いか**だけで決めていた。許容の *量* は sustain が先読みしているのに、
        // *側* の選択だけが現在地基準という非対称があった。
        // 実測 (autoware(12)-(21)、9走行・**着手182件**):
        //   到達地点で反対側のほうが 1.0m 以上広い側を選んだ着手 **66件 (36%)**
        //   うち **65件 (98%) は反対側でも必要分離1.20mを作れた**（相手が邪魔で
        //   選べなかったのは1件だけ）。s=40-80 の実例:
        //     s=69.0 右を選択 → 到達時 0.60m（反対側 4.08m・相手は横 -0.03m）
        //     s=72.0 左を選択 → 到達時 0.62m（反対側 4.22m）
        //   ＝ **0.6m しかない側を選んで 4.0m 空いている側を捨てている。**
        // この帯 (s=60-79) は同じ9走行で **壁の42%(15/36)・追突の24%(8/33)** が集中する
        // 最大の失点帯で、原因はコリドーの左右反転（[[wide_side_swaps_at_s70]]）:
        //     s=57.8 左許容0.66/右4.06 → s=75.6 左3.92/**右0.62**
        //   着手時に広かった側が 17m 先では 0.62m。横の戻り速度は実測 0.12-0.20m/s
        //   なので 2.4秒では 0.3-0.5m しか戻れず、**3.4m の不足は原理的に埋まらない**。
        // ⚠️ 差が閾値を超えたときだけ側を変える。小さい差で振ると、従来の
        //   「自車が既に居る側を優先」（横切りで TRUE_rival_clearance が 0.02m まで
        //   詰まった 2026-07-29 の実測）に戻ってしまう。
        // ⚠️ 変えるのは**最初の選択だけ**。maneuver 中の選び直しは入れない
        //   （[[t8_overtake_pushes_into_rival]]: 側が latch され相手が動いても
        //   再評価されないのは *仕様* で、途中で振ると横切りが起きる）。
        const double arr_bias =
          get_bb_double(config().blackboard, "param_overtake_side_arrival_bias_m", 0.0);
        const double arr_l = get_bb_double(config().blackboard, "corridor_arrival_ub", -1.0);
        const double arr_r = get_bb_double(config().blackboard, "corridor_arrival_lb", -1.0);
        bool decided_by_arrival = false;
        if (arr_bias > 0.0 && arr_l >= 0.0 && arr_r >= 0.0 &&
            std::abs(arr_l - arr_r) > arr_bias)
        {
          side_sign_ = (arr_l > arr_r) ? 1.0 : -1.0;
          allowed_for_side = (side_sign_ >= 0.0) ? allowed_left : allowed_right;
          decided_by_arrival = true;
          static rclcpp::Clock arr_clock(RCL_STEADY_TIME);
          RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), arr_clock, 1000,
                               "🧭 側を到達地点で選ぶ: %s（到達時の許容 左%.2f/右%.2f, "
                               "現在地 左%.2f/右%.2f）",
                               (side_sign_ >= 0.0) ? "左" : "右",
                               arr_l, arr_r, allowed_left, allowed_right);
        }
        if (!decided_by_arrival) {
          const double cross_left = std::abs(allowed_left - ego_lat_now);
          const double cross_right = std::abs(-allowed_right - ego_lat_now);
          side_sign_ = (cross_left <= cross_right) ? 1.0 : -1.0;
          allowed_for_side = (side_sign_ >= 0.0) ? allowed_left : allowed_right;
        }
      } else if (sep_left > sep_right) {
        side_sign_ = 1.0;   // 左が広い
        allowed_for_side = allowed_left;
      } else if (sep_right > sep_left) {
        side_sign_ = -1.0;  // 右が広い
        allowed_for_side = allowed_right;
      } else {
        // 完全に同値のときだけ既定側に倒す（実質は初期化前の縮退ケース）。
        side_sign_ = (default_pass_side >= 0.0) ? 1.0 : -1.0;
        allowed_for_side = (side_sign_ >= 0.0) ? allowed_left : allowed_right;
      }
      (void)rival_side_threshold;  // 側の決定は分離の大小で行うため未使用
    }

    // 【コリドーで頭打ちにする + 抜けない場所では見送る】
    // bt_navigator は元来まったく地図を見ず、offset_d をそのまま指令していた。実測では
    // 追い越し時の中心線間クリアランス中央値が0.52mしか出ておらず（車体が触れない
    // 最低条件は両車の半幅の和=1.45m）、offset_dを上げても壁に寄るだけで解が無かった。
    // その地点の走行可能幅から「実際に出せるオフセット」を求め、それでも必要な分離が
    // 取れないなら追い越しを見送って車間追従（FollowBaseTrajectoryAction）へ落とす。
    {
      double front_lat = 0.0;
      config().blackboard->get("front_vehicle_lateral", front_lat);
      // 上で選んだ「広い側」で見込める中心線間の横分離。これでも足りないなら、
      // 両側とも足りないということなので追い越しを見送り、車間追従へ落とす。
      const double separation = std::abs(side_sign_ * allowed_for_side - front_lat);
      if (separation < min_overtake_clearance) {
        static rclcpp::Clock skip_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), skip_clock, 1000,
                             "🚫 追い越し見送り: 広い側でも分離%.2fm しか取れない "
                             "(必要%.2fm, side=%s, allowed=%.2fm, front_lat=%.2fm)",
                             separation, min_overtake_clearance,
                             side_sign_ >= 0.0 ? "左" : "右", allowed_for_side, front_lat);
        if (!overtake_committed(config().blackboard, committed_offset_magnitude_)) {
          return BT::NodeStatus::FAILURE;
        }
      }
      offset_magnitude = allowed_for_side;

      // 【低速では指令オフセットを絞る・2026-08-13 race122-128 の実測で追加】
      // 遅い車の後ろで這いながら大きなオフセットを出すと、**指令したより外へ流れて**
      // 壁に挟まる。実測（指令>0.2m の 1371 tick、速度で層別した「実横位置 − 指令」）:
      //     v 0-1.5m/s  中央 **+0.34m**  p90 **+1.13m**   ← 這うと行き過ぎる
      //     v 1.5-3     中央  +0.11m     p90  +0.59m
      //     v 3-6       中央  +0.19m     p90  +0.97m
      //     v 6-12      中央 **-0.33m**  p90  +0.46m      ← 速いと届かない（既知）
      // 曲率では差が出ない（-0.16〜+0.06m）ので、律速は速度のほう。
      // 遭遇45件の内訳でも、**失敗した遭遇は指令より外へ出ている**
      //   （実横位置−指令 の中央 +0.19m vs 成功 +0.07m、Mann-Whitney p=0.024）。
      // ⚠️ 「失敗は指令オフセットが大きい」は**棄却済み**。遭遇の入り口では
      //    成功1.27m / 失敗1.29m で差が無く(p=0.70)、差が出るのは行き過ぎ量だけ。
      //    したがって直すべきは「出す量」ではなく「這っている間に出す量」。
      // ★ゲート（分離が足りるか）には掛けない。掛けると低速で追い越しを断るようになり、
      //   「0.6m/s で這う自車が12.8m先の停止車を抜けない」という過去の不具合に戻る。
      //   ここでは着手はするが、速度が乗るまで横へ出る量だけを抑える。
      // offset_speed_scale_v <= 0 で無効（従来動作）。
      const double sc_v =
        get_bb_double(config().blackboard, "param_offset_speed_scale_v", 0.0);
      if (sc_v > 0.1) {
        const double sc_min =
          get_bb_double(config().blackboard, "param_offset_speed_scale_min", 0.35);
        const double v_now = get_bb_double(config().blackboard, "ego_speed", 0.0);
        const double scale = std::clamp(v_now / sc_v, sc_min, 1.0);
        offset_magnitude *= scale;
        static rclcpp::Clock sc_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), sc_clock, 1000,
                             "🐢 低速なので指令オフセットを絞る: %.2f -> %.2fm "
                             "(v=%.2fm/s, 倍率%.2f)",
                             allowed_for_side, offset_magnitude, v_now, scale);
      }
      committed_offset_magnitude_ = offset_magnitude;  // 着手後もこの丸めを保持する
      static rclcpp::Clock side_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), side_clock, 1000,
                           "↔️ 追い越し側=%s (分離%.2fm, allowed=%.2fm, front_lat=%.2fm)",
                           side_sign_ >= 0.0 ? "左" : "右",
                           separation, allowed_for_side, front_lat);
    }

    // 【まず減速してから曲がる】このマニューバの要求曲率(kappa_max)を安全に追従
    // できる速度(v_safe)まで、まだ落ちていなければオフセット0のまま直進減速する。
    // ここで着手（anchor確定・side決定）してしまうと、横方向の追従は弧長基準で
    // 進むため、巡航速度のまま接近距離を使い切ってしまい、未クリアランスのまま
    // 前方車に到達する（gate2で実測）。IsRivalAheadがSUCCESSし続ける限りこの
    // ExecuteOvertakeActionがtickされ続けるので、v_safe以下に落ちるまで
    // 毎tickここでSUCCESS（減速のみ）を返し続け、DrivingLayer側のFallbackが
    // FollowBaseTrajectoryAction（巡航速度に戻す）へ落ちないようにする。
    const double ego_speed = std::hypot(
      ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);
    if (ego_speed > v_safe) {
      Trajectory brake_traj = *base_traj_ptr;
      const float v_safe_f = static_cast<float>(v_safe);
      for (auto & p : brake_traj.points) {
        if (p.longitudinal_velocity_mps > v_safe_f) {
          p.longitudinal_velocity_mps = v_safe_f;
        }
      }
      config().blackboard->set("traj_source", std::string("🔄Overtake(制動)"));
      config().blackboard->set("output_trajectory", brake_traj);
      static rclcpp::Clock prep_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), prep_clock, 500,
                           "🐢 Preparing overtake: braking %.2f -> %.2fm/s (v_safe) "
                           "before committing to the lateral maneuver", ego_speed, v_safe);
      return BT::NodeStatus::SUCCESS;
    }

    // 【訂正】以前ここに「自車が“今”前方車に対してどちら側にいるかを最優先する」
    // ロジックを試験的に入れていたが、実測（現場を目視確認）の結果これは誤りだった。
    // このコーナーでは自車が着手時点でego_lateral=+2.45mの側（中央線基準でプラス側）
    // にいたが、これは単にコース形状（左カーブ）で自然に生じる横ズレであり、
    // 「プラス側=安全」を意味しなかった。実際には正の法線方向（左）側にすぐ壁があり、
    // 負の法線方向（右）側が走行可能な空間だった。自車の現在位置基準の判断はコース
    // 形状由来のノイズを安全方向の判断と混同してしまうため使わない。
    // 前方車が中央からどちらかへ寄っていれば、その反対側（空いている側）を抜く。
    // 中央寄りで判断できない場合は default_pass_side（既定は右）を使う。
    // 【重要】ここは前方車の位置だけで決めており、コース上の壁・境界は見ていない。
    // このトラックでは右側に十分なスペースがあることを前提に既定側を右にしている。
    // side_sign_ は上のコリドー判定の直前で決定済み。
    // レーンチェンジ区間の起点をこの瞬間の自車位置に固定する。
    // 以後このマニューバが続く限り、この固定点からmaneuver_length走った所で
    // 満オフセットに達し、それより先はずっと満オフセットを維持する
    // （＝自車位置基準で毎tick引き直すと満オフセットに追いつけない問題の対策）。
    anchor_x_ = ego_odom_ptr->pose.pose.position.x;
    anchor_y_ = ego_odom_ptr->pose.pose.position.y;
    // 新しいマニューバの開始。closest_idxのヒントも作り直す（前回マニューバの
    // 古いインデックスを引きずらない）。
    has_closest_idx_hint_ = false;
    maneuver_started_s_ = now_s;
  }

  // 【追い越しは有界にする・2026-08-02 実測で追加】
  // 実測(run 20260802-161838)では追い越しが **169秒間途切れず**続き、走行267秒の
  // 63% を占めた。arc_from_anchor が 0→40m→0→30m と何度もリセットされ、
  // 指令オフセットは ±0.5〜1.8m を絶えず揺れ、実現値も +1.87〜-1.27m と符号が
  // 反転し続けていた。**車はレース中ずっと横に振られ続けており**、その結果
  // 2周目に壁ペナルティが7〜12秒間隔で7件出た（特定の場所が悪いのではなく、
  // どこにいても振られているから壁が近い所で当たる）。
  // 復帰で直したのと同じ構造の欠陥＝「終わる条件が無い」。
  // 抜けないまま長引く追い越しは、抜く価値より横に振られる害のほうが大きい。
  {
    // 【止まったまま進まないなら打ち切る・2026-08-02 実測で追加】
    // 実測(run 20260802-175902): 相手が停止して 3.94m 先を塞ぎ、自車は
    //   offset 0.52/0.52m, ego_lat=-0.37m, front_lat=-0.31m,
    //   TRUE_rival_clearance=0.06m, ego_speed=0.00m/s
    // で固まった。側(side_sign_)は「相手が -1.78m にいた時点」の幾何で左に確定し、
    // 以後 latch されて再評価されない。相手が正面へ移動して右が広くなった後も
    // 左のコリドー 0.51m へ寄せ続け、実クリアランス 6cm で詰んでいた。
    // 可否判定側は右の分離 1.49m を見ており、**判定と動作が逆の側を向いていた**。
    // latch はマニューバ中の側の反転を防ぐために要るので外さない。代わりに
    // 「止まったまま進まない」を打ち切り条件にし、いったん FollowLayer へ落として
    // オフセットを 0 に戻してから、見送り期間の後にゼロから側を選び直させる。
    const double ego_v_now = std::hypot(
      ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);
    if (ego_v_now >= kStallSpeedThreshold) {
      stall_since_s_ = 0.0;
    } else if (stall_since_s_ <= 0.0) {
      stall_since_s_ = now_s;
    }
    const bool stalled = (maneuver_started_s_ > 0.0) && (stall_since_s_ > 0.0) &&
                         (now_s - stall_since_s_ > kStallGiveupSec);
    if (stalled) {
      static rclcpp::Clock stall_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), stall_clock, 2000,
                           "⏱️ 追い越しを打ち切り: %.1f秒 停止したまま進んでいない"
                           "（側=%s のまま詰んでいる可能性）",
                           now_s - stall_since_s_, side_sign_ >= 0.0 ? "左" : "右");
    }
    if (stalled ||
        (maneuver_started_s_ > 0.0 && now_s - maneuver_started_s_ > kMaxOvertakeSec)) {
      static rclcpp::Clock giveup_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), giveup_clock, 2000,
                           "⏱️ 追い越しを打ち切り: %.0f秒かけて抜けていない（上限%.0f秒）",
                           now_s - maneuver_started_s_, kMaxOvertakeSec);
      maneuver_started_s_ = 0.0;
      committed_maneuver_length_ = 0.0;
      side_sign_ = 0.0;   // 次はゼロから側を選び直す
      stall_since_s_ = 0.0;
      // 【諦めた状態を保持する】これが無いと次の tick で即座に再着手し、
      // 打ち切り→再着手→また打ち切り を繰り返して車を横に振り続ける。
      giveup_until_s_ = now_s + kGiveupCooldownSec;
      // 「この見送りは打ち切り由来」と、打ち切った地点を覚えておく。
      // 上の ▶️ 早期解除は、ここから kRetryMoveM 動くまで効かせない。
      giveup_from_timeout_ = true;
      giveup_x_ = ego_odom_ptr->pose.pose.position.x;
      giveup_y_ = ego_odom_ptr->pose.pose.position.y;
      // 再挑戦は「より手前から緩やかに」。同じ横オフセットを長い距離で作れば
      // 必要な横加速度が下がり、コリドーからはみ出しにくくなる。
      retry_length_scale_ = std::min(retry_length_scale_ * 1.2, kMaxRetryLengthScale);
      return BT::NodeStatus::FAILURE;   // FollowLayer（減速して相手のリアに追従）へ落とす
    }
  }

  // 【毎tick コリドーで丸め直す・2026-07-31 実測で追加】
  // 従来はコリドーによる丸めが未着手ブランチの中だけで行われ、着手した次のtickには
  // ローカル変数 offset_magnitude が生の offset_d(1.8m) に戻っていた。その結果
  //   ・着手地点で許されたのは 1.48m なのに -1.80m を指令し続ける
  //   ・指令を抱えたまま、着手時より狭い区間へ入っても縮まない
  // という二重の穴があり、クラウド実測(run 20260730-213455)の壁接触3件はすべて
  // 「壁まで1.00-1.33m」＝丸めが効いていれば起きない位置で発生していた。
  // 着手時の丸め値を保持し、さらに今この瞬間のコリドーでも頭打ちにする。
  // 縮む向きの変更は rate_limit を通るので、急に引き戻して相手に寄ることはない。
  {
    const double ub = get_bb_double(config().blackboard, "corridor_ub", 99.0);
    const double lb = get_bb_double(config().blackboard, "corridor_lb", -99.0);
    // 【速度依存の壁マージン・2026-08-20】低速でだけ上乗せする（0.0 で無効＝既定）。
    // 実測: 0.5-2m/s では95%の時間カーブ内側に張り付き壁まで0.67m（半幅0.65＝実質2cm）、
    // 8-12m/s では1.44m。corridor_margin 一律1.30 はこの差を織り込んでいない。
    // ⚠️param_corridor_margin 自体は書き換えない（corridor_ub/lb は publish 時に
    //    margin を足し消費時に引く設計なので、tick ごとに動くと足し引きがずれる）。
    const double margin_bonus =
      get_bb_double(config().blackboard, "param_corridor_margin_bonus", 0.0);
    const double margin_eff = corridor_margin + margin_bonus;
    double live_allowed = (side_sign_ >= 0.0)
      ? std::max(0.0, ub - margin_eff)
      : std::max(0.0, -lb - margin_eff);
    // 【戻り切れる分だけ許す・2026-08-20】corridor_retreat_* は
    // 「d先の狭い所に着くまでに横へ戻り切れる量」。-1 は無効（既定）。
    // ⚠️ ここでしか使わない。corridor_ub/lb 側へ折り込むと**清走の横目標**が動く
    //    （[[lateral_target_is_corridor_center]]、実測で eval が 243.9→246.0秒）。
    //    追い越しのオフセットだけを縛るのが要点。
    {
      const double rt = (side_sign_ >= 0.0)
        ? get_bb_double(config().blackboard, "corridor_retreat_ub", -1.0)
        : get_bb_double(config().blackboard, "corridor_retreat_lb", -1.0);
      if (rt >= 0.0 && rt < live_allowed) {
        static rclcpp::Clock rt_clock(RCL_STEADY_TIME);
        RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), rt_clock, 2000,
                             "↩️ 戻り切れないので許容を %.2f→%.2fm へ下げる（%s側）",
                             live_allowed, rt, (side_sign_ >= 0.0) ? "右" : "左");
        live_allowed = rt;
      }
    }

    // 【自車位置から実測した空きでも頭打ちにする・2026-08-01】
    // corridor_ub/lb は参照線からの幅なので、車が参照線から外れているぶんが
    // 織り込まれない。コーナーでは実測で 2-3m 外れており、そこへ corridor 基準の
    // オフセットを出すと足し算になって壁に当たる。公式判定でもペナルティ24件中
    // 21件が wall だった（run 20260731-233508/234115/234927/235750）。
    // ego_room_* は占有格子へ自車の姿勢でレイを飛ばした実測値。そこから車体の
    // 外接円半径ぶん(corridor_margin と同値)を引いたものが、今この瞬間に
    // その方向へ出せる上限。
    // 【この頭打ちは実測で差し戻した・2026-08-01】
    //     live_allowed = min(live_allowed, |applied| + max(0, ego_room - corridor_margin))
    // としたところ、16km/h の相手でペナルティ 6件 -> 15件、スタック 64 -> 155tick に
    // 悪化した（基準 run 20260731-234115 vs run 20260801-002941、いずれも制御32Hz）。
    // 原因はレイの向き。ego_room_* は車体の *真横* へ飛ばして測っているので、
    // コーナーでは走行可能な方向ではなく内側の壁までの距離を返し、実際より狭いと
    // 判定する。その過小評価で「もう寄れない」と判断し、回避できずにスタックが増えた。
    // 使うなら、真横ではなく「これから通る経路の法線方向」で測る必要がある。
    // ego_room_left/right の publish 自体は残してある（誤りは使い方の側）。
    // 【着手時の値では固定しない・2026-07-31 の overtake-ab 実測】最初この丸めを
    // min(着手時, 現在) にしたところ、狭い区間で着手した 0.51m が最後まで上限に
    // なり、その先の広い区間へ出ても広がらないので分離1.45mに一度も届かず、
    // 追い越しが1回も成立しなかった（6周中2周が56.7s/71.4s、接触は0）。
    // corridor_ub/lb は「この先 maneuver+hold ぶんの区間で維持できる幅」として
    // publish されているので、現在値だけで頭打ちにすれば
    // 「出た先が壁」は防ぎつつ、広い所では出せる量まで戻せる。
    // 【一度出したら引き戻さない・2026-08-05 実測で追加】
    // 着手判定は毎tick走り続けるので、横へ出ている最中に「分離不足」「寄り切り距離
    // 不足」が立つとオフセット目標がその場で縮み、車は相手の後ろへ戻って減速する。
    // 実測（race27）では追い越し中の急減速5回すべてで、直前0.1〜1.2秒以内に
    // 「着手見送り」が出てオフセットが 1.80m → 0.51m へ引き戻されていた
    // （速度 4.01 → 1.57m/s）。同じ形が race24 で17回、race26 で20回、race27 で15回。
    // 特に「寄り切り距離不足」は近づくほど不成立になるので、**接近するほど引き返す**。
    //
    // そこで、一度 overtake_commit_min 以上出せたら、そのピークの hold 割合を
    // **下限** として保持する。⚠️ 上限側（live_allowed）は従来どおり効かせるので、
    // 壁やコリドーの外へ出ることはない。
    // ⚠️ 2026-07-31 に「着手時の値で **上限** を固定」して失敗した記録があるが
    // （狭い所で着手した0.51mが最後まで上限になり追い越しが1回も成立しなかった）、
    // これは下限なので別物。overtake_commit_hold <= 0 で無効（既定）。
    const double hold = get_bb_double(config().blackboard, "param_overtake_commit_hold", 0.0);
    const double commit_min =
      get_bb_double(config().blackboard, "param_overtake_commit_min", 1.0);
    if (hold > 0.0) {
      committed_offset_magnitude_ = std::max(committed_offset_magnitude_, std::abs(applied));
      if (committed_offset_magnitude_ >= commit_min) {
        offset_magnitude = std::max(std::abs(offset_magnitude),
                                    committed_offset_magnitude_ * hold);
      }
    }
    // 【拘束の出所を記録する・2026-08-19】既定 0 ＝ 無効。
    // s≈70 で指令が潰される経路は live_allowed だと実測で確定しているが
    // （lb と指令が小数第2位まで一致）、その live_allowed を作る sustain が
    // 「先の狭さを shape で割って甘く見積もっている」かどうかは、
    // sustain / 生の room / live_allowed のどれもログに出ていないので検証できない。
    // 3値と、commit hold の下限が上書きされたかを1行で出す。
    if (get_bb_double(config().blackboard, "param_debug_allowed_log", 0.0) > 0.0) {
      const double raw_room = (side_sign_ >= 0.0)
        ? get_bb_double(config().blackboard, "corridor_room_ub_raw", -1.0)
        : get_bb_double(config().blackboard, "corridor_room_lb_raw", -1.0);
      const double sustain = (side_sign_ >= 0.0)
        ? get_bb_double(config().blackboard, "corridor_sustain_ub", -1.0)
        : get_bb_double(config().blackboard, "corridor_sustain_lb", -1.0);
      const double floor_from_hold =
        (hold > 0.0 && committed_offset_magnitude_ >= commit_min)
          ? committed_offset_magnitude_ * hold : 0.0;
      static rclcpp::Clock dbg_clock(RCL_STEADY_TIME);
      RCLCPP_INFO_THROTTLE(
        rclcpp::get_logger("bt_navigator"), dbg_clock, 500,
        "🔍 許容の内訳: s=%.1f side=%s live_allowed=%.2f (sustain=%.2f 生room=%.2f margin=%.2f) "
        "hold下限=%.2f 採用=%.2f 点ごと成形後@足元=%.2f(前tick)%s",
        get_bb_double(config().blackboard, "ego_arc_s", -1.0),
        (side_sign_ >= 0.0) ? "右" : "左", live_allowed, sustain, raw_room, corridor_margin,
        floor_from_hold, std::min(std::abs(offset_magnitude), live_allowed),
        std::abs(shaped_at_ego_),
        (floor_from_hold > live_allowed + 1e-3) ? " ← hold下限が上書きされた" : "");
    }
    // 【掃引ガードを消費する・2026-08-20】既定 OFF（node 側の horizon が 0.0 なら
    // sweep_guard_* は DBL_MAX なので、この分岐は何もしない）。
    // 出している側のオフセットについてだけ、掃引で壁に近づくと分かった量ぶん下げる。
    // ⚠️瞬時値(ego_room)で頭打ちにするのは清走の56%を0.5m絞るので不可だった。掃引は
    //    誤警報 2.8% で、しかも「これから通る所」を見るので正常な旋回と区別できる。
    // ⚠️戻すのはレート制限(offset_rate)を通るので急に引き戻さない。
    {
      const double thr = get_bb_double(
        config().blackboard, "param_sweep_guard_clearance_m", 0.20);
      const double sw = (side_sign_ >= 0.0)
        ? get_bb_double(config().blackboard, "sweep_guard_left", 1e9)
        : get_bb_double(config().blackboard, "sweep_guard_right", 1e9);
      const double cut_max = get_bb_double(
        config().blackboard, "param_sweep_guard_max_correction_m", 0.40);
      if (sw < thr - 1e-6) {
        // 足りない分だけ引く。上限は閾値とは別パラメータ（感度と介入の強さを分ける）。
        const double cut = std::min(cut_max, thr - sw);
        const double reduced = std::max(0.0, std::abs(offset_magnitude) - cut);
        if (reduced < std::abs(offset_magnitude)) {
          static rclcpp::Clock sgc_clock(RCL_STEADY_TIME);
          RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), sgc_clock, 1000,
                               "🧹 掃引ガードでオフセットを %.2f→%.2fm へ下げる"
                               "（%s側の掃引余裕 %.2fm < 閾値 %.2fm）",
                               std::abs(offset_magnitude), reduced,
                               (side_sign_ >= 0.0) ? "左" : "右", sw, thr);
        }
        offset_magnitude = reduced;
      }
    }
    offset_magnitude = std::min(std::abs(offset_magnitude), live_allowed);
  }

  // オフセットがほぼ0へ戻ったらコミットを解除する（次の追い越しへ持ち越さない）。
  if (std::abs(applied) < 0.05) { committed_offset_magnitude_ = 0.0; }

  // 現在の横オフセットを target_offset へ向けてレート制限でせり出す
  const double target_offset = side_sign_ * std::abs(offset_magnitude);
  applied = rate_limit(applied, target_offset, offset_rate * dt);
  config().blackboard->set("applied_offset", applied);

  size_t new_closest_idx = 0;
  // 【各点のコリドーで成形する・2026-08-02】着手地点で許された量に律速されず、
  // 先で広がっていればそこまで出す。傾き上限で連続性（＝追従可能性）を担保する。
  CorridorShaping shaping;
  config().blackboard->get("corridor_points", shaping.pts);
  shaping.margin = corridor_margin;
  // ⚠️上の margin_bonus はブロックスコープなので読み直す（同じ値）。
  shaping.margin_bonus =
    get_bb_double(config().blackboard, "param_corridor_margin_bonus", 0.0);
  Trajectory out = build_offset_trajectory(
    *base_traj_ptr,
    ego_odom_ptr->pose.pose.position.x, ego_odom_ptr->pose.pose.position.y,
    applied, maneuver_length_eff,
    anchor_x_, anchor_y_,
    has_closest_idx_hint_, closest_idx_hint_, &new_closest_idx,
    shaping.pts ? &shaping : nullptr, &shaped_at_ego_);
  closest_idx_hint_ = new_closest_idx;
  has_closest_idx_hint_ = true;

  // 【target_speedが無視されていたバグの修正】この関数はXMLでtarget_speedを
  // 受け取りポートにも定義しているが、これまで一度もgetInputされておらず
  // 完全に無視されていた。そのためbase_trajectory由来の巡航速度のまま
  // 追い越し区間へ突入しており、MPC(e_psi重視でe_y追従が弱いQチューニング)が
  // 横オフセット指令に追いつく時間を確保できず、実クリアランス不足のまま
  // 前方車（駐車カート）へ接触していた（実測でgate2衝突の直接要因）。
  // ベース軌道より速い場合のみ減速適用（すでに遅い区間を無理に加速させない）。
  // マニューバ中も v_safe（このoffset_d/maneuver_lengthが要求する曲率を安全に
  // 追従できる上限速度）を超えさせない。target_speedはそれとは独立した
  // 追加の上限として扱う（両者のうち小さい方を採用）。
  double speed_cap_mps = std::min(target_speed_kmh / 3.6, v_safe);

  double ego_lateral_from_base = 0.0;
  config().blackboard->get("ego_lateral_from_base", ego_lateral_from_base);
  double front_vehicle_lateral_dbg = 0.0;
  config().blackboard->get("front_vehicle_lateral", front_vehicle_lateral_dbg);
  // 【実クリアランスは自車の姿勢基準で測る・2026-07-31 実測で変更】
  // 旧: |ego_lateral_from_base - front_vehicle_lateral|。どちらも「参照線からの横距離」
  // だが、自車と相手は 5-20m 離れた別の弧長位置に居るため、コースが曲がっていれば
  // 差を取っても実際の横方向の余裕にならない。実測(run 20260731-232249、756サンプル)で
  // 中央値 0.57m と出ていたが、真の相対横距離は 2.35m あった（誤差 p90 11.44m）。
  // この過小評価のせいで「詰めない」規則が常時発動し、前走車に張り付いたまま
  // 抜けず、やがて緊急停止 -> スタック -> 後退の泥沼に入っていた。
  // front_vehicle_lateral_rel は bt_navigator_node が V2X の生位置から自車の姿勢で
  // 直接測った値なので、参照線も弧長も経由しない。
  //
  // 【自車姿勢基準に変えて差し戻した・2026-08-01】front_vehicle_lateral_rel（V2Xの生位置を
  // 自車の姿勢で測った横成分）に置き換えたが、これは誤り。相手が遠くカーブの先に居ると
  // 「横成分」が巨大になる（実測 run 20260801-001254 で中央値9.44m・最大38.86m）。
  // その結果、下の追突防止の速度制限が事実上ずっと無効化され、16km/h のペナルティが
  // 6件 -> 11件に悪化した。
  // 正しい問いは「並んだときに幅が足りるか」で、それは *同じ弧長位置* で比べないと
  // 答えられない。ego_lateral_from_base と front_vehicle_lateral はどちらも
  // 「その車の位置での参照線からの横距離」なので、両車が線の形をなぞる限り、
  // 差は「自車が相手の位置まで進んだときの横の隙間」を近似する。これが元の設計意図。
  //
  // 【この差し戻しに至る前の誤検証について】自車姿勢基準の指標を「今後3秒の最接近距離と
  // 相関 +0.617、参照線基準は +0.043」として採用したが、この検証は循環していた。
  // 自車姿勢基準の横成分は距離が離れるほど大きくなるので、距離と相関するのは当然で、
  // 横方向の余裕を測れている証拠にはならない。
  const double true_rival_clearance =
    std::abs(ego_lateral_from_base - front_vehicle_lateral_dbg);
  const double ego_speed_now = std::hypot(
    ego_odom_ptr->twist.twist.linear.x, ego_odom_ptr->twist.twist.linear.y);
  const double arc_length_from_anchor = std::hypot(
    ego_odom_ptr->pose.pose.position.x - anchor_x_,
    ego_odom_ptr->pose.pose.position.y - anchor_y_);
  double dbg_gap = 0.0, dbg_closing = 0.0;
  config().blackboard->get("front_vehicle_gap", dbg_gap);
  config().blackboard->get("front_vehicle_closing_speed", dbg_closing);

  // 【横に出切るまでは相手に詰めない・2026-07-31 実測で追加】
  // true_rival_clearance（＝いま現実に空いている中心線間の横距離）は、これまで
  // ログに出すだけで一度も判断に使われていなかった。着手可否が使う「分離」は
  // 満オフセット到達後の予測値なので、寄り切る前は現実と大きく食い違う。
  // クラウド実測(run 20260730-213455 t=397.8)では 分離1.51m(必要1.45m)で青信号が
  // 出ている裏で true_rival_clearance は 0.57-0.77m しかなく、その状態のまま
  // closing 0.9m/s で詰めて追突している（gap 5.1m -> 1.68m）。
  // 幅が足りないうちは相手の速度までしか出さない＝車間を維持したまま横に出る。
  // 相手の後方に十分な車間があるうち（下の min_gap 以遠）は、詰めないと永遠に
  // 追い越しが始まらないので制限しない。
  // 【詰めてよい限界は速度で決まる・2026-07-31 実測で変更】
  // 旧: gap < kNoCloseGapM(6.0m 固定) なら常に相手の速度へ落とす。
  // これは「直線に入る前のコーナーで相手の直後まで詰める」という、追い越しに
  // 唯一有効な準備動作を構造的に禁止していた。直線の長さは 30-44m しかなく、
  // 6m 空けたまま直線に入ると、速度差 0.84m/s では詰めるだけで直線を使い切る。
  // 正しい限界は速度で決まる。三項に分ける:
  //     限界 = 車体長 + 反応距離(自車速度 * kHeadwaySec) + 速度差^2/(2*abort_decel)
  //
  // 【自車の絶対速度の項が要る理由・2026-07-31】速度差だけで決めると、自車8m/s・
  // 相手7.9m/s のとき限界が 2.0m になる。前走車はクラウド実測で 7.8-15.2km/h の
  // 遅い車であり、コーナー手前で自分の都合で減速する。その瞬間に 8m/s で 2m 後ろに
  // 居れば追突は避けられない。速度差が消える距離ではなく、自車速度に比例した
  // 余裕が要る。
  //   コーナー(自車2m/s, 速度差0.5m/s): 2.0 + 0.6 + 0.06 = 2.7m まで詰めてよい
  //   直線  (自車8m/s, 速度差2.0m/s): 2.0 + 2.4 + 1.00 = 5.4m 空ける
  // 「遅いところでは詰め、速いところでは空ける」＝コーナーで並びかけて直線で抜く。
  // 【速度依存の限界車間・障害物扱いは実測で差し戻した・2026-08-01】
  //     限界 = 2.0m + 0.3s*自車速度 + closing^2/(2*abort_decel)
  //     障害物(相手<5m/s)には速度を合わせず 4m/s を下限にする
  //     障害物には直線を待たずに着手する
  // の3点を同時に入れた結果、16km/h の相手でペナルティ 6件 -> 11件に悪化した
  // （基準 run 20260731-234115 vs run 20260801-001254、いずれも制御32Hz）。
  // 「コーナーで詰めて直線で抜く」という狙い自体は正しいはずだが、この形では
  // 車間を詰めた状態で壁際の判断が増え、崩れる回数が増えた。戻すときは3点を
  // 同時にではなく1点ずつ、16km/h と 12km/h で測ること。
  const double min_gap = kNoCloseGapM;
  // 【緩めた要求分離をここでも使う・2026-08-09 race64 の実測で修正】
  // update_overtake_viability() は「低速で張り付いた秒数」に応じて要求分離を
  // 1.45m から min_overtake_clearance_floor(1.32m) まで緩める（🪫 のログ）。
  // ところがその緩和は着手可否の判定にしか使われておらず、**この 🤝 は生の
  // 1.45m を読み続けていた**。実測(🤝 の true_clearance を全数集計):
  //     race60 n=22 中央0.69 / race61 n=31 中央0.92
  //     race63 n=56 中央0.50 / race64 n=59 中央0.62 最大1.37  ← 1.45m 到達 0%
  // **一度も届いていない**ので、他車6m以内では常に speed_cap = 相手の速度 が
  // 有効になり、縦速度が相手に固定されていた。届かない理由も数字が合う:
  //     コリドーが許す allowed 中央1.41m × MPC の実現率 0.51-0.74 ≒ 作れる分離 約1.0m
  // ゲートが系の物理的上限より上に置かれていた。
  // ⚠️ 緩和の条件も下限も既存のまま。1.32m は車体が触れる 1.30m より上なので、
  //    「触れてよい」ようにしたわけではない。0 を書けば従来動作（生の1.45m）。
  // ⚠️ ここは gap<6m のときだけ効く速度上限で、着手可否そのものは別途 viable 側が見る。
  double required_sep = min_overtake_clearance;
  {
    const double eff = get_bb_double(config().blackboard, "overtake_required_sep_eff", 0.0);
    if (eff > 0.0) { required_sep = std::min(required_sep, eff); }
  }
  if (true_rival_clearance < required_sep && dbg_gap < min_gap) {
    const double rival_speed = std::max(0.0, ego_speed_now - dbg_closing);
    // 【障害物には速度を合わせない・2026-07-31】クラウドの3台構成は
    // 「自車 + 対戦相手 + 遅いコンピューター車」で、後者は競争相手ではなく
    // 進路を塞ぐギミックである（実測: d3 は平均7.8km/h、周回間のばらつき0.06m/sで
    // 完全に同じ走りを繰り返す。対戦相手 d2 は15.2km/hでばらつき1.70m/s）。
    // 障害物に速度を合わせると自車まで 2-3m/s に落ち、その速度では横に動けず
    // 緊急停止 -> スタック -> 後退 -> 接触の連鎖に入る（実測 run 20260731-232249:
    // 12km/h の相手にラップ141秒、スタック192tick、接触5件）。
    // 横へ寄る操作が成立する速度は下回らせない。
    speed_cap_mps = std::min(speed_cap_mps, rival_speed);
    // 【最終段の下限に上書きさせない・2026-08-09】下の for でここの cap を out へ
    // 掛けても、bt_navigator_node が publish 直前に apply_min_cruise_speed で
    // 全点を 4.17m/s へ引き上げるので cap は車に届かない。実測(race57, T8 進入)で
    // speed_cap=1.44m/s を出しながら 6.66m/s で詰め、1秒後に接触した。
    // Blackboard 経由で「この tick は詰めてはいけない」を最終段へ伝える。
    config().blackboard->set("close_quarters_cap", speed_cap_mps);
    static rclcpp::Clock hold_clock(RCL_STEADY_TIME);
    RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"), hold_clock, 1000,
                         "🤝 横に出切るまで詰めない: true_clearance=%.2fm (必要%.2fm"
                         "%s), gap=%.2fm < 限界%.2fm (closing=%.2fm/s) -> speed_cap=%.2fm/s",
                         true_rival_clearance, required_sep,
                         (required_sep < min_overtake_clearance - 1e-3) ? "・🪫緩和済" : "",
                         dbg_gap, min_gap, dbg_closing, speed_cap_mps);
  }

  for (auto & p : out.points) {
    if (p.longitudinal_velocity_mps > speed_cap_mps) {
      p.longitudinal_velocity_mps = static_cast<float>(speed_cap_mps);
    }
  }
  config().blackboard->set("traj_source", std::string("🔄Overtake"));
  config().blackboard->set("output_trajectory", out);
  static rclcpp::Clock throttle_clock(RCL_STEADY_TIME);
  RCLCPP_INFO_THROTTLE(rclcpp::get_logger("bt_navigator"),
                       throttle_clock, 500,
                       "🔄 Overtaking. offset %.2f/%.2fm (ego_lat_from_base=%.2fm, front_lat=%.2fm, "
                       "TRUE_rival_clearance=%.2fm, v_safe=%.2fm/s, "
                       "ego_speed=%.2fm/s, speed_cap=%.2fm/s, arc_from_anchor=%.2fm/%.2fm, "
                       "gap=%.2fm, closing=%.2fm/s"
                       // 【診断・2026-08-11 race86】T8入口で停止車の横に並びながら
                       // target_offset=0.00 のまま157秒動けなかった。道幅も分離も足りて
                       // いる計算になるのに 0 になる経路が静的に追えないので、
                       // offset_magnitude を決める入力をそのまま出す。挙動は変えない。
                       ", side=%s, corridor_ub=%.2f, corridor_lb=%.2f, corridor_margin=%.2f"
                       ", committed=%.2f)",
                       applied, target_offset, ego_lateral_from_base, front_vehicle_lateral_dbg,
                       true_rival_clearance, v_safe,
                       ego_speed_now, speed_cap_mps, arc_length_from_anchor, maneuver_length_eff,
                       dbg_gap, dbg_closing,
                       side_sign_ >= 0.0 ? "左" : "右",
                       get_bb_double(config().blackboard, "corridor_ub", 99.0),
                       get_bb_double(config().blackboard, "corridor_lb", -99.0),
                       corridor_margin, committed_offset_magnitude_);
  return BT::NodeStatus::SUCCESS;
}

} // namespace bt_navigator
