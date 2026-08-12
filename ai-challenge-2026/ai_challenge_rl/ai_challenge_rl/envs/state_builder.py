import numpy as np
from scipy.spatial import KDTree

class StateBuilder:
    def __init__(self, reference_trajectory: np.ndarray):
        """
        Args:
            reference_trajectory: サンプルの走行軌跡データ。
                                  形状は (N, 2) で [[x1, y1], [x2, y2], ...] を想定。
        """
        self.trajectory = reference_trajectory
        # CPUで超高速に近傍探索を行うためのツリーを構築
        self.kdtree = KDTree(self.trajectory)
        
    def build(self, current_pose, current_velocity, current_steering):
        """ROSの生データから強化学習用の状態ベクトル(Observation)を生成"""
        if current_pose is None:
            # データがまだ届いていない初期状態のフォールバック
            return np.zeros(6, dtype=np.float32)
            
        x = current_pose.position.x
        y = current_pose.position.y
        
        # 1. サンプル軌跡の中で、現在位置に一番近い点(インデックス)を検索
        distance, closest_idx = self.kdtree.query([x, y])
        
        # 2. 進行方向のズレ（クロストラックエラー: CTE）の計算
        # 近傍点とその次の点をつなぐベクトル
        next_idx = (closest_idx + 1) % len(self.trajectory)
        p1 = self.trajectory[closest_idx]
        p2 = self.trajectory[next_idx]
        
        # 自車へのベクトルと軌跡ベクトルの外積から、左右どちらにどれだけズレているかを算出
        line_vec = p2 - p1
        line_len = np.linalg.norm(line_vec)
        if line_len > 1e-5:
            line_unit_vec = line_vec / line_len
            car_vec = np.array([x, y]) - p1
            # 外積で左右の符号付き偏差(CTE)を取得
            cte = car_vec[0] * line_unit_vec[1] - car_vec[1] * line_unit_vec[0]
        else:
            cte = 0.0

        # 3. 前方のコース曲率の簡易表現 (例: 10点先、20点先の相対座標)
        lookahead_idx_1 = (closest_idx + 10) % len(self.trajectory)
        lookahead_p = self.trajectory[lookahead_idx_1]
        lookahead_vec = lookahead_p - np.array([x, y])
        
        # 4. すべての状態を1つのベクトルに結合
        # [クロストラックエラー, 現在の速度, 現在のステアリング角, 前方目標の相対X, 前方目標の相対Y]
        state = np.array([
            cte,
            current_velocity,
            current_steering,
            lookahead_vec[0],
            lookahead_vec[1]
        ], dtype=np.float32)
        
        return state
