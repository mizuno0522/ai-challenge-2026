import numpy as np

class RewardFunction:
    def __init__(self):
        self.prev_action = np.zeros(2, dtype=np.float32) # [target_speed, steering]
        
    def compute(self, state, current_velocity, action, is_collision):
        """
        Args:
            state: StateBuilderで作った状態ベクトル [cte, velocity, steering, ...]
            current_velocity: 現在の実際の速度 (m/s)
            action: 今回AIが出した行動 [目標速度, 目標ステアリング]
            is_collision: 衝突ノイズや急減速から判定した衝突フラグ
        """
        cte = state[0]
        
        # 1. 基本報酬: 進行方向へ進んでいる速度（速度が出るほど高報酬）
        # ただしコースアウト(CTEが大きい)している時は速度報酬を減衰させる
        cte_penalty_factor = np.exp(-0.5 * (cte ** 2)) # ズレが0なら1.0、離れるほど0に近づく
        reward = current_velocity * cte_penalty_factor
        
        # 2. コースアウト・ライン逸脱ペナルティ
        # サンプル軌跡から2.5メートル以上離れたらペナルティ
        if abs(cte) > 2.5:
            reward -= 10.0
            
        # 3. 躍度（Jerk）ペナルティ: スムーズな運転を促す
        # 前回のアクションとの差分が大きい（急ハンドル、急ブレーキ）ほどマイナス
        action_jerk = np.linalg.norm(action - self.prev_action)
        reward -= 0.5 * action_jerk
        
        # 4. 衝突ペナルティ（エピソード終了レベルの重大ペナルティ）
        if is_collision:
            reward -= 100.0
            
        # 次回ステップのために現在のアクションを保存
        self.prev_action = action.copy()
        
        return float(reward)

    def check_terminal(self, state, is_collision, elapsed_steps):
        """エピソードを終了(リセット)するかどうかの判定"""
        cte = state[0]
        
        # 著しいコースアウト、または壁への衝突、またはタイムアウト(例: 1エピソード1000ステップ)
        terminated = False
        truncated = False
        
        if abs(cte) > 3.0 or is_collision:
            terminated = True
        if elapsed_steps >= 1000:
            truncated = True
            
        return terminated, truncated
