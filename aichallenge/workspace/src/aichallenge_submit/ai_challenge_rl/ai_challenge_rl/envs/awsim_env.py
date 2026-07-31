import gymnasium as gym
from gymnasium import spaces
import numpy as np
import time

from ai_challenge_rl.envs.state_builder import StateBuilder
from ai_challenge_rl.envs.reward import RewardFunction
from ai_challenge_rl.core.trajectory_loader import TrajectoryLoader

class AWSIMEnv(gym.Env):
    metadata = {"render_modes": ["human"]}

    def __init__(self, ros_interface):
        super(AWSIMEnv, self).__init__()
        self.ros_interface = ros_interface
        
        # 1. サンプルのTrajectoryデータをロード (仮のCSVパス。実際の設定に合わせて変更)
        # 形状は (N, 2) の numpy 配列を想定
        loader = TrajectoryLoader()
        ref_trajectory = loader.load_from_csv("/tmp/sample_trajectory.csv")
        
        # コンポーネントの初期化
        self.state_builder = StateBuilder(ref_trajectory)
        self.reward_function = RewardFunction()
        
        # 2. Action空間の定義: [目標速度(m/s), 目標ステアリング角(rad)]
        # カートの性能に合わせて限界値を設定（例: 0〜15m/s、-0.5〜0.5rad）
        self.action_space = spaces.Box(
            low=np.array([0.0, -0.5], dtype=np.float32),
            high=np.array([15.0, 0.5], dtype=np.float32),
            dtype=np.float32
        )
        
        # 3. Observation空間の定義 (StateBuilder.build が返すベクトルの形状)
        # 今回は5つの要素を持つ連続値ベクトル
        self.observation_space = spaces.Box(
            low=-np.inf, high=np.inf, shape=(5,), dtype=np.float32
        )
        
        self.elapsed_steps = 0
        self.prev_velocity = 0.0

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.elapsed_steps = 0
        self.prev_velocity = 0.0
        
        # AWSIMへの初期位置リセット要求トピックの送信や、
        # 車両が完全に停止/初期化されるまで少し待機するロジックをここに挟む
        self.ros_interface.publish_control_cmd(0.0, 0.0)
        time.sleep(0.5) 
        
        # 初期状態の取得
        current_pose = self.ros_interface.get_latest_pose()
        current_vel = self.ros_interface.get_latest_velocity()
        current_steer = self.ros_interface.get_latest_steering()
        
        state = self.state_builder.build(current_pose, current_vel, current_steer)
        info = {}
        
        return state, info

    def step(self, action):
        self.elapsed_steps += 1
        
        # 1. AIが決めたAction（目標速度、操舵角）をROSトピックとしてPublish
        target_speed = float(action[0])
        target_steer = float(action[1])
        self.ros_interface.publish_control_cmd(target_speed, target_steer)
        
        # 2. シミュレータ側の物理演算が進むのをわずかに待つ (同期通信がない場合のタイムステップ制御)
        # AWSIMのシミュレーション周期（例: 20Hzなら0.05秒）に合わせる
        time.sleep(0.05)
        
        # 3. 最新の車両状態をリポジトリ(ros_interface)から引き出す
        current_pose = self.ros_interface.get_latest_pose()
        current_vel = self.ros_interface.get_latest_velocity()
        current_steer = self.ros_interface.get_latest_steering()
        
        # 4. 衝突判定ロジック: 前のステップからの異常な急減速を検知（壁クラッシュなど）
        is_collision = False
        if self.prev_velocity > 3.0 and current_vel < 0.5:
            is_collision = True
        self.prev_velocity = current_vel
        
        # 5. 次の状態、報酬、終了判定を計算
        state = self.state_builder.build(current_pose, current_vel, current_steer)
        reward = self.reward_function.compute(state, current_vel, action, is_collision)
        terminated, truncated = self.reward_function.check_terminal(state, is_collision, self.elapsed_steps)
        
        info = {"is_success": truncated and not terminated}
        
        return state, reward, terminated, truncated, info
