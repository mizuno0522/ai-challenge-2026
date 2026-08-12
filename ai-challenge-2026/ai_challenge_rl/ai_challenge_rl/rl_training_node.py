#!/usr/bin/env python3
import rclpy
import threading
from rclpy.executors import MultiThreadedExecutor

# Stable-Baselines3 (PPOアルゴリズム) のインポート
# ※事前に pip install stable-baselines3 でインストールしてください
from stable_baselines3 import PPO

# 自作モジュールからのインポート
from ai_challenge_rl.envs.awsim_env import AWSIMEnv
from ai_challenge_rl.core.ros_interface import ROSInterface

def ros_spin_thread(executor):
    """ROS 2のトピック通信をバックグラウンドで処理し続けるスレッド"""
    try:
        executor.spin()
    except Exception as e:
        print(f"[ROS Thread] Spin interrupted: {e}")

def main(args=None):
    # 1. ROS 2の初期化
    rclpy.init(args=args)
    
    # 2. ROS 2通信を担うインターフェースノードの生成
    ros_interface = ROSInterface()
    
    # マルチスレッドエグゼキュータの設定（トピックの受信漏れを防ぐ）
    executor = MultiThreadedExecutor()
    executor.add_node(ros_interface)
    
    # ROSのスレッドをバックグラウンドで開始
    spin_thread = threading.Thread(target=ros_spin_thread, args=(executor,), daemon=True)
    spin_thread.start()
    ros_interface.get_logger().info("ROS 2 spin thread started.")

    try:
        # 3. カスタムGymnasium環境の生成（ROSインターフェースをインジェクション）
        ros_interface.get_logger().info("Initializing Gymnasium Environment...")
        env = AWSIMEnv(ros_interface=ros_interface)
        
        # 4. 強化学習モデル（PPO）の定義
        # CPU環境を想定しているため、MlpPolicy（多層パーセプトロン）を使用
        ros_interface.get_logger().info("Configuring RL Agent (PPO)...")
        model = PPO(
            policy="MlpPolicy",
            env=env,
            learning_rate=3e-4,
            n_steps=2048,
            batch_size=64,
            n_epochs=10,
            gamma=0.99,
            verbose=1,
            tensorboard_log="./tensorboard_logs/ai_challenge_rl/"
        )
        
        # 5. 学習の実行（まずはトータル10万ステップの探索）
        ros_interface.get_logger().info("Starting Reinforcement Learning Training...")
        model.learn(total_timesteps=100000, progress_bar=True)
        
        # 6. 学習済みモデルの保存
        ros_interface.get_logger().info("Training finished. Saving model...")
        model.save("awsim_ppo_trajectory_model")
        
    except KeyboardInterrupt:
        ros_interface.get_logger().info("Training interrupted by user.")
    finally:
        # 7. 終了処理
        ros_interface.get_logger().info("Shutting down nodes...")
        executor.shutdown()
        ros_interface.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        print("Shutdown complete.")

if __name__ == '__main__':
    main()
