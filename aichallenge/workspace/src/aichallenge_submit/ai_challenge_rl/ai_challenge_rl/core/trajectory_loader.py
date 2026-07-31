#!/usr/bin/env python3
import os
import numpy as np

class TrajectoryLoader:
    def __init__(self):
        pass

    def load_from_csv(self, file_path: str) -> np.ndarray:
        """
        CSVファイルから走行軌跡の X, Y 座標を読み込む
        想定CSVフォーマット例:
        x, y, yaw, velocity ... （先頭2列が X, Y 座標であること）
        """
        if not os.path.exists(file_path):
            raise FileNotFoundError(f"Trajectory file not found at: {file_path}")

        try:
            # 最初の1行がヘッダー（文字列）の場合は、skiprows=1 でスキップします。
            # 使う列を columns=(0, 1) で指定し、XとYの座標だけを抽出
            data = np.loadtxt(file_path, delimiter=',', skiprows=1, usecols=(0, 1))
            
            # データの健全性チェック
            if data.ndim != 2 or data.shape[1] != 2:
                raise ValueError("Trajectory data must be an (N, 2) array of X and Y coordinates.")
                
            print(f"[TrajectoryLoader] Successfully loaded {len(data)} points from {file_path}")
            return data.astype(np.float32)

        except Exception as e:
            print(f"[TrajectoryLoader] Error loading CSV: {e}")
            # 万が一読み込めなかった場合のデバッグ用ダミーデータ生成（半径50mの円形コース）
            print("[TrajectoryLoader] Falling back to generating a dummy circular trajectory...")
            theta = np.linspace(0, 2 * np.pi, 360)
            x = 50.0 * np.cos(theta)
            y = 50.0 * np.sin(theta)
            return np.stack([x, y], axis=1).astype(np.float32)
