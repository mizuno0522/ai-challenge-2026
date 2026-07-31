import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # パッケージのシェアディレクトリを取得
    package_dir = get_package_share_directory('ai_challenge_rl')
    
    # config/training_config.yaml のパスを設定
    config_file_path = os.path.join(package_dir, 'config', 'training_config.yaml')

    # 強化学習ノードの定義
    rl_training_node = Node(
        package='ai_challenge_rl',
        executable='rl_training_node',
        name='rl_training_node',
        output='screen',
        # YAMLパラメータファイルをノードに渡す
        parameters=[config_file_path],
        # ログレベルをINFOに設定
        arguments=['--ros-args', '--log-level', 'info']
    )

    return LaunchDescription([
        rl_training_node
    ])
