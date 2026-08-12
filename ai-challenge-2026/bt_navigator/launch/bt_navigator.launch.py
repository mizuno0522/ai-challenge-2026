import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. パッケージの share ディレクトリを取得
    pkg_dir = get_package_share_directory('bt_navigator')
    
    # 2. config/wet_safety.yaml の絶対パスを生成
    param_file_path = os.path.join(pkg_dir, 'config', 'dry_aggressive.yaml')
    
    # 3. bt_navigator_node の起動定義
    bt_navigator_node = Node(
        package='bt_navigator',
        executable='bt_navigator_node',
        name='bt_navigator_node',
        output='screen',
        # ここで yaml ファイルのパスをそのまま配列で渡します
        parameters=[param_file_path]
    )
    
    return LaunchDescription([
        bt_navigator_node
    ])
