cmake_minimum_required(VERSION 3.8)
project(bt_navigator)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -----------------------------------------------------------------------------
# 依存パッケージの検索
# -----------------------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
# 【コンポーネント化同期】コンポーネント登録マクロ用の依存を追加
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(autoware_auto_planning_msgs REQUIRED)
# 【前方車両検知】V2X 他車位置配列（大会環境で実配信）を購読するための依存
find_package(v2x_msgs REQUIRED)

# -----------------------------------------------------------------------------
# インクルードディレクトリの設定
# -----------------------------------------------------------------------------
include_directories(
  include
)

# -----------------------------------------------------------------------------
# ターゲット（実行ファイル）の設定
# -----------------------------------------------------------------------------
add_executable(bt_navigator_node
  src/main.cpp
  src/bt_navigator_node.cpp
  src/bt_nodes/condition_nodes.cpp
  src/bt_nodes/action_nodes.cpp
)

# 依存メッセージ等のインターフェースおよびコアライブラリをターゲットに紐付け
# 【環境同期】v2x_msgs（前方車検知）、rclcpp_components を含め依存関係を解決
ament_target_dependencies(bt_navigator_node
  rclcpp
  rclcpp_components
  behaviortree_cpp
  geometry_msgs
  nav_msgs
  std_msgs
  autoware_auto_planning_msgs
  v2x_msgs
)

# -----------------------------------------------------------------------------
# インストール設定
# -----------------------------------------------------------------------------
# バイナリのインストール設定
install(TARGETS bt_navigator_node
  DESTINATION lib/${PROJECT_NAME}
)

# launch ディレクトリと config ディレクトリを install 空間にコピーする設定
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

# -----------------------------------------------------------------------------
# 終了処理
# -----------------------------------------------------------------------------
ament_package()
