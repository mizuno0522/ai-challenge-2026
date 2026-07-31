#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "bt_navigator/bt_navigator_node.hpp"

int main(int argc, char ** argv)
{
  // 1. ROS 2 環境の初期化
  rclcpp::init(argc, argv);

  // 2. 独自のノードオプションが必要な場合はここで設定（マルチスレッド実行など）
  rclcpp::NodeOptions options;

  // 3. bt_navigator_node の作成
  auto node = std::make_shared<bt_navigator::BtNavigatorNode>(options);

  // 4. ノードの実行（シグナルを待機し、コールバックやタイマーを回し続ける）
  rclcpp::spin(node);

  // 5. 終了処理
  rclcpp::shutdown();
  return 0;
}
