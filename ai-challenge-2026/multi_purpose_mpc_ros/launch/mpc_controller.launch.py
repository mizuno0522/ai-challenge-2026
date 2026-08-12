from pathlib import Path
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
)

from launch_ros.actions import Node, SetParameter


def launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_obstacle_avoidance = LaunchConfiguration("use_obstacle_avoidance")
    use_boost_acceleration = LaunchConfiguration("use_boost_acceleration")
    use_stats = LaunchConfiguration("use_stats")
    # 【MPPI ハイブリッド・2026-08-01】true にすると MPPI と control_selector を足し、
    # NMPC の出力先を専用トピックへ逃がす。false（既定）なら NMPC が従来どおり
    # /control/command/control_cmd を直接 publish するので挙動は一切変わらない。
    use_mppi = LaunchConfiguration("use_mppi")
    mppi_on = IfCondition(use_mppi)

    config_path = (
        Path(get_package_share_directory("multi_purpose_mpc_ros"))
        / "config"
        / "config.yaml"
    )

    ref_vel_path = (
        Path(get_package_share_directory("multi_purpose_mpc_ros"))
        / "config"
        / "ref_vel.yaml"
    )

    mpc_controller = Node(
        package="multi_purpose_mpc_ros",
        executable="run_mpc_controller.bash",
        name="mpc_controller",
        output="both",
        emulate_tty=True,  # https://github.com/ros2/launch/issues/188
        sigterm_timeout="10",
        arguments=[
            "--config_path",
            str(config_path),
            "--ref_vel_path",
            str(ref_vel_path),
            "--ros-args",
            "--log-level",
            "info",
        ],
        parameters=[
            {"use_boost_acceleration": use_boost_acceleration},
            {"use_obstacle_avoidance": use_obstacle_avoidance},
            {"use_stats": use_stats},
            # OpaqueFunction の中なので実値が取れる。条件付きのトピック名は
            # 置換式でやるより、ここで解決してしまうほうが読みやすい。
            {"command_topic": "/control/command/control_cmd_nmpc"
                if use_mppi.perform(context).lower() in ("true", "1")
                else "/control/command/control_cmd"},
        ],
    )

    mppi_controller = Node(
        package="multi_purpose_mpc_ros",
        executable="run_mppi_controller.bash",
        name="mppi_controller",
        output="both",
        emulate_tty=True,
        sigterm_timeout="10",
        arguments=["--ros-args", "--log-level", "info"],
        condition=mppi_on,
    )

    control_selector = Node(
        package="multi_purpose_mpc_ros",
        executable="run_control_selector.bash",
        name="control_selector",
        output="both",
        emulate_tty=True,
        arguments=["--ros-args", "--log-level", "info"],
        condition=mppi_on,
    )

    boost_commander = Node(
        package="multi_purpose_mpc_ros",
        executable="boost_commander",
        name="boost_commander",
        output="both",
        emulate_tty=True,  # https://github.com/ros2/launch/issues/188
        arguments=[
            "--ros-args",
            "--log-level",
            "info",
        ],
        condition=IfCondition(use_boost_acceleration),
    )

    path_constraints_provider = Node(
        package="multi_purpose_mpc_ros",
        executable="path_constraints_provider.bash",
        name="path_constraints_provider",
        output="both",
        emulate_tty=True,  # https://github.com/ros2/launch/issues/188
        arguments=[
            "--config_path",
            str(config_path),
            "--ros-args",
            "--log-level",
            "info",
        ],
        parameters=[
            {"use_boost_acceleration": use_boost_acceleration},
            {"use_obstacle_avoidance": use_obstacle_avoidance},
        ],
        condition=IfCondition(use_obstacle_avoidance),
    )

    return [
        SetParameter('use_sim_time', use_sim_time),
        mpc_controller, boost_commander, path_constraints_provider,
        mppi_controller, control_selector]


def generate_launch_description():
    arg_configs = [
        # (arg_name, default_value, description)
        ("use_sim_time", "true", "Use simulation time or not"),
        (
            "use_boost_acceleration",
            "false",
            "Use the boost acceleration for AWSIM simulation",
        ),
        (
            "use_obstacle_avoidance",
            "false",
            "Use the functionality of obstacle avoidance",
        ),
        (
            "use_stats",
            "false",
            "Use the execution statistics",
        ),
        (
            "use_mppi",
            "false",
            "Run MPPI alongside NMPC and switch between them with control_selector",
        ),
    ]

    declared_arguments = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, description in arg_configs
    ]

    return LaunchDescription(
        declared_arguments + [OpaqueFunction(function=launch_setup)]
    )
