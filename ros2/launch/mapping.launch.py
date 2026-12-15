"""Launch Livox_Mapping (headless-first native Rust FAST-LIO2 + SLAM node) and optional RViz2."""

import os
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_paths():
    """Resolve config.yaml and rviz config whether launched from source tree or colcon install."""
    here = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.abspath(os.path.join(here, "..", ".."))
    src_cfg = os.path.join(repo_root, "config.yaml")
    src_rviz = os.path.abspath(os.path.join(here, "..", "rviz", "livox_mapping.rviz"))
    src_bin = os.path.join(repo_root, "Livox_Mapping")

    if os.path.exists(src_cfg):
        return src_cfg, src_rviz, src_bin if os.path.exists(src_bin) else None

    try:
        share_dir = get_package_share_directory("livox_mapping")
        return (
            os.path.join(share_dir, "config.yaml"),
            os.path.join(share_dir, "rviz", "livox_mapping.rviz"),
            None,
        )
    except PackageNotFoundError:
        return src_cfg, src_rviz, None


def _build_mapper_action(context, *_args, **_kwargs):
    _, _, src_bin = _default_paths()

    cfg = LaunchConfiguration("config").perform(context).strip()
    profile = LaunchConfiguration("profile").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower()
    mode = LaunchConfiguration("mode").perform(context).strip()
    inp = LaunchConfiguration("input").perform(context).strip()

    cli_args = []
    if cfg:
        cli_args.extend(["--config", cfg])
    cli_args.append("--headless" if headless in ("true", "1", "yes", "") else "--gui")
    if profile:
        cli_args.extend(["--profile", profile])
    if mode:
        cli_args.extend(["--mode", mode])
    if inp:
        cli_args.extend(["--input", inp])

    if src_bin is not None:
        return [
            ExecuteProcess(
                cmd=[src_bin, *cli_args],
                output="screen",
                emulate_tty=True,
            )
        ]

    return [
        Node(
            package="livox_mapping",
            executable="Livox_Mapping",
            name="livox_mapping",
            output="screen",
            emulate_tty=True,
            arguments=cli_args,
        )
    ]


def generate_launch_description():
    default_cfg, default_rviz, _ = _default_paths()

    config_arg = DeclareLaunchArgument(
        "config",
        default_value=default_cfg,
        description="Path to master YAML config file (config.yaml)",
    )
    profile_arg = DeclareLaunchArgument(
        "profile",
        default_value="",
        description="Optional YAML profile override (e.g. indoor_high_detail.yaml)",
    )
    headless_arg = DeclareLaunchArgument(
        "headless",
        default_value="true",
        description="Run without GUI (true = headless ROS 2 node, false = open Vulkan 3D GUI)",
    )
    mode_arg = DeclareLaunchArgument(
        "mode",
        default_value="",
        description="Optional session mode override: mapping | preview | sim",
    )
    input_arg = DeclareLaunchArgument(
        "input",
        default_value="",
        description="Optional input source override: livox_sdk2 | ros2_topics",
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="Launch RViz2 preconfigured for Livox_Mapping topics",
    )
    rviz_config_arg = DeclareLaunchArgument(
        "rviz_config",
        default_value=default_rviz,
        description="Path to RViz2 configuration file",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="livox_mapping_rviz2",
        arguments=["-d", LaunchConfiguration("rviz_config")],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    return LaunchDescription(
        [
            config_arg,
            profile_arg,
            headless_arg,
            mode_arg,
            input_arg,
            rviz_arg,
            rviz_config_arg,
            OpaqueFunction(function=_build_mapper_action),
            rviz_node,
        ]
    )
