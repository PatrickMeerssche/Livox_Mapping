"""Launch Livox_Mapping (headless-first native Rust FAST-LIO2 + SLAM node) and optional RViz2."""

import os
from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_paths():
    """Resolve config.yaml, rviz config, and whether the ament package is installed."""
    here = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.abspath(os.path.join(here, "..", ".."))
    src_cfg = os.path.join(repo_root, "config.yaml")
    src_rviz = os.path.abspath(os.path.join(here, "..", "rviz", "livox_mapping.rviz"))

    # Prefer installed package when available so ROS 2 launch Node remappings work natively,
    # while still pointing default config to the live repo config.yaml if launched from source!
    pkg_installed = False
    share_dir = None
    try:
        share_dir = get_package_share_directory("livox_mapping")
        pkg_installed = True
    except PackageNotFoundError:
        pass

    if os.path.exists(src_cfg):
        return src_cfg, src_rviz, repo_root, pkg_installed

    if share_dir is not None:
        return (
            os.path.join(share_dir, "config.yaml"),
            os.path.join(share_dir, "rviz", "livox_mapping.rviz"),
            None,
            True,
        )

    return src_cfg, src_rviz, repo_root, False


def _build_mapper_action(context, *_args, **_kwargs):
    _, _, repo_root, pkg_installed = _default_paths()

    cfg = LaunchConfiguration("config").perform(context).strip()
    profile = LaunchConfiguration("profile").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower()
    mode = LaunchConfiguration("mode").perform(context).strip()
    inp = LaunchConfiguration("input").perform(context).strip()

    cli_args = []
    if cfg:
        cli_args.extend(["--config", cfg])
    # Only override config.yaml's `runtime.headless` when explicitly passed on launch CLI
    if headless in ("true", "1", "yes"):
        cli_args.append("--headless")
    elif headless in ("false", "0", "no"):
        cli_args.append("--gui")
    if profile:
        cli_args.extend(["--profile", profile])
    if mode:
        cli_args.extend(["--mode", mode])
    if inp:
        cli_args.extend(["--input", inp])

    if pkg_installed:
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

    # Fallback for running `ros2 launch ros2/launch/mapping.launch.py` without colcon install
    src_bin = None
    if repo_root is not None:
        for cand in (
            os.path.join(repo_root, "Livox_Mapping"),
            os.path.join(repo_root, "target", "release", "Livox_Mapping"),
        ):
            if os.path.isfile(cand) and os.access(cand, os.X_OK):
                src_bin = cand
                break

    if src_bin is None:
        raise RuntimeError(
            "Livox_Mapping executable not found. Build it first with `./Build.sh --colcon && ./Install.sh`."
        )

    return [
        ExecuteProcess(
            cmd=[src_bin, *cli_args],
            output="screen",
            emulate_tty=True,
        )
    ]


def generate_launch_description():
    default_cfg, default_rviz, _, _ = _default_paths()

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
        default_value="",
        description="Optional override: true = headless ROS 2 node, false = Vulkan 3D GUI (empty = use config.yaml)",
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
