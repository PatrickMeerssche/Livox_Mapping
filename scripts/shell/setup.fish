# =============================================================================
# Livox_Mapping — Native Fish Shell Environment & Tab-Completion Setup
# =============================================================================
# Usage (source — do not execute):
#   source /path/to/Livox_Mapping/scripts/shell/setup.fish
#
# Compatible with Fish 3.3+ (Ubuntu 22.04) through Fish 4.x (no Fish 3.5-only
# `path` builtin used, and no `bass` plugin required!).
#
# What it does:
#   1. Auto-configures ROS 2 (/opt/ros/{humble,jazzy,iron,galactic}) natively in Fish
#   2. Auto-overlays the local colcon package (ros2/install/livox_mapping) if built
#   3. Registers full Fish tab-completion for `Livox_Mapping` and `./Livox_Mapping`
#      (including dynamic `profiles/*.yaml` completion!)
#   4. Adds lightweight `ros2` tab-completion (packages, launch files, launch args,
#      local `.launch.py` paths, live topics, and services) if not already loaded,
#      and enables local file completion for `ros2 launch <path>` alongside ros2.fish
# =============================================================================

set -g _livox_fish_dir (cd (dirname (status --current-filename))/../..; and pwd)

function _livox_prepend_colon_path -a var_name dir
    if not test -d "$dir"
        return
    end
    if not set -q $var_name; or test -z "$$var_name"
        set -gx $var_name "$dir"
    else if not string match -q "*:$dir:*" ":$$var_name:"
        set -gx $var_name "$dir:$$var_name"
    end
end

# 1. Native Fish ROS 2 underlay (only if AMENT_PREFIX_PATH not yet configured)
if not set -q AMENT_PREFIX_PATH; or test -z "$AMENT_PREFIX_PATH"
    for _distro in "$ROS_DISTRO" humble jazzy iron galactic
        if test -n "$_distro"; and test -d "/opt/ros/$_distro"
            set -l _ros_prefix "/opt/ros/$_distro"
            set -gx ROS_VERSION 2
            set -gx ROS_PYTHON_VERSION 3
            set -gx ROS_DISTRO $_distro
            if not set -q ROS_LOCALHOST_ONLY
                set -gx ROS_LOCALHOST_ONLY 0
            end
            _livox_prepend_colon_path AMENT_PREFIX_PATH $_ros_prefix
            _livox_prepend_colon_path CMAKE_PREFIX_PATH $_ros_prefix
            for _pydir in $_ros_prefix/local/lib/python*/dist-packages $_ros_prefix/lib/python*/site-packages
                _livox_prepend_colon_path PYTHONPATH $_pydir
            end
            _livox_prepend_colon_path LD_LIBRARY_PATH $_ros_prefix/lib
            for _archlib in $_ros_prefix/lib/*-linux-gnu
                _livox_prepend_colon_path LD_LIBRARY_PATH $_archlib
            end
            _livox_prepend_colon_path LD_LIBRARY_PATH $_ros_prefix/opt/rviz_ogre_vendor/lib
            fish_add_path --prepend $_ros_prefix/bin
            break
        end
    end
end

# 2. Overlay local Livox_Mapping colcon install if built (`./Build.sh --colcon`)
set -l _livox_overlay "$_livox_fish_dir/ros2/install/livox_mapping"
if test -d "$_livox_overlay"
    _livox_prepend_colon_path AMENT_PREFIX_PATH "$_livox_overlay"
    _livox_prepend_colon_path CMAKE_PREFIX_PATH "$_livox_overlay"
end

functions -e _livox_prepend_colon_path

# 3. Fish tab-completion for `Livox_Mapping` and `./Livox_Mapping`
function __livox_mapping_profiles
    set -l pdir "$_livox_fish_dir/profiles"
    if test -d ./profiles
        set pdir ./profiles
    end
    if test -d "$pdir"
        for f in $pdir/*.yaml $pdir/*.yml
            if test -f "$f"
                basename -- "$f"
            end
        end
    end
end

for _cmd in Livox_Mapping ./Livox_Mapping
    complete -c $_cmd -e
    complete -c $_cmd -s c -l config -r -F -d "Path to master YAML config (default: ./config.yaml)"
    complete -c $_cmd -s p -l profile -x -a "(__livox_mapping_profiles)" -d "Override YAML profile in profiles/"
    complete -c $_cmd -l headless -d "Run without GUI (headless ROS 2 node)"
    complete -c $_cmd -l gui -d "Launch Vulkan 3D GUI alongside ROS 2"
    complete -c $_cmd -l mode -x -a "mapping preview sim" -d "Override runtime.mode"
    complete -c $_cmd -l input -x -a "livox_sdk2 ros2_topics" -d "Override runtime.input_source"
    complete -c $_cmd -l no-ros2 -d "Disable ROS 2 node for this run"
    complete -c $_cmd -l list-profiles -d "List available YAML profiles and exit"
    complete -c $_cmd -l diag -d "Run 5-second headless Mid-360 hardware diagnostic"
    complete -c $_cmd -s h -l help -d "Show help message"
    complete -c $_cmd -n "string match -q 'profile=*' -- (commandline -ct)" -x -a "(__livox_mapping_profiles | string replace -r '^' 'profile=')" -d "YAML profile"
end

# 4. ROS 2 Fish autocomplete support (compatible with Fish 3.3+ and works alongside kpbaks/ros2.fish)
if command -q ros2
    # Always allow local path completion for `ros2 launch ros2/launch/...`
    complete -c ros2 -n "__fish_seen_subcommand_from launch; and test (count (commandline -opc)) -eq 2; and string match -qr '[/.]' -- (commandline -ct)" -F

    # If the user does NOT have a full ros2.fish completion installed, register a portable Fish 3.3+ one
    if not test -f "$HOME/.config/fish/completions/ros2.fish"; and not functions -q __fish_ros2_print_packages
        function __livox_ros2_pkgs
            ros2 pkg list 2>/dev/null
        end
        function __livox_ros2_launch_files -a pkg
            set -l pfx (ros2 pkg prefix $pkg 2>/dev/null)
            if test -d "$pfx/share/$pkg/launch"
                for f in $pfx/share/$pkg/launch/*.py $pfx/share/$pkg/launch/*.xml $pfx/share/$pkg/launch/*.yaml $pfx/share/$pkg/launch/*.yml
                    if test -f "$f"
                        basename -- "$f"
                    end
                end
            end
        end
        function __livox_ros2_topics
            ros2 topic list 2>/dev/null
        end
        function __livox_ros2_services
            ros2 service list 2>/dev/null
        end

        complete -c ros2 -f
        complete -c ros2 -n "not __fish_seen_subcommand_from action bag component daemon doctor interface launch lifecycle node param pkg run service topic" -a "action bag component daemon doctor interface launch lifecycle node param pkg run service topic"
        complete -c ros2 -n "__fish_seen_subcommand_from bag; and test (count (commandline -opc)) -eq 2" -a "info play record"
        complete -c ros2 -n "__fish_seen_subcommand_from bag; and test (count (commandline -opc)) -ge 3" -F
        complete -c ros2 -n "__fish_seen_subcommand_from launch; and test (count (commandline -opc)) -eq 2" -a "(__livox_ros2_pkgs)"
        complete -c ros2 -n "__fish_seen_subcommand_from launch; and test (count (commandline -opc)) -eq 2; and string match -qr '[/.]' -- (commandline -ct)" -F
        complete -c ros2 -n "__fish_seen_subcommand_from launch; and test (count (commandline -opc)) -eq 3" -a "(__livox_ros2_launch_files (commandline -opc)[3])"
        complete -c ros2 -n "__fish_seen_subcommand_from run; and test (count (commandline -opc)) -eq 2" -a "(__livox_ros2_pkgs)"
        complete -c ros2 -n "__fish_seen_subcommand_from topic; and test (count (commandline -opc)) -eq 2" -a "bw delay echo find hz info list pub type"
        complete -c ros2 -n "__fish_seen_subcommand_from topic; and test (count (commandline -opc)) -eq 3" -a "(__livox_ros2_topics)"
        complete -c ros2 -n "__fish_seen_subcommand_from service; and test (count (commandline -opc)) -eq 2" -a "call find list type"
        complete -c ros2 -n "__fish_seen_subcommand_from service; and test (count (commandline -opc)) -eq 3" -a "(__livox_ros2_services)"
        complete -c ros2 -n "__fish_seen_subcommand_from node; and test (count (commandline -opc)) -eq 2" -a "info list"
        complete -c ros2 -n "__fish_seen_subcommand_from pkg; and test (count (commandline -opc)) -eq 2" -a "create executables list prefix xml"
    end
end
