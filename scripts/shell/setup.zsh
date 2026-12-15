# =============================================================================
# Livox_Mapping — Zsh Environment & Tab-Completion Setup
# =============================================================================
# Usage (source — do not execute):
#   source /path/to/Livox_Mapping/scripts/shell/setup.zsh
#
# What it does:
#   1. Auto-sources ROS 2 (/opt/ros/{humble,jazzy,iron,galactic}/setup.zsh) if needed
#   2. Auto-sources the local colcon overlay (ros2/install/setup.zsh) if built
#   3. Enables ROS 2 CLI argcomplete tab-completion via compinit + bashcompinit
#   4. Enables native Zsh tab-completion for `Livox_Mapping` and `./Livox_Mapping`
#      (including dynamic `profiles/*.yaml` completion!)
# =============================================================================

_livox_zsh_dir="${${(%):-%x}:A:h:h:h}"

# 1. Source ROS 2 underlay if not already active
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
  for _distro in "${ROS_DISTRO:-}" humble jazzy iron galactic; do
    if [[ -n "$_distro" && -f "/opt/ros/$_distro/setup.zsh" ]]; then
      source "/opt/ros/$_distro/setup.zsh"
      break
    fi
  done
  unset _distro
fi

# 2. Source local Livox_Mapping colcon overlay if built (`./Build.sh --colcon`)
if [[ -f "$_livox_zsh_dir/ros2/install/setup.zsh" ]]; then
  source "$_livox_zsh_dir/ros2/install/setup.zsh"
fi

# 3. Enable Zsh completion + ROS 2 argcomplete
if [[ -o interactive ]]; then
  autoload -Uz compinit && compinit -C
  autoload -Uz bashcompinit && bashcompinit

  if (( $+commands[register-python-argcomplete3] )); then
    eval "$(register-python-argcomplete3 ros2)"
  elif (( $+commands[register-python-argcomplete] )); then
    eval "$(register-python-argcomplete ros2)"
  fi

  # 4. Native Zsh tab-completion for `Livox_Mapping` and `./Livox_Mapping`
  _livox_mapping_profiles_zsh() {
    local pdir="$_livox_zsh_dir/profiles"
    [[ -d "./profiles" ]] && pdir="./profiles"
    local -a profiles
    if [[ -d "$pdir" ]]; then
      profiles=( "$pdir"/*.yaml(N:t) "$pdir"/*.yml(N:t) )
    fi
    _describe 'YAML profile' profiles
  }

  _livox_mapping_complete_zsh() {
    if [[ "${words[CURRENT]}" == profile=* ]]; then
      compset -P 'profile='
      _livox_mapping_profiles_zsh
      return
    fi

    _arguments -s \
      '(-c --config)'{-c,--config=}'[Path to master YAML config]:YAML file:_files -g "*.y(a|)ml"' \
      '(-p --profile)'{-p,--profile=}'[YAML profile in profiles/]:profile:_livox_mapping_profiles_zsh' \
      '--headless[Run without GUI (headless ROS 2 node)]' \
      '--gui[Open Vulkan 3D GUI alongside ROS 2]' \
      '--mode=[Session mode]:mode:(mapping preview sim)' \
      '--input=[Sensor input source]:input:(livox_sdk2 ros2_topics)' \
      '--no-ros2[Disable ROS 2 node for this run]' \
      '--list-profiles[List available YAML profiles and exit]' \
      '--diag[Run 5-second Mid-360 hardware diagnostic]' \
      '(-h --help)'{-h,--help}'[Show help message]' \
      '*:profile override:compadd -S "" profile='
  }

  compdef _livox_mapping_complete_zsh Livox_Mapping ./Livox_Mapping
fi
