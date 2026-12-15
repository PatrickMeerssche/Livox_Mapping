# =============================================================================
# Livox_Mapping — Bash Environment & Tab-Completion Setup
# =============================================================================
# Usage (source — do not execute):
#   source /path/to/Livox_Mapping/scripts/shell/setup.bash
#
# What it does:
#   1. Auto-sources ROS 2 (/opt/ros/{humble,jazzy,iron,galactic}/setup.bash) if needed
#   2. Auto-sources the local colcon overlay (ros2/install/setup.bash) if built
#   3. Enables ROS 2 CLI argcomplete tab-completion
#   4. Enables tab-completion for `Livox_Mapping` and `./Livox_Mapping`
#      (including dynamic `profiles/*.yaml` completion!)
# =============================================================================

_livox_bash_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

# 1. Source ROS 2 underlay if not already active
if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
  for _distro in "${ROS_DISTRO:-}" humble jazzy iron galactic; do
    if [[ -n "$_distro" && -f "/opt/ros/$_distro/setup.bash" ]]; then
      # shellcheck source=/dev/null
      source "/opt/ros/$_distro/setup.bash"
      break
    fi
  done
  unset _distro
fi

# 2. Source local Livox_Mapping colcon overlay if built (`./Build.sh --colcon`)
if [[ -f "$_livox_bash_dir/ros2/install/setup.bash" ]]; then
  # shellcheck source=/dev/null
  source "$_livox_bash_dir/ros2/install/setup.bash"
fi

# 3. Ensure ros2 argcomplete is active in interactive Bash shells
if [[ $- == *i* ]]; then
  if command -v register-python-argcomplete3 >/dev/null 2>&1; then
    eval "$(register-python-argcomplete3 ros2)"
  elif command -v register-python-argcomplete >/dev/null 2>&1; then
    eval "$(register-python-argcomplete ros2)"
  fi
fi

# 4. Tab-completion for `Livox_Mapping` and `./Livox_Mapping`
_livox_mapping_list_profiles() {
  local pdir="$_livox_bash_dir/profiles"
  [[ -d "./profiles" ]] && pdir="./profiles"
  if [[ -d "$pdir" ]]; then
    local f
    for f in "$pdir"/*.yaml "$pdir"/*.yml; do
      [[ -e "$f" ]] && basename -- "$f"
    done
  fi
}

_livox_mapping_complete_bash() {
  local cur prev
  cur="${COMP_WORDS[COMP_CWORD]}"
  prev="${COMP_WORDS[COMP_CWORD-1]}"

  case "$prev" in
    -p|--profile)
      mapfile -t COMPREPLY < <(compgen -W "$(_livox_mapping_list_profiles)" -- "$cur")
      return 0
      ;;
    -c|--config)
      mapfile -t COMPREPLY < <(compgen -f -X '!*.y?(a)ml' -- "$cur")
      return 0
      ;;
    --mode)
      mapfile -t COMPREPLY < <(compgen -W "mapping preview sim" -- "$cur")
      return 0
      ;;
    --input)
      mapfile -t COMPREPLY < <(compgen -W "livox_sdk2 ros2_topics" -- "$cur")
      return 0
      ;;
  esac

  if [[ "$cur" == profile=* ]]; then
    local val="${cur#profile=}"
    mapfile -t COMPREPLY < <(compgen -P "profile=" -W "$(_livox_mapping_list_profiles)" -- "$val")
    return 0
  elif [[ "$cur" == --profile=* ]]; then
    local val="${cur#--profile=}"
    mapfile -t COMPREPLY < <(compgen -P "--profile=" -W "$(_livox_mapping_list_profiles)" -- "$val")
    return 0
  elif [[ "$cur" == --mode=* ]]; then
    local val="${cur#--mode=}"
    mapfile -t COMPREPLY < <(compgen -P "--mode=" -W "mapping preview sim" -- "$val")
    return 0
  elif [[ "$cur" == --input=* ]]; then
    local val="${cur#--input=}"
    mapfile -t COMPREPLY < <(compgen -P "--input=" -W "livox_sdk2 ros2_topics" -- "$val")
    return 0
  elif [[ "$cur" == --config=* ]]; then
    local val="${cur#--config=}"
    mapfile -t COMPREPLY < <(compgen -P "--config=" -f -- "$val")
    return 0
  fi

  local opts="-c --config -p --profile profile= --headless --gui --mode --input --no-ros2 --list-profiles --diag -h --help"
  mapfile -t COMPREPLY < <(compgen -W "$opts" -- "$cur")
}

complete -F _livox_mapping_complete_bash Livox_Mapping ./Livox_Mapping
