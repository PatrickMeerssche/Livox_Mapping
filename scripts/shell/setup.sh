# =============================================================================
# Livox_Mapping — POSIX sh / dash / systemd Environment Setup
# =============================================================================
# Usage (source — do not execute):
#   . /path/to/Livox_Mapping/scripts/shell/setup.sh
#
# When sourcing from outside the repository root, optionally set:
#   LIVOX_MAPPING_DIR=/path/to/Livox_Mapping . "$LIVOX_MAPPING_DIR/scripts/shell/setup.sh"
# =============================================================================

_livox_sh_dir=""
if [ -n "${LIVOX_MAPPING_DIR:-}" ] && [ -d "$LIVOX_MAPPING_DIR" ]; then
  _livox_sh_dir="$LIVOX_MAPPING_DIR"
elif [ -f "./config.yaml" ] && [ -d "./scripts/shell" ]; then
  _livox_sh_dir="$(pwd)"
fi

# Temporarily relax `set -u` (`nounset`) while sourcing ROS 2 setup scripts
_livox_restore_nounset=0
case "$-" in
  *u*) set +u; _livox_restore_nounset=1 ;;
esac

if [ -z "${AMENT_PREFIX_PATH:-}" ]; then
  for _distro in "${ROS_DISTRO:-}" humble jazzy iron galactic; do
    if [ -n "$_distro" ] && [ -f "/opt/ros/$_distro/setup.sh" ]; then
      # shellcheck source=/dev/null
      . "/opt/ros/$_distro/setup.sh"
      break
    fi
  done
  unset _distro
fi

if [ -n "$_livox_sh_dir" ] && [ -f "$_livox_sh_dir/ros2/install/setup.sh" ]; then
  # shellcheck source=/dev/null
  . "$_livox_sh_dir/ros2/install/setup.sh"
fi

if [ "$_livox_restore_nounset" -eq 1 ]; then
  set -u
fi
unset _livox_restore_nounset _livox_sh_dir
