# =============================================================================
# Livox_Mapping — POSIX sh / dash / systemd Environment Setup
# =============================================================================
# Usage (source — do not execute):
#   . /path/to/Livox_Mapping/scripts/shell/setup.sh
#
# Lightweight POSIX-compliant environment loader for `/bin/sh`, Dockerfiles,
# CI pipelines, cron, and systemd `ExecStart` commands.
# =============================================================================

_livox_sh_dir=""
if [ -n "${LIVOX_MAPPING_DIR:-}" ] && [ -d "$LIVOX_MAPPING_DIR" ]; then
  _livox_sh_dir="$LIVOX_MAPPING_DIR"
elif [ -f "./config.yaml" ] && [ -d "./scripts/shell" ]; then
  _livox_sh_dir="$(pwd)"
fi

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

unset _livox_sh_dir
