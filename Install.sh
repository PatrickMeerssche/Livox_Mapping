#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_DIR"

INSTALL_SHELL=""
BUILD_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --shell)
      if [[ $# -ge 2 && "$2" != --* ]]; then
        INSTALL_SHELL="$2"
        shift 2
      else
        INSTALL_SHELL="auto"
        shift
      fi
      ;;
    --shell=*)
      INSTALL_SHELL="${1#--shell=}"
      shift
      ;;
    -h|--help)
      echo "Usage: ./Install.sh [--shell [auto|bash|zsh|fish]] [Build.sh options...]"
      echo "  (default)             Installs ./Livox_Mapping in the repo root (no desktop/app links)."
      echo "  --shell [SHELL]       Optionally register ROS 2 + Livox_Mapping tab-completion in"
      echo "                        ~/.bashrc, ~/.zshrc, or ~/.config/fish/config.fish."
      exit 0
      ;;
    *)
      BUILD_ARGS+=("$1")
      shift
      ;;
  esac
done

RELEASE_BIN="$REPO_DIR/target/release/Livox_Mapping"
OUT_BIN="$REPO_DIR/Livox_Mapping"

# Build first if the release binary does not exist yet OR explicit Build.sh flags were passed
if [[ ! -x "$RELEASE_BIN" || ${#BUILD_ARGS[@]} -gt 0 ]]; then
  echo "Running ./Build.sh ${BUILD_ARGS[*]}..."
  "$REPO_DIR/Build.sh" "${BUILD_ARGS[@]}"
fi

# Atomically install executable directly in the main folder of the repository (no desktop/app link).
# Copying to a temp file + mv avoids ETXTBSY ("Text file busy") if ./Livox_Mapping is running.
TMP_BIN="${OUT_BIN}.install.tmp"
install -m 0755 "$RELEASE_BIN" "$TMP_BIN"
mv -f "$TMP_BIN" "$OUT_BIN"

# Ensure default runtime directories exist
mkdir -p "$REPO_DIR/maps" "$REPO_DIR/logs" "$REPO_DIR/profiles"

if [[ ! -f "$REPO_DIR/config.yaml" ]]; then
  echo "Warning: config.yaml not found in $REPO_DIR — Livox_Mapping will generate defaults on startup."
fi

# Optional shell environment + tab-completion registration (`./Install.sh --shell [auto|bash|zsh|fish]`)
if [[ -n "$INSTALL_SHELL" ]]; then
  if [[ "$INSTALL_SHELL" == "auto" ]]; then
    INSTALL_SHELL="$(basename -- "${SHELL:-bash}")"
  fi
  MARKER="# Livox_Mapping shell integration"
  case "$INSTALL_SHELL" in
    bash)
      RC_FILE="$HOME/.bashrc"
      LINE="source \"$REPO_DIR/scripts/shell/setup.bash\""
      ;;
    zsh)
      RC_FILE="$HOME/.zshrc"
      LINE="source \"$REPO_DIR/scripts/shell/setup.zsh\""
      ;;
    fish)
      RC_FILE="$HOME/.config/fish/config.fish"
      mkdir -p "$(dirname "$RC_FILE")"
      LINE="source \"$REPO_DIR/scripts/shell/setup.fish\""
      ;;
    *)
      echo "Unsupported shell '$INSTALL_SHELL' (supported: bash, zsh, fish)." >&2
      echo "For POSIX sh / dash / systemd, source: . \"$REPO_DIR/scripts/shell/setup.sh\"" >&2
      exit 2
      ;;
  esac

  touch "$RC_FILE"
  if grep -Fq "$LINE" "$RC_FILE"; then
    echo "Shell integration already present in $RC_FILE"
  else
    printf '\n%s\n%s\n' "$MARKER" "$LINE" >> "$RC_FILE"
    echo "Added Livox_Mapping + ROS 2 tab-completion to $RC_FILE"
    echo "Reload your shell with: source \"$RC_FILE\""
  fi
fi

echo ""
echo "Installed executable:  $OUT_BIN"
echo "Master YAML config:    $REPO_DIR/config.yaml"
echo "Profiles directory:    $REPO_DIR/profiles/"
echo "Logs directory:        $REPO_DIR/logs/"
echo ""
echo "Shell environment & tab-completion (ROS 2 + Livox_Mapping profiles):"
echo "  Bash : source scripts/shell/setup.bash"
echo "  Zsh  : source scripts/shell/setup.zsh"
echo "  Fish : source scripts/shell/setup.fish"
echo "  sh   : . scripts/shell/setup.sh"
echo "  (Or persist automatically with: ./Install.sh --shell)"
echo ""
echo "Run headless (default):"
echo "  ./Livox_Mapping"
echo "  ./Livox_Mapping profile=indoor_high_detail.yaml"
echo ""
echo "Run with Vulkan 3D GUI:"
echo "  ./Livox_Mapping --gui"
echo ""
echo "Launch with RViz2:"
echo "  ros2 launch livox_mapping mapping.launch.py rviz:=true"
echo ""
echo "Hardware check (5s):"
echo "  ./Livox_Mapping --diag"
