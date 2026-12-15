#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_DIR"

RUN_TESTS=0
HEADLESS_ONLY=0
NO_ROS2=0
RUN_COLCON=0

for arg in "$@"; do
  case "$arg" in
    --test)
      RUN_TESTS=1
      ;;
    --headless)
      HEADLESS_ONLY=1
      ;;
    --no-ros2)
      NO_ROS2=1
      ;;
    --colcon)
      RUN_COLCON=1
      ;;
    -h|--help)
      echo "Usage: ./Build.sh [--test] [--headless] [--no-ros2] [--colcon]"
      echo "  --test       Run workspace unit tests before building"
      echo "  --headless   Build pure headless ROS 2 binary (no GTK3 / Vulkan GUI deps)"
      echo "  --no-ros2    Build standalone GUI binary without ROS 2 (r2r) bindings"
      echo "  --colcon     Also build & install the ros2/ ament_cmake package via colcon"
      exit 0
      ;;
    *)
      echo "Error: Unknown argument '$arg'" >&2
      echo "Usage: ./Build.sh [--test] [--headless] [--no-ros2] [--colcon]" >&2
      exit 2
      ;;
  esac
done

if [[ "$HEADLESS_ONLY" -eq 1 && "$NO_ROS2" -eq 1 ]]; then
  echo "Error: Cannot combine --headless and --no-ros2 (use default, --headless, or --no-ros2)." >&2
  exit 2
fi

echo "=== Livox_Mapping Build (ROS 2 Branch) ==="

# 1. Verify required build tools
MISSING=()
for tool in cargo rustc cmake g++ pkg-config; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    MISSING+=("$tool")
  fi
done

if [[ ${#MISSING[@]} -gt 0 ]]; then
  echo "Error: Missing required tools: ${MISSING[*]}" >&2
  echo "" >&2
  echo "Install dependencies on Ubuntu/Debian:" >&2
  echo "  sudo apt update && sudo apt install -y build-essential cmake pkg-config libclang-dev libgtk-3-dev libgl1-mesa-dev" >&2
  echo "  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh" >&2
  exit 1
fi

# 2. Check GTK3 development headers only when building with GUI feature
if [[ "$HEADLESS_ONLY" -eq 0 ]]; then
  if ! pkg-config --exists gtk+-3.0 2>/dev/null; then
    echo "Error: GTK3 dev headers (gtk+-3.0) not found." >&2
    echo "Install with: sudo apt install -y libgtk-3-dev" >&2
    echo "Or build headless-only without GUI: ./Build.sh --headless" >&2
    exit 1
  fi
fi

# 3. Source ROS 2 environment when building with r2r support
CARGO_FEATURE_ARGS=()
if [[ "$NO_ROS2" -eq 1 ]]; then
  echo "Mode: Standalone GUI (no ROS 2)"
  CARGO_FEATURE_ARGS=(--no-default-features --features gui)
else
  if [[ -z "${AMENT_PREFIX_PATH:-}" ]]; then
    ROS_SETUP=""
    for distro in "${ROS_DISTRO:-}" humble jazzy iron galactic; do
      if [[ -n "$distro" && -f "/opt/ros/$distro/setup.bash" ]]; then
        ROS_SETUP="/opt/ros/$distro/setup.bash"
        break
      fi
    done
    if [[ -z "$ROS_SETUP" ]]; then
      echo "Error: ROS 2 installation not found in /opt/ros/ and AMENT_PREFIX_PATH is unset." >&2
      echo "Source your ROS 2 setup.bash first (e.g. source /opt/ros/humble/setup.bash)," >&2
      echo "or build without ROS 2 using: ./Build.sh --no-ros2" >&2
      exit 1
    fi
    echo "Sourcing ROS 2 environment: $ROS_SETUP"
    set +u
    # shellcheck source=/dev/null
    source "$ROS_SETUP"
    set -u
  else
    echo "Using active ROS 2 environment (ROS_DISTRO=${ROS_DISTRO:-custom})"
  fi

  # Restrict r2r IDL codegen to the exact ROS 2 message/service packages we use for fast builds.
  export IDL_PACKAGE_FILTER="std_msgs;std_srvs;builtin_interfaces;geometry_msgs;sensor_msgs;nav_msgs;tf2_msgs;visualization_msgs;diagnostic_msgs;rcl_interfaces;action_msgs;unique_identifier_msgs"

  if [[ "$HEADLESS_ONLY" -eq 1 ]]; then
    echo "Mode: Headless ROS 2 Node (r2r + DDS, zero GUI deps)"
    CARGO_FEATURE_ARGS=(--no-default-features --features ros2)
  else
    echo "Mode: Full ROS 2 Node + Vulkan 3D GUI (r2r + gui)"
    CARGO_FEATURE_ARGS=(--features ros2,gui)
  fi
fi

# 4. Locate libclang for livox-sdk2-sys and r2r bindgen; fall back to local download (no sudo) if missing
LDCONFIG_OUT="$(ldconfig -p 2>/dev/null || true)"
if ! grep -Eq 'libclang(-[0-9]+)?\.so' <<<"$LDCONFIG_OUT"; then
  echo "System libclang not found — using local libclang in .build_deps/ (no sudo needed)..."
  MULTIARCH="$(dpkg-architecture -qDEB_HOST_MULTIARCH 2>/dev/null || echo "x86_64-linux-gnu")"
  DEPS_DIR="$REPO_DIR/.build_deps"
  LIB_DIR="$DEPS_DIR/root/usr/lib/$MULTIARCH"
  if [[ ! -d "$LIB_DIR" ]] || ! compgen -G "$LIB_DIR/libclang*.so*" >/dev/null; then
    mkdir -p "$DEPS_DIR"
    (
      cd "$DEPS_DIR"
      CLANG_PKG="$(apt-cache pkgnames libclang1 2>/dev/null | grep -E '^libclang1(-[0-9]+)?$' | sort -V | tail -n 1 || true)"
      if [[ -n "$CLANG_PKG" ]]; then
        LLVM_DEP="$(apt-cache depends "$CLANG_PKG" 2>/dev/null | awk '/Depends: libllvm/{print $2; exit}' || true)"
        apt-get download "$CLANG_PKG" ${LLVM_DEP:+"$LLVM_DEP"}
      else
        apt-get download libclang1-14 libllvm14 2>/dev/null || apt-get download libclang1 libllvm18
      fi
      for f in *.deb; do dpkg-deb -x "$f" root; done
    )
  fi
  export LIBCLANG_PATH="$LIB_DIR"
  export LD_LIBRARY_PATH="$LIB_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

# Ensure bindgen/libclang can always locate compiler builtin headers (stdbool.h, stddef.h, etc.)
# even when libclang1 is installed without libclang-common-XX-dev.
if ! compgen -G "/usr/lib/clang/*/include/stdbool.h" >/dev/null 2>&1 \
   && ! compgen -G "/usr/lib/llvm-*/lib/clang/*/include/stdbool.h" >/dev/null 2>&1; then
  GCC_INC_DIR="$(gcc -print-file-name=include 2>/dev/null || true)"
  if [[ -z "$GCC_INC_DIR" || ! -f "$GCC_INC_DIR/stdbool.h" ]]; then
    STDBOOL_H="$(find /usr/lib/gcc -name stdbool.h -print -quit 2>/dev/null || true)"
    [[ -n "$STDBOOL_H" ]] && GCC_INC_DIR="$(dirname "$STDBOOL_H")"
  fi
  if [[ -n "$GCC_INC_DIR" && -f "$GCC_INC_DIR/stdbool.h" ]]; then
    export BINDGEN_EXTRA_CLANG_ARGS="${BINDGEN_EXTRA_CLANG_ARGS:+$BINDGEN_EXTRA_CLANG_ARGS }-isystem $GCC_INC_DIR"
  fi
fi

# 5. Optional unit tests (`./Build.sh --test`)
if [[ "$RUN_TESTS" -eq 1 ]]; then
  echo "Running workspace unit tests (fast-lio + YAML config + SLAM backend + dynamic ray-carving)..."
  cargo test --workspace --release "${CARGO_FEATURE_ARGS[@]}"
fi

# 6. Build optimized release binary
echo "Compiling Livox_Mapping (release)..."
cargo build --release "${CARGO_FEATURE_ARGS[@]}"

# 7. Optional colcon package build (`./Build.sh --colcon`)
if [[ "$RUN_COLCON" -eq 1 ]]; then
  if ! command -v colcon >/dev/null 2>&1; then
    echo "Error: colcon not found in PATH." >&2
    exit 1
  fi
  echo "Building ROS 2 ament_cmake package in ros2/..."
  (
    cd "$REPO_DIR/ros2"
    colcon build --symlink-install --packages-select livox_mapping
  )
  echo "Source colcon overlay with: source $REPO_DIR/ros2/install/setup.bash"
fi

echo ""
echo "Build complete: $REPO_DIR/target/release/Livox_Mapping"
echo "Run ./Install.sh to place the Livox_Mapping executable in the repo root."
