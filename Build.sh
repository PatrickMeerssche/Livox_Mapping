#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_DIR"

RUN_TESTS=0
for arg in "$@"; do
  case "$arg" in
    --test)
      RUN_TESTS=1
      ;;
    -h|--help)
      echo "Usage: ./Build.sh [--test]"
      echo "  --test   Run all unit tests (fast-lio + SLAM backend + dynamic filter) before building"
      exit 0
      ;;
    *)
      echo "Error: Unknown argument '$arg'" >&2
      echo "Usage: ./Build.sh [--test]" >&2
      exit 2
      ;;
  esac
done

echo "=== Livox_Mapping Build ==="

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

# 2. Check GTK3 development headers (needed for native file dialogs via rfd)
if ! pkg-config --exists gtk+-3.0 2>/dev/null; then
  echo "Error: GTK3 dev headers (gtk+-3.0) not found." >&2
  echo "Install with: sudo apt install -y libgtk-3-dev" >&2
  exit 1
fi

# 3. Locate libclang for livox-sdk2-sys bindgen; fall back to local download (no sudo) if missing
# Avoid piping ldconfig directly into grep -q under `set -o pipefail` (prevents SIGPIPE 141!)
LDCONFIG_OUT="$(ldconfig -p 2>/dev/null || true)"
if ! grep -Fq "libclang" <<<"$LDCONFIG_OUT"; then
  echo "System libclang not found — fetching libclang locally into .build_deps/ (no sudo needed)..."
  MULTIARCH="$(dpkg-architecture -qDEB_HOST_MULTIARCH 2>/dev/null || echo "x86_64-linux-gnu")"
  DEPS_DIR="$REPO_DIR/.build_deps"
  LIB_DIR="$DEPS_DIR/root/usr/lib/$MULTIARCH"
  if [[ ! -d "$LIB_DIR" ]] || ! compgen -G "$LIB_DIR/libclang*.so*" >/dev/null; then
    mkdir -p "$DEPS_DIR"
    (
      cd "$DEPS_DIR"
      # Pick whichever libclang1 + matching libllvm pair is available in apt cache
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
  STDBOOL_H="$(find /usr/lib/gcc -name stdbool.h -print -quit 2>/dev/null || true)"
  export LIBCLANG_PATH="$LIB_DIR"
  export LD_LIBRARY_PATH="$LIB_DIR${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
  if [[ -n "$STDBOOL_H" ]]; then
    export BINDGEN_EXTRA_CLANG_ARGS="-isystem $(dirname "$STDBOOL_H")"
  fi
fi

# 4. Optional unit tests (`./Build.sh --test`)
if [[ "$RUN_TESTS" -eq 1 ]]; then
  echo "Running workspace unit tests (fast-lio + SLAM backend + dynamic ray-carving)..."
  cargo test --workspace --release
fi

# 5. Build optimized release binary
echo "Compiling Livox_Mapping (release)..."
cargo build --release

echo ""
echo "Build complete: $REPO_DIR/target/release/Livox_Mapping"
echo "Run ./Install.sh to place the Livox_Mapping executable in the repo root."
