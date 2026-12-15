#!/usr/bin/env bash
set -euo pipefail

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$REPO_DIR"

RELEASE_BIN="$REPO_DIR/target/release/Livox_Mapping"
OUT_BIN="$REPO_DIR/Livox_Mapping"

# Build first if the release binary does not exist yet
if [[ ! -x "$RELEASE_BIN" ]]; then
  echo "Release binary not found — running ./Build.sh first..."
  "$REPO_DIR/Build.sh"
fi

# Atomically install executable directly in the main folder of the repository (no desktop/app link).
# Copying to a temp file + mv avoids ETXTBSY ("Text file busy") if ./Livox_Mapping is running.
TMP_BIN="${OUT_BIN}.install.tmp"
install -m 0755 "$RELEASE_BIN" "$TMP_BIN"
mv -f "$TMP_BIN" "$OUT_BIN"

# Ensure default config and output directory exist
mkdir -p "$REPO_DIR/maps"
if [[ ! -f "$REPO_DIR/mid360_config.json" ]]; then
  cat > "$REPO_DIR/mid360_config.json" <<'EOF'
{
  "MID360": {
    "lidar_net_info": {
      "cmd_data_port": 56100,
      "push_msg_port": 56200,
      "point_data_port": 56300,
      "imu_data_port": 56400,
      "log_data_port": 56500
    },
    "host_net_info": [
      {
        "host_ip": "192.168.1.5",
        "multicast_ip": "224.1.1.5",
        "cmd_data_port": 56101,
        "push_msg_port": 56201,
        "point_data_port": 56301,
        "imu_data_port": 56401,
        "log_data_port": 56501
      }
    ]
  }
}
EOF
fi

echo ""
echo "Installed executable: $OUT_BIN"
echo "Launch with:          ./Livox_Mapping"
echo "Hardware check (5s):  ./Livox_Mapping --diag"
