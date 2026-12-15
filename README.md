# Livox_Mapping (ROS 2 Humble Edition — `ros2` branch)

A high-performance Rust 3D spatial mapping & SLAM node for the **Livox Mid-360** LiDAR, combining **Livox-SDK2**, **FAST-LIO2**, **Loop Closure + SE(3) Pose-Graph Optimization**, **Global Lost-Tracking Relocalization**, **3D Free-Space Ray-Carving (Moving-Object Cleanup)**, **100% YAML Environment + Profile Configuration**, **Dual Terminal + File Logging**, and **Native ROS 2 Humble (`r2r` / DDS)** topic publishing and topic-driven control — designed to run **headless by default** with an optional **Vulkan (`wgpu`)** 3D GUI.

> Looking for the standalone zero-ROS GUI edition? See the [`main`](https://github.com/PatrickMeerssche/Livox_Mapping/tree/main) branch.
> For the complete parameter reference, tuning cheat sheet, `ros2 bag` workflows, systemd deployment, and troubleshooting, see **[docs/GUIDE.md](docs/GUIDE.md)**.

---

## Highlights

- **Native In-Process ROS 2 Humble (`r2r` -> C `rcl` -> DDS):** Zero Python/WebSocket bridge overhead, single-copy `PointCloud2` packing, non-blocking bounded DDS outbound queue so 10 Hz FAST-LIO2 never stalls.
- **100% YAML Configuration (`config.yaml` + `profiles/*.yaml`):**
  - [`config.yaml`](config.yaml) holds **environment settings**: active `profile`, `profiles_dir`, runtime (`headless`, `auto_start`, `mode`, `input_source`), network (`host_ip: "auto"` auto-detects your Mid-360 `192.168.1.x` Ethernet interface!), export paths/format, logging, ROS 2 node/frames/rates/topics, viewport, and simulator options.
  - [`profiles/*.yaml`](profiles/) holds **all point-cloud, IMU, FAST-LIO2, SLAM, and moving-object cleanup parameters** — every key is documented inline. Drop any custom `.yaml` into `profiles/` and activate it by changing one line (`profile: my_robot.yaml`), passing `profile=my_robot.yaml`, or publishing to `/livox_mapping/cmd/profile`.
- **Headless-First + Optional Vulkan 3D GUI:**
  - Runs headless by default (`runtime.headless: true`), ready for onboard robots, Jetson, SSH, or `ros2 launch`.
  - Pass `--gui` for the live Vulkan (`wgpu`) 3D viewport + ZED-style controls (never overwrites `config.yaml` on exit).
  - Build without any GUI/GTK/Vulkan dependencies via `./Build.sh --headless`.
- **Full ROS 2 Data & Topic Control:**
  - Every data stream (registered cloud, raw cloud, accumulated map, IMU, odometry, pose, path, `/tf` + `/tf_static`, loop-closure markers, diagnostics, status JSON) has its own configurable topic in `config.yaml`.
  - Every operation (`start`, `stop`, `pause`, `resume`, `clear`, `optimize`, `clean_ghosts`, `relocalize`, `save`, `shutdown`, profile/mode switching, live YAML parameter patching) is controllable via ROS 2 topics AND `std_srvs/srv/Trigger` services, with structured acknowledgments on `/livox_mapping/cmd/ack`.
  - Supports `input_source: "ros2_topics"` to ingest `sensor_msgs/PointCloud2` + `sensor_msgs/Imu` from `ros2 bag play` or an external driver.
- **Full Terminal + File Logging (`logs/`):**
  - Timestamped structured logging (`tracing`) to both terminal and `logs/livox_mapping_<YYYY-MM-DD_HH-MM-SS>.log` with automatic retention pruning.

---

## Quick Start (Ubuntu 22.04 + ROS 2 Humble)

### 1. Install Dependencies
```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config libclang-dev libgtk-3-dev libgl1-mesa-dev
```
*(For pure headless builds on robots/servers, `libgtk-3-dev` and `libgl1-mesa-dev` are not required.)*

If you don't already have Rust (≥ 1.85, edition 2024):
```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"
```

### 2. Build
```bash
source /opt/ros/humble/setup.bash
./Build.sh --colcon
```

Build flags:
- `./Build.sh` — build full ROS 2 + Vulkan 3D GUI release binary (`ros2,gui`).
- `./Build.sh --test` — run all 50 workspace unit tests before building.
- `./Build.sh --headless` — compile pure headless ROS 2 binary (no GTK3 / Vulkan GUI dependencies).
- `./Build.sh --no-ros2` — compile standalone GUI without ROS 2 bindings.
- `./Build.sh --colcon` — also build & install the `ros2/` `ament_cmake` package so `ros2 launch livox_mapping ...` and `ros2` shell tab-completion work!

### 3. Install
Places the compiled `Livox_Mapping` executable directly in the main folder of this repository (no desktop or menu links created) and prepares `maps/`, `logs/`, and `profiles/`:
```bash
./Install.sh
```

### 4. Shell Setup & Tab-Completion (Bash, Zsh, Fish, POSIX `sh`)
Portable scripts in [`scripts/shell/`](scripts/shell/) auto-load ROS 2, overlay the local `livox_mapping` colcon package, enable `ros2` autocomplete (including Fish 3.3+ compatibility), and add dynamic `--profile` / `profile=` tab-completion for `./Livox_Mapping`:

| Shell | One-Time Current Session | Persist Automatically |
|---|---|---|
| **Bash** | `source scripts/shell/setup.bash` | `./Install.sh --shell bash` |
| **Zsh** | `source scripts/shell/setup.zsh` | `./Install.sh --shell zsh` |
| **Fish** | `source scripts/shell/setup.fish` | `./Install.sh --shell fish` |
| **POSIX `sh` / `dash`** | `. scripts/shell/setup.sh` | *(for systemd / Docker / CI)* |

*(Or run `./Install.sh --shell` to auto-detect your current `$SHELL`.)*

---

## Running `Livox_Mapping`

### Headless ROS 2 Node (Default)
```bash
source /opt/ros/humble/setup.bash
./Livox_Mapping
```

Override profile, mode, or config on the command line (temporary — never overwrites `config.yaml`):
```bash
./Livox_Mapping profile=indoor_high_detail.yaml
./Livox_Mapping --config config.yaml --profile outdoor_fast.yaml --mode mapping
./Livox_Mapping --headless --mode sim                   # Offline simulation test
./Livox_Mapping --input ros2_topics                     # Subscribe to ROS 2 bag/driver topics
./Livox_Mapping --list-profiles                         # List all YAML profiles in profiles/
./Livox_Mapping --diag                                  # 5-second Mid-360 hardware packet check
```

### With Vulkan 3D GUI
```bash
source /opt/ros/humble/setup.bash
./Livox_Mapping --gui
```

### Via `ros2 launch` (+ Optional RViz2)
After `./Build.sh --colcon` (recommended — enables full `ros2` tab-completion!):
```bash
source ros2/install/setup.bash
ros2 launch livox_mapping mapping.launch.py rviz:=true
ros2 launch livox_mapping mapping.launch.py profile:=indoor_high_detail.yaml rviz:=true
```
Or directly from the repo root without colcon:
```bash
ros2 launch ros2/launch/mapping.launch.py profile:=balanced_mid360.yaml rviz:=true
```

---

## YAML Configuration & Profiles

### Master Config: [`config.yaml`](config.yaml)
Every section and field is commented inline. Change one line to switch profiles:
```yaml
profile: "balanced_mid360.yaml"
profiles_dir: "./profiles"

runtime:
  headless: true           # false -> open Vulkan 3D GUI
  auto_start: true         # false -> boot idle and wait for ROS 2 `start`
  mode: "mapping"          # "mapping" | "preview" | "sim"
  input_source: "livox_sdk2" # "livox_sdk2" | "ros2_topics"

network:
  host_ip: "auto"          # Auto-detects active wired 192.168.1.x interface (or pin e.g. "192.168.1.1")
```

### Default Profiles in [`profiles/`](profiles/)
| Profile | Output Voxel | Tracking Voxel | Best For |
|---|---|---|---|
| [`profiles/indoor_high_detail.yaml`](profiles/indoor_high_detail.yaml) | `0.04 m` | `0.20 m` | Rooms, corridors, detailed architectural scans |
| [`profiles/balanced_mid360.yaml`](profiles/balanced_mid360.yaml) | `0.08 m` | `0.30 m` | General handheld / mobile-robot indoor & mixed mapping |
| [`profiles/outdoor_fast.yaml`](profiles/outdoor_fast.yaml) | `0.15 m` | `0.50 m` | Large outdoor areas, fast UGVs, Jetson / RPi |
| [`profiles/custom_template.yaml`](profiles/custom_template.yaml) | `0.08 m` | `0.30 m` | Annotated starter template for your own custom profiles |

---

## ROS 2 Topics, TF2 & Topic-Driven Control

All topics default under `/livox_mapping/...` (fully customizable in `config.yaml`).

### Published Data Topics
| Topic | Type | Description |
|---|---|---|
| `/livox_mapping/cloud_raw` | `sensor_msgs/PointCloud2` | Undistorted per-scan LiDAR points in `livox_frame` |
| `/livox_mapping/cloud_registered` | `sensor_msgs/PointCloud2` | World-aligned per-scan points in `map` frame |
| `/livox_mapping/map_cloud` | `sensor_msgs/PointCloud2` | Accumulated dense global 3D map in `map` frame |
| `/livox_mapping/imu` | `sensor_msgs/Imu` | Mid-360 IMU stream in `livox_frame` (SI m/s² & rad/s) |
| `/livox_mapping/odometry` | `nav_msgs/Odometry` | 6-DoF pose & velocity in `map` / `base_link` |
| `/livox_mapping/pose` | `geometry_msgs/PoseStamped` | Current sensor pose in `map` frame |
| `/livox_mapping/path` | `nav_msgs/Path` | Full SLAM trajectory in `map` frame |
| `/livox_mapping/loop_closures` | `visualization_msgs/MarkerArray` | Loop-closure links & nodes for RViz2 |
| `/livox_mapping/status_text` | `std_msgs/String` | Live tracking state & JSON telemetry summary |
| `/livox_mapping/status` | `diagnostic_msgs/DiagnosticArray` | Structured health, residual, KF, loops, drops |
| `/livox_mapping/cmd/ack` | `std_msgs/String` | Command execution acknowledgment (`ok: ...` / `err: ...`) |
| `/tf` & `/tf_static` | `tf2_msgs/TFMessage` | REP-105 tree: `map -> odom -> base_link -> livox_frame` |

### Control Topics (`ros2 topic pub`)
```bash
# Lifecycle & SLAM actions: start | stop | pause | resume | clear | optimize | clean_ghosts | relocalize | save | shutdown
ros2 topic pub --once /livox_mapping/cmd/control std_msgs/msg/String "{data: 'pause'}"
ros2 topic pub --once /livox_mapping/cmd/control std_msgs/msg/String "{data: 'resume'}"
ros2 topic pub --once /livox_mapping/cmd/control std_msgs/msg/String "{data: 'optimize'}"
ros2 topic pub --once /livox_mapping/cmd/control std_msgs/msg/String "{data: 'clean_ghosts'}"

# Switch YAML profile dynamically (restarts cleanly if running)
ros2 topic pub --once /livox_mapping/cmd/profile std_msgs/msg/String "{data: 'indoor_high_detail.yaml'}"

# Save map to default folder (empty string) or a custom path
ros2 topic pub --once /livox_mapping/cmd/save_map std_msgs/msg/String "{data: '/tmp/my_map.ply'}"

# Switch mode: mapping | preview | sim
ros2 topic pub --once /livox_mapping/cmd/mode std_msgs/msg/String "{data: 'mapping'}"

# Live YAML parameter patch (applied on next start/restart)
ros2 topic pub --once /livox_mapping/cmd/param std_msgs/msg/String "{data: 'lio.dense_map_voxel: 0.05'}"

# Watch command acknowledgments
ros2 topic echo /livox_mapping/cmd/ack
```

All lifecycle actions are also exposed as `std_srvs/srv/Trigger` services under `/livox_mapping/{start,stop,pause,resume,clear,optimize,clean_ghosts,relocalize,save_map}`.

---

## Repository Structure

```text
Livox_Mapping/
├── Build.sh                       # ROS 2 + Rust release build (--test, --headless, --no-ros2, --colcon)
├── Install.sh                     # Places ./Livox_Mapping executable in repo root + dirs
├── config.yaml                    # Master environment YAML configuration (fully commented)
├── docs/
│   └── GUIDE.md                   # Deep-dive ROS 2, YAML tuning, ros2 bag, systemd & troubleshooting guide
├── profiles/                      # Pointcloud / IMU / SLAM parameter profiles (fully commented)
│   ├── indoor_high_detail.yaml
│   ├── balanced_mid360.yaml
│   ├── outdoor_fast.yaml
│   └── custom_template.yaml
├── logs/                          # Runtime session logs (gitignored)
├── maps/                          # Exported 3D maps & trajectories (gitignored)
├── ros2/                          # Standard ROS 2 ament_cmake package
│   ├── package.xml
│   ├── CMakeLists.txt
│   ├── launch/mapping.launch.py
│   └── rviz/livox_mapping.rviz
├── scripts/shell/                 # Portable shell setup + autocomplete (Bash, Zsh, Fish, sh)
│   ├── setup.bash
│   ├── setup.zsh
│   ├── setup.fish
│   └── setup.sh
├── crates/fast-lio/               # Core FAST-LIO2 library
└── src/
    ├── main.rs                    # CLI, headless runner (SIGINT/SIGTERM), optional Vulkan GUI
    ├── config.rs                  # YAML EnvConfig + ProfileConfig + auto host_ip + ephemeral SDK2 JSON
    ├── logging.rs                 # Dual terminal + logs/*.log tracing setup & pruning
    ├── ros2_bridge.rs             # Native r2r DDS publishers, TF2, control topics & services
    ├── engine.rs                  # Livox-SDK2 / ROS 2 input / Sim workers & unified control dispatch
    ├── slam_backend.rs            # Multi-scan keyframes, Scan Context, ICP, SE(3) PGO, relocalizer
    ├── dynamic_filter.rs          # 3D Free-Space Ray-Carving moving-object cleanup
    ├── renderer.rs                # Vulkan (wgpu) 3D renderer (feature = "gui")
    ├── io.rs                      # PCD / PLY (ASCII & Binary), XYZ, and pos_log.txt I/O
    └── ui.rs                      # Optional ZED-style GUI with YAML profile selector (feature = "gui")
```

---

## Attribution & License

- Core FAST-LIO2 Rust port in `crates/fast-lio` is based on [DoraCN/FAST-LIO](https://github.com/DoraCN/FAST-LIO) (MIT OR Apache-2.0), ported from [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO).
- Livox Mid-360 hardware communication uses [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) via the `livox-sdk2` crate.
- Native ROS 2 Humble bindings use [`r2r`](https://github.com/sequenceplanner/r2r).
