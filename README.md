<div align="center">

# Livox_Mapping

**Real-Time 3D LiDAR-Inertial Mapping & SLAM for the Livox Mid-360 — Built in Rust with Native ROS 2 Humble**

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Rust](https://img.shields.io/badge/Rust-2024_Edition-DEA584?logo=rust&logoColor=black)](https://www.rust-lang.org/)
[![Vulkan](https://img.shields.io/badge/3D_GUI-Vulkan_(wgpu)-AC162C?logo=vulkan&logoColor=white)](https://wgpu.rs/)
[![Sensor](https://img.shields.io/badge/LiDAR-Livox_Mid--360-0891B2)](#)
[![Shells](https://img.shields.io/badge/Shells-Bash_%7C_Zsh_%7C_Fish_%7C_sh-10B981)](#shell-setup--tab-completion)

*Plug in your Mid-360, run one command, and get drift-corrected 3D maps, live ROS 2 topics & TF2, moving-object cleanup, and an optional Vulkan 3D studio.*

<br>

![Livox_Mapping Live Vulkan 3D GUI with Livox Mid-360](docs/images/gui_live_mid360.png)

<sub>Live indoor capture from a Livox Mid-360 (`indoor_high_detail.yaml` — 4 cm dense map, 1.30 cm plane residual, 126k+ points in 6.6 s on Vulkan 4× MSAA).</sub>

</div>

---

> **Branch note:** You are on the **`ros2`** branch (native ROS 2 Humble + YAML profiles + headless-first). Looking for the standalone zero-ROS GUI edition? Switch to [`main`](https://github.com/PatrickMeerssche/Livox_Mapping/tree/main).
> Need deep tuning tips, QoS tables, `ros2 bag` replay, systemd setup, or troubleshooting? Read the **[Complete User Guide (docs/GUIDE.md)](docs/GUIDE.md)**.

---

## Why Livox_Mapping?

- **Built for real robots & headless runs** — Starts headless by default with everything preset in [`config.yaml`](config.yaml), logs every detail to terminal + `logs/`, and stops cleanly on `Ctrl+C` / `SIGTERM` with automatic map export.
- **Maximum-performance ROS 2 Humble (`r2r` / DDS)** — Talks directly to C `rcl` in-process (zero Python/bridge overhead, single-copy `PointCloud2` packing, non-blocking outbound queue so DDS never stalls 10 Hz SLAM).
- **100% YAML, profile-driven** — Environment settings live in [`config.yaml`](config.yaml); all LiDAR/IMU/SLAM parameters live in [`profiles/*.yaml`](profiles/). Switch presets by changing one line, passing `profile=indoor_high_detail.yaml`, or sending a ROS 2 topic message.
- **Auto-correcting SLAM** — Combines **FAST-LIO2** odometry, **Loop Closure + SE(3) Pose-Graph Optimization**, **360° Lost-Tracking Relocalization**, and **3D Free-Space Ray-Carving** to automatically erase ghost smears from walking people.
- **Optional Vulkan 3D Studio** — Add `--gui` anytime for a fast 4× MSAA GPU viewport, live Z-slice ceiling cutter, and one-click profile switching — or compile pure headless with zero GUI/GTK dependencies (`./Build.sh --headless`).

---

## Visual Tour

### 1. Headless ROS 2 Node + Topic-Driven Control
Run with no monitor over SSH, on a Jetson, or via `ros2 launch` — and control every action (`start`, `pause`, `optimize`, `clean_ghosts`, `save_map`, hot-switching YAML profiles) straight over ROS 2 topics:

![Headless ROS 2 Terminal Session](docs/images/headless_terminal.svg)

### 2. Native RViz2 & TF2 Out of the Box
One launch command brings up the headless mapper, full REP-105 TF tree (`map → odom → base_link → livox_frame`), and a preconfigured RViz2 workspace:

```bash
ros2 launch livox_mapping mapping.launch.py rviz:=true
```

![Live RViz2 Visualization with Livox Mid-360](docs/images/rviz2_ros2_live.png)

### 3. How It Works

![Livox_Mapping System Architecture](docs/images/architecture.svg)

---

## Quick Start (3 Steps)

### Step 1 — Install Prerequisites (Ubuntu 22.04 + ROS 2 Humble)
```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config libclang-dev libgtk-3-dev libgl1-mesa-dev
```
*(Building pure headless for a robot/server? You can skip `libgtk-3-dev` and `libgl1-mesa-dev`.)*

Need Rust (≥ 1.85)?
```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"
```

### Step 2 — Build & Install
```bash
source /opt/ros/humble/setup.bash
./Build.sh --colcon
./Install.sh
```
This compiles the optimized binary, builds the `ros2/` package, and places `./Livox_Mapping` right in the repository root (no desktop/menu clutter).

> **Other build modes:**
> - `./Build.sh --test` — run all 50 unit tests before building
> - `./Build.sh --headless` — compile pure headless ROS 2 binary (no GTK3 / Vulkan needed)
> - `./Build.sh --no-ros2` — standalone GUI without ROS 2

### Step 3 — Plug In Your Mid-360 & Run
Connect the Mid-360 via Ethernet (its `host_ip: "auto"` setting automatically finds your `192.168.1.x` Ethernet port!). Hold the sensor **still for 1–2 seconds** at startup until `TRACKING OK` appears.

```bash
# Headless ROS 2 node (default — uses config.yaml)
./Livox_Mapping

# Pick a specific YAML profile on the fly
./Livox_Mapping profile=indoor_high_detail.yaml

# Open the live Vulkan 3D GUI alongside ROS 2
./Livox_Mapping --gui

# Launch with preconfigured RViz2
ros2 launch livox_mapping mapping.launch.py rviz:=true

# Quick 5-second hardware check (verifies packets, IMU, HW clock)
./Livox_Mapping --diag
```

---

## Shell Setup & Tab-Completion

Portable scripts in [`scripts/shell/`](scripts/shell/) load ROS 2, overlay `livox_mapping`, enable `ros2` tab-completion (including Ubuntu 22.04 Fish 3.3+), and autocomplete `--profile` / `profile=` directly from your `profiles/` folder:

| Shell | Try in Current Terminal | Enable Permanently |
|---|---|---|
| **Bash** | `source scripts/shell/setup.bash` | `./Install.sh --shell bash` |
| **Zsh** | `source scripts/shell/setup.zsh` | `./Install.sh --shell zsh` |
| **Fish** | `source scripts/shell/setup.fish` | `./Install.sh --shell fish` |
| **POSIX `sh` / `dash`** | `. scripts/shell/setup.sh` | *(for systemd / Docker / CI)* |

*(Or simply run `./Install.sh --shell` to auto-detect your current shell.)*

---

## YAML Config & Profiles

Every single YAML file is commented inline so you can edit it without guessing:

- **[`config.yaml`](config.yaml)** — *Environment settings*: active `profile`, headless/GUI mode, `host_ip: "auto"`, save directory & format (`ply_binary`, `pcd_binary`, `xyz`), `logs/` verbosity, and all ROS 2 topic/frame names.
- **[`profiles/`](profiles/)** — *LiDAR, IMU, FAST-LIO2, SLAM & Ray-Carving settings*:

| Profile | Map Detail | Tracking Voxel | Best For |
|---|---|---|---|
| [`indoor_high_detail.yaml`](profiles/indoor_high_detail.yaml) | **4 cm** | 20 cm | Rooms, labs, buildings, detailed indoor scans |
| [`balanced_mid360.yaml`](profiles/balanced_mid360.yaml) | **8 cm** | 30 cm | General handheld & mobile-robot mapping *(default)* |
| [`outdoor_fast.yaml`](profiles/outdoor_fast.yaml) | **15 cm** | 50 cm | Large outdoor areas, UGVs/drones, Jetson & RPi 5 |
| [`custom_template.yaml`](profiles/custom_template.yaml) | **8 cm** | 30 cm | Copy this to create your own custom profile |

Create your own profile in seconds:
```bash
cp profiles/custom_template.yaml profiles/my_robot.yaml
# Edit profiles/my_robot.yaml, then run:
./Livox_Mapping profile=my_robot.yaml
```

---

## ROS 2 Topics & Control

<details open>
<summary><strong>Control Everything via ROS 2 Topics (click to expand/collapse)</strong></summary>

```bash
# Lifecycle & SLAM actions: start | stop | pause | resume | clear | optimize | clean_ghosts | relocalize | save | shutdown
ros2 topic pub --once /livox_mapping/cmd/control  std_msgs/msg/String "{data: 'pause'}"
ros2 topic pub --once /livox_mapping/cmd/control  std_msgs/msg/String "{data: 'resume'}"
ros2 topic pub --once /livox_mapping/cmd/control  std_msgs/msg/String "{data: 'optimize'}"
ros2 topic pub --once /livox_mapping/cmd/control  std_msgs/msg/String "{data: 'clean_ghosts'}"

# Hot-switch YAML profile at runtime
ros2 topic pub --once /livox_mapping/cmd/profile  std_msgs/msg/String "{data: 'indoor_high_detail.yaml'}"

# Save map ("" = auto-timestamped in maps/, or pass a custom path)
ros2 topic pub --once /livox_mapping/cmd/save_map std_msgs/msg/String "{data: '/tmp/my_map.ply'}"

# Patch any YAML parameter live (applied on next start/restart)
ros2 topic pub --once /livox_mapping/cmd/param    std_msgs/msg/String "{data: 'lio.dense_map_voxel: 0.05'}"

# Watch acknowledgments ("ok: ..." / "err: ...")
ros2 topic echo /livox_mapping/cmd/ack
```

All lifecycle actions are also available as `std_srvs/srv/Trigger` services under `/livox_mapping/{start,stop,pause,resume,clear,optimize,clean_ghosts,relocalize,save_map}`.

</details>

<details>
<summary><strong>Published Data Topics & TF2 Tree (12 streams)</strong></summary>

| Topic | Type | Description |
|---|---|---|
| `/livox_mapping/map_cloud` | `sensor_msgs/PointCloud2` | Accumulated dense global 3D map (`map` frame) |
| `/livox_mapping/cloud_registered` | `sensor_msgs/PointCloud2` | Per-scan registered cloud (`map` frame, 10 Hz) |
| `/livox_mapping/cloud_raw` | `sensor_msgs/PointCloud2` | Raw pre-undistortion scan (`livox_frame`, optional) |
| `/livox_mapping/imu` | `sensor_msgs/Imu` | Mid-360 IMU in SI m/s² & rad/s (`base_link`, 200 Hz) |
| `/livox_mapping/odometry` | `nav_msgs/Odometry` | 6-DoF pose (`map`) & body-frame velocity (`base_link`) |
| `/livox_mapping/pose` | `geometry_msgs/PoseStamped` | Current sensor pose (`map` frame) |
| `/livox_mapping/path` | `nav_msgs/Path` | Full optimized SLAM trajectory |
| `/livox_mapping/loop_closures` | `visualization_msgs/MarkerArray` | Loop-closure links & nodes for RViz2 |
| `/livox_mapping/status_text` | `std_msgs/String` | Live JSON telemetry snapshot |
| `/livox_mapping/status` | `diagnostic_msgs/DiagnosticArray` | Structured ROS 2 health diagnostics |
| `/livox_mapping/cmd/ack` | `std_msgs/String` | Command execution responses |
| `/tf` & `/tf_static` | `tf2_msgs/TFMessage` | REP-105 tree: `map → odom → base_link → livox_frame` |

*Replay `ros2 bag` recordings by running `./Livox_Mapping --input ros2_topics` (subscribes to `/livox/lidar` & `/livox/imu` by default).*

</details>

<details>
<summary><strong>Repository Layout</strong></summary>

```text
Livox_Mapping/
├── Build.sh                       # Build script (--test, --headless, --no-ros2, --colcon)
├── Install.sh                     # Installs ./Livox_Mapping in repo root (+ optional --shell)
├── config.yaml                    # Master environment YAML config (commented inline)
├── profiles/                      # LiDAR / IMU / SLAM YAML profiles (commented inline)
├── docs/
│   ├── GUIDE.md                   # Complete tuning, QoS, ros2 bag, systemd & troubleshooting guide
│   └── images/                    # Live GUI, RViz2, headless terminal & architecture visuals
├── ros2/                          # Standard ROS 2 ament_cmake package (launch + RViz2)
├── scripts/shell/                 # Bash, Zsh, Fish & POSIX sh setup + tab-completion
├── logs/                          # Auto-pruned session logs (gitignored)
├── maps/                          # Exported PLY/PCD/XYZ maps & trajectories (gitignored)
├── crates/fast-lio/               # Core FAST-LIO2 library
└── src/                           # Rust engine, SLAM backend, ray-carving, r2r bridge & Vulkan GUI
```

</details>

---

## Documentation & Attribution

- **[docs/GUIDE.md](docs/GUIDE.md)** — Complete parameter tuning cheat sheet, ROS 2 QoS reference, `ros2 bag` record/replay, multi-robot namespacing, systemd service template, and troubleshooting.
- Core FAST-LIO2 Rust port in `crates/fast-lio` is based on [DoraCN/FAST-LIO](https://github.com/DoraCN/FAST-LIO) (MIT OR Apache-2.0), ported from [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO).
- Livox Mid-360 hardware communication uses [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) via `livox-sdk2`; native ROS 2 Humble bindings use [`r2r`](https://github.com/sequenceplanner/r2r).
