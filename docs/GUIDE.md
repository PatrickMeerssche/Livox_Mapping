# Livox_Mapping — Complete ROS 2, YAML & Tuning Guide

This guide covers architecture, YAML configuration and profile tuning, ROS 2 Humble topics/services/QoS, `ros2 bag` replay, shell autocomplete (Bash & Fish), headless robot deployment, and troubleshooting.

---

## 1. Architecture Overview

```text
  Livox Mid-360 (UDP)  ──or──  ROS 2 Bag / Driver (/livox/lidar + /livox/imu)
           │
           ▼
   ┌──────────────────────────────────────────────────────────────┐
   │  Livox_Mapping Engine (Rust, 10 Hz LiDAR + 200 Hz IMU)       │
   │                                                              │
   │  1. Hardware Clock Sync & Mid-360 Noise Tag Filter (0x3F)    │
   │  2. FAST-LIO2 (18-DoF Manifold IEKF + Motion Undistortion    │
   │     + Incremental ikd-Tree + Corridor Degeneracy Guard)      │
   │  3. Keyframe SLAM Backend (Multi-Scan Keyframes, Scan        │
   │     Context, Point-to-Plane ICP, Sparse SE(3) LM+PCG PGO,    │
   │     360 deg + Gravity Auto-Relocalization)                   │
   │  4. 3D Free-Space Ray-Carving (Moving-Object / Ghost Erase)  │
   │  5. Decoupled High-Res Dense Output Map + PLY/PCD/XYZ Export │
   └──────────────┬──────────────────────────────┬────────────────┘
                  │                              │
                  ▼                              ▼
   Native ROS 2 Humble Bridge (`r2r`/DDS)    Optional Vulkan 3D GUI (`--gui`)
   • PointCloud2, Imu, Odometry, Path        • 4x MSAA Instanced Cloud
   • /tf (map->odom->base_link)              • Live Z-Slice Cutter
   • /tf_static (base_link->livox_frame)     • YAML Profile Selector
   • Topic Controls + std_srvs/Trigger       • Telemetry HUD & Console
   • Dual Terminal + logs/*.log (`tracing`)
```

**Why `r2r`?** `r2r` links directly against ROS 2's C `rcl` library in-process — no Python interpreter, no WebSocket/bridge serialization, single-copy `bytemuck::cast_slice` `PointCloud2` packing, and a bounded non-blocking outbound queue (`try_send`) so slow DDS subscribers never stall the 10 Hz SLAM thread.

---

## 2. YAML Configuration Model

Configuration is cleanly split into two layers:

| File | Scope | When to Edit |
|---|---|---|
| [`config.yaml`](../config.yaml) | **Environment** (active `profile`, headless/GUI, network IP/ports, export paths, logging, ROS 2 node/frames/topics) | Per-machine / per-robot setup |
| [`profiles/*.yaml`](../profiles/) | **Sensor & SLAM Parameters** (LiDAR filtering, voxel sizes, IMU noise/extrinsics, loop closure, relocalization, ray-carving) | Per-environment or per-mission tuning |

### Switching Profiles
You can switch profiles in **4 ways**:
1. **Default in `config.yaml`:** set `profile: "indoor_high_detail.yaml"`
2. **CLI override (does not modify `config.yaml`):**
   ```bash
   ./Livox_Mapping profile=indoor_high_detail.yaml
   # or
   ./Livox_Mapping --profile outdoor_fast.yaml
   ```
3. **`ros2 launch` argument:**
   ```bash
   ros2 launch livox_mapping mapping.launch.py profile:=indoor_high_detail.yaml rviz:=true
   ```
4. **Live ROS 2 topic at runtime:**
   ```bash
   ros2 topic pub --once /livox_mapping/cmd/profile std_msgs/msg/String "{data: 'outdoor_fast.yaml'}"
   ```

### Creating Your Own Custom Profile
```bash
cp profiles/custom_template.yaml profiles/my_robot.yaml
# Edit profiles/my_robot.yaml (every field is commented inline)
./Livox_Mapping --list-profiles
./Livox_Mapping profile=my_robot.yaml
```
Any omitted key in a custom profile automatically inherits safe Mid-360 defaults.

---

## 3. Parameter Tuning Cheat Sheet

### Built-In Profiles
| Profile | `dense_map_voxel` | `filter_size_map` | `det_range` | `blind` | Target Use |
|---|---|---|---|---|---|
| `indoor_high_detail.yaml` | `0.04 m` | `0.20 m` | `60 m` | `0.65 m` | Rooms, labs, tight indoor scans |
| `balanced_mid360.yaml` | `0.08 m` | `0.30 m` | `100 m` | `0.80 m` | General handheld & mobile robots |
| `outdoor_fast.yaml` | `0.15 m` | `0.50 m` | `200 m` | `1.00 m` | Large campuses, fast UGVs, Jetson/RPi |

### Scenario-Specific Tuning Advice
- **Handheld walking:** Keep `lio.blind >= 0.65` (0.75–0.85 m is ideal) so your torso/arm doesn't appear as a static object moving with the LiDAR. Hold still for **1–2 seconds** after startup until `health=TRACKING OK`.
- **Long featureless corridors:** Keep `slam.loop_max_icp_rmse <= 0.05` and `slam.loop_min_fitness >= 0.58` so repetitive hallway geometry never triggers false loop closures.
- **High-vibration UGV / drone:** Raise `lio.gyr_cov` to `0.20–0.30` and `lio.acc_cov` to `0.25–0.50`. Set `lio.blind` just outside your robot's chassis radius.
- **Upside-down or tilted Mid-360 mount:** Keep `lio.extrinsic_t` and `lio.extrinsic_r` at the Mid-360 factory values (those describe the internal LiDAR-to-IMU transform inside the Mid-360 housing!) and publish your robot's `base_link -> livox_frame` mounting transform if needed.
- **Crowded environments (many moving people):** Lower `dynamic_filter.min_clear_obs` to `2` and `dynamic_filter.clear_ratio` to `1.2`, or raise `dynamic_filter.rays_per_frame` to `1500`.
- **Low-power SBC (Jetson Orin Nano / Raspberry Pi 5):** Start from `outdoor_fast.yaml` (or set `point_filter_num: 4`, `max_iteration: 3`, `rays_per_frame: 500`, `ros2.rates.map_cloud_hz: 0.5`) and compile headless-only (`./Build.sh --headless`).

---

## 4. Complete ROS 2 Humble Reference

### Published Topics & QoS
*(Shown with default `node_name: "livox_mapping"`, `namespace: ""`.)*

| Topic | Message Type | QoS | Rate | Frame | Description |
|---|---|---|---|---|---|
| `/livox_mapping/cloud_registered` | `sensor_msgs/PointCloud2` | SensorData (BestEffort) | 10 Hz | `map` | Per-scan motion-undistorted registered cloud (`x,y,z,intensity`) |
| `/livox_mapping/cloud_raw` | `sensor_msgs/PointCloud2` | SensorData (BestEffort) | 10 Hz* | `livox_frame` | Raw pre-undistortion scan (*when `ros2.rates.publish_raw_cloud: true`) |
| `/livox_mapping/map_cloud` | `sensor_msgs/PointCloud2` | Reliable + TransientLocal | `map_cloud_hz` (1 Hz) | `map` | Full accumulated dense 3D map (latched for late RViz2 joins) |
| `/livox_mapping/imu` | `sensor_msgs/Imu` | SensorData (BestEffort) | 200 Hz | `base_link` | Mid-360 IMU in SI (`m/s^2`, `rad/s`) |
| `/livox_mapping/odometry` | `nav_msgs/Odometry` | Reliable | 10 Hz | `map` → `base_link` | 6-DoF pose (`map`) & body-frame twist (`base_link`) |
| `/livox_mapping/pose` | `geometry_msgs/PoseStamped` | Reliable | 10 Hz | `map` | 6-DoF sensor pose |
| `/livox_mapping/path` | `nav_msgs/Path` | Reliable | 1–10 Hz | `map` | Full SLAM trajectory (updated after PGO) |
| `/livox_mapping/loop_closures` | `visualization_msgs/MarkerArray` | Reliable + TransientLocal | On loop/PGO | `map` | Green loop-closure links & keyframe markers (latched) |
| `/livox_mapping/status` | `diagnostic_msgs/DiagnosticArray` | Reliable | `status_hz` (2 Hz) | — | Standard ROS 2 diagnostics (`OK`/`WARN`/`ERROR`) |
| `/livox_mapping/status_text` | `std_msgs/String` | Reliable | `status_hz` (2 Hz) | — | Compact JSON telemetry snapshot |
| `/livox_mapping/cmd/ack` | `std_msgs/String` | Reliable | On command | — | `"ok: ..."` or `"err: ..."` response for every control message |
| `/tf` | `tf2_msgs/TFMessage` | Reliable | 10 Hz | `map` → `odom` → `base_link` | REP-105 SLAM + odometry transforms |
| `/tf_static` | `tf2_msgs/TFMessage` | Reliable + TransientLocal | Latched | `base_link` → `livox_frame` | Static sensor extrinsic transform |

### Control Topics (`std_msgs/msg/String`)

| Topic | Accepted Payloads | Example |
|---|---|---|
| `/livox_mapping/cmd/control` | `start`, `stop`, `pause`, `resume`, `clear`, `optimize`, `clean_ghosts`, `relocalize`, `save`, `save:<path>`, `profile:<file>`, `mode:<mode>`, `reload`, `shutdown` | `ros2 topic pub --once /livox_mapping/cmd/control std_msgs/msg/String "{data: 'pause'}"` |
| `/livox_mapping/cmd/profile` | Profile filename in `profiles/` (restarts cleanly if running) | `ros2 topic pub --once /livox_mapping/cmd/profile std_msgs/msg/String "{data: 'indoor_high_detail.yaml'}"` |
| `/livox_mapping/cmd/save_map` | `""` (auto path in `export.output_dir`) or custom file path (`.ply`/`.pcd`/`.xyz`) | `ros2 topic pub --once /livox_mapping/cmd/save_map std_msgs/msg/String "{data: '/tmp/lab.ply'}"` |
| `/livox_mapping/cmd/mode` | `mapping`, `preview`, `sim` | `ros2 topic pub --once /livox_mapping/cmd/mode std_msgs/msg/String "{data: 'preview'}"` |
| `/livox_mapping/cmd/param` | Dot-path or nested YAML patch (applied on next start/restart) | `ros2 topic pub --once /livox_mapping/cmd/param std_msgs/msg/String "{data: 'lio.dense_map_voxel: 0.05'}"` |

### Services (`std_srvs/srv/Trigger`)
```bash
ros2 service call /livox_mapping/start        std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/stop         std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/pause        std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/resume       std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/clear        std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/optimize     std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/clean_ghosts std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/relocalize   std_srvs/srv/Trigger "{}"
ros2 service call /livox_mapping/save_map     std_srvs/srv/Trigger "{}"
```

### Multi-Robot Namespacing
Set `ros2.namespace: "/robot1"` in `config.yaml`:
- Node becomes `/robot1/livox_mapping`
- All `~/` topics automatically expand per ROS 2 private-topic rules to `/robot1/livox_mapping/map_cloud`, `/robot1/livox_mapping/odometry`, `/robot1/livox_mapping/cmd/control`, etc.

### Recording & Replaying `ros2 bag`
Record raw data from `Livox_Mapping` (set `ros2.rates.publish_raw_cloud: true` in `config.yaml`):
```bash
ros2 bag record -o my_scan /livox_mapping/cloud_raw /livox_mapping/imu
```
Replay offline into `Livox_Mapping`:
1. Set `ros2.topics.in_cloud: "/livox_mapping/cloud_raw"` and `ros2.topics.in_imu: "/livox_mapping/imu"` (or `/livox/lidar` & `/livox/imu` for `livox_ros_driver2` bags).
2. Run:
   ```bash
   ./Livox_Mapping --input ros2_topics profile=indoor_high_detail.yaml
   ros2 bag play my_scan
   ```

---

## 5. Building the ROS 2 Package & Enabling Shell Autocomplete

To get full `ros2 launch livox_mapping <TAB>`, `ros2 run livox_mapping <TAB>`, and launch-argument (`profile:=`, `rviz:=`, etc.) tab completion:

### 1. Build the `ros2/` `ament_cmake` package
```bash
source /opt/ros/humble/setup.bash
./Build.sh --colcon
```

### 2. Source the portable shell script (Bash, Zsh, Fish, or POSIX `sh`)
Every supported shell has a ready-to-use script in [`scripts/shell/`](../scripts/shell/) that auto-loads ROS 2, overlays `ros2/install`, enables `ros2` autocomplete, and adds dynamic `profiles/*.yaml` tab-completion for `./Livox_Mapping`:

- **Bash:**
  ```bash
  source /path/to/Livox_Mapping/scripts/shell/setup.bash
  # Or persist to ~/.bashrc:
  ./Install.sh --shell bash
  ```
- **Zsh:**
  ```zsh
  source /path/to/Livox_Mapping/scripts/shell/setup.zsh
  # Or persist to ~/.zshrc:
  ./Install.sh --shell zsh
  ```
- **Fish (3.3+ / Ubuntu 22.04 through Fish 4.x — native, no `bass` needed):**
  ```fish
  source /path/to/Livox_Mapping/scripts/shell/setup.fish
  # Or persist to ~/.config/fish/config.fish:
  ./Install.sh --shell fish
  ```
  *(Note: On Ubuntu 22.04's Fish 3.3.1, third-party `kpbaks/ros2.fish` uses Fish 3.5's `path basename` builtin which fails on `ros2 launch`. Our `scripts/shell/setup.fish` uses portable POSIX `basename` and works out of the box without any Fish plugin.)*
- **POSIX `sh` / `dash` / Docker / systemd:**
  ```sh
  LIVOX_MAPPING_DIR=/path/to/Livox_Mapping . "$LIVOX_MAPPING_DIR/scripts/shell/setup.sh"
  ```
- **Note on `ros2 daemon`:** If newly launched topics don't show up in tab-completion immediately, restart the ROS 2 discovery daemon:
  ```bash
  ros2 daemon stop && ros2 daemon start
  ```

---

## 6. Headless Robot / Systemd Deployment

For an onboard robot (Jetson, NUC, Raspberry Pi) with no monitor:
1. Build pure headless (no GTK3/Vulkan needed):
   ```bash
   source /opt/ros/humble/setup.bash
   ./Build.sh --headless
   ./Install.sh
   ```
2. Example systemd unit (`/etc/systemd/system/livox-mapping.service`):
   ```ini
   [Unit]
   Description=Livox_Mapping Headless ROS 2 SLAM Node
   After=network-online.target
   Wants=network-online.target

   [Service]
   Type=simple
   User=robot
   WorkingDirectory=/opt/Livox_Mapping
   ExecStart=/bin/bash -c 'source /opt/ros/humble/setup.bash && exec /opt/Livox_Mapping/Livox_Mapping --config /opt/Livox_Mapping/config.yaml'
   KillSignal=SIGTERM
   TimeoutStopSec=15
   Restart=on-failure
   RestartSec=3

   [Install]
   WantedBy=multi-user.target
   ```
   `SIGTERM` triggers graceful finalization (final pose-graph optimization + auto-save to `maps/` + clean DDS shutdown).

---

## 7. Reading Logs & Diagnostics

Every run writes a timestamped log to `logs/livox_mapping_YYYY-MM-DD_HH-MM-SS.log` (with `file_level: "debug"` by default) and prints live telemetry lines every `telemetry_interval_secs`:
```text
TELEM mode=MAPPING (MID-360) health=TRACKING OK t=12.4s pts=68412 kf=14 loops=1 reloc=0 clean=342 frames=120 imu=2410 res=1.48cm drops=0 pos=(+2.14,-0.83,+0.02) rpy=(+0.2,-0.1,+42.5)
```
- `health`: `INITIALIZING` (hold still 1–2 s) → `TRACKING OK` → `RELOCALIZING` (auto-recovering) / `DEGRADED` / `LINK LOST`.
- `res`: Mean point-to-plane ICP residual (`1.0–2.5 cm` is typical indoors on Mid-360; `> 8 cm` indicates rapid motion or occlusion).
- `drops`: Ethernet packet gaps `> 0.6 s`. If `drops > 0`, check your RJ45 cable latch or PoE/power adapter.
- `clean`: Dynamic ghost voxels erased by 3D free-space ray-carving.

---

## 8. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `bind failed / Create detection socket failed` | Configured `network.host_ip` is not assigned to any local interface | Set `network.host_ip: "auto"` in `config.yaml` (auto-detects your `192.168.1.x` Ethernet NIC) or set the exact IP from `ip -4 addr show`. |
| `error while loading shared libraries: librcl_action.so` | ROS 2 environment not sourced | Run `source /opt/ros/humble/setup.bash` (or use Fish's `setup.fish`) before launching `./Livox_Mapping`. |
| `ros2 launch livox_mapping` doesn't autocomplete | `ros2/` package not built/sourced into `AMENT_PREFIX_PATH` | Run `./Build.sh --colcon` and source `ros2/install/setup.bash` (or add to `AMENT_PREFIX_PATH` in Fish). |
| `ros2 topic list` doesn't show `/livox_mapping/...` from another terminal/PC | Mismatched `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY=1`, or firewall blocking UDP multicast | Ensure matching `ROS_DOMAIN_ID`, set `ROS_LOCALHOST_ONLY=0`, and run `ros2 daemon stop && ros2 daemon start`. |
| Stuck on `INITIALIZING` | Mid-360 moving during first 150 IMU samples, or no IMU packets arriving | Hold sensor still for 2 seconds; run `./Livox_Mapping --diag` to confirm `imu=` count increments at ~200 Hz. |
| Map doubles / drifts in a narrow hallway | Corridor geometric degeneracy or loose loop threshold | Use `indoor_high_detail.yaml` or `balanced_mid360.yaml`, walk smoothly, and keep `blind >= 0.70 m` when handheld. |
