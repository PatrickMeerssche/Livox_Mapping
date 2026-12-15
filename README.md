# Livox_Mapping

A standalone, **zero-ROS** Rust 3D spatial mapping studio for the **Livox Mid-360** LiDAR, combining **Livox-SDK2**, **FAST-LIO2**, **Loop Closure + SE(3) Pose-Graph Optimization**, **Global Lost-Tracking Relocalization**, and **Real-Time Moving-Object Cleanup (3D Free-Space Ray-Carving)** inside a single native **Vulkan (`wgpu`)** 3D GUI.

---

## Features

- **Zero ROS, Zero PCL** — single native Rust executable with vendored C++ Livox-SDK2 (`livox-sdk2`) and local FAST-LIO2 core (`crates/fast-lio`).
- **ZED-Style One-Click Workflow:**
  - **Start Mapping / Pause / Stop** with live hardware-accelerated **Vulkan (`wgpu`)** 4× MSAA instanced point-cloud rendering (Turbo, Viridis, Intensity, Distance, Solid colormaps + live GPU Z-slice ceiling/floor cutter; automatic GL fallback if Vulkan is unavailable).
  - **Live Preview** mode to verify Mid-360 connection and aiming before starting SLAM.
  - **Sim Demo** mode to test 3D mapping, loop closure, and export without hardware attached.
  - **Open / Save Maps** in `PLY` (ASCII / Binary), `PCD` (ASCII / Binary), and `XYZ`, plus `pos_log.txt` trajectory export.
- **Mid-360 Hardware Clock Sync & Noise Filtering:**
  - Uses the Mid-360's shared 64-bit hardware nanosecond clock (`packet.timestamp()`) for both LiDAR and IMU packets with exact per-point `time_interval` interpolation for accurate motion undistortion.
  - Filters Mid-360 spatial/dragging, atmospheric, and low-confidence noise tags (`0x3F`) and protects against multi-second Ethernet link dropouts.
- **Keyframe SLAM Auto-Correction & Lost-Tracking Relocalization:**
  - Accumulates full 10 Hz scans into dense local keyframes so loop-closure rebuilds preserve full 4 cm resolution.
  - **Scan Context + 3D Point-to-Plane ICP + Sparse SE(3) Pose-Graph Optimization (LM + Block-6×6 PCG)** automatically corrects drift on revisited loops.
  - **Auto-Relocalization** detects tracking loss or Ethernet link drops, matches the live scan globally (360° yaw + gravity roll/pitch + ICP), anchors cleanly to the map, and resumes mapping without double walls.
- **Moving-Object / Ghost Cleanup (3D Free-Space Ray-Carving):**
  - Automatically erases smears left by people or moving objects in real time (and on demand via **Clean Ghosts**) as soon as subsequent rays pass through that space to static surfaces behind them.

---

## Quick Start (Ubuntu 22.04 / 24.04)

### 1. Install Dependencies
```bash
sudo apt update
sudo apt install -y build-essential cmake pkg-config libclang-dev libgtk-3-dev libgl1-mesa-dev
```
If you don't already have Rust (≥ 1.85, edition 2024):
```bash
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh
source "$HOME/.cargo/env"
```
*(Note: `Build.sh` also includes an automatic no-`sudo` local `libclang` fallback if `libclang-dev` is not installed system-wide.)*

### 2. Build
```bash
./Build.sh
```
To run all unit tests (FAST-LIO2, Point-to-Plane ICP, Pose-Graph Loop Closure, 360° Relocalization, and Dynamic Ray-Carving) alongside the build:
```bash
./Build.sh --test
```

### 3. Install
Places the compiled `Livox_Mapping` executable directly in the main folder of this repository (no desktop or menu links created):
```bash
./Install.sh
```

### 4. Run
1. Connect your Livox Mid-360 via Ethernet and set your PC's Ethernet interface to a static IP on the Mid-360 subnet (e.g. `192.168.1.5/24`, or pick your existing Ethernet IP from the **Detected Local IPs** dropdown in the sidebar).
2. Launch the GUI from the repository root:
   ```bash
   ./Livox_Mapping
   ```
3. Keep the Mid-360 **still for 1–2 seconds** right after clicking **Start Mapping** until the top-left HUD shows **`TRACKING OK`** (`Scan: ~100.3 ms | Clock: HW ns`), then walk smoothly.
4. Click **Stop** (auto-saves into `./maps/map_<timestamp>/`) or **Save Map** to choose a custom location/format.

*(Optional CLI flags: `./Livox_Mapping --diag` for a 5-second headless hardware check, `./Livox_Mapping --help` for usage.)*

---

## 3D Viewport Controls

| Input | Action |
|---|---|
| **Left Drag** | Orbit camera |
| **Right Drag** / **Middle Drag** / **Shift + Left Drag** | Pan camera |
| **Scroll Wheel** | Zoom in / out |
| **Double-Click** | Reset camera |

---

## Repository Structure

```text
Livox_Mapping/
├── Build.sh               # Dependency check + release build (+ optional --test)
├── Install.sh             # Places ./Livox_Mapping executable in the repo root
├── README.md              # Documentation
├── Cargo.toml             # Self-contained Rust project manifest
├── mid360_config.json     # Default Livox-SDK2 Mid-360 network config
├── crates/
│   └── fast-lio/          # Core FAST-LIO2 library (MIT/Apache-2.0, with dt-gap guard & reloc)
└── src/
    ├── main.rs            # Application entrypoint & --diag mode
    ├── config.rs          # Portable config, presets, and Livox-SDK2 JSON I/O
    ├── engine.rs          # Livox-SDK2 live worker, preview, sim demo, link-drop guard
    ├── slam_backend.rs    # Multi-scan keyframes, Scan Context, ICP, SE(3) PGO, relocalizer
    ├── dynamic_filter.rs  # 3D Free-Space Ray-Carving moving-object cleanup
    ├── renderer.rs        # Vulkan (wgpu) 4x MSAA instanced point cloud, trajectory & loop-link renderer
    ├── io.rs              # PCD / PLY (ASCII & Binary), XYZ, and pos_log.txt I/O
    └── ui.rs              # ZED-style GUI layout & live telemetry HUD
```

---

## Tips for Best Results

- **Cable stability:** Watch the `Drops:` counter in the HUD — a loose RJ45 latch on the laptop port can flap Ethernet for ~3 s while walking. Auto-relocalization recovers from drops automatically, and securing the cable avoids them completely.
- **Handheld blind zone:** Keep `Blind Zone Min Range` at `0.65–0.80 m` when holding the Mid-360 by hand so your own body doesn't create a moving-with-sensor surface.
- **Presets:** Use **Indoor High Detail** (`4 cm` output map, `20 cm` tracking `ikd-Tree`), **Balanced Mid-360** (`8 cm` map, `30 cm` tracking), or **Outdoor Fast** (`15 cm` map, `50 cm` tracking).

---

## Attribution & License

- Core FAST-LIO2 Rust port in `crates/fast-lio` is based on [DoraCN/FAST-LIO](https://github.com/DoraCN/FAST-LIO) (MIT OR Apache-2.0), ported from [hku-mars/FAST_LIO](https://github.com/hku-mars/FAST_LIO).
- Livox Mid-360 hardware communication uses [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) via the `livox-sdk2` crate.
