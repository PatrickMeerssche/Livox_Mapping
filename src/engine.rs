use std::collections::VecDeque;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use fast_lio::data_source::{DataSource, SimParams, SimSource};
use fast_lio::laser_mapping::LaserMapping;
use fast_lio::types::{AviaMsg, AviaPointMsg, ImuRaw, LidarType, SensorData, TimeUnit};
use livox_sdk2::{Packet, Sdk};

use crate::config::{AppConfig, DynamicFilterConfig, ExportConfig, ViewConfig};
use crate::dynamic_filter::DynamicVoxelMap;
use crate::io::{export_map, export_trajectory, PointGpu, PoseSample};
use crate::slam_backend::{
    iso_from_pos_quat, pos_quat_from_iso, SlamBackend, SlamBackendConfig,
};

const ACC_G_TO_MPS2: f64 = 9.80665;

#[derive(Clone, Debug)]
pub struct LiveExportSettings {
    pub export: ExportConfig,
    pub z_clip_enabled: bool,
    pub z_clip_min: f32,
    pub z_clip_max: f32,
}

impl LiveExportSettings {
    pub fn from_cfg(export: &ExportConfig, view: &ViewConfig) -> Self {
        Self {
            export: export.clone(),
            z_clip_enabled: view.z_clip_enabled,
            z_clip_min: view.z_clip_min.min(view.z_clip_max),
            z_clip_max: view.z_clip_max.max(view.z_clip_min),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SessionMode {
    Idle,
    LivePreview,
    LiveMapping,
    SimDemo,
    Stopping,
}

impl SessionMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::LivePreview => "LIVE PREVIEW",
            Self::LiveMapping => "MAPPING (MID-360)",
            Self::SimDemo => "SIMULATION",
            Self::Stopping => "STOPPING / SAVING...",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum TrackingHealth {
    #[default]
    Idle,
    Initializing,
    Good,
    Degraded,
    LinkLost,
    Relocalizing,
}

impl TrackingHealth {
    pub fn label(self) -> &'static str {
        match self {
            Self::Idle => "IDLE",
            Self::Initializing => "HOLD STILL — INITIALIZING IMU",
            Self::Good => "TRACKING OK",
            Self::Degraded => "DEGRADED — SLOW DOWN",
            Self::LinkLost => "LINK LOST — CHECK ETHERNET CABLE",
            Self::Relocalizing => "RELOCALIZING AGAINST MAP...",
        }
    }
}

#[derive(Clone, Debug)]
pub struct DiscoveredDevice {
    pub type_name: String,
    pub lidar_ip: String,
    pub sn: String,
}

#[derive(Clone, Debug, Default)]
pub struct Telemetry {
    pub elapsed_secs: f64,
    pub sensor_samples: u64,
    pub lidar_frames: u64,
    pub imu_samples: u64,
    pub skipped_frames: u64,
    pub rejected_frames: u64,
    pub link_drops: u64,
    pub keyframes: usize,
    pub loop_closures: usize,
    pub optimizations: u64,
    pub relocalizations: u64,
    pub cleaned_points: u64,
    pub map_points: usize,
    pub ikdtree_points: i32,
    pub effct_feat_num: usize,
    pub res_mean: f64,
    pub last_scan_span_ms: f32,
    pub using_hw_clock: bool,
    pub health: TrackingHealth,
    pub pos: [f64; 3],
    pub quat: [f64; 4],
    pub vel: [f64; 3],
    pub bg: [f64; 3],
    pub ba: [f64; 3],
    pub last_imu_acc: [f64; 3],
    pub last_imu_gyr: [f64; 3],
    pub points_per_sec: f32,
    pub z_min: f32,
    pub z_max: f32,
}

pub struct SharedMapData {
    pub points: Vec<PointGpu>,
    pub trajectory: Vec<[f32; 3]>,
    pub loop_links: Vec<([f32; 3], [f32; 3])>,
    pub poses: Vec<PoseSample>,
    pub telemetry: Telemetry,
    pub devices: Vec<DiscoveredDevice>,
    pub logs: VecDeque<String>,
    pub version: u64,
    /// Incremented whenever `points` is replaced, cleared, or shortened (not on append)
    /// so the Vulkan renderer can do fast incremental GPU buffer appends.
    pub full_sync_epoch: u64,
    pub mode: SessionMode,
    pub last_saved_info: Option<String>,
}

impl Default for SharedMapData {
    fn default() -> Self {
        let mut tel = Telemetry::default();
        tel.quat = [1.0, 0.0, 0.0, 0.0];
        tel.z_min = -1.0;
        tel.z_max = 3.0;
        Self {
            points: Vec::new(),
            trajectory: Vec::new(),
            loop_links: Vec::new(),
            poses: Vec::new(),
            telemetry: tel,
            devices: Vec::new(),
            logs: VecDeque::with_capacity(200),
            version: 0,
            full_sync_epoch: 0,
            mode: SessionMode::Idle,
            last_saved_info: None,
        }
    }
}

impl SharedMapData {
    pub fn push_log(&mut self, msg: impl Into<String>) {
        let ts = chrono::Local::now().format("%H:%M:%S");
        if self.logs.len() >= 200 {
            self.logs.pop_front();
        }
        self.logs.push_back(format!("[{ts}] {}", msg.into()));
    }
}

pub struct MappingEngine {
    pub shared: Arc<Mutex<SharedMapData>>,
    live_export: Arc<Mutex<LiveExportSettings>>,
    stop_flag: Arc<AtomicBool>,
    pause_flag: Arc<AtomicBool>,
    optimize_now_flag: Arc<AtomicBool>,
    relocalize_now_flag: Arc<AtomicBool>,
    clean_now_flag: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

impl MappingEngine {
    pub fn new() -> Self {
        let (maj, min, pat) = livox_sdk2::sdk_version();
        let mut init = SharedMapData::default();
        init.push_log(format!(
            "Livox_Mapping initialized (Livox-SDK2 v{maj}.{min}.{pat}, FAST-LIO2 + Loop Closure PGO + Relocalization + Dynamic Cleanup)."
        ));
        init.push_log(
            "Tip: Keep the Mid-360 still for 1-2 s when starting so IMU gravity & gyro bias initialize cleanly.",
        );
        Self {
            shared: Arc::new(Mutex::new(init)),
            live_export: Arc::new(Mutex::new(LiveExportSettings::from_cfg(
                &ExportConfig::default(),
                &ViewConfig::default(),
            ))),
            stop_flag: Arc::new(AtomicBool::new(false)),
            pause_flag: Arc::new(AtomicBool::new(false)),
            optimize_now_flag: Arc::new(AtomicBool::new(false)),
            relocalize_now_flag: Arc::new(AtomicBool::new(false)),
            clean_now_flag: Arc::new(AtomicBool::new(false)),
            worker: None,
        }
    }

    pub fn update_live_export(&self, export: &ExportConfig, view: &ViewConfig) {
        if let Ok(mut g) = self.live_export.lock() {
            *g = LiveExportSettings::from_cfg(export, view);
        }
    }

    pub fn is_running(&mut self) -> bool {
        if let Some(h) = &self.worker {
            if h.is_finished() {
                let h = self.worker.take().unwrap();
                let _ = h.join();
                if let Ok(mut s) = self.shared.lock() {
                    s.mode = SessionMode::Idle;
                    s.telemetry.health = TrackingHealth::Idle;
                }
                return false;
            }
            return true;
        }
        false
    }

    pub fn is_stopping(&self) -> bool {
        self.worker.is_some() && self.stop_flag.load(Ordering::Relaxed)
    }

    /// Non-blocking stop request for the UI thread: signals the worker to finalize PGO,
    /// auto-save, and disconnect in the background without freezing the GUI.
    pub fn request_stop(&mut self) {
        if self.worker.is_none() {
            return;
        }
        self.stop_flag.store(true, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);
        self.optimize_now_flag.store(false, Ordering::SeqCst);
        self.relocalize_now_flag.store(false, Ordering::SeqCst);
        self.clean_now_flag.store(false, Ordering::SeqCst);
        if let Ok(mut s) = self.shared.lock() {
            if s.mode != SessionMode::Idle {
                s.mode = SessionMode::Stopping;
            }
        }
    }

    pub fn is_paused(&self) -> bool {
        self.pause_flag.load(Ordering::Relaxed)
    }

    pub fn toggle_pause(&self) {
        let prev = self.pause_flag.fetch_xor(true, Ordering::SeqCst);
        if let Ok(mut s) = self.shared.lock() {
            s.push_log(if prev {
                "Resumed map accumulation."
            } else {
                "Paused map accumulation (tracking continues in background)."
            });
        }
    }

    pub fn request_optimize_now(&self) {
        self.optimize_now_flag.store(true, Ordering::SeqCst);
    }

    pub fn request_relocalize_now(&self) {
        self.relocalize_now_flag.store(true, Ordering::SeqCst);
    }

    pub fn request_clean_dynamic_now(&self) {
        self.clean_now_flag.store(true, Ordering::SeqCst);
    }

    pub fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);
        self.optimize_now_flag.store(false, Ordering::SeqCst);
        self.relocalize_now_flag.store(false, Ordering::SeqCst);
        self.clean_now_flag.store(false, Ordering::SeqCst);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
        if let Ok(mut s) = self.shared.lock() {
            s.mode = SessionMode::Idle;
            s.telemetry.health = TrackingHealth::Idle;
        }
    }

    pub fn clear_map(&mut self) {
        if let Ok(mut s) = self.shared.lock() {
            s.points.clear();
            s.trajectory.clear();
            s.loop_links.clear();
            s.poses.clear();
            s.telemetry.map_points = 0;
            s.telemetry.ikdtree_points = 0;
            s.telemetry.lidar_frames = 0;
            s.telemetry.sensor_samples = 0;
            s.telemetry.imu_samples = 0;
            s.telemetry.skipped_frames = 0;
            s.telemetry.rejected_frames = 0;
            s.telemetry.link_drops = 0;
            s.telemetry.keyframes = 0;
            s.telemetry.loop_closures = 0;
            s.telemetry.optimizations = 0;
            s.telemetry.relocalizations = 0;
            s.telemetry.cleaned_points = 0;
            s.telemetry.elapsed_secs = 0.0;
            s.telemetry.pos = [0.0; 3];
            s.telemetry.quat = [1.0, 0.0, 0.0, 0.0];
            s.telemetry.vel = [0.0; 3];
            s.telemetry.health = TrackingHealth::Idle;
            s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
            s.version = s.version.wrapping_add(1);
            s.push_log("Cleared map, keyframes, and trajectory.");
        }
    }

    pub fn load_external_points(&mut self, pts: Vec<PointGpu>, label: &str) {
        self.stop();
        if let Ok(mut s) = self.shared.lock() {
            let (zmin, zmax) = compute_z_bounds(&pts);
            let n = pts.len();
            s.points = pts;
            s.trajectory.clear();
            s.loop_links.clear();
            s.poses.clear();
            s.telemetry.map_points = n;
            s.telemetry.z_min = zmin;
            s.telemetry.z_max = zmax;
            s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
            s.version = s.version.wrapping_add(1);
            s.push_log(format!("Loaded {n} points from {label}"));
        }
    }

    pub fn start_live_mapping(&mut self, cfg: AppConfig) {
        self.stop();
        self.clear_map();
        self.update_live_export(&cfg.export, &cfg.view);
        self.stop_flag.store(false, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);
        self.optimize_now_flag.store(false, Ordering::SeqCst);
        self.relocalize_now_flag.store(false, Ordering::SeqCst);
        self.clean_now_flag.store(false, Ordering::SeqCst);

        let shared = self.shared.clone();
        let live_export = self.live_export.clone();
        let stop_flag = self.stop_flag.clone();
        let pause_flag = self.pause_flag.clone();
        let optimize_flag = self.optimize_now_flag.clone();
        let reloc_flag = self.relocalize_now_flag.clone();
        let clean_flag = self.clean_now_flag.clone();

        if let Ok(mut s) = shared.lock() {
            s.mode = SessionMode::LiveMapping;
            s.telemetry.health = TrackingHealth::Initializing;
            s.devices.clear();
            s.push_log(format!(
                "Starting Mid-360 mapping (tracking={:.2}m, dense={:.2}m, loop_closure={}, auto_reloc={}, dynamic_clean={})...",
                cfg.lio.filter_size_map,
                cfg.lio.dense_map_voxel,
                cfg.slam.enabled && cfg.slam.loop_closure_enabled,
                cfg.slam.enabled && cfg.slam.auto_relocalize,
                cfg.dynamic_filter.enabled
            ));
        }

        let handle = std::thread::Builder::new()
            .name("livox-mapping-worker".to_string())
            .spawn(move || {
                run_livox_worker(
                    cfg,
                    false,
                    shared,
                    live_export,
                    stop_flag,
                    pause_flag,
                    optimize_flag,
                    reloc_flag,
                    clean_flag,
                );
            })
            .expect("spawn mapping worker");
        self.worker = Some(handle);
    }

    pub fn start_live_preview(&mut self, cfg: AppConfig) {
        self.stop();
        self.clear_map();
        self.update_live_export(&cfg.export, &cfg.view);
        self.stop_flag.store(false, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);

        let shared = self.shared.clone();
        let live_export = self.live_export.clone();
        let stop_flag = self.stop_flag.clone();
        let pause_flag = self.pause_flag.clone();
        let optimize_flag = self.optimize_now_flag.clone();
        let reloc_flag = self.relocalize_now_flag.clone();
        let clean_flag = self.clean_now_flag.clone();

        if let Ok(mut s) = shared.lock() {
            s.mode = SessionMode::LivePreview;
            s.telemetry.health = TrackingHealth::Idle;
            s.devices.clear();
            s.push_log(format!(
                "Starting Live Preview (raw Mid-360 point cloud, host_ip={})...",
                cfg.livox.host_ip
            ));
        }

        let handle = std::thread::Builder::new()
            .name("livox-preview-worker".to_string())
            .spawn(move || {
                run_livox_worker(
                    cfg,
                    true,
                    shared,
                    live_export,
                    stop_flag,
                    pause_flag,
                    optimize_flag,
                    reloc_flag,
                    clean_flag,
                );
            })
            .expect("spawn preview worker");
        self.worker = Some(handle);
    }

    pub fn start_sim_demo(&mut self, cfg: AppConfig) {
        self.stop();
        self.clear_map();
        self.update_live_export(&cfg.export, &cfg.view);
        self.stop_flag.store(false, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);
        self.optimize_now_flag.store(false, Ordering::SeqCst);

        let shared = self.shared.clone();
        let live_export = self.live_export.clone();
        let stop_flag = self.stop_flag.clone();
        let pause_flag = self.pause_flag.clone();
        let optimize_flag = self.optimize_now_flag.clone();

        if let Ok(mut s) = shared.lock() {
            s.mode = SessionMode::SimDemo;
            s.telemetry.health = TrackingHealth::Initializing;
            s.devices = vec![DiscoveredDevice {
                type_name: "SimSource (Synthetic)".to_string(),
                lidar_ip: "127.0.0.1".to_string(),
                sn: "SIM-DEMO-001".to_string(),
            }];
            s.push_log(format!(
                "Starting FAST-LIO Simulation Demo ({:.0}s, loop_closure={})...",
                cfg.sim.duration,
                cfg.slam.enabled && cfg.slam.loop_closure_enabled
            ));
        }

        let handle = std::thread::Builder::new()
            .name("fast-lio-sim-worker".to_string())
            .spawn(move || {
                run_sim_worker(cfg, shared, live_export, stop_flag, pause_flag, optimize_flag);
            })
            .expect("spawn sim worker");
        self.worker = Some(handle);
    }
}

impl Drop for MappingEngine {
    fn drop(&mut self) {
        self.stop();
    }
}

fn make_slam_backend(cfg: &AppConfig) -> SlamBackend {
    SlamBackend::new(SlamBackendConfig {
        enabled: cfg.slam.enabled,
        keyframe_dist_m: cfg.slam.keyframe_dist_m,
        keyframe_angle_deg: cfg.slam.keyframe_angle_deg,
        loop_closure_enabled: cfg.slam.loop_closure_enabled,
        loop_search_radius_m: cfg.slam.loop_search_radius_m,
        loop_min_kf_gap: cfg.slam.loop_min_kf_gap,
        loop_max_icp_rmse: cfg.slam.loop_max_icp_rmse,
        loop_min_fitness: cfg.slam.loop_min_fitness,
        auto_relocalize: cfg.slam.auto_relocalize,
        dense_voxel_m: cfg.lio.dense_map_voxel,
    })
}

/// Synchronized nanosecond clock shared between the point-cloud callback and IMU callback.
/// Adds a +10 s positive baseline offset so timestamps are strictly positive even if the
/// first IMU packet slightly precedes the first LiDAR packet.
struct SharedClock {
    prefer_hw: bool,
    host_t0: Instant,
    hw_epoch_ns: Option<u64>,
    using_hw: bool,
}

const CLOCK_BASE_OFFSET_NS: i128 = 10_000_000_000;

impl SharedClock {
    fn new(prefer_hw: bool) -> Self {
        Self {
            prefer_hw,
            host_t0: Instant::now(),
            hw_epoch_ns: None,
            using_hw: false,
        }
    }

    /// Returns `None` if hardware clock mode is active and a corrupted zero-timestamp packet arrives.
    fn packet_time(&mut self, packet: &Packet<'_>) -> Option<(i128, f64, bool)> {
        let raw_ns = u64::from_le_bytes(packet.timestamp());
        if self.prefer_hw {
            if raw_ns > 0 {
                let epoch = *self.hw_epoch_ns.get_or_insert(raw_ns);
                self.using_hw = true;
                let rel_ns = CLOCK_BASE_OFFSET_NS + (raw_ns as i128 - epoch as i128);
                if rel_ns <= 0 {
                    return None;
                }
                return Some((rel_ns, (rel_ns as f64) * 1e-9, true));
            } else if self.using_hw {
                // Never mix host clock domain into an active HW-clock session
                return None;
            }
        }
        let host_ns = CLOCK_BASE_OFFSET_NS + (self.host_t0.elapsed().as_nanos() as i128);
        Some((host_ns, (host_ns as f64) * 1e-9, false))
    }
}

struct FrameAcc {
    scan_period_ns: i128,
    frame_start_ns: Option<i128>,
    last_offset_ns: u32,
    points: Vec<AviaPointMsg>,
}

impl FrameAcc {
    fn new(scan_period_ms: f64) -> Self {
        let scan_period_ns = ((scan_period_ms.clamp(20.0, 500.0)) * 1_000_000.0) as i128;
        Self {
            scan_period_ns,
            frame_start_ns: None,
            last_offset_ns: 0,
            points: Vec::with_capacity(24_000),
        }
    }

    fn take(&mut self) -> Option<(AviaMsg, f32)> {
        let start_ns = self.frame_start_ns.take()?;
        let pts = std::mem::take(&mut self.points);
        let span_ms = self.last_offset_ns as f32 / 1_000_000.0;
        self.last_offset_ns = 0;
        if pts.is_empty() {
            return None;
        }
        Some((
            AviaMsg {
                stamp: (start_ns as f64) * 1e-9,
                points: pts,
            },
            span_ms,
        ))
    }
}

enum WorkerPacket {
    Imu(ImuRaw, bool),
    Lidar(AviaMsg, f32, bool),
}

fn push_rebuilt_slam_map(
    slam: &SlamBackend,
    dyn_cfg: &DynamicFilterConfig,
    dense_map: &mut DynamicVoxelMap,
    synced_dense_len: &mut usize,
    shared: &Arc<Mutex<SharedMapData>>,
) -> u64 {
    let (pts, traj, links, cleaned) = slam.rebuild_global_map(dyn_cfg);
    dense_map.reset_from_points(&pts);
    // Store latest batch cleanup count separately from live carving so repeated
    // "Clean Ghosts" / loop closures never double-count the same ghost voxels.
    dense_map.batch_cleaned = cleaned;
    *synced_dense_len = dense_map.points.len();
    let (zmin, zmax) = dense_map.z_bounds();
    if let Ok(mut s) = shared.lock() {
        s.points = dense_map.points.clone();
        s.trajectory = traj;
        s.loop_links = links;
        // Refresh exported pose trajectory smoothly using optimized keyframe poses
        // (avoids zig-zagging between uncorrected intermediate frames and PGO keyframes!)
        if !slam.keyframes.is_empty() {
            s.poses = slam
                .keyframes
                .iter()
                .map(|kf| {
                    let (kp, kq) = pos_quat_from_iso(&kf.opt_pose);
                    PoseSample {
                        time: kf.time,
                        pos: kp,
                        quat: kq,
                        vel: [0.0; 3],
                        bg: s.telemetry.bg,
                        ba: s.telemetry.ba,
                        effct_feat_num: s.telemetry.effct_feat_num,
                        res_mean: s.telemetry.res_mean,
                    }
                })
                .collect();
        }
        s.telemetry.map_points = s.points.len();
        s.telemetry.z_min = zmin;
        s.telemetry.z_max = zmax;
        s.telemetry.keyframes = slam.keyframes.len();
        s.telemetry.loop_closures = slam.loop_edges.len();
        s.telemetry.optimizations = slam.optimization_count;
        s.telemetry.cleaned_points = dense_map.total_cleaned();
        s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
        s.version = s.version.wrapping_add(1);
    }
    cleaned
}

#[allow(clippy::too_many_arguments)]
fn run_livox_worker(
    cfg: AppConfig,
    preview_only: bool,
    shared: Arc<Mutex<SharedMapData>>,
    live_export: Arc<Mutex<LiveExportSettings>>,
    stop_flag: Arc<AtomicBool>,
    pause_flag: Arc<AtomicBool>,
    optimize_flag: Arc<AtomicBool>,
    reloc_flag: Arc<AtomicBool>,
    clean_flag: Arc<AtomicBool>,
) {
    let cfg_path = match cfg.livox.write_sdk2_json() {
        Ok(p) => p,
        Err(e) => {
            if let Ok(mut s) = shared.lock() {
                s.push_log(format!("ERROR: {e}"));
                s.mode = SessionMode::Idle;
                s.telemetry.health = TrackingHealth::Idle;
            }
            return;
        }
    };

    let cfg_str = cfg_path.to_string_lossy().to_string();
    let mut sdk = match Sdk::new(&cfg_str) {
        Ok(s) => s,
        Err(e) => {
            if let Ok(mut s) = shared.lock() {
                s.push_log(format!(
                    "ERROR: Failed to initialize Livox-SDK2 with {}: {e}",
                    cfg_path.display()
                ));
                s.mode = SessionMode::Idle;
                s.telemetry.health = TrackingHealth::Idle;
            }
            return;
        }
    };

    if let Ok(mut s) = shared.lock() {
        s.push_log(format!(
            "Livox-SDK2 started with {}. Listening for Mid-360 packets...",
            cfg_path.display()
        ));
    }

    let (tx, rx) = mpsc::channel::<WorkerPacket>();
    let clock = Arc::new(Mutex::new(SharedClock::new(cfg.livox.use_hardware_timestamps)));
    let frame = Arc::new(Mutex::new(FrameAcc::new(cfg.livox.scan_period_ms)));

    let shared_dev = shared.clone();
    let stop_dev = stop_flag.clone();
    sdk.set_device_change_callback(move |dev| {
        if stop_dev.load(Ordering::Relaxed) {
            return;
        }
        if let Ok(mut s) = shared_dev.lock() {
            let entry = DiscoveredDevice {
                type_name: dev.type_name().to_string(),
                lidar_ip: dev.lidar_ip.clone(),
                sn: dev.sn.clone(),
            };
            if !s.devices.iter().any(|d| d.sn == entry.sn && d.lidar_ip == entry.lidar_ip) {
                s.push_log(format!(
                    "Discovered {} @ {} (SN: {})",
                    entry.type_name, entry.lidar_ip, entry.sn
                ));
                s.devices.push(entry);
            }
        }
    });

    let pc_clock = clock.clone();
    let pc_frame = frame.clone();
    let pc_tx = tx.clone();
    let stop_pc = stop_flag.clone();
    let strict_tag = cfg.livox.strict_tag_filter;
    let max_range_sq = (cfg.lio.det_range as f64).powi(2);

    sdk.set_point_cloud_callback(move |_handle, _dev_type, packet: Packet<'_>| {
        if stop_pc.load(Ordering::Relaxed) {
            return;
        }
        let pts = packet.points();
        if pts.is_empty() {
            return;
        }

        let (pkt_ns, _pkt_sec, using_hw) = {
            let Ok(mut clk) = pc_clock.lock() else {
                return;
            };
            let Some(t) = clk.packet_time(&packet) else {
                return;
            };
            t
        };
        let packet_span_ns = (packet.time_interval() as i128) * 100;
        let n_pts = pts.len();
        let step_ns: i128 = if n_pts > 1 {
            packet_span_ns / (n_pts as i128 - 1)
        } else {
            0
        };

        let Ok(mut acc) = pc_frame.lock() else {
            return;
        };
        let reset_ns = (acc.scan_period_ns * 2).max(250_000_000);
        let start_ns = match acc.frame_start_ns {
            Some(s) => {
                let dt = pkt_ns - s;
                if dt < -5_000_000 {
                    return;
                }
                if dt > reset_ns {
                    acc.points.clear();
                    acc.last_offset_ns = 0;
                    acc.frame_start_ns = Some(pkt_ns);
                    pkt_ns
                } else {
                    s
                }
            }
            None => {
                acc.frame_start_ns = Some(pkt_ns);
                pkt_ns
            }
        };

        let base_ns = (pkt_ns - start_ns).max(0);
        for (k, p) in pts.iter().enumerate() {
            if p.reflectivity == 0xFF {
                continue;
            }
            // Reject spatial/dragging fly-points (0x03), atmospheric noise (0x0C), and low-confidence returns (0x30)
            if strict_tag && (p.tag & 0x3F) != 0 {
                continue;
            }
            let r2 = p.x * p.x + p.y * p.y + p.z * p.z;
            if r2 <= 1e-6 || r2 > max_range_sq || !r2.is_finite() {
                continue;
            }
            let off_ns = (base_ns + step_ns * (k as i128)).clamp(0, u32::MAX as i128) as u32;
            if off_ns > acc.last_offset_ns {
                acc.last_offset_ns = off_ns;
            }
            acc.points.push(AviaPointMsg {
                x: p.x as f32,
                y: p.y as f32,
                z: p.z as f32,
                reflectivity: p.reflectivity,
                tag: p.tag as u16,
                line: 0,
                offset_time: off_ns,
            });
        }

        if (pkt_ns + packet_span_ns - start_ns) >= acc.scan_period_ns {
            if let Some((msg, span_ms)) = acc.take() {
                let _ = pc_tx.send(WorkerPacket::Lidar(msg, span_ms, using_hw));
            }
        }
    });

    let imu_clock = clock.clone();
    let imu_tx = tx;
    let stop_imu = stop_flag.clone();
    let acc_scale = if cfg.livox.acc_in_g { ACC_G_TO_MPS2 } else { 1.0 };

    sdk.set_imu_callback(move |_handle, _dev_type, packet: Packet<'_>| {
        if stop_imu.load(Ordering::Relaxed) {
            return;
        }
        let imus = packet.imu_points();
        if imus.is_empty() {
            return;
        }
        let (_pkt_ns, base_sec, using_hw) = {
            let Ok(mut clk) = imu_clock.lock() else {
                return;
            };
            let Some(t) = clk.packet_time(&packet) else {
                return;
            };
            t
        };
        for (idx, imu) in imus.iter().enumerate() {
            let stamp = base_sec + (idx as f64) * 0.005;
            let _ = imu_tx.send(WorkerPacket::Imu(
                ImuRaw {
                    stamp,
                    acc: [
                        imu.acc_x as f64 * acc_scale,
                        imu.acc_y as f64 * acc_scale,
                        imu.acc_z as f64 * acc_scale,
                    ],
                    gyr: [imu.gyro_x as f64, imu.gyro_y as f64, imu.gyro_z as f64],
                },
                using_hw,
            ));
        }
    });

    // Live Mid-360 mode always feeds AviaMsg in nanoseconds/microseconds direct mode
    let mut lio_cfg = cfg.lio.to_lio_config();
    lio_cfg.lidar_type = LidarType::Avia;
    lio_cfg.feature_extract_enable = false;
    lio_cfg.timestamp_unit = TimeUnit::Us;

    let mut mapping = if preview_only {
        None
    } else {
        Some(LaserMapping::new(&lio_cfg))
    };

    let mut slam = make_slam_backend(&cfg);
    let mut dense_map = DynamicVoxelMap::new(cfg.lio.dense_map_voxel);
    let use_dense_map = cfg.lio.use_dense_map;
    let divergence_guard = cfg.lio.divergence_guard;
    let mut force_full_sync = false;
    let mut has_optimized_map = false;

    let t0 = Instant::now();
    let mut last_ui_push = Instant::now();
    let mut last_rate_check = Instant::now();
    let mut recent_pts: usize = 0;
    let mut points_per_sec: f32 = 0.0;
    let mut n_sensor: u64 = 0;
    let mut n_imu: u64 = 0;
    let mut n_frames: u64 = 0;
    let mut n_skipped: u64 = 0;
    let mut n_rejected: u64 = 0;
    let mut n_link_drops: u64 = 0;
    let mut n_relocs: u64 = 0;
    let mut consecutive_degraded: u32 = 0;
    let mut need_relocalize = false;
    let mut last_reloc_attempt = Instant::now() - Duration::from_secs(10);
    let mut last_packet_rx = Instant::now();
    let mut currently_link_lost = false;
    let mut last_imu_acc = [0.0; 3];
    let mut last_imu_gyr = [0.0; 3];
    let mut last_imu_stamp = f64::NEG_INFINITY;
    let mut last_lidar_stamp = f64::NEG_INFINITY;
    let mut last_scan_span_ms = 0.0f32;
    let mut using_hw_clock = false;
    let mut logged_clock_diag = false;
    // Divergence guard tracks jumps strictly in odometry frame so PGO/loop-closure
    // corrections to `odom_to_map` NEVER trigger false tracking loss!
    let mut prev_good_odom_pos: Option<[f64; 3]> = None;
    let mut prev_good_odom_quat: Option<[f64; 4]> = None;
    let mut preview_ring: Vec<PointGpu> = Vec::with_capacity(60_000);
    let mut synced_dense_len: usize = 0;
    let mut dirty_map = false;
    let mut health = if preview_only {
        TrackingHealth::Idle
    } else {
        TrackingHealth::Initializing
    };

    while !stop_flag.load(Ordering::Relaxed) {
        if cfg.livox.auto_stop_enabled
            && !preview_only
            && t0.elapsed().as_secs_f64() >= cfg.livox.auto_stop_secs
        {
            if let Ok(mut s) = shared.lock() {
                s.push_log(format!(
                    "Auto-stop timer reached ({:.1}s).",
                    cfg.livox.auto_stop_secs
                ));
            }
            break;
        }

        // Manual "Optimize Map Now" button
        if !preview_only && optimize_flag.swap(false, Ordering::SeqCst) {
            if slam.optimize_pose_graph() {
                let cleaned = push_rebuilt_slam_map(
                    &slam,
                    &cfg.dynamic_filter,
                    &mut dense_map,
                    &mut synced_dense_len,
                    &shared,
                );
                force_full_sync = false;
                has_optimized_map = true;
                if let Ok(mut s) = shared.lock() {
                    s.push_log(format!(
                        "Optimized map: {} keyframes, {} loop closures, {} ghost pts cleaned.",
                        slam.keyframes.len(),
                        slam.loop_edges.len(),
                        cleaned
                    ));
                }
            } else if let Ok(mut s) = shared.lock() {
                s.push_log(format!(
                    "Pose graph checked ({} keyframes, {} loop closures) — revisit a scanned area to form a loop.",
                    slam.keyframes.len(),
                    slam.loop_edges.len()
                ));
            }
        }

        // Manual "Clean Ghosts" button (full multi-keyframe free-space ray-carving pass!)
        if !preview_only && clean_flag.swap(false, Ordering::SeqCst) {
            if slam.keyframes.len() >= 2 {
                let mut forced_dyn = cfg.dynamic_filter.clone();
                forced_dyn.enabled = true;
                let cleaned = push_rebuilt_slam_map(
                    &slam,
                    &forced_dyn,
                    &mut dense_map,
                    &mut synced_dense_len,
                    &shared,
                );
                force_full_sync = false;
                has_optimized_map = true;
                if let Ok(mut s) = shared.lock() {
                    s.push_log(format!(
                        "Dynamic cleanup finished across {} keyframes: removed {} moving/ghost points.",
                        slam.keyframes.len(),
                        cleaned
                    ));
                }
            } else if let Ok(mut s) = shared.lock() {
                s.push_log("Need at least 2 keyframes before running multi-keyframe dynamic cleanup.");
            }
        }

        // Manual "Relocalize Now" button
        if !preview_only && reloc_flag.swap(false, Ordering::SeqCst) {
            if slam.keyframes.len() >= 3 {
                need_relocalize = true;
                health = TrackingHealth::Relocalizing;
                if let Ok(mut s) = shared.lock() {
                    s.push_log("Manual relocalization requested — matching live scan against map...");
                }
            } else if let Ok(mut s) = shared.lock() {
                s.push_log("Need at least 3 keyframes before relocalizing.");
            }
        }

        if last_rate_check.elapsed() >= Duration::from_secs(1) {
            let dt = last_rate_check.elapsed().as_secs_f32().max(0.001);
            points_per_sec = recent_pts as f32 / dt;
            recent_pts = 0;
            last_rate_check = Instant::now();

            let devs = sdk.devices();
            if !devs.is_empty() {
                if let Ok(mut s) = shared.lock() {
                    for d in devs {
                        if !s.devices.iter().any(|x| x.sn == d.sn && x.lidar_ip == d.lidar_ip) {
                            s.push_log(format!(
                                "Connected {} @ {} (SN: {})",
                                d.type_name(),
                                d.lidar_ip,
                                d.sn
                            ));
                            s.devices.push(DiscoveredDevice {
                                type_name: d.type_name().to_string(),
                                lidar_ip: d.lidar_ip,
                                sn: d.sn,
                            });
                        }
                    }
                }
            }
        }

        let first = match rx.recv_timeout(Duration::from_millis(15)) {
            Ok(p) => Some(p),
            Err(mpsc::RecvTimeoutError::Timeout) => None,
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        };

        let mut pending = Vec::with_capacity(32);
        if let Some(p) = first {
            pending.push(p);
            while let Ok(more) = rx.try_recv() {
                pending.push(more);
                if pending.len() >= 128 {
                    break;
                }
            }
        }

        if !pending.is_empty() {
            last_packet_rx = Instant::now();
            if currently_link_lost {
                currently_link_lost = false;
                if slam.cfg.enabled && slam.cfg.auto_relocalize && slam.keyframes.len() >= 3 {
                    need_relocalize = true;
                    health = TrackingHealth::Relocalizing;
                    if let Ok(mut s) = shared.lock() {
                        s.push_log("Ethernet link restored — auto-relocalizing against existing map...");
                    }
                } else if let Ok(mut s) = shared.lock() {
                    s.push_log("Ethernet link restored — resuming Mid-360 tracking.");
                }
            }
        } else if n_sensor > 0
            && !currently_link_lost
            && last_packet_rx.elapsed() > Duration::from_millis(600)
        {
            currently_link_lost = true;
            n_link_drops += 1;
            health = TrackingHealth::LinkLost;
            if let Ok(mut s) = shared.lock() {
                s.push_log(
                    "ERROR: Sensor stream stalled (>0.6s) — Ethernet link drop detected! Hold still until re-locked.",
                );
            }
        }

        let paused = pause_flag.load(Ordering::Relaxed);

        for pkt in pending {
            n_sensor += 1;
            match pkt {
                WorkerPacket::Imu(imu, hw) => {
                    using_hw_clock = hw;
                    if imu.stamp <= last_imu_stamp {
                        continue;
                    }
                    last_imu_stamp = imu.stamp;
                    n_imu += 1;
                    last_imu_acc = imu.acc;
                    last_imu_gyr = imu.gyr;
                    if let Some(m) = mapping.as_mut() {
                        m.add_imu(&imu);
                    }
                }
                WorkerPacket::Lidar(msg, span_ms, hw) => {
                    using_hw_clock = hw;
                    last_scan_span_ms = span_ms;
                    recent_pts += msg.points.len();
                    if !logged_clock_diag {
                        logged_clock_diag = true;
                        if let Ok(mut s) = shared.lock() {
                            s.push_log(format!(
                                "First scan received: {} pts, span={:.1} ms, clock={}",
                                msg.points.len(),
                                span_ms,
                                if hw { "Mid-360 HW ns (synced)" } else { "Host monotonic" }
                            ));
                        }
                    }
                    if msg.stamp <= last_lidar_stamp {
                        continue;
                    }
                    last_lidar_stamp = msg.stamp;

                    if preview_only {
                        if !paused {
                            preview_ring.clear();
                            let blind_sq = (cfg.lio.blind as f32).powi(2);
                            let max_sq = cfg.lio.det_range * cfg.lio.det_range;
                            for p in &msg.points {
                                let d2 = p.x * p.x + p.y * p.y + p.z * p.z;
                                if d2 >= blind_sq && d2 <= max_sq {
                                    preview_ring.push(PointGpu {
                                        x: p.x,
                                        y: p.y,
                                        z: p.z,
                                        intensity: p.reflectivity as f32,
                                    });
                                }
                            }
                            n_frames += 1;
                            dirty_map = true;
                        }
                    } else if let Some(m) = mapping.as_mut() {
                        m.add_lidar_avia(&msg);
                    }
                }
            }

            if let Some(m) = mapping.as_mut() {
                while m.has_data() {
                    if let Some(res) = m.run_once() {
                        n_frames += 1;
                        slam.set_world_gravity(m.gravity_vec());

                        // Attempt Global Relocalization if requested or triggered by link loss / degradation
                        if need_relocalize
                            && slam.cfg.enabled
                            && slam.keyframes.len() >= 3
                            && last_reloc_attempt.elapsed() >= Duration::from_millis(400)
                        {
                            last_reloc_attempt = Instant::now();
                            let imu_pts = m.last_undistorted_imu_points();
                            if let Some((reloc_iso, matched_kf, rmse, fit)) =
                                slam.relocalize_scan(&imu_pts, last_imu_acc)
                            {
                                let submap = slam.build_world_submap_around(
                                    &reloc_iso.translation.vector,
                                    25.0,
                                    cfg.lio.filter_size_map,
                                );
                                m.relocalize_pose(
                                    reloc_iso.translation.vector,
                                    reloc_iso.rotation,
                                    Some(submap),
                                );
                                // Immediately record the relocalized keyframe at the exact matched pose & scan
                                slam.add_relocalized_keyframe(
                                    res.time,
                                    reloc_iso,
                                    matched_kf,
                                    rmse,
                                    &imu_pts,
                                );
                                let (rp, rq) = pos_quat_from_iso(&reloc_iso);
                                prev_good_odom_pos = Some(rp);
                                prev_good_odom_quat = Some(rq);
                                consecutive_degraded = 0;
                                need_relocalize = false;
                                n_relocs += 1;
                                health = TrackingHealth::Good;
                                if let Ok(mut s) = shared.lock() {
                                    // Break rendered trajectory line cleanly at the relocalization jump
                                    if !s.trajectory.is_empty() {
                                        s.trajectory.push([f32::NAN, f32::NAN, f32::NAN]);
                                    }
                                    s.trajectory.push([rp[0] as f32, rp[1] as f32, rp[2] as f32]);
                                    s.push_log(format!(
                                        "Relocalized! Anchored to KF #{matched_kf} (RMSE {:.1} cm, {:.0}% inliers) — resuming high-res mapping.",
                                        rmse * 100.0,
                                        fit * 100.0
                                    ));
                                }
                                continue;
                            }
                        }

                        // Compute odometry-frame pose & check divergence strictly in odom frame
                        let odom_pos = [res.pos[0], res.pos[1], res.pos[2]];
                        let odom_quat = res.quat;
                        let odom_iso = iso_from_pos_quat(odom_pos, odom_quat);
                        let speed =
                            (res.vel[0].powi(2) + res.vel[1].powi(2) + res.vel[2].powi(2)).sqrt();

                        let mut frame_ok =
                            res.effct_feat_num >= 40 && res.res_mean < 0.11 && speed < 5.0;
                        if let (Some(pp), Some(pq)) = (prev_good_odom_pos, prev_good_odom_quat) {
                            let dp = ((odom_pos[0] - pp[0]).powi(2)
                                + (odom_pos[1] - pp[1]).powi(2)
                                + (odom_pos[2] - pp[2]).powi(2))
                            .sqrt();
                            let dot = (odom_quat[0] * pq[0]
                                + odom_quat[1] * pq[1]
                                + odom_quat[2] * pq[2]
                                + odom_quat[3] * pq[3])
                                .abs()
                                .clamp(0.0, 1.0);
                            let dtheta_deg = 2.0 * dot.acos().to_degrees();
                            if dp > 0.65 || dtheta_deg > 42.0 {
                                frame_ok = false;
                            }
                        }

                        if n_frames <= 3 {
                            health = TrackingHealth::Initializing;
                        } else if need_relocalize {
                            health = TrackingHealth::Relocalizing;
                            n_rejected += 1;
                        } else if frame_ok {
                            health = TrackingHealth::Good;
                            consecutive_degraded = 0;
                            prev_good_odom_pos = Some(odom_pos);
                            prev_good_odom_quat = Some(odom_quat);
                        } else {
                            health = TrackingHealth::Degraded;
                            n_rejected += 1;
                            consecutive_degraded += 1;
                            if consecutive_degraded >= 6
                                && slam.cfg.enabled
                                && slam.cfg.auto_relocalize
                                && slam.keyframes.len() >= 3
                            {
                                need_relocalize = true;
                                health = TrackingHealth::Relocalizing;
                                if let Ok(mut s) = shared.lock() {
                                    s.push_log(
                                        "Tracking lost for 6 frames — starting automatic global relocalization...",
                                    );
                                }
                            }
                        }

                        // Keyframe & Loop Closure PGO auto-correction (points consistently in IMU frame!)
                        let mut map_rebuilt_this_frame = false;
                        if !paused && slam.cfg.enabled && frame_ok && !need_relocalize {
                            let imu_pts = m.last_undistorted_imu_points();
                            if slam.should_add_keyframe(&odom_iso, res.time) {
                                if let Some(loop_msg) = slam.add_keyframe(res.time, odom_iso, &imu_pts) {
                                    push_rebuilt_slam_map(
                                        &slam,
                                        &cfg.dynamic_filter,
                                        &mut dense_map,
                                        &mut synced_dense_len,
                                        &shared,
                                    );
                                    force_full_sync = false;
                                    has_optimized_map = true;
                                    map_rebuilt_this_frame = true;
                                    if let Ok(mut s) = shared.lock() {
                                        s.push_log(loop_msg);
                                    }
                                }
                            } else {
                                // Fold every 10 Hz scan into the active keyframe so PGO rebuilds
                                // preserve 100% of the dense non-repetitive Mid-360 resolution!
                                slam.accumulate_scan_into_active_keyframe(&odom_iso, &imu_pts);
                            }
                        }

                        // Compute map-frame pose AFTER potential PGO update so telemetry & trajectory match
                        let map_iso = slam.odom_to_map * odom_iso;
                        let (pos_arr, quat_arr) = pos_quat_from_iso(&map_iso);

                        // Live incremental dense map update + real-time free-space ray-carving
                        if !map_rebuilt_this_frame
                            && !paused
                            && !need_relocalize
                            && (use_dense_map || has_optimized_map)
                            && (!divergence_guard || frame_ok || n_frames <= 5)
                        {
                            let world_scan = m.last_undistorted_world_points();
                            let origin = [pos_arr[0] as f32, pos_arr[1] as f32, pos_arr[2] as f32];
                            let (added, removed) = dense_map.integrate_scan(
                                &world_scan,
                                &slam.odom_to_map,
                                origin,
                                &cfg.dynamic_filter,
                            );
                            if added > 0 || removed > 0 {
                                dirty_map = true;
                            }
                            if removed > 0 {
                                force_full_sync = true;
                            }
                        } else if !use_dense_map && !has_optimized_map {
                            dirty_map = true;
                        }

                        if let Ok(mut s) = shared.lock() {
                            let pose = PoseSample {
                                time: res.time,
                                pos: pos_arr,
                                quat: quat_arr,
                                vel: [res.vel[0], res.vel[1], res.vel[2]],
                                bg: [res.bg[0], res.bg[1], res.bg[2]],
                                ba: [res.ba[0], res.ba[1], res.ba[2]],
                                effct_feat_num: res.effct_feat_num,
                                res_mean: res.res_mean,
                            };
                            if !map_rebuilt_this_frame && (frame_ok || n_frames <= 5) {
                                s.trajectory.push([
                                    pos_arr[0] as f32,
                                    pos_arr[1] as f32,
                                    pos_arr[2] as f32,
                                ]);
                            }
                            s.telemetry.pos = pose.pos;
                            s.telemetry.quat = pose.quat;
                            s.telemetry.vel = pose.vel;
                            s.telemetry.bg = pose.bg;
                            s.telemetry.ba = pose.ba;
                            s.telemetry.ikdtree_points = res.map_points;
                            s.telemetry.effct_feat_num = pose.effct_feat_num;
                            s.telemetry.res_mean = pose.res_mean;
                            s.telemetry.keyframes = slam.keyframes.len();
                            s.telemetry.loop_closures = slam.loop_edges.len();
                            s.telemetry.optimizations = slam.optimization_count;
                            s.telemetry.relocalizations = n_relocs;
                            s.poses.push(pose);
                        }
                    } else {
                        if !m.is_waiting_for_imu() {
                            n_skipped += 1;
                        }
                        break;
                    }
                }
            }
        }

        if last_ui_push.elapsed() >= Duration::from_millis(160) {
            last_ui_push = Instant::now();
            if dirty_map {
                if preview_only {
                    let (zmin, zmax) = compute_z_bounds(&preview_ring);
                    if let Ok(mut s) = shared.lock() {
                        s.telemetry.map_points = preview_ring.len();
                        s.telemetry.z_min = zmin;
                        s.telemetry.z_max = zmax;
                        s.points = preview_ring.clone();
                        s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
                        s.version = s.version.wrapping_add(1);
                    }
                } else if use_dense_map || has_optimized_map {
                    if force_full_sync || dense_map.points.len() < synced_dense_len {
                        let (zmin, zmax) = dense_map.z_bounds();
                        if let Ok(mut s) = shared.lock() {
                            s.points = dense_map.points.clone();
                            s.telemetry.map_points = s.points.len();
                            s.telemetry.z_min = zmin;
                            s.telemetry.z_max = zmax;
                            s.telemetry.cleaned_points = dense_map.total_cleaned();
                            s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
                            s.version = s.version.wrapping_add(1);
                        }
                        synced_dense_len = dense_map.points.len();
                        force_full_sync = false;
                    } else if dense_map.points.len() > synced_dense_len {
                        let new_slice = &dense_map.points[synced_dense_len..];
                        let (zmin, zmax) = dense_map.z_bounds();
                        if let Ok(mut s) = shared.lock() {
                            s.points.extend_from_slice(new_slice);
                            s.telemetry.map_points = s.points.len();
                            s.telemetry.z_min = zmin;
                            s.telemetry.z_max = zmax;
                            s.telemetry.cleaned_points = dense_map.total_cleaned();
                            s.version = s.version.wrapping_add(1);
                        }
                        synced_dense_len = dense_map.points.len();
                    }
                } else if let Some(m) = mapping.as_mut() {
                    m.ikdtree.flatten_to_storage();
                    let pts: Vec<PointGpu> = m
                        .ikdtree
                        .pcl_storage
                        .iter()
                        .map(|p| PointGpu {
                            x: p.x,
                            y: p.y,
                            z: p.z,
                            intensity: p.intensity,
                        })
                        .collect();
                    let (zmin, zmax) = compute_z_bounds(&pts);
                    if let Ok(mut s) = shared.lock() {
                        s.telemetry.map_points = pts.len();
                        s.telemetry.z_min = zmin;
                        s.telemetry.z_max = zmax;
                        s.points = pts;
                        s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
                        s.version = s.version.wrapping_add(1);
                    }
                }
                dirty_map = false;
            }

            if let Ok(mut s) = shared.lock() {
                s.telemetry.elapsed_secs = t0.elapsed().as_secs_f64();
                s.telemetry.sensor_samples = n_sensor;
                s.telemetry.imu_samples = n_imu;
                s.telemetry.lidar_frames = n_frames;
                s.telemetry.skipped_frames = n_skipped;
                s.telemetry.rejected_frames = n_rejected;
                s.telemetry.link_drops = n_link_drops;
                s.telemetry.keyframes = slam.keyframes.len();
                s.telemetry.loop_closures = slam.loop_edges.len();
                s.telemetry.optimizations = slam.optimization_count;
                s.telemetry.relocalizations = n_relocs;
                s.telemetry.cleaned_points = dense_map.total_cleaned();
                s.telemetry.last_imu_acc = last_imu_acc;
                s.telemetry.last_imu_gyr = last_imu_gyr;
                s.telemetry.points_per_sec = points_per_sec;
                s.telemetry.last_scan_span_ms = last_scan_span_ms;
                s.telemetry.using_hw_clock = using_hw_clock;
                s.telemetry.health = health;
            }
        }
    }

    // Final PGO + multi-keyframe dynamic cleanup rebuild, then optional auto-save
    if let Some(m) = mapping.as_mut() {
        if slam.cfg.enabled && !slam.loop_edges.is_empty() {
            slam.optimize_pose_graph();
            push_rebuilt_slam_map(
                &slam,
                &cfg.dynamic_filter,
                &mut dense_map,
                &mut synced_dense_len,
                &shared,
            );
            has_optimized_map = true;
        }
        let final_pts: Vec<PointGpu> =
            if (use_dense_map || has_optimized_map) && !dense_map.points.is_empty() {
                dense_map.points.clone()
            } else {
                m.ikdtree.flatten_to_storage();
                m.ikdtree
                    .pcl_storage
                    .iter()
                    .map(|p| PointGpu {
                        x: p.x,
                        y: p.y,
                        z: p.z,
                        intensity: p.intensity,
                    })
                    .collect()
            };
        let (zmin, zmax) = compute_z_bounds(&final_pts);
        let poses_copy = if let Ok(mut s) = shared.lock() {
            s.telemetry.map_points = final_pts.len();
            s.telemetry.z_min = zmin;
            s.telemetry.z_max = zmax;
            s.points = final_pts.clone();
            s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
            s.version = s.version.wrapping_add(1);
            s.poses.clone()
        } else {
            Vec::new()
        };

        let exp = live_export
            .lock()
            .map(|g| g.clone())
            .unwrap_or_else(|_| LiveExportSettings::from_cfg(&cfg.export, &cfg.view));
        if exp.export.auto_save_on_stop && !final_pts.is_empty() {
            auto_save_session(&exp, &final_pts, &poses_copy, &shared);
        }
    }

    drop(sdk);

    if let Ok(mut s) = shared.lock() {
        s.mode = SessionMode::Idle;
        s.telemetry.health = TrackingHealth::Idle;
        s.push_log(format!(
            "Livox-SDK2 disconnected cleanly (frames: {n_frames}, KF: {}, loops: {}, relocs: {n_relocs}, rejected: {n_rejected}).",
            slam.keyframes.len(),
            slam.loop_edges.len()
        ));
    }
}

fn run_sim_worker(
    cfg: AppConfig,
    shared: Arc<Mutex<SharedMapData>>,
    live_export: Arc<Mutex<LiveExportSettings>>,
    stop_flag: Arc<AtomicBool>,
    pause_flag: Arc<AtomicBool>,
    optimize_flag: Arc<AtomicBool>,
) {
    let sim_params = SimParams {
        imu_hz: 200.0,
        lidar_hz: 10.0,
        duration: cfg.sim.duration.clamp(5.0, 300.0),
        radius: cfg.sim.radius.clamp(1.0, 50.0),
        omega: cfg.sim.omega.clamp(0.05, 2.0),
        height: cfg.sim.height.clamp(0.2, 10.0),
        points_per_scan: cfg.sim.points_per_scan.clamp(300, 10000),
        ..Default::default()
    };
    let mut source = SimSource::new(&sim_params);

    let mut lio_cfg = cfg.lio.to_lio_config();
    lio_cfg.lidar_type = LidarType::Velo16;
    lio_cfg.timestamp_unit = TimeUnit::Ms;
    lio_cfg.n_scans = 16;
    lio_cfg.feature_extract_enable = false;
    lio_cfg.extrinsic_t = [0.0, 0.0, 0.0];
    lio_cfg.extrinsic_r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

    let mut mapping = LaserMapping::new(&lio_cfg);
    let mut slam = make_slam_backend(&cfg);
    let mut dense_map = DynamicVoxelMap::new(cfg.lio.dense_map_voxel);
    let use_dense_map = cfg.lio.use_dense_map;
    let mut synced_dense_len = 0usize;
    let mut force_full_sync = false;
    let mut has_optimized_map = false;

    let t0 = Instant::now();
    let mut n_sensor = 0u64;
    let mut n_imu = 0u64;
    let mut n_frames = 0u64;
    let mut n_skipped = 0u64;
    let mut last_imu_acc = [0.0; 3];
    let mut last_imu_gyr = [0.0; 3];
    let mut last_ui_push = Instant::now();

    while !stop_flag.load(Ordering::Relaxed) {
        if optimize_flag.swap(false, Ordering::SeqCst) && slam.optimize_pose_graph() {
            push_rebuilt_slam_map(
                &slam,
                &cfg.dynamic_filter,
                &mut dense_map,
                &mut synced_dense_len,
                &shared,
            );
            force_full_sync = false;
            has_optimized_map = true;
        }
        if pause_flag.load(Ordering::Relaxed) {
            std::thread::sleep(Duration::from_millis(30));
            continue;
        }
        let Some(data) = source.next() else {
            break;
        };
        n_sensor += 1;
        let mut got_lidar = false;
        match data {
            SensorData::Imu(imu) => {
                n_imu += 1;
                last_imu_acc = imu.acc;
                last_imu_gyr = imu.gyr;
                mapping.add_imu(&imu);
            }
            SensorData::LidarAvia(msg) => {
                got_lidar = true;
                mapping.add_lidar_avia(&msg);
            }
            SensorData::LidarStandard(msg) => {
                got_lidar = true;
                mapping.add_lidar_standard(&msg);
            }
        }

        if mapping.has_data() {
            if let Some(res) = mapping.run_once() {
                n_frames += 1;
                slam.set_world_gravity(mapping.gravity_vec());
                let odom_iso = iso_from_pos_quat([res.pos[0], res.pos[1], res.pos[2]], res.quat);
                let mut rebuilt = false;
                if slam.cfg.enabled {
                    let imu_pts = mapping.last_undistorted_imu_points();
                    if slam.should_add_keyframe(&odom_iso, res.time) {
                        if let Some(msg) = slam.add_keyframe(res.time, odom_iso, &imu_pts) {
                            push_rebuilt_slam_map(
                                &slam,
                                &cfg.dynamic_filter,
                                &mut dense_map,
                                &mut synced_dense_len,
                                &shared,
                            );
                            force_full_sync = false;
                            has_optimized_map = true;
                            rebuilt = true;
                            if let Ok(mut s) = shared.lock() {
                                s.push_log(msg);
                            }
                        }
                    } else {
                        slam.accumulate_scan_into_active_keyframe(&odom_iso, &imu_pts);
                    }
                }
                let map_iso = slam.odom_to_map * odom_iso;
                let (pos_arr, quat_arr) = pos_quat_from_iso(&map_iso);
                if !rebuilt && (use_dense_map || has_optimized_map) {
                    let world_scan = mapping.last_undistorted_world_points();
                    let origin = [pos_arr[0] as f32, pos_arr[1] as f32, pos_arr[2] as f32];
                    let (_, removed) = dense_map.integrate_scan(
                        &world_scan,
                        &slam.odom_to_map,
                        origin,
                        &cfg.dynamic_filter,
                    );
                    if removed > 0 {
                        force_full_sync = true;
                    }
                }
                if let Ok(mut s) = shared.lock() {
                    let pose = PoseSample {
                        time: res.time,
                        pos: pos_arr,
                        quat: quat_arr,
                        vel: [res.vel[0], res.vel[1], res.vel[2]],
                        bg: [res.bg[0], res.bg[1], res.bg[2]],
                        ba: [res.ba[0], res.ba[1], res.ba[2]],
                        effct_feat_num: res.effct_feat_num,
                        res_mean: res.res_mean,
                    };
                    if !rebuilt {
                        s.trajectory.push([
                            pos_arr[0] as f32,
                            pos_arr[1] as f32,
                            pos_arr[2] as f32,
                        ]);
                    }
                    s.telemetry.pos = pose.pos;
                    s.telemetry.quat = pose.quat;
                    s.telemetry.vel = pose.vel;
                    s.telemetry.bg = pose.bg;
                    s.telemetry.ba = pose.ba;
                    s.telemetry.ikdtree_points = res.map_points;
                    s.telemetry.effct_feat_num = pose.effct_feat_num;
                    s.telemetry.res_mean = pose.res_mean;
                    s.telemetry.keyframes = slam.keyframes.len();
                    s.telemetry.loop_closures = slam.loop_edges.len();
                    s.telemetry.optimizations = slam.optimization_count;
                    s.telemetry.health = if n_frames <= 3 {
                        TrackingHealth::Initializing
                    } else {
                        TrackingHealth::Good
                    };
                    s.poses.push(pose);
                }
            } else if !mapping.is_waiting_for_imu() {
                n_skipped += 1;
            }
        }

        if got_lidar && cfg.sim.realtime_pacing {
            std::thread::sleep(Duration::from_millis(25));
        }

        if last_ui_push.elapsed() >= Duration::from_millis(80) {
            last_ui_push = Instant::now();
            if use_dense_map || has_optimized_map {
                if force_full_sync || dense_map.points.len() < synced_dense_len {
                    let (zmin, zmax) = dense_map.z_bounds();
                    if let Ok(mut s) = shared.lock() {
                        s.points = dense_map.points.clone();
                        s.telemetry.map_points = s.points.len();
                        s.telemetry.z_min = zmin;
                        s.telemetry.z_max = zmax;
                        s.telemetry.cleaned_points = dense_map.total_cleaned();
                        s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
                        s.version = s.version.wrapping_add(1);
                    }
                    synced_dense_len = dense_map.points.len();
                    force_full_sync = false;
                } else if dense_map.points.len() > synced_dense_len {
                    let new_slice = &dense_map.points[synced_dense_len..];
                    let (zmin, zmax) = dense_map.z_bounds();
                    if let Ok(mut s) = shared.lock() {
                        s.points.extend_from_slice(new_slice);
                        s.telemetry.map_points = s.points.len();
                        s.telemetry.z_min = zmin;
                        s.telemetry.z_max = zmax;
                        s.telemetry.cleaned_points = dense_map.total_cleaned();
                        s.version = s.version.wrapping_add(1);
                    }
                    synced_dense_len = dense_map.points.len();
                }
            } else {
                mapping.ikdtree.flatten_to_storage();
                let pts: Vec<PointGpu> = mapping
                    .ikdtree
                    .pcl_storage
                    .iter()
                    .map(|p| PointGpu {
                        x: p.x,
                        y: p.y,
                        z: p.z,
                        intensity: p.intensity,
                    })
                    .collect();
                let (zmin, zmax) = compute_z_bounds(&pts);
                if let Ok(mut s) = shared.lock() {
                    s.telemetry.map_points = pts.len();
                    s.telemetry.z_min = zmin;
                    s.telemetry.z_max = zmax;
                    s.points = pts;
                    s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
                    s.version = s.version.wrapping_add(1);
                }
            }
            if let Ok(mut s) = shared.lock() {
                s.telemetry.elapsed_secs = t0.elapsed().as_secs_f64();
                s.telemetry.sensor_samples = n_sensor;
                s.telemetry.imu_samples = n_imu;
                s.telemetry.lidar_frames = n_frames;
                s.telemetry.skipped_frames = n_skipped;
                s.telemetry.last_imu_acc = last_imu_acc;
                s.telemetry.last_imu_gyr = last_imu_gyr;
                s.telemetry.last_scan_span_ms = 100.0;
                s.telemetry.points_per_sec = (cfg.sim.points_per_scan as f32) * 10.0;
            }
        }
    }

    if slam.cfg.enabled && !slam.loop_edges.is_empty() {
        slam.optimize_pose_graph();
        push_rebuilt_slam_map(
            &slam,
            &cfg.dynamic_filter,
            &mut dense_map,
            &mut synced_dense_len,
            &shared,
        );
        has_optimized_map = true;
    }

    let final_pts: Vec<PointGpu> =
        if (use_dense_map || has_optimized_map) && !dense_map.points.is_empty() {
            dense_map.points.clone()
        } else {
            mapping.ikdtree.flatten_to_storage();
            mapping
                .ikdtree
                .pcl_storage
                .iter()
                .map(|p| PointGpu {
                    x: p.x,
                    y: p.y,
                    z: p.z,
                    intensity: p.intensity,
                })
                .collect()
        };
    let (zmin, zmax) = compute_z_bounds(&final_pts);
    let poses_copy = if let Ok(mut s) = shared.lock() {
        s.telemetry.elapsed_secs = t0.elapsed().as_secs_f64();
        s.telemetry.sensor_samples = n_sensor;
        s.telemetry.imu_samples = n_imu;
        s.telemetry.lidar_frames = n_frames;
        s.telemetry.skipped_frames = n_skipped;
        s.telemetry.map_points = final_pts.len();
        s.telemetry.z_min = zmin;
        s.telemetry.z_max = zmax;
        s.points = final_pts.clone();
        s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
        s.version = s.version.wrapping_add(1);
        s.poses.clone()
    } else {
        Vec::new()
    };

    let exp = live_export
        .lock()
        .map(|g| g.clone())
        .unwrap_or_else(|_| LiveExportSettings::from_cfg(&cfg.export, &cfg.view));
    if exp.export.auto_save_on_stop && !final_pts.is_empty() {
        auto_save_session(&exp, &final_pts, &poses_copy, &shared);
    }

    if let Ok(mut s) = shared.lock() {
        s.mode = SessionMode::Idle;
        s.telemetry.health = TrackingHealth::Idle;
        s.push_log(format!(
            "Simulation finished ({n_frames} frames, {} map points, {} loops).",
            final_pts.len(),
            slam.loop_edges.len()
        ));
    }
}

pub fn auto_save_session(
    exp: &LiveExportSettings,
    points: &[PointGpu],
    poses: &[PoseSample],
    shared: &Arc<Mutex<SharedMapData>>,
) {
    let ts = chrono::Local::now().format("%Y-%m-%d_%H-%M-%S");
    let dir = PathBuf::from(&exp.export.output_dir).join(format!("map_{ts}"));
    let map_path = dir.join(format!("map.{}", exp.export.format.extension()));
    let z_clip = if exp.export.apply_z_clip_on_export && exp.z_clip_enabled {
        Some((exp.z_clip_min, exp.z_clip_max))
    } else {
        None
    };

    match export_map(&map_path, points, exp.export.format, z_clip) {
        Ok(n) => {
            let mut msg = format!("Saved {n} points -> {}", map_path.display());
            if exp.export.save_trajectory && !poses.is_empty() {
                let traj_path = dir.join("pos_log.txt");
                if let Ok(np) = export_trajectory(&traj_path, poses) {
                    msg.push_str(&format!(" (+ {np} poses in pos_log.txt)"));
                }
            }
            if let Ok(mut s) = shared.lock() {
                s.last_saved_info = Some(map_path.to_string_lossy().to_string());
                s.push_log(msg);
            }
        }
        Err(e) => {
            if let Ok(mut s) = shared.lock() {
                s.push_log(format!("ERROR saving map: {e}"));
            }
        }
    }
}

fn compute_z_bounds(pts: &[PointGpu]) -> (f32, f32) {
    if pts.is_empty() {
        return (-1.0, 3.0);
    }
    let mut zmin = f32::INFINITY;
    let mut zmax = f32::NEG_INFINITY;
    for p in pts {
        if p.z.is_finite() {
            zmin = zmin.min(p.z);
            zmax = zmax.max(p.z);
        }
    }
    if !zmin.is_finite() || !zmax.is_finite() {
        return (-1.0, 3.0);
    }
    if (zmax - zmin).abs() < 0.05 {
        return (zmin - 0.5, zmin + 1.5);
    }
    (zmin, zmax)
}

/// 5-second live end-to-end hardware diagnostic running the real `run_livox_worker`
/// against the connected Mid-360 and printing live telemetry & logs.
pub fn run_live_diag(cfg: AppConfig) {
    let mut cfg = cfg;
    cfg.export.auto_save_on_stop = false;
    let mut engine = MappingEngine::new();
    engine.start_live_mapping(cfg);
    for sec in 1..=5 {
        std::thread::sleep(Duration::from_secs(1));
        let s = engine.shared.lock().unwrap();
        let t = &s.telemetry;
        println!(
            "[t={sec}s] health={:?} frames={} imu={} kf={} loops={} reloc={} map_pts={} feats={} res={:.2}cm scan={:.1}ms hw={} pos=({:+.3},{:+.3},{:+.3}) rej={}",
            t.health,
            t.lidar_frames,
            t.imu_samples,
            t.keyframes,
            t.loop_closures,
            t.relocalizations,
            t.map_points,
            t.effct_feat_num,
            t.res_mean * 100.0,
            t.last_scan_span_ms,
            t.using_hw_clock,
            t.pos[0],
            t.pos[1],
            t.pos[2],
            t.rejected_frames,
        );
    }
    engine.stop();
    let s = engine.shared.lock().unwrap();
    for line in &s.logs {
        println!("LOG: {line}");
    }
}
