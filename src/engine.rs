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
use nalgebra::Vector3;

use crate::config::{
    AppConfig, DynamicFilterConfig, ExportConfig, InputSource, MapFormat, RunMode, ViewConfig,
};
use crate::dynamic_filter::DynamicVoxelMap;
use crate::io::{export_map, export_trajectory, PointGpu, PoseSample};
use crate::ros2_bridge::{
    wall_ros_time_sec, ControlCommand, Ros2Handle, Ros2OutMsg, Ros2SensorPacket,
};
use crate::slam_backend::{
    iso_from_pos_quat, pos_quat_from_iso, SlamBackend, SlamBackendConfig,
};

const ACC_G_TO_MPS2: f64 = 9.80665;
const CLOCK_BASE_OFFSET_NS: i128 = 10_000_000_000;

#[derive(Clone, Debug)]
pub struct LiveExportSettings {
    pub output_dir: PathBuf,
    pub export: ExportConfig,
    pub z_clip_min: f32,
    pub z_clip_max: f32,
}

impl LiveExportSettings {
    pub fn from_app(cfg: &AppConfig) -> Self {
        let zmin = cfg.env.view.z_clip_min.min(cfg.env.view.z_clip_max);
        let zmax = cfg.env.view.z_clip_max.max(cfg.env.view.z_clip_min);
        Self {
            output_dir: cfg.output_dir_path(),
            export: cfg.env.export.clone(),
            z_clip_min: zmin,
            z_clip_max: zmax,
        }
    }

    #[allow(dead_code)]
    pub fn from_parts(output_dir: PathBuf, export: &ExportConfig, view: &ViewConfig) -> Self {
        Self {
            output_dir,
            export: export.clone(),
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
    /// Push a log entry into the in-memory ring buffer AND emit it via `tracing`
    /// so every single event lands in BOTH the terminal and `logs/livox_mapping_*.log`.
    pub fn push_log(&mut self, msg: impl Into<String>) {
        let text = msg.into();
        if text.starts_with("ERROR") {
            tracing::error!("{text}");
        } else if text.starts_with("WARN")
            || text.starts_with("Tracking lost")
            || text.contains("Link lost")
            || text.contains("stalled")
        {
            tracing::warn!("{text}");
        } else {
            tracing::info!("{text}");
        }
        let ts = chrono::Local::now().format("%H:%M:%S");
        if self.logs.len() >= 200 {
            self.logs.pop_front();
        }
        self.logs.push_back(format!("[{ts}] {text}"));
    }
}

pub struct MappingEngine {
    pub shared: Arc<Mutex<SharedMapData>>,
    live_export: Arc<Mutex<LiveExportSettings>>,
    ros2: Ros2Handle,
    stop_flag: Arc<AtomicBool>,
    pause_flag: Arc<AtomicBool>,
    optimize_now_flag: Arc<AtomicBool>,
    relocalize_now_flag: Arc<AtomicBool>,
    clean_now_flag: Arc<AtomicBool>,
    worker: Option<JoinHandle<()>>,
}

impl MappingEngine {
    pub fn new(ros2: Ros2Handle) -> Self {
        let (maj, min, pat) = livox_sdk2::sdk_version();
        let mut init = SharedMapData::default();
        init.push_log(format!(
            "Livox_Mapping initialized (Livox-SDK2 v{maj}.{min}.{pat}, FAST-LIO2 + PGO + Reloc + Ray-Carving, ROS2={}).",
            ros2.is_enabled()
        ));
        Self {
            shared: Arc::new(Mutex::new(init)),
            live_export: Arc::new(Mutex::new(LiveExportSettings::from_app(&AppConfig::default()))),
            ros2,
            stop_flag: Arc::new(AtomicBool::new(false)),
            pause_flag: Arc::new(AtomicBool::new(false)),
            optimize_now_flag: Arc::new(AtomicBool::new(false)),
            relocalize_now_flag: Arc::new(AtomicBool::new(false)),
            clean_now_flag: Arc::new(AtomicBool::new(false)),
            worker: None,
        }
    }

    pub fn update_live_export(&self, cfg: &AppConfig) {
        if let Ok(mut g) = self.live_export.lock() {
            *g = LiveExportSettings::from_app(cfg);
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

    #[allow(dead_code)]
    pub fn is_stopping(&self) -> bool {
        self.worker.is_some() && self.stop_flag.load(Ordering::Relaxed)
    }

    #[allow(dead_code)]
    pub fn is_paused(&self) -> bool {
        self.pause_flag.load(Ordering::Relaxed)
    }

    pub fn set_paused(&self, paused: bool) {
        let prev = self.pause_flag.swap(paused, Ordering::SeqCst);
        if prev != paused {
            if let Ok(mut s) = self.shared.lock() {
                s.push_log(if paused {
                    "Paused map accumulation (tracking continues in background)."
                } else {
                    "Resumed map accumulation."
                });
            }
        }
    }

    #[allow(dead_code)]
    pub fn toggle_pause(&self) {
        let cur = self.pause_flag.load(Ordering::SeqCst);
        self.set_paused(!cur);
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

    #[allow(dead_code)]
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

    pub fn stop(&mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);
        self.optimize_now_flag.store(false, Ordering::SeqCst);
        self.relocalize_now_flag.store(false, Ordering::SeqCst);
        self.clean_now_flag.store(false, Ordering::SeqCst);
        self.ros2.set_sensor_sink(None);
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
            s.telemetry.bg = [0.0; 3];
            s.telemetry.ba = [0.0; 3];
            s.telemetry.effct_feat_num = 0;
            s.telemetry.res_mean = 0.0;
            s.telemetry.points_per_sec = 0.0;
            s.telemetry.last_scan_span_ms = 0.0;
            s.telemetry.z_min = -1.0;
            s.telemetry.z_max = 3.0;
            s.telemetry.health = TrackingHealth::Idle;
            s.last_saved_info = None;
            s.full_sync_epoch = s.full_sync_epoch.wrapping_add(1);
            s.version = s.version.wrapping_add(1);
            s.push_log("Cleared map, keyframes, and trajectory.");
        }
        if self.ros2.is_enabled() {
            self.ros2.send(Ros2OutMsg::ClearVisuals);
        }
    }

    #[allow(dead_code)]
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

    pub fn start_configured_mode(&mut self, cfg: AppConfig) {
        match cfg.env.runtime.mode {
            RunMode::Mapping => self.start_live_mapping(cfg),
            RunMode::Preview => self.start_live_preview(cfg),
            RunMode::Sim => self.start_sim_demo(cfg),
        }
    }

    pub fn start_live_mapping(&mut self, cfg: AppConfig) {
        self.stop();
        self.clear_map();
        self.update_live_export(&cfg);
        self.ros2.sync_runtime_config(&cfg);
        self.ros2.send(Ros2OutMsg::StaticExtrinsic {
            extrinsic_t: cfg.profile.lio.extrinsic_t,
            extrinsic_r: cfg.profile.lio.extrinsic_r,
        });
        self.stop_flag.store(false, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);
        self.optimize_now_flag.store(false, Ordering::SeqCst);
        self.relocalize_now_flag.store(false, Ordering::SeqCst);
        self.clean_now_flag.store(false, Ordering::SeqCst);

        let shared = self.shared.clone();
        let live_export = self.live_export.clone();
        let ros2 = self.ros2.clone();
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
                "Starting mapping [profile='{}' ({}), input={}, tracking={:.2}m, dense={:.2}m, loop={}, reloc={}, dyn_clean={}]...",
                cfg.env.profile,
                cfg.profile.name,
                cfg.env.runtime.input_source.as_str(),
                cfg.profile.lio.filter_size_map,
                cfg.profile.lio.dense_map_voxel,
                cfg.profile.slam.enabled && cfg.profile.slam.loop_closure_enabled,
                cfg.profile.slam.enabled && cfg.profile.slam.auto_relocalize,
                cfg.profile.dynamic_filter.enabled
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
                    ros2,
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
        self.update_live_export(&cfg);
        self.ros2.sync_runtime_config(&cfg);
        self.ros2.send(Ros2OutMsg::StaticExtrinsic {
            extrinsic_t: cfg.profile.lio.extrinsic_t,
            extrinsic_r: cfg.profile.lio.extrinsic_r,
        });
        self.stop_flag.store(false, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);

        let shared = self.shared.clone();
        let live_export = self.live_export.clone();
        let ros2 = self.ros2.clone();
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
                "Starting Live Preview (input={}, host_ip={})...",
                cfg.env.runtime.input_source.as_str(),
                cfg.env.network.host_ip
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
                    ros2,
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
        self.update_live_export(&cfg);
        self.ros2.sync_runtime_config(&cfg);
        self.ros2.send(Ros2OutMsg::StaticExtrinsic {
            extrinsic_t: [0.0, 0.0, 0.0],
            extrinsic_r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        });
        self.stop_flag.store(false, Ordering::SeqCst);
        self.pause_flag.store(false, Ordering::SeqCst);
        self.optimize_now_flag.store(false, Ordering::SeqCst);

        let shared = self.shared.clone();
        let live_export = self.live_export.clone();
        let ros2 = self.ros2.clone();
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
                "Starting FAST-LIO Simulation Demo ({:.0}s, profile='{}', loop_closure={})...",
                cfg.env.sim.duration,
                cfg.env.profile,
                cfg.profile.slam.enabled && cfg.profile.slam.loop_closure_enabled
            ));
        }

        let handle = std::thread::Builder::new()
            .name("fast-lio-sim-worker".to_string())
            .spawn(move || {
                run_sim_worker(
                    cfg,
                    shared,
                    live_export,
                    ros2,
                    stop_flag,
                    pause_flag,
                    optimize_flag,
                );
            })
            .expect("spawn sim worker");
        self.worker = Some(handle);
    }

    /// Save the current in-memory point cloud & trajectory on demand (e.g. from ROS 2 `~/cmd/save_map`).
    pub fn save_current_map(
        &self,
        cfg: &AppConfig,
        custom_target: &str,
    ) -> Result<String, String> {
        let (pts, poses) = {
            let s = self.shared.lock().unwrap_or_else(|e| e.into_inner());
            (s.points.clone(), s.poses.clone())
        };
        if pts.is_empty() {
            return Err("No points in map yet to save".to_string());
        }
        let exp = LiveExportSettings::from_app(cfg);
        let trimmed = custom_target.trim();
        let (map_path, traj_path, fmt) = if trimmed.is_empty() {
            let ts = chrono::Local::now().format("%Y-%m-%d_%H-%M-%S");
            let dir = exp.output_dir.join(format!("map_{ts}"));
            let mp = dir.join(format!("map.{}", exp.export.format.extension()));
            let tp = dir.join("pos_log.txt");
            (mp, tp, exp.export.format)
        } else {
            let full = cfg.resolve_safe_save_target(trimmed)?;
            let fmt = MapFormat::from_path_ext(&full, exp.export.format);
            let stem = full
                .file_stem()
                .and_then(|s| s.to_str())
                .unwrap_or("map");
            let tp = full.with_file_name(format!("{stem}_pos_log.txt"));
            (full, tp, fmt)
        };

        let z_clip = if exp.export.apply_z_clip_on_export {
            Some((exp.z_clip_min, exp.z_clip_max))
        } else {
            None
        };

        let n = export_map(&map_path, &pts, fmt, z_clip)?;
        let mut msg = format!("Saved {n} points -> {}", map_path.display());
        if exp.export.save_trajectory && !poses.is_empty() {
            if let Ok(np) = export_trajectory(&traj_path, &poses) {
                msg.push_str(&format!(
                    " (+ {np} poses in {})",
                    traj_path.file_name().unwrap_or_default().to_string_lossy()
                ));
            }
        }
        if let Ok(mut s) = self.shared.lock() {
            s.last_saved_info = Some(map_path.to_string_lossy().to_string());
            s.push_log(msg.clone());
        }
        Ok(msg)
    }

    /// Unified ROS 2 topic/service command dispatcher — works identically in headless AND GUI modes!
    /// Returns `(should_shutdown, ack_message)`.
    pub fn dispatch_control_command(
        &mut self,
        cfg: &mut AppConfig,
        cmd: ControlCommand,
    ) -> (bool, String) {
        tracing::info!("ROS 2 command received: {cmd:?}");
        let mut should_shutdown = false;
        let ack = match cmd {
            ControlCommand::Start => {
                if self.is_running() {
                    "ok: already running".to_string()
                } else {
                    self.start_configured_mode(cfg.clone());
                    format!(
                        "ok: started mode={} profile={}",
                        cfg.env.runtime.mode.as_str(),
                        cfg.env.profile
                    )
                }
            }
            ControlCommand::Stop => {
                if self.is_running() {
                    self.stop();
                    "ok: stopped cleanly".to_string()
                } else {
                    "ok: already idle".to_string()
                }
            }
            ControlCommand::Pause => {
                self.set_paused(true);
                "ok: paused".to_string()
            }
            ControlCommand::Resume => {
                self.set_paused(false);
                "ok: resumed".to_string()
            }
            ControlCommand::Clear => {
                if self.is_running() {
                    "err: stop mapping before clearing map".to_string()
                } else {
                    self.clear_map();
                    "ok: cleared map".to_string()
                }
            }
            ControlCommand::Optimize => {
                self.request_optimize_now();
                "ok: optimization requested".to_string()
            }
            ControlCommand::Relocalize => {
                self.request_relocalize_now();
                "ok: relocalization requested".to_string()
            }
            ControlCommand::CleanGhosts => {
                self.request_clean_dynamic_now();
                "ok: ghost cleanup requested".to_string()
            }
            ControlCommand::SaveMap(target) => match self.save_current_map(cfg, &target) {
                Ok(msg) => format!("ok: {msg}"),
                Err(e) => {
                    tracing::error!("ROS 2 save_map failed: {e}");
                    format!("err: {e}")
                }
            },
            ControlCommand::SwitchProfile(name) => {
                let was_running = self.is_running();
                match cfg.reload_profile_safe(&name) {
                    Ok(path) => {
                        self.update_live_export(cfg);
                        self.ros2.sync_runtime_config(cfg);
                        if was_running {
                            self.start_configured_mode(cfg.clone());
                            format!(
                                "ok: switched profile to '{}' ({}) and restarted session",
                                cfg.env.profile,
                                path.display()
                            )
                        } else {
                            self.ros2.send(Ros2OutMsg::StaticExtrinsic {
                                extrinsic_t: cfg.profile.lio.extrinsic_t,
                                extrinsic_r: cfg.profile.lio.extrinsic_r,
                            });
                            format!(
                                "ok: loaded profile '{}' ({})",
                                cfg.env.profile,
                                path.display()
                            )
                        }
                    }
                    Err(e) => {
                        tracing::error!("SwitchProfile('{name}') failed: {e}");
                        format!("err: {e}")
                    }
                }
            }
            ControlCommand::SwitchMode(mode_str) => match RunMode::parse_str(&mode_str) {
                Some(m) => {
                    cfg.env.runtime.mode = m;
                    if self.is_running() {
                        self.start_configured_mode(cfg.clone());
                        format!("ok: switched mode to '{}' and restarted", m.as_str())
                    } else {
                        format!("ok: set mode to '{}'", m.as_str())
                    }
                }
                None => format!(
                    "err: unknown mode '{mode_str}' (use mapping | preview | sim)"
                ),
            },
            ControlCommand::ReloadConfig => {
                let was_running = self.is_running();
                match AppConfig::load(Some(&cfg.config_path), None) {
                    Ok(fresh) => {
                        *cfg = fresh;
                        self.update_live_export(cfg);
                        self.ros2.sync_runtime_config(cfg);
                        if was_running {
                            self.start_configured_mode(cfg.clone());
                        } else {
                            self.ros2.send(Ros2OutMsg::StaticExtrinsic {
                                extrinsic_t: cfg.profile.lio.extrinsic_t,
                                extrinsic_r: cfg.profile.lio.extrinsic_r,
                            });
                        }
                        format!(
                            "ok: reloaded {} + profile {}",
                            cfg.config_path.display(),
                            cfg.env.profile
                        )
                    }
                    Err(e) => {
                        tracing::error!("ReloadConfig failed: {e}");
                        format!("err: {e}")
                    }
                }
            }
            ControlCommand::PatchParam(patch) => match cfg.apply_yaml_patch(&patch) {
                Ok(msg) => {
                    self.update_live_export(cfg);
                    self.ros2.sync_runtime_config(cfg);
                    if !self.is_running() {
                        self.ros2.send(Ros2OutMsg::StaticExtrinsic {
                            extrinsic_t: cfg.profile.lio.extrinsic_t,
                            extrinsic_r: cfg.profile.lio.extrinsic_r,
                        });
                    }
                    format!("ok: {msg}")
                }
                Err(e) => {
                    tracing::error!("PatchParam failed: {e}");
                    format!("err: {e}")
                }
            },
            ControlCommand::Shutdown => {
                should_shutdown = true;
                self.stop();
                "ok: shutting down".to_string()
            }
        };

        self.ros2.publish_ack(ack.clone());
        (should_shutdown, ack)
    }

    /// Publish periodic ROS 2 status + diagnostic snapshot from shared telemetry.
    pub fn publish_ros2_status(&self, profile_name: &str) {
        if !self.ros2.is_enabled() {
            return;
        }
        let (mode, tel) = {
            let s = self.shared.lock().unwrap_or_else(|e| e.into_inner());
            (s.mode, s.telemetry.clone())
        };
        self.ros2.send(Ros2OutMsg::Status {
            mode,
            profile_name: profile_name.to_string(),
            telemetry: tel,
        });
    }
}

impl Drop for MappingEngine {
    fn drop(&mut self) {
        self.stop();
    }
}

fn make_slam_backend(cfg: &AppConfig) -> SlamBackend {
    SlamBackend::new(SlamBackendConfig {
        enabled: cfg.profile.slam.enabled,
        keyframe_dist_m: cfg.profile.slam.keyframe_dist_m,
        keyframe_angle_deg: cfg.profile.slam.keyframe_angle_deg,
        loop_closure_enabled: cfg.profile.slam.loop_closure_enabled,
        loop_search_radius_m: cfg.profile.slam.loop_search_radius_m,
        loop_min_kf_gap: cfg.profile.slam.loop_min_kf_gap,
        loop_max_icp_rmse: cfg.profile.slam.loop_max_icp_rmse,
        loop_min_fitness: cfg.profile.slam.loop_min_fitness,
        auto_relocalize: cfg.profile.slam.auto_relocalize,
        dense_voxel_m: cfg.profile.lio.dense_map_voxel,
    })
}

/// Synchronized nanosecond clock shared between the point-cloud callback and IMU callback.
struct SharedClock {
    prefer_hw: bool,
    host_t0: Instant,
    hw_epoch_ns: Option<u64>,
    using_hw: bool,
}

impl SharedClock {
    fn new(prefer_hw: bool) -> Self {
        Self {
            prefer_hw,
            host_t0: Instant::now(),
            hw_epoch_ns: None,
            using_hw: false,
        }
    }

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

/// Convert a sensor/FAST-LIO timestamp (seconds) into a consistent ROS 2 epoch timestamp.
/// - In `ros2_topics` mode, preserves the exact incoming bag/driver timestamp directly.
/// - In `livox_sdk2` / `sim` mode, anchors the first sample ONCE to wall-clock ROS epoch time
///   so all IMU, scans, odometry, pose, path, and `/tf` messages share a jitter-free clock!
#[inline]
fn to_ros_stamp(sensor_sec: f64, preserve_direct: bool, epoch_offset: &mut Option<f64>) -> f64 {
    if !sensor_sec.is_finite() || sensor_sec <= 0.0 {
        return wall_ros_time_sec();
    }
    if preserve_direct || sensor_sec > 1_000_000_000.0 {
        return sensor_sec;
    }
    let off = *epoch_offset.get_or_insert_with(|| wall_ros_time_sec() - sensor_sec);
    sensor_sec + off
}

fn push_rebuilt_slam_map(
    slam: &SlamBackend,
    dyn_cfg: &DynamicFilterConfig,
    dense_map: &mut DynamicVoxelMap,
    synced_dense_len: &mut usize,
    shared: &Arc<Mutex<SharedMapData>>,
    ros2: &Ros2Handle,
    stamp_sec: f64,
) -> u64 {
    let (pts, traj, links, cleaned) = slam.rebuild_global_map(dyn_cfg);
    dense_map.reset_from_points(&pts);
    dense_map.batch_cleaned = cleaned;
    *synced_dense_len = dense_map.points.len();
    let (zmin, zmax) = dense_map.z_bounds();

    if ros2.is_enabled() {
        let kf_pts: Vec<[f32; 3]> = slam
            .keyframes
            .iter()
            .map(|k| {
                let t = k.opt_pose.translation.vector;
                [t.x as f32, t.y as f32, t.z as f32]
            })
            .collect();
        ros2.send(Ros2OutMsg::MapCloud {
            stamp_sec,
            points: dense_map.points.clone(),
        });
        ros2.send(Ros2OutMsg::Path {
            stamp_sec,
            points: traj.clone(),
        });
        ros2.send(Ros2OutMsg::LoopMarkers {
            stamp_sec,
            links: links.clone(),
            keyframes: kf_pts,
        });
    }

    if let Ok(mut s) = shared.lock() {
        s.points = dense_map.points.clone();
        s.trajectory = traj;
        s.loop_links = links;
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
    ros2: Ros2Handle,
    stop_flag: Arc<AtomicBool>,
    pause_flag: Arc<AtomicBool>,
    optimize_flag: Arc<AtomicBool>,
    reloc_flag: Arc<AtomicBool>,
    clean_flag: Arc<AtomicBool>,
) {
    let (tx, rx) = mpsc::channel::<WorkerPacket>();
    let mut sdk_guard: Option<Sdk> = None;
    let mut runtime_json_path: Option<PathBuf> = None;
    let mut ros2_fwd_handle: Option<JoinHandle<()>> = None;
    let is_ros2_input = cfg.env.runtime.input_source == InputSource::Ros2Topics;
    let mut ros_epoch_offset: Option<f64> = None;
    let mut last_ros_stamp = wall_ros_time_sec();

    match cfg.env.runtime.input_source {
        InputSource::Ros2Topics => {
            if !ros2.is_enabled() {
                if let Ok(mut s) = shared.lock() {
                    s.push_log(
                        "ERROR: input_source is 'ros2_topics' but ROS 2 bridge is disabled!",
                    );
                    s.mode = SessionMode::Idle;
                    s.telemetry.health = TrackingHealth::Idle;
                }
                return;
            }
            let (ros_tx, ros_rx) = mpsc::channel::<Ros2SensorPacket>();
            ros2.set_sensor_sink(Some(ros_tx));
            let fwd_tx = tx.clone();
            let stop_fwd = stop_flag.clone();
            ros2_fwd_handle = std::thread::Builder::new()
                .name("ros2-input-forwarder".to_string())
                .spawn(move || {
                    while !stop_fwd.load(Ordering::Relaxed) {
                        match ros_rx.recv_timeout(Duration::from_millis(50)) {
                            Ok(Ros2SensorPacket::Imu(imu)) => {
                                let _ = fwd_tx.send(WorkerPacket::Imu(imu, true));
                            }
                            Ok(Ros2SensorPacket::Lidar(msg, span_ms)) => {
                                let _ = fwd_tx.send(WorkerPacket::Lidar(msg, span_ms, true));
                            }
                            Err(mpsc::RecvTimeoutError::Timeout) => {}
                            Err(mpsc::RecvTimeoutError::Disconnected) => break,
                        }
                    }
                })
                .ok();
            if let Ok(mut s) = shared.lock() {
                s.devices = vec![DiscoveredDevice {
                    type_name: "ROS 2 Topics".to_string(),
                    lidar_ip: cfg.env.ros2.resolve_topic(&cfg.env.ros2.topics.in_cloud),
                    sn: cfg.env.ros2.resolve_topic(&cfg.env.ros2.topics.in_imu),
                }];
                s.push_log(format!(
                    "Listening for ROS 2 sensor topics: cloud='{}', imu='{}'...",
                    cfg.env.ros2.resolve_topic(&cfg.env.ros2.topics.in_cloud),
                    cfg.env.ros2.resolve_topic(&cfg.env.ros2.topics.in_imu)
                ));
            }
        }
        InputSource::LivoxSdk2 => {
            let (cfg_path, effective_host_ip, ip_note) =
                match cfg.env.network.write_runtime_sdk2_json() {
                    Ok(v) => v,
                    Err(e) => {
                        if let Ok(mut s) = shared.lock() {
                            s.push_log(format!("ERROR: {e}"));
                            s.mode = SessionMode::Idle;
                            s.telemetry.health = TrackingHealth::Idle;
                        }
                        return;
                    }
                };
            if let Some(note) = ip_note {
                if let Ok(mut s) = shared.lock() {
                    s.push_log(note);
                }
            }
            runtime_json_path = Some(cfg_path.clone());

            let cfg_str = cfg_path.to_string_lossy().to_string();
            let mut sdk = match Sdk::new(&cfg_str) {
                Ok(s) => s,
                Err(e) => {
                    if let Ok(mut s) = shared.lock() {
                        s.push_log(format!(
                            "ERROR: Failed to initialize Livox-SDK2 (host_ip={effective_host_ip}): {e}"
                        ));
                        s.mode = SessionMode::Idle;
                        s.telemetry.health = TrackingHealth::Idle;
                    }
                    let _ = std::fs::remove_file(&cfg_path);
                    return;
                }
            };

            if let Ok(mut s) = shared.lock() {
                s.push_log(format!(
                    "Livox-SDK2 started (host_ip={effective_host_ip}, ports={}/{}). Listening for Mid-360 packets...",
                    cfg.env.network.host_ports.point,
                    cfg.env.network.host_ports.imu
                ));
            }

            let clock = Arc::new(Mutex::new(SharedClock::new(
                cfg.profile.sensor.use_hardware_timestamps,
            )));
            let frame = Arc::new(Mutex::new(FrameAcc::new(cfg.profile.sensor.scan_period_ms)));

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
                    if !s
                        .devices
                        .iter()
                        .any(|d| d.sn == entry.sn && d.lidar_ip == entry.lidar_ip)
                    {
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
            let strict_tag = cfg.profile.sensor.strict_tag_filter;
            let max_range_sq = (cfg.profile.lio.det_range as f64).powi(2);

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
            let acc_scale = if cfg.profile.sensor.acc_in_g {
                ACC_G_TO_MPS2
            } else {
                1.0
            };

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

            sdk_guard = Some(sdk);
        }
    }

    let mut lio_cfg = cfg.profile.lio.to_lio_config();
    lio_cfg.lidar_type = LidarType::Avia;
    lio_cfg.feature_extract_enable = false;
    lio_cfg.timestamp_unit = TimeUnit::Us;

    let mut mapping = if preview_only {
        None
    } else {
        Some(LaserMapping::new(&lio_cfg))
    };

    let mut slam = make_slam_backend(&cfg);
    let mut dense_map = DynamicVoxelMap::new(cfg.profile.lio.dense_map_voxel);
    let use_dense_map = cfg.profile.lio.use_dense_map;
    let divergence_guard = cfg.profile.lio.divergence_guard;
    let mut force_full_sync = false;
    let mut has_optimized_map = false;

    let map_pub_interval = Duration::from_secs_f64(
        (1.0 / cfg.env.ros2.rates.map_cloud_hz.clamp(0.1, 10.0)).max(0.1),
    );
    let mut last_ros_map_pub = Instant::now();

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
    let mut prev_odom_pos: Option<[f64; 3]> = None;
    let mut prev_odom_quat: Option<[f64; 4]> = None;
    let mut prev_odom_time: Option<f64> = None;
    let max_speed_mps = cfg.profile.lio.max_speed_mps.clamp(1.0, 60.0);
    let mut preview_ring: Vec<PointGpu> = Vec::with_capacity(60_000);
    let mut synced_dense_len: usize = 0;
    let mut dirty_map = false;
    let mut health = if preview_only {
        TrackingHealth::Idle
    } else {
        TrackingHealth::Initializing
    };

    while !stop_flag.load(Ordering::Relaxed) {
        if cfg.profile.sensor.auto_stop_enabled
            && !preview_only
            && t0.elapsed().as_secs_f64() >= cfg.profile.sensor.auto_stop_secs
        {
            if let Ok(mut s) = shared.lock() {
                s.push_log(format!(
                    "Auto-stop timer reached ({:.1}s).",
                    cfg.profile.sensor.auto_stop_secs
                ));
            }
            break;
        }

        if !preview_only && optimize_flag.swap(false, Ordering::SeqCst) {
            if slam.optimize_pose_graph() {
                let cleaned = push_rebuilt_slam_map(
                    &slam,
                    &cfg.profile.dynamic_filter,
                    &mut dense_map,
                    &mut synced_dense_len,
                    &shared,
                    &ros2,
                    last_ros_stamp,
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

        if !preview_only && clean_flag.swap(false, Ordering::SeqCst) {
            if slam.keyframes.len() >= 2 {
                let mut forced_dyn = cfg.profile.dynamic_filter.clone();
                forced_dyn.enabled = true;
                let cleaned = push_rebuilt_slam_map(
                    &slam,
                    &forced_dyn,
                    &mut dense_map,
                    &mut synced_dense_len,
                    &shared,
                    &ros2,
                    last_ros_stamp,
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
                s.push_log(
                    "Need at least 2 keyframes before running multi-keyframe dynamic cleanup.",
                );
            }
        }

        if !preview_only && reloc_flag.swap(false, Ordering::SeqCst) {
            if slam.keyframes.len() >= 3 {
                need_relocalize = true;
                health = TrackingHealth::Relocalizing;
                if let Ok(mut s) = shared.lock() {
                    s.push_log(
                        "Manual relocalization requested — matching live scan against map...",
                    );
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

            if let Some(sdk) = &sdk_guard {
                let devs = sdk.devices();
                if !devs.is_empty() {
                    if let Ok(mut s) = shared.lock() {
                        for d in devs {
                            if !s
                                .devices
                                .iter()
                                .any(|x| x.sn == d.sn && x.lidar_ip == d.lidar_ip)
                            {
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
                        s.push_log(
                            "Sensor stream restored — auto-relocalizing against existing map...",
                        );
                    }
                } else if let Ok(mut s) = shared.lock() {
                    s.push_log("Sensor stream restored — resuming Mid-360 tracking.");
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
                    "ERROR: Sensor stream stalled (>0.6s) — link drop detected! Hold still until re-locked.",
                );
            }
        }

        let paused = pause_flag.load(Ordering::Relaxed);

        for pkt in pending {
            n_sensor += 1;
            match pkt {
                WorkerPacket::Imu(imu, hw) => {
                    using_hw_clock = hw;
                    // Handle ros2 bag --loop backward timestamp jumps cleanly instead of locking out
                    if imu.stamp + 1.0 < last_imu_stamp {
                        tracing::info!(
                            prev = last_imu_stamp,
                            now = imu.stamp,
                            "Detected backward IMU timestamp jump (bag loop/restart) — resetting clock tracker"
                        );
                        ros_epoch_offset = None;
                    } else if imu.stamp <= last_imu_stamp {
                        continue;
                    }
                    last_imu_stamp = imu.stamp;
                    let ros_ts = to_ros_stamp(imu.stamp, is_ros2_input, &mut ros_epoch_offset);
                    last_ros_stamp = ros_ts;
                    n_imu += 1;
                    last_imu_acc = imu.acc;
                    last_imu_gyr = imu.gyr;
                    // Never re-publish IMU when ingesting from ROS 2 topics (prevents DDS feedback loops!)
                    if ros2.is_enabled() && !is_ros2_input {
                        ros2.send(Ros2OutMsg::Imu {
                            stamp_sec: ros_ts,
                            acc: imu.acc,
                            gyr: imu.gyr,
                        });
                    }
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
                                if is_ros2_input {
                                    "ROS 2 topic stamp"
                                } else if hw {
                                    "Mid-360 HW ns (synced)"
                                } else {
                                    "Host monotonic"
                                }
                            ));
                        }
                    }
                    if msg.stamp + 1.0 < last_lidar_stamp {
                        tracing::info!(
                            prev = last_lidar_stamp,
                            now = msg.stamp,
                            "Detected backward LiDAR timestamp jump (bag loop/restart) — resetting clock tracker"
                        );
                        ros_epoch_offset = None;
                    } else if msg.stamp <= last_lidar_stamp {
                        continue;
                    }
                    last_lidar_stamp = msg.stamp;
                    let ros_ts = to_ros_stamp(msg.stamp, is_ros2_input, &mut ros_epoch_offset);
                    last_ros_stamp = ros_ts;

                    if ros2.publish_raw_enabled() && !is_ros2_input {
                        let raw_pts: Vec<PointGpu> = msg
                            .points
                            .iter()
                            .map(|p| PointGpu {
                                x: p.x,
                                y: p.y,
                                z: p.z,
                                intensity: p.reflectivity as f32,
                            })
                            .collect();
                        ros2.send(Ros2OutMsg::RawScan {
                            stamp_sec: ros_ts,
                            points: raw_pts,
                        });
                    }

                    if preview_only {
                        if !paused {
                            preview_ring.clear();
                            let blind_sq = (cfg.profile.lio.blind as f32).powi(2);
                            let max_sq = cfg.profile.lio.det_range * cfg.profile.lio.det_range;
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
                            if ros2.is_enabled() {
                                ros2.send(Ros2OutMsg::RegisteredScan {
                                    stamp_sec: ros_ts,
                                    points: preview_ring.clone(),
                                });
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
                                    cfg.profile.lio.filter_size_map,
                                );
                                m.relocalize_pose(
                                    reloc_iso.translation.vector,
                                    reloc_iso.rotation,
                                    Some(submap),
                                );
                                slam.add_relocalized_keyframe(
                                    res.time,
                                    reloc_iso,
                                    matched_kf,
                                    rmse,
                                    &imu_pts,
                                );
                                let (rp, rq) = pos_quat_from_iso(&reloc_iso);
                                prev_odom_pos = Some(rp);
                                prev_odom_quat = Some(rq);
                                prev_odom_time = Some(res.time);
                                consecutive_degraded = 0;
                                need_relocalize = false;
                                n_relocs += 1;
                                health = TrackingHealth::Good;
                                if let Ok(mut s) = shared.lock() {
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

                        let odom_pos = [res.pos[0], res.pos[1], res.pos[2]];
                        let odom_quat = res.quat;
                        let odom_iso = iso_from_pos_quat(odom_pos, odom_quat);
                        let speed =
                            (res.vel[0].powi(2) + res.vel[1].powi(2) + res.vel[2].powi(2)).sqrt();

                        // Compare against the immediately previous frame scaled by actual dt so a single
                        // dropped scan or fast vehicle motion never permanently latches `frame_ok = false`.
                        let mut frame_ok = res.effct_feat_num >= 40
                            && res.res_mean < 0.11
                            && speed < max_speed_mps;
                        if let (Some(pp), Some(pq)) = (prev_odom_pos, prev_odom_quat) {
                            let dt = prev_odom_time
                                .map(|pt| (res.time - pt).clamp(0.05, 1.0))
                                .unwrap_or(0.1);
                            let max_dp = (max_speed_mps * dt * 1.4).max(0.65);
                            let max_dtheta_deg = (420.0 * dt).clamp(42.0, 140.0);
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
                            if dp > max_dp || dtheta_deg > max_dtheta_deg {
                                frame_ok = false;
                                tracing::debug!(
                                    dp = format_args!("{dp:.3}"),
                                    max_dp = format_args!("{max_dp:.2}"),
                                    dtheta_deg = format_args!("{dtheta_deg:.1}"),
                                    "Divergence guard rejected odometry jump"
                                );
                            }
                        }
                        // Always advance previous-frame reference on finite states so tracking can self-recover
                        if odom_pos.iter().all(|v| v.is_finite())
                            && odom_quat.iter().all(|v| v.is_finite())
                        {
                            prev_odom_pos = Some(odom_pos);
                            prev_odom_quat = Some(odom_quat);
                            prev_odom_time = Some(res.time);
                        }

                        if n_frames <= 3 {
                            health = TrackingHealth::Initializing;
                        } else if need_relocalize {
                            health = TrackingHealth::Relocalizing;
                            n_rejected += 1;
                        } else if frame_ok {
                            health = TrackingHealth::Good;
                            consecutive_degraded = 0;
                        } else {
                            health = TrackingHealth::Degraded;
                            n_rejected += 1;
                            consecutive_degraded += 1;
                            tracing::debug!(
                                feats = res.effct_feat_num,
                                res_mean = format_args!("{:.4}", res.res_mean),
                                speed = format_args!("{speed:.2}"),
                                consecutive_degraded,
                                "Degraded tracking frame"
                            );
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

                        let frame_ros_ts =
                            to_ros_stamp(res.time, is_ros2_input, &mut ros_epoch_offset);
                        last_ros_stamp = frame_ros_ts;

                        let mut map_rebuilt_this_frame = false;
                        if !paused && slam.cfg.enabled && frame_ok && !need_relocalize {
                            let imu_pts = m.last_undistorted_imu_points();
                            if slam.should_add_keyframe(&odom_iso, res.time) {
                                if let Some(loop_msg) =
                                    slam.add_keyframe(res.time, odom_iso, &imu_pts)
                                {
                                    push_rebuilt_slam_map(
                                        &slam,
                                        &cfg.profile.dynamic_filter,
                                        &mut dense_map,
                                        &mut synced_dense_len,
                                        &shared,
                                        &ros2,
                                        frame_ros_ts,
                                    );
                                    force_full_sync = false;
                                    has_optimized_map = true;
                                    map_rebuilt_this_frame = true;
                                    if let Ok(mut s) = shared.lock() {
                                        s.push_log(loop_msg);
                                    }
                                }
                            } else {
                                slam.accumulate_scan_into_active_keyframe(&odom_iso, &imu_pts);
                            }
                        }

                        let map_iso = slam.odom_to_map * odom_iso;
                        let (pos_arr, quat_arr) = pos_quat_from_iso(&map_iso);

                        let world_scan = m.last_undistorted_world_points();

                        // Publish per-scan registered cloud + odometry + REP-105 TF with IDENTICAL timestamp!
                        if ros2.is_enabled() {
                            let reg_pts: Vec<PointGpu> = world_scan
                                .iter()
                                .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
                                .map(|p| {
                                    let v = slam.odom_to_map.rotation
                                        * Vector3::new(p.x as f64, p.y as f64, p.z as f64)
                                        + slam.odom_to_map.translation.vector;
                                    PointGpu {
                                        x: v.x as f32,
                                        y: v.y as f32,
                                        z: v.z as f32,
                                        intensity: p.intensity,
                                    }
                                })
                                .collect();
                            ros2.send(Ros2OutMsg::RegisteredScan {
                                stamp_sec: frame_ros_ts,
                                points: reg_pts,
                            });
                            let ang_vel_body = [
                                last_imu_gyr[0] - res.bg[0],
                                last_imu_gyr[1] - res.bg[1],
                                last_imu_gyr[2] - res.bg[2],
                            ];
                            ros2.send(Ros2OutMsg::OdometryAndTf {
                                stamp_sec: frame_ros_ts,
                                odom_pose: odom_iso,
                                odom_to_map: slam.odom_to_map,
                                vel_world: [res.vel[0], res.vel[1], res.vel[2]],
                                ang_vel_body,
                                res_mean_m: res.res_mean,
                            });
                        }

                        if !map_rebuilt_this_frame
                            && !paused
                            && !need_relocalize
                            && (use_dense_map || has_optimized_map)
                            && (!divergence_guard || frame_ok || n_frames <= 5)
                        {
                            let origin =
                                [pos_arr[0] as f32, pos_arr[1] as f32, pos_arr[2] as f32];
                            let (added, removed) = dense_map.integrate_scan(
                                &world_scan,
                                &slam.odom_to_map,
                                origin,
                                &cfg.profile.dynamic_filter,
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

                        let traj_for_ros = if let Ok(mut s) = shared.lock() {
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
                            if ros2.is_enabled() && n_frames % 5 == 0 {
                                Some(s.trajectory.clone())
                            } else {
                                None
                            }
                        } else {
                            None
                        };
                        if let Some(traj) = traj_for_ros {
                            ros2.send(Ros2OutMsg::Path {
                                stamp_sec: frame_ros_ts,
                                points: traj,
                            });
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

        // Periodic ROS 2 global map cloud publisher (configurable Hz; supports both dense & ikd-Tree modes)
        if ros2.is_enabled() && !preview_only && last_ros_map_pub.elapsed() >= map_pub_interval {
            last_ros_map_pub = Instant::now();
            if (use_dense_map || has_optimized_map) && !dense_map.points.is_empty() {
                ros2.send(Ros2OutMsg::MapCloud {
                    stamp_sec: last_ros_stamp,
                    points: dense_map.points.clone(),
                });
            } else if !use_dense_map && !has_optimized_map {
                if let Some(m) = mapping.as_mut() {
                    m.ikdtree.flatten_to_storage();
                    if !m.ikdtree.pcl_storage.is_empty() {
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
                        ros2.send(Ros2OutMsg::MapCloud {
                            stamp_sec: last_ros_stamp,
                            points: pts,
                        });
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

    // Stop sensor ingestion BEFORE final PGO & auto-save (critical for auto-stop timer!)
    stop_flag.store(true, Ordering::SeqCst);
    ros2.set_sensor_sink(None);
    if let Some(h) = ros2_fwd_handle.take() {
        let _ = h.join();
    }
    drop(sdk_guard);
    if let Some(p) = runtime_json_path.take() {
        let _ = std::fs::remove_file(p);
    }

    // Final PGO + multi-keyframe dynamic cleanup rebuild, then optional auto-save
    if let Some(m) = mapping.as_mut() {
        if slam.cfg.enabled && !slam.loop_edges.is_empty() {
            slam.optimize_pose_graph();
            push_rebuilt_slam_map(
                &slam,
                &cfg.profile.dynamic_filter,
                &mut dense_map,
                &mut synced_dense_len,
                &shared,
                &ros2,
                last_ros_stamp,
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

        if ros2.is_enabled() && !final_pts.is_empty() {
            ros2.send(Ros2OutMsg::MapCloud {
                stamp_sec: last_ros_stamp,
                points: final_pts.clone(),
            });
        }

        let exp = live_export
            .lock()
            .map(|g| g.clone())
            .unwrap_or_else(|_| LiveExportSettings::from_app(&cfg));
        if exp.export.auto_save_on_stop && !final_pts.is_empty() {
            auto_save_session(&exp, &final_pts, &poses_copy, &shared);
        }
    }

    if let Ok(mut s) = shared.lock() {
        s.mode = SessionMode::Idle;
        s.telemetry.health = TrackingHealth::Idle;
        s.push_log(format!(
            "Mapping session ended cleanly (frames: {n_frames}, KF: {}, loops: {}, relocs: {n_relocs}, rejected: {n_rejected}).",
            slam.keyframes.len(),
            slam.loop_edges.len()
        ));
    }
}

#[allow(clippy::too_many_arguments)]
fn run_sim_worker(
    cfg: AppConfig,
    shared: Arc<Mutex<SharedMapData>>,
    live_export: Arc<Mutex<LiveExportSettings>>,
    ros2: Ros2Handle,
    stop_flag: Arc<AtomicBool>,
    pause_flag: Arc<AtomicBool>,
    optimize_flag: Arc<AtomicBool>,
) {
    let sim_params = SimParams {
        imu_hz: 200.0,
        lidar_hz: 10.0,
        duration: cfg.env.sim.duration.clamp(5.0, 300.0),
        radius: cfg.env.sim.radius.clamp(1.0, 50.0),
        omega: cfg.env.sim.omega.clamp(0.05, 2.0),
        height: cfg.env.sim.height.clamp(0.2, 10.0),
        points_per_scan: cfg.env.sim.points_per_scan.clamp(300, 10000),
        ..Default::default()
    };
    let mut source = SimSource::new(&sim_params);

    let mut lio_cfg = cfg.profile.lio.to_lio_config();
    lio_cfg.lidar_type = LidarType::Velo16;
    lio_cfg.timestamp_unit = TimeUnit::Ms;
    lio_cfg.n_scans = 16;
    lio_cfg.feature_extract_enable = false;
    lio_cfg.extrinsic_t = [0.0, 0.0, 0.0];
    lio_cfg.extrinsic_r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];

    let mut mapping = LaserMapping::new(&lio_cfg);
    let mut slam = make_slam_backend(&cfg);
    let mut dense_map = DynamicVoxelMap::new(cfg.profile.lio.dense_map_voxel);
    let use_dense_map = cfg.profile.lio.use_dense_map;
    let mut synced_dense_len = 0usize;
    let mut force_full_sync = false;
    let mut has_optimized_map = false;

    let map_pub_interval = Duration::from_secs_f64(
        (1.0 / cfg.env.ros2.rates.map_cloud_hz.clamp(0.1, 10.0)).max(0.1),
    );
    let mut last_ros_map_pub = Instant::now();

    let t0 = Instant::now();
    let mut ros_epoch_offset: Option<f64> = None;
    let mut last_ros_stamp = wall_ros_time_sec();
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
                &cfg.profile.dynamic_filter,
                &mut dense_map,
                &mut synced_dense_len,
                &shared,
                &ros2,
                last_ros_stamp,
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
                let ros_ts = to_ros_stamp(imu.stamp, false, &mut ros_epoch_offset);
                last_ros_stamp = ros_ts;
                if ros2.is_enabled() {
                    ros2.send(Ros2OutMsg::Imu {
                        stamp_sec: ros_ts,
                        acc: imu.acc,
                        gyr: imu.gyr,
                    });
                }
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
                let frame_ros_ts = to_ros_stamp(res.time, false, &mut ros_epoch_offset);
                last_ros_stamp = frame_ros_ts;
                let odom_iso = iso_from_pos_quat([res.pos[0], res.pos[1], res.pos[2]], res.quat);
                let mut rebuilt = false;
                if slam.cfg.enabled {
                    let imu_pts = mapping.last_undistorted_imu_points();
                    if slam.should_add_keyframe(&odom_iso, res.time) {
                        if let Some(msg) = slam.add_keyframe(res.time, odom_iso, &imu_pts) {
                            push_rebuilt_slam_map(
                                &slam,
                                &cfg.profile.dynamic_filter,
                                &mut dense_map,
                                &mut synced_dense_len,
                                &shared,
                                &ros2,
                                frame_ros_ts,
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
                let world_scan = mapping.last_undistorted_world_points();

                if ros2.is_enabled() {
                    let reg_pts: Vec<PointGpu> = world_scan
                        .iter()
                        .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
                        .map(|p| {
                            let v = slam.odom_to_map.rotation
                                * Vector3::new(p.x as f64, p.y as f64, p.z as f64)
                                + slam.odom_to_map.translation.vector;
                            PointGpu {
                                x: v.x as f32,
                                y: v.y as f32,
                                z: v.z as f32,
                                intensity: p.intensity,
                            }
                        })
                        .collect();
                    ros2.send(Ros2OutMsg::RegisteredScan {
                        stamp_sec: frame_ros_ts,
                        points: reg_pts,
                    });
                    let ang_vel_body = [
                        last_imu_gyr[0] - res.bg[0],
                        last_imu_gyr[1] - res.bg[1],
                        last_imu_gyr[2] - res.bg[2],
                    ];
                    ros2.send(Ros2OutMsg::OdometryAndTf {
                        stamp_sec: frame_ros_ts,
                        odom_pose: odom_iso,
                        odom_to_map: slam.odom_to_map,
                        vel_world: [res.vel[0], res.vel[1], res.vel[2]],
                        ang_vel_body,
                        res_mean_m: res.res_mean,
                    });
                }

                if !rebuilt && (use_dense_map || has_optimized_map) {
                    let origin = [pos_arr[0] as f32, pos_arr[1] as f32, pos_arr[2] as f32];
                    let (_, removed) = dense_map.integrate_scan(
                        &world_scan,
                        &slam.odom_to_map,
                        origin,
                        &cfg.profile.dynamic_filter,
                    );
                    if removed > 0 {
                        force_full_sync = true;
                    }
                }
                let traj_for_ros = if let Ok(mut s) = shared.lock() {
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
                    if ros2.is_enabled() && n_frames % 5 == 0 {
                        Some(s.trajectory.clone())
                    } else {
                        None
                    }
                } else {
                    None
                };
                if let Some(traj) = traj_for_ros {
                    ros2.send(Ros2OutMsg::Path {
                        stamp_sec: frame_ros_ts,
                        points: traj,
                    });
                }
            } else if !mapping.is_waiting_for_imu() {
                n_skipped += 1;
            }
        }

        if got_lidar && cfg.env.sim.realtime_pacing {
            std::thread::sleep(Duration::from_millis(25));
        }

        if ros2.is_enabled() && last_ros_map_pub.elapsed() >= map_pub_interval {
            last_ros_map_pub = Instant::now();
            if (use_dense_map || has_optimized_map) && !dense_map.points.is_empty() {
                ros2.send(Ros2OutMsg::MapCloud {
                    stamp_sec: last_ros_stamp,
                    points: dense_map.points.clone(),
                });
            } else if !use_dense_map && !has_optimized_map {
                mapping.ikdtree.flatten_to_storage();
                if !mapping.ikdtree.pcl_storage.is_empty() {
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
                    ros2.send(Ros2OutMsg::MapCloud {
                        stamp_sec: last_ros_stamp,
                        points: pts,
                    });
                }
            }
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
                s.telemetry.points_per_sec = (cfg.env.sim.points_per_scan as f32) * 10.0;
            }
        }
    }

    if slam.cfg.enabled && !slam.loop_edges.is_empty() {
        slam.optimize_pose_graph();
        push_rebuilt_slam_map(
            &slam,
            &cfg.profile.dynamic_filter,
            &mut dense_map,
            &mut synced_dense_len,
            &shared,
            &ros2,
            last_ros_stamp,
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

    if ros2.is_enabled() && !final_pts.is_empty() {
        ros2.send(Ros2OutMsg::MapCloud {
            stamp_sec: last_ros_stamp,
            points: final_pts.clone(),
        });
    }

    let exp = live_export
        .lock()
        .map(|g| g.clone())
        .unwrap_or_else(|_| LiveExportSettings::from_app(&cfg));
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
    let dir = exp.output_dir.join(format!("map_{ts}"));
    let map_path = dir.join(format!("map.{}", exp.export.format.extension()));
    let z_clip = if exp.export.apply_z_clip_on_export {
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
pub fn run_live_diag(mut cfg: AppConfig) {
    if cfg.env.runtime.input_source != InputSource::LivoxSdk2 {
        tracing::warn!(
            "--diag checks direct Livox Mid-360 hardware (overriding input_source from '{}' to 'livox_sdk2')",
            cfg.env.runtime.input_source.as_str()
        );
        cfg.env.runtime.input_source = InputSource::LivoxSdk2;
    }
    cfg.env.export.auto_save_on_stop = false;
    let mut engine = MappingEngine::new(Ros2Handle::disabled());
    engine.start_live_mapping(cfg);
    let mut failed_early = false;
    for sec in 1..=5 {
        std::thread::sleep(Duration::from_secs(1));
        let running = engine.is_running();
        let s = engine.shared.lock().unwrap_or_else(|e| e.into_inner());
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
        if !running {
            failed_early = true;
            eprintln!("Diagnostic worker exited early! Recent logs:");
            for line in &s.logs {
                eprintln!("  {line}");
            }
            break;
        }
    }
    engine.stop();
    if failed_early {
        std::process::exit(1);
    }
}
