use std::path::{Path, PathBuf};

use fast_lio::laser_mapping::LioConfig;
use fast_lio::types::{LidarType, TimeUnit};
use serde::{Deserialize, Serialize};

pub const CURRENT_CONFIG_VERSION: u32 = 3;

/// Resolve the portable repository / application root directory.
/// Handles `<repo>/target/{debug,release}/Livox_Mapping` and `.../deps/<test-bin>`.
pub fn app_root_dir() -> PathBuf {
    if let Ok(exe) = std::env::current_exe() {
        if let Some(mut dir) = exe.parent() {
            if dir.file_name().and_then(|s| s.to_str()) == Some("deps") {
                if let Some(p) = dir.parent() {
                    dir = p;
                }
            }
            let name = dir.file_name().and_then(|s| s.to_str()).unwrap_or("");
            if name == "release" || name == "debug" {
                if let Some(parent) = dir.parent() {
                    if parent.file_name().and_then(|s| s.to_str()) == Some("target") {
                        if let Some(repo) = parent.parent() {
                            return repo.to_path_buf();
                        }
                    }
                }
            }
            return dir.to_path_buf();
        }
    }
    std::env::current_dir().unwrap_or_else(|_| PathBuf::from("."))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum MapFormat {
    PcdAscii,
    PcdBinary,
    PlyAscii,
    PlyBinary,
    Xyz,
}

impl MapFormat {
    pub const ALL: [MapFormat; 5] = [
        MapFormat::PcdAscii,
        MapFormat::PcdBinary,
        MapFormat::PlyAscii,
        MapFormat::PlyBinary,
        MapFormat::Xyz,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::PcdAscii => "PCD (ASCII)",
            Self::PcdBinary => "PCD (Binary - Compact)",
            Self::PlyAscii => "PLY (ASCII - CloudCompare/MeshLab)",
            Self::PlyBinary => "PLY (Binary - Fast/Compact)",
            Self::Xyz => "XYZ (Plain Text)",
        }
    }

    pub fn extension(self) -> &'static str {
        match self {
            Self::PcdAscii | Self::PcdBinary => "pcd",
            Self::PlyAscii | Self::PlyBinary => "ply",
            Self::Xyz => "xyz",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ColorMode {
    HeightTurbo,
    HeightViridis,
    Intensity,
    Distance,
    SolidCyan,
}

impl ColorMode {
    pub const ALL: [ColorMode; 5] = [
        ColorMode::HeightTurbo,
        ColorMode::HeightViridis,
        ColorMode::Intensity,
        ColorMode::Distance,
        ColorMode::SolidCyan,
    ];

    pub fn label(self) -> &'static str {
        match self {
            Self::HeightTurbo => "Height (Turbo)",
            Self::HeightViridis => "Height (Viridis)",
            Self::Intensity => "Reflectivity / Intensity",
            Self::Distance => "Distance from Origin",
            Self::SolidCyan => "Solid Cyan",
        }
    }

    pub fn as_i32(self) -> i32 {
        match self {
            Self::HeightTurbo => 0,
            Self::HeightViridis => 1,
            Self::Intensity => 2,
            Self::Distance => 3,
            Self::SolidCyan => 4,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LidarTypeCfg {
    Avia,
    Velo16,
    Oust64,
    Marsim,
}

impl LidarTypeCfg {
    pub fn to_fast_lio(self) -> LidarType {
        match self {
            Self::Avia => LidarType::Avia,
            Self::Velo16 => LidarType::Velo16,
            Self::Oust64 => LidarType::Oust64,
            Self::Marsim => LidarType::Marsim,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum TimeUnitCfg {
    Sec,
    Ms,
    Us,
    Ns,
}

impl TimeUnitCfg {
    pub fn to_fast_lio(self) -> TimeUnit {
        match self {
            Self::Sec => TimeUnit::Sec,
            Self::Ms => TimeUnit::Ms,
            Self::Us => TimeUnit::Us,
            Self::Ns => TimeUnit::Ns,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct LivoxNetConfig {
    pub config_json_path: String,
    pub host_ip: String,
    pub multicast_ip: String,
    pub lidar_cmd_port: u16,
    pub lidar_push_port: u16,
    pub lidar_point_port: u16,
    pub lidar_imu_port: u16,
    pub lidar_log_port: u16,
    pub host_cmd_port: u16,
    pub host_push_port: u16,
    pub host_point_port: u16,
    pub host_imu_port: u16,
    pub host_log_port: u16,
    pub acc_in_g: bool,
    pub use_hardware_timestamps: bool,
    pub strict_tag_filter: bool,
    pub scan_period_ms: f64,
    pub auto_stop_enabled: bool,
    pub auto_stop_secs: f64,
}

impl Default for LivoxNetConfig {
    fn default() -> Self {
        Self {
            config_json_path: app_root_dir()
                .join("mid360_config.json")
                .to_string_lossy()
                .to_string(),
            host_ip: "192.168.1.5".to_string(),
            multicast_ip: "224.1.1.5".to_string(),
            lidar_cmd_port: 56100,
            lidar_push_port: 56200,
            lidar_point_port: 56300,
            lidar_imu_port: 56400,
            lidar_log_port: 56500,
            host_cmd_port: 56101,
            host_push_port: 56201,
            host_point_port: 56301,
            host_imu_port: 56401,
            host_log_port: 56501,
            acc_in_g: true,
            use_hardware_timestamps: true,
            strict_tag_filter: true,
            scan_period_ms: 100.0,
            auto_stop_enabled: false,
            auto_stop_secs: 60.0,
        }
    }
}

impl LivoxNetConfig {
    /// Serialize into the official Livox-SDK2 Mid-360 JSON schema.
    pub fn to_sdk2_json(&self) -> String {
        let obj = serde_json::json!({
            "MID360": {
                "lidar_net_info": {
                    "cmd_data_port": self.lidar_cmd_port,
                    "push_msg_port": self.lidar_push_port,
                    "point_data_port": self.lidar_point_port,
                    "imu_data_port": self.lidar_imu_port,
                    "log_data_port": self.lidar_log_port
                },
                "host_net_info": [
                    {
                        "host_ip": self.host_ip,
                        "multicast_ip": self.multicast_ip,
                        "cmd_data_port": self.host_cmd_port,
                        "push_msg_port": self.host_push_port,
                        "point_data_port": self.host_point_port,
                        "imu_data_port": self.host_imu_port,
                        "log_data_port": self.host_log_port
                    }
                ]
            }
        });
        serde_json::to_string_pretty(&obj).unwrap_or_default()
    }

    pub fn write_sdk2_json(&self) -> Result<PathBuf, String> {
        let p = PathBuf::from(&self.config_json_path);
        if let Some(parent) = p.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)
                    .map_err(|e| format!("Failed to create config dir: {e}"))?;
            }
        }
        std::fs::write(&p, self.to_sdk2_json())
            .map_err(|e| format!("Failed to write {}: {e}", p.display()))?;
        Ok(p)
    }

    pub fn load_from_sdk2_json(&mut self, path: &Path) -> Result<(), String> {
        let txt = std::fs::read_to_string(path)
            .map_err(|e| format!("Failed to read {}: {e}", path.display()))?;
        let v: serde_json::Value =
            serde_json::from_str(&txt).map_err(|e| format!("Invalid JSON: {e}"))?;
        let mid = v
            .get("MID360")
            .ok_or_else(|| "JSON missing top-level \"MID360\" object".to_string())?;
        if let Some(l) = mid.get("lidar_net_info") {
            if let Some(x) = l.get("cmd_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.lidar_cmd_port = x;
            }
            if let Some(x) = l.get("push_msg_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.lidar_push_port = x;
            }
            if let Some(x) = l.get("point_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.lidar_point_port = x;
            }
            if let Some(x) = l.get("imu_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.lidar_imu_port = x;
            }
            if let Some(x) = l.get("log_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.lidar_log_port = x;
            }
        }
        if let Some(h) = mid
            .get("host_net_info")
            .and_then(|x| x.as_array())
            .and_then(|a| a.first())
        {
            if let Some(s) = h.get("host_ip").and_then(|x| x.as_str()) {
                self.host_ip = s.to_string();
            }
            if let Some(s) = h.get("multicast_ip").and_then(|x| x.as_str()) {
                self.multicast_ip = s.to_string();
            }
            if let Some(x) = h.get("cmd_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.host_cmd_port = x;
            }
            if let Some(x) = h.get("push_msg_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.host_push_port = x;
            }
            if let Some(x) = h.get("point_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.host_point_port = x;
            }
            if let Some(x) = h.get("imu_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.host_imu_port = x;
            }
            if let Some(x) = h.get("log_data_port").and_then(|x| x.as_u64()).and_then(|x| u16::try_from(x).ok()) {
                self.host_log_port = x;
            }
        }
        self.config_json_path = path.to_string_lossy().to_string();
        Ok(())
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct FastLioParams {
    pub lidar_type: LidarTypeCfg,
    pub feature_extract_enable: bool,
    pub point_filter_num: i32,
    pub blind: f64,
    pub n_scans: usize,
    pub scan_rate: i32,
    pub timestamp_unit: TimeUnitCfg,
    /// Odometry surface voxel (kept >= 0.2m so 5-NN plane normals resist Mid-360 2cm noise)
    pub filter_size_surf: f32,
    /// ikd-Tree tracking voxel (kept >= 0.2m for stable tracking)
    pub filter_size_map: f32,
    /// Build a separate high-density voxel-hashed map for display & export while ikd-Tree tracks cleanly
    pub use_dense_map: bool,
    /// Voxel size (m) of the separate high-density display & export map (e.g. 0.04-0.15 m)
    pub dense_map_voxel: f32,
    /// Skip inserting frames with bad residuals or impossible pose jumps into the dense map
    pub divergence_guard: bool,
    pub cube_len: f64,
    pub det_range: f32,
    pub fov_deg: f64,
    pub gyr_cov: f64,
    pub acc_cov: f64,
    pub b_gyr_cov: f64,
    pub b_acc_cov: f64,
    pub extrinsic_est_en: bool,
    pub time_sync_en: bool,
    pub time_offset_lidar_to_imu: f64,
    pub extrinsic_t: [f64; 3],
    pub extrinsic_r: [f64; 9],
    pub max_iteration: usize,
}

impl Default for FastLioParams {
    fn default() -> Self {
        // Rock-solid Mid-360 defaults:
        // - extrinsic_est_en = false (Mid-360 has rigid factory-calibrated built-in IMU)
        // - filter_size_surf/map = 0.30 m (clean 5-NN plane fitting despite 2cm Mid-360 range noise)
        // - blind = 0.80 m (rejects handheld operator's body/arms)
        // - dense_map_voxel = 0.08 m (crisp 8 cm output map decoupled from ikd-Tree tracking!)
        Self {
            lidar_type: LidarTypeCfg::Avia,
            feature_extract_enable: false,
            point_filter_num: 3,
            blind: 0.80,
            n_scans: 4,
            scan_rate: 10,
            timestamp_unit: TimeUnitCfg::Us,
            filter_size_surf: 0.30,
            filter_size_map: 0.30,
            use_dense_map: true,
            dense_map_voxel: 0.08,
            divergence_guard: true,
            cube_len: 1000.0,
            det_range: 100.0,
            fov_deg: 360.0,
            gyr_cov: 0.1,
            acc_cov: 0.1,
            b_gyr_cov: 0.0001,
            b_acc_cov: 0.0001,
            extrinsic_est_en: false,
            time_sync_en: false,
            time_offset_lidar_to_imu: 0.0,
            extrinsic_t: [-0.011, -0.02329, 0.04412],
            extrinsic_r: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            max_iteration: 4,
        }
    }
}

impl FastLioParams {
    pub fn to_lio_config(&self) -> LioConfig {
        let det_range = self.det_range.clamp(5.0, 500.0);
        // Ensure local map cube always exceeds 2 * MOV_THRESHOLD * det_range (= 3.0 * det_range)
        // so lasermap_fov_segment never slides & deletes the entire ikd-Tree every frame.
        let cube_len = self
            .cube_len
            .clamp(50.0, 5000.0)
            .max((det_range as f64) * 3.5);
        LioConfig {
            lidar_type: self.lidar_type.to_fast_lio(),
            feature_extract_enable: self.feature_extract_enable,
            point_filter_num: self.point_filter_num.max(1),
            blind: self.blind.max(0.0),
            n_scans: self.n_scans.max(1),
            scan_rate: self.scan_rate.max(1),
            timestamp_unit: self.timestamp_unit.to_fast_lio(),
            filter_size_surf: self.filter_size_surf.clamp(0.05, 5.0),
            filter_size_map: self.filter_size_map.clamp(0.05, 5.0),
            cube_len,
            det_range,
            fov_deg: self.fov_deg.clamp(30.0, 360.0),
            gyr_cov: self.gyr_cov.max(1e-8),
            acc_cov: self.acc_cov.max(1e-8),
            b_gyr_cov: self.b_gyr_cov.max(1e-10),
            b_acc_cov: self.b_acc_cov.max(1e-10),
            extrinsic_est_en: self.extrinsic_est_en,
            time_sync_en: self.time_sync_en,
            time_offset_lidar_to_imu: self.time_offset_lidar_to_imu,
            extrinsic_t: self.extrinsic_t,
            extrinsic_r: self.extrinsic_r,
            max_iteration: self.max_iteration.clamp(1, 20),
        }
    }

    pub fn apply_indoor_high_detail(&mut self) {
        // Keep tracking ikd-Tree at 0.20 m so planes stay clean, while saving a 4 cm dense map!
        self.filter_size_map = 0.20;
        self.filter_size_surf = 0.20;
        self.use_dense_map = true;
        self.dense_map_voxel = 0.04;
        self.point_filter_num = 2;
        self.blind = 0.65;
        self.det_range = 60.0;
        self.cube_len = 500.0;
        self.extrinsic_est_en = false;
        self.max_iteration = 4;
    }

    pub fn apply_balanced_mid360(&mut self) {
        self.filter_size_map = 0.30;
        self.filter_size_surf = 0.30;
        self.use_dense_map = true;
        self.dense_map_voxel = 0.08;
        self.point_filter_num = 3;
        self.blind = 0.80;
        self.det_range = 100.0;
        self.cube_len = 1000.0;
        self.extrinsic_est_en = false;
        self.max_iteration = 4;
    }

    pub fn apply_outdoor_fast(&mut self) {
        self.filter_size_map = 0.50;
        self.filter_size_surf = 0.50;
        self.use_dense_map = true;
        self.dense_map_voxel = 0.15;
        self.point_filter_num = 4;
        self.blind = 1.00;
        self.det_range = 200.0;
        self.cube_len = 1500.0;
        self.extrinsic_est_en = false;
        self.max_iteration = 3;
    }

    pub fn set_mid360_factory_extrinsics(&mut self) {
        self.extrinsic_t = [-0.011, -0.02329, 0.04412];
        self.extrinsic_r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    }

    pub fn set_identity_extrinsics(&mut self) {
        self.extrinsic_t = [0.0, 0.0, 0.0];
        self.extrinsic_r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ExportConfig {
    pub output_dir: String,
    pub format: MapFormat,
    pub auto_save_on_stop: bool,
    pub save_trajectory: bool,
    pub apply_z_clip_on_export: bool,
}

impl Default for ExportConfig {
    fn default() -> Self {
        Self {
            output_dir: app_root_dir()
                .join("maps")
                .to_string_lossy()
                .to_string(),
            format: MapFormat::PlyBinary,
            auto_save_on_stop: true,
            save_trajectory: true,
            apply_z_clip_on_export: false,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ViewConfig {
    pub color_mode: ColorMode,
    pub point_size: f32,
    pub color_z_min: f32,
    pub color_z_max: f32,
    pub auto_color_range: bool,
    pub z_clip_enabled: bool,
    pub z_clip_min: f32,
    pub z_clip_max: f32,
    pub show_grid: bool,
    pub show_axes: bool,
    pub show_trajectory: bool,
    pub show_loop_closures: bool,
    pub show_sensor_pose: bool,
    pub follow_sensor: bool,
    pub grid_extent: i32,
}

impl Default for ViewConfig {
    fn default() -> Self {
        Self {
            color_mode: ColorMode::HeightTurbo,
            point_size: 2.5,
            color_z_min: -1.5,
            color_z_max: 4.0,
            auto_color_range: true,
            z_clip_enabled: false,
            z_clip_min: -2.0,
            z_clip_max: 2.5,
            show_grid: true,
            show_axes: true,
            show_trajectory: true,
            show_loop_closures: true,
            show_sensor_pose: true,
            follow_sensor: false,
            grid_extent: 25,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SimConfig {
    pub duration: f64,
    pub radius: f64,
    pub omega: f64,
    pub height: f64,
    pub points_per_scan: usize,
    pub realtime_pacing: bool,
}

impl Default for SimConfig {
    fn default() -> Self {
        Self {
            duration: 25.0,
            radius: 5.0,
            omega: 0.25,
            height: 1.2,
            points_per_scan: 1800,
            realtime_pacing: true,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SlamConfig {
    pub enabled: bool,
    pub keyframe_dist_m: f64,
    pub keyframe_angle_deg: f64,
    pub loop_closure_enabled: bool,
    pub loop_search_radius_m: f64,
    pub loop_min_kf_gap: usize,
    pub loop_max_icp_rmse: f64,
    pub loop_min_fitness: f64,
    pub auto_relocalize: bool,
}

impl Default for SlamConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            keyframe_dist_m: 0.60,
            keyframe_angle_deg: 20.0,
            loop_closure_enabled: true,
            loop_search_radius_m: 3.5,
            loop_min_kf_gap: 20,
            loop_max_icp_rmse: 0.05,
            loop_min_fitness: 0.58,
            auto_relocalize: true,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct DynamicFilterConfig {
    pub enabled: bool,
    pub live_carving: bool,
    pub min_clear_obs: u16,
    pub clear_ratio: f32,
    pub max_carve_range_m: f32,
    pub stop_margin_m: f32,
    pub rays_per_frame: usize,
}

impl Default for DynamicFilterConfig {
    fn default() -> Self {
        Self {
            enabled: true,
            live_carving: true,
            min_clear_obs: 3,
            clear_ratio: 1.5,
            max_carve_range_m: 15.0,
            stop_margin_m: 0.28,
            rays_per_frame: 1000,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct AppConfig {
    pub config_version: u32,
    pub livox: LivoxNetConfig,
    pub lio: FastLioParams,
    pub slam: SlamConfig,
    pub dynamic_filter: DynamicFilterConfig,
    pub export: ExportConfig,
    pub view: ViewConfig,
    pub sim: SimConfig,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            config_version: CURRENT_CONFIG_VERSION,
            livox: LivoxNetConfig::default(),
            lio: FastLioParams::default(),
            slam: SlamConfig::default(),
            dynamic_filter: DynamicFilterConfig::default(),
            export: ExportConfig::default(),
            view: ViewConfig::default(),
            sim: SimConfig::default(),
        }
    }
}

impl AppConfig {
    pub fn default_settings_path() -> PathBuf {
        app_root_dir().join("livox_mapping_settings.json")
    }

    pub fn load_or_default() -> Self {
        let p = Self::default_settings_path();
        if let Ok(txt) = std::fs::read_to_string(&p) {
            if let Ok(mut cfg) = serde_json::from_str::<Self>(&txt) {
                // Migrate older settings with unstable tracking / loose loop-closure params
                if cfg.config_version < 2 {
                    cfg.lio.apply_balanced_mid360();
                    cfg.lio.set_mid360_factory_extrinsics();
                    cfg.livox.use_hardware_timestamps = true;
                    cfg.livox.strict_tag_filter = true;
                }
                if cfg.config_version < 3 {
                    cfg.slam = SlamConfig::default();
                    cfg.config_version = CURRENT_CONFIG_VERSION;
                }
                return cfg;
            }
        }
        let mut cfg = Self::default();
        let json_path = PathBuf::from(&cfg.livox.config_json_path);
        if json_path.exists() {
            let _ = cfg.livox.load_from_sdk2_json(&json_path);
        }
        cfg
    }

    pub fn save_to(&self, path: &Path) -> Result<(), String> {
        if let Some(parent) = path.parent() {
            if !parent.as_os_str().is_empty() {
                std::fs::create_dir_all(parent)
                    .map_err(|e| format!("create settings dir: {e}"))?;
            }
        }
        let txt = serde_json::to_string_pretty(self).map_err(|e| format!("serialize: {e}"))?;
        std::fs::write(path, txt).map_err(|e| format!("write settings: {e}"))
    }
}

/// Detect local IPv4 addresses on Linux (`ip -4 -o addr show`) for convenient Host IP selection.
pub fn detect_local_ipv4s() -> Vec<(String, String)> {
    let mut out = Vec::new();
    if let Ok(output) = std::process::Command::new("ip")
        .args(["-4", "-o", "addr", "show"])
        .output()
    {
        if output.status.success() {
            let s = String::from_utf8_lossy(&output.stdout);
            for line in s.lines() {
                let parts: Vec<&str> = line.split_whitespace().collect();
                if parts.len() >= 4 {
                    let iface = parts[1];
                    if iface == "lo" {
                        continue;
                    }
                    if let Some(ip) = parts[3].split('/').next() {
                        out.push((iface.to_string(), ip.to_string()));
                    }
                }
            }
        }
    }
    out
}
