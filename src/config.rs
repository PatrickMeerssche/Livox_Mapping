use std::path::{Path, PathBuf};

use fast_lio::laser_mapping::LioConfig;
use fast_lio::types::{LidarType, TimeUnit};
use serde::{Deserialize, Serialize};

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
#[serde(rename_all = "snake_case")]
pub enum MapFormat {
    #[serde(alias = "PcdAscii")]
    PcdAscii,
    #[serde(alias = "PcdBinary")]
    PcdBinary,
    #[serde(alias = "PlyAscii")]
    PlyAscii,
    #[serde(alias = "PlyBinary")]
    PlyBinary,
    #[serde(alias = "Xyz")]
    Xyz,
}

impl MapFormat {
    #[allow(dead_code)]
    pub const ALL: [MapFormat; 5] = [
        MapFormat::PcdAscii,
        MapFormat::PcdBinary,
        MapFormat::PlyAscii,
        MapFormat::PlyBinary,
        MapFormat::Xyz,
    ];

    #[allow(dead_code)]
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

    pub fn from_path_ext(path: &Path, fallback: Self) -> Self {
        match path
            .extension()
            .and_then(|s| s.to_str())
            .map(|s| s.to_ascii_lowercase())
            .as_deref()
        {
            Some("pcd") => match fallback {
                MapFormat::PcdAscii => MapFormat::PcdAscii,
                _ => MapFormat::PcdBinary,
            },
            Some("ply") => match fallback {
                MapFormat::PlyAscii => MapFormat::PlyAscii,
                _ => MapFormat::PlyBinary,
            },
            Some("xyz") => MapFormat::Xyz,
            _ => fallback,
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
    #[allow(dead_code)]
    pub const ALL: [ColorMode; 5] = [
        ColorMode::HeightTurbo,
        ColorMode::HeightViridis,
        ColorMode::Intensity,
        ColorMode::Distance,
        ColorMode::SolidCyan,
    ];

    #[allow(dead_code)]
    pub fn label(self) -> &'static str {
        match self {
            Self::HeightTurbo => "Height (Turbo)",
            Self::HeightViridis => "Height (Viridis)",
            Self::Intensity => "Reflectivity / Intensity",
            Self::Distance => "Distance from Origin",
            Self::SolidCyan => "Solid Cyan",
        }
    }

    #[allow(dead_code)]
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

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RunMode {
    Mapping,
    Preview,
    Sim,
}

impl RunMode {
    pub fn parse_str(s: &str) -> Option<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "mapping" | "live" | "live_mapping" | "slam" => Some(Self::Mapping),
            "preview" | "live_preview" => Some(Self::Preview),
            "sim" | "sim_demo" | "simulation" => Some(Self::Sim),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Mapping => "mapping",
            Self::Preview => "preview",
            Self::Sim => "sim",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InputSource {
    LivoxSdk2,
    Ros2Topics,
}

impl InputSource {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::LivoxSdk2 => "livox_sdk2",
            Self::Ros2Topics => "ros2_topics",
        }
    }
}

// ============================================================================
// Master Environment Configuration (`config.yaml`)
// ============================================================================

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct RuntimeConfig {
    pub headless: bool,
    pub auto_start: bool,
    pub mode: RunMode,
    pub input_source: InputSource,
}

impl Default for RuntimeConfig {
    fn default() -> Self {
        Self {
            headless: true,
            auto_start: true,
            mode: RunMode::Mapping,
            input_source: InputSource::LivoxSdk2,
        }
    }
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct PortSet {
    pub cmd: u16,
    pub push: u16,
    pub point: u16,
    pub imu: u16,
    pub log: u16,
}

impl Default for PortSet {
    fn default() -> Self {
        Self {
            cmd: 56100,
            push: 56200,
            point: 56300,
            imu: 56400,
            log: 56500,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct NetworkConfig {
    pub host_ip: String,
    pub multicast_ip: String,
    pub lidar_ports: PortSet,
    pub host_ports: PortSet,
}

impl Default for NetworkConfig {
    fn default() -> Self {
        Self {
            host_ip: "auto".to_string(),
            multicast_ip: "224.1.1.5".to_string(),
            lidar_ports: PortSet {
                cmd: 56100,
                push: 56200,
                point: 56300,
                imu: 56400,
                log: 56500,
            },
            host_ports: PortSet {
                cmd: 56101,
                push: 56201,
                point: 56301,
                imu: 56401,
                log: 56501,
            },
        }
    }
}

impl NetworkConfig {
    /// Resolve `host_ip` to an actual local IPv4 address bound on this machine.
    ///
    /// - If `host_ip` is `"auto"` / empty, automatically selects the local `192.168.1.x`
    ///   (Mid-360 default subnet) interface, or the first wired Ethernet / non-VPN IPv4.
    /// - If `host_ip` is set to a specific IP that is NOT assigned on this machine,
    ///   falls back to an active `192.168.1.x` interface (with an explanatory note) so
    ///   Livox-SDK2 does not fail with `bind failed` when moving across hosts/adapters.
    pub fn resolve_effective_host_ip(&self) -> (String, Option<String>) {
        let configured = self.host_ip.trim();
        let locals = detect_local_ipv4s();
        let is_auto = configured.is_empty() || configured.eq_ignore_ascii_case("auto");

        if !is_auto && locals.iter().any(|(_, ip)| ip == configured) {
            return (configured.to_string(), None);
        }

        // Priority: wired 192.168.1.x -> any 192.168.1.x -> wired non-VPN/virtual -> any non-VPN/virtual
        let is_wired = |iface: &str| iface.starts_with("en") || iface.starts_with("eth");
        let is_cgnat = |ip: &str| {
            let mut it = ip.split('.').filter_map(|s| s.parse::<u8>().ok());
            matches!((it.next(), it.next()), (Some(100), Some(b)) if (64..=127).contains(&b))
        };
        let is_vpn_or_virtual = |iface: &str, ip: &str| {
            iface.starts_with("tailscale")
                || iface.starts_with("wg")
                || iface.starts_with("tun")
                || iface.starts_with("tap")
                || iface.starts_with("docker")
                || iface.starts_with("br-")
                || iface.starts_with("virbr")
                || iface.starts_with("veth")
                || iface.starts_with("podman")
                || iface.starts_with("cni")
                || iface.starts_with("zt")
                || ip.starts_with("169.254.")
                || is_cgnat(ip)
        };

        let pick = locals
            .iter()
            .find(|(ifn, ip)| is_wired(ifn) && ip.starts_with("192.168.1."))
            .or_else(|| locals.iter().find(|(_, ip)| ip.starts_with("192.168.1.")))
            .or_else(|| {
                locals
                    .iter()
                    .find(|(ifn, ip)| is_wired(ifn) && !is_vpn_or_virtual(ifn, ip))
            })
            .or_else(|| locals.iter().find(|(ifn, ip)| !is_vpn_or_virtual(ifn, ip)))
            .or_else(|| locals.first());

        if let Some((iface, ip)) = pick {
            let note = if is_auto {
                format!("Auto-selected host_ip={ip} on interface '{iface}'")
            } else {
                let avail = locals
                    .iter()
                    .map(|(n, a)| format!("{n}:{a}"))
                    .collect::<Vec<_>>()
                    .join(", ");
                format!(
                    "Configured host_ip='{configured}' is not assigned on this host (available: [{avail}]); using '{ip}' ({iface})"
                )
            };
            (ip.clone(), Some(note))
        } else {
            let fallback = if is_auto {
                "192.168.1.5".to_string()
            } else {
                configured.to_string()
            };
            (
                fallback,
                Some("No active non-loopback IPv4 interfaces detected — verify Ethernet link to Mid-360".to_string()),
            )
        }
    }

    /// Synthesize Livox-SDK2's required JSON payload from YAML network settings.
    pub fn to_sdk2_json_with_ip(&self, effective_host_ip: &str) -> String {
        let obj = serde_json::json!({
            "MID360": {
                "lidar_net_info": {
                    "cmd_data_port": self.lidar_ports.cmd,
                    "push_msg_port": self.lidar_ports.push,
                    "point_data_port": self.lidar_ports.point,
                    "imu_data_port": self.lidar_ports.imu,
                    "log_data_port": self.lidar_ports.log
                },
                "host_net_info": [
                    {
                        "host_ip": effective_host_ip,
                        "multicast_ip": self.multicast_ip,
                        "cmd_data_port": self.host_ports.cmd,
                        "push_msg_port": self.host_ports.push,
                        "point_data_port": self.host_ports.point,
                        "imu_data_port": self.host_ports.imu,
                        "log_data_port": self.host_ports.log
                    }
                ]
            }
        });
        serde_json::to_string_pretty(&obj).unwrap_or_default()
    }

    /// Write an ephemeral runtime SDK2 JSON file in private runtime/temp dir so users only manage YAML.
    pub fn write_runtime_sdk2_json(&self) -> Result<(PathBuf, String, Option<String>), String> {
        use std::sync::atomic::{AtomicU64, Ordering};
        static SDK2_JSON_SEQ: AtomicU64 = AtomicU64::new(0);
        let (effective_ip, note) = self.resolve_effective_host_ip();
        let base_dir = std::env::var_os("XDG_RUNTIME_DIR")
            .map(PathBuf::from)
            .filter(|p| p.is_dir())
            .unwrap_or_else(std::env::temp_dir);
        let seq = SDK2_JSON_SEQ.fetch_add(1, Ordering::Relaxed);
        let path = base_dir.join(format!(
            "livox_mapping_sdk2_{}_{}.json",
            std::process::id(),
            seq
        ));
        std::fs::write(&path, self.to_sdk2_json_with_ip(&effective_ip))
            .map_err(|e| format!("Failed to write runtime SDK2 JSON {}: {e}", path.display()))?;
        Ok((path, effective_ip, note))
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
    pub allow_arbitrary_save_paths: bool,
}

impl Default for ExportConfig {
    fn default() -> Self {
        Self {
            output_dir: "./maps".to_string(),
            format: MapFormat::PlyBinary,
            auto_save_on_stop: true,
            save_trajectory: true,
            apply_z_clip_on_export: false,
            allow_arbitrary_save_paths: false,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct LoggingConfig {
    pub log_dir: String,
    pub terminal_level: String,
    pub file_level: String,
    pub telemetry_interval_secs: f64,
    pub max_log_files: usize,
}

impl Default for LoggingConfig {
    fn default() -> Self {
        Self {
            log_dir: "./logs".to_string(),
            terminal_level: "info".to_string(),
            file_level: "debug".to_string(),
            telemetry_interval_secs: 2.0,
            max_log_files: 20,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Ros2Frames {
    pub map: String,
    pub odom: String,
    pub base_link: String,
    pub lidar: String,
    pub publish_tf: bool,
    pub publish_static_extrinsic_tf: bool,
}

impl Default for Ros2Frames {
    fn default() -> Self {
        Self {
            map: "map".to_string(),
            odom: "odom".to_string(),
            base_link: "base_link".to_string(),
            lidar: "livox_frame".to_string(),
            publish_tf: true,
            publish_static_extrinsic_tf: true,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Ros2Rates {
    pub map_cloud_hz: f64,
    pub status_hz: f64,
    pub publish_raw_cloud: bool,
}

impl Default for Ros2Rates {
    fn default() -> Self {
        Self {
            map_cloud_hz: 1.0,
            status_hz: 2.0,
            publish_raw_cloud: false,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Ros2Topics {
    pub cloud_registered: String,
    pub cloud_raw: String,
    pub map_cloud: String,
    pub imu: String,
    pub odometry: String,
    pub pose: String,
    pub path: String,
    pub loop_closures: String,
    pub status: String,
    pub status_text: String,
    pub cmd_ack: String,
    pub in_cloud: String,
    pub in_imu: String,
    pub cmd_control: String,
    pub cmd_profile: String,
    pub cmd_save_map: String,
    pub cmd_mode: String,
    pub cmd_param: String,
}

impl Default for Ros2Topics {
    fn default() -> Self {
        Self {
            cloud_registered: "~/cloud_registered".to_string(),
            cloud_raw: "~/cloud_raw".to_string(),
            map_cloud: "~/map_cloud".to_string(),
            imu: "~/imu".to_string(),
            odometry: "~/odometry".to_string(),
            pose: "~/pose".to_string(),
            path: "~/path".to_string(),
            loop_closures: "~/loop_closures".to_string(),
            status: "~/status".to_string(),
            status_text: "~/status_text".to_string(),
            cmd_ack: "~/cmd/ack".to_string(),
            in_cloud: "/livox/lidar".to_string(),
            in_imu: "/livox/imu".to_string(),
            cmd_control: "~/cmd/control".to_string(),
            cmd_profile: "~/cmd/profile".to_string(),
            cmd_save_map: "~/cmd/save_map".to_string(),
            cmd_mode: "~/cmd/mode".to_string(),
            cmd_param: "~/cmd/param".to_string(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct Ros2Config {
    pub enabled: bool,
    pub node_name: String,
    pub namespace: String,
    pub frames: Ros2Frames,
    pub rates: Ros2Rates,
    pub topics: Ros2Topics,
}

impl Default for Ros2Config {
    fn default() -> Self {
        Self {
            enabled: true,
            node_name: "livox_mapping".to_string(),
            namespace: String::new(),
            frames: Ros2Frames::default(),
            rates: Ros2Rates::default(),
            topics: Ros2Topics::default(),
        }
    }
}

impl Ros2Config {
    /// Expand ROS 2 `~/foo` private topic shorthands per ROS 2 naming rules:
    /// - `namespace == ""` (or `"/"`) -> `/<node_name>/foo`
    /// - `namespace == "/robot1"`     -> `/robot1/<node_name>/foo`
    pub fn resolve_topic(&self, raw: &str) -> String {
        let trimmed = raw.trim();
        let ns = self.namespace.trim().trim_matches('/');
        let node = self.node_name.trim().trim_matches('/');
        if trimmed == "~" {
            return if ns.is_empty() {
                format!("/{node}")
            } else {
                format!("/{ns}/{node}")
            };
        }
        if let Some(rest) = trimmed.strip_prefix("~/") {
            let rest = rest.trim_start_matches('/');
            return if ns.is_empty() {
                format!("/{node}/{rest}")
            } else {
                format!("/{ns}/{node}/{rest}")
            };
        }
        if trimmed.starts_with('/') {
            trimmed.to_string()
        } else if ns.is_empty() {
            format!("/{trimmed}")
        } else {
            format!("/{ns}/{trimmed}")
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

/// Top-level `config.yaml` schema (environment, network, logging, paths, ROS 2, active profile).
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct EnvConfig {
    pub profile: String,
    pub profiles_dir: String,
    pub runtime: RuntimeConfig,
    pub network: NetworkConfig,
    pub export: ExportConfig,
    pub logging: LoggingConfig,
    pub ros2: Ros2Config,
    pub view: ViewConfig,
    pub sim: SimConfig,
}

impl Default for EnvConfig {
    fn default() -> Self {
        Self {
            profile: "balanced_mid360.yaml".to_string(),
            profiles_dir: "./profiles".to_string(),
            runtime: RuntimeConfig::default(),
            network: NetworkConfig::default(),
            export: ExportConfig::default(),
            logging: LoggingConfig::default(),
            ros2: Ros2Config::default(),
            view: ViewConfig::default(),
            sim: SimConfig::default(),
        }
    }
}

// ============================================================================
// Sensor / SLAM Profile Configuration (`profiles/<name>.yaml`)
// ============================================================================

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct SensorParams {
    pub acc_in_g: bool,
    pub use_hardware_timestamps: bool,
    pub strict_tag_filter: bool,
    pub scan_period_ms: f64,
    pub auto_stop_enabled: bool,
    pub auto_stop_secs: f64,
}

impl Default for SensorParams {
    fn default() -> Self {
        Self {
            acc_in_g: true,
            use_hardware_timestamps: true,
            strict_tag_filter: true,
            scan_period_ms: 100.0,
            auto_stop_enabled: false,
            auto_stop_secs: 60.0,
        }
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
    pub filter_size_surf: f32,
    pub filter_size_map: f32,
    pub use_dense_map: bool,
    pub dense_map_voxel: f32,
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
    pub max_speed_mps: f64,
}

impl Default for FastLioParams {
    fn default() -> Self {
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
            max_speed_mps: 8.0,
        }
    }
}

impl FastLioParams {
    pub fn to_lio_config(&self) -> LioConfig {
        let det_range = self.det_range.clamp(5.0, 500.0);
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

    #[allow(dead_code)]
    pub fn set_mid360_factory_extrinsics(&mut self) {
        self.extrinsic_t = [-0.011, -0.02329, 0.04412];
        self.extrinsic_r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
    }

    #[allow(dead_code)]
    pub fn set_identity_extrinsics(&mut self) {
        self.extrinsic_t = [0.0, 0.0, 0.0];
        self.extrinsic_r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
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

/// Complete sensor + SLAM profile loaded from `profiles/<profile>.yaml`.
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(default)]
pub struct ProfileConfig {
    pub name: String,
    pub description: String,
    pub sensor: SensorParams,
    pub lio: FastLioParams,
    pub slam: SlamConfig,
    pub dynamic_filter: DynamicFilterConfig,
}

impl Default for ProfileConfig {
    fn default() -> Self {
        Self {
            name: "Balanced Mid-360".to_string(),
            description: "Default 8 cm dense map with 30 cm tracking ikd-Tree".to_string(),
            sensor: SensorParams::default(),
            lio: FastLioParams::default(),
            slam: SlamConfig::default(),
            dynamic_filter: DynamicFilterConfig::default(),
        }
    }
}

// ============================================================================
// Combined Runtime AppConfig (EnvConfig + Active ProfileConfig)
// ============================================================================

#[derive(Clone, Debug)]
pub struct AppConfig {
    pub config_path: PathBuf,
    pub profile_path: PathBuf,
    pub env: EnvConfig,
    pub profile: ProfileConfig,
}

impl Default for AppConfig {
    fn default() -> Self {
        let root = app_root_dir();
        let env = EnvConfig::default();
        let profile_path = root.join("profiles").join(&env.profile);
        Self {
            config_path: root.join("config.yaml"),
            profile_path,
            env,
            profile: ProfileConfig::default(),
        }
    }
}

impl AppConfig {
    pub fn default_config_path() -> PathBuf {
        app_root_dir().join("config.yaml")
    }

    /// Resolve a relative path in `config.yaml` relative to the directory containing `config.yaml`.
    pub fn resolve_path(&self, raw: &str) -> PathBuf {
        let p = PathBuf::from(raw);
        if p.is_absolute() {
            return p;
        }
        let base = self
            .config_path
            .parent()
            .filter(|d| !d.as_os_str().is_empty())
            .map(Path::to_path_buf)
            .unwrap_or_else(app_root_dir);
        base.join(p)
    }

    /// Resolve a relative writable runtime directory (`maps/`, `logs/`).
    /// When `config.yaml` lives inside a ROS 2 colcon `install/.../share/` prefix or a read-only
    /// system directory (`/opt/ros/...`, `/usr/...`), resolve relative paths against the user's
    /// working directory (or `$HOME/.local/share/livox_mapping`) so colcon cleans never delete
    /// user maps/logs and read-only installs never fail with `EACCES`.
    fn resolve_writable_dir(&self, raw: &str) -> PathBuf {
        let p = PathBuf::from(raw);
        if p.is_absolute() {
            return p;
        }
        let cfg_parent = self
            .config_path
            .parent()
            .filter(|d| !d.as_os_str().is_empty())
            .map(Path::to_path_buf)
            .unwrap_or_else(app_root_dir);
        let s = cfg_parent.to_string_lossy();
        let in_install_share = s.contains("/install/")
            || s.contains("/share/livox_mapping")
            || s.starts_with("/opt/")
            || s.starts_with("/usr/");
        if !in_install_share {
            return cfg_parent.join(p);
        }
        if let Ok(cwd) = std::env::current_dir() {
            let cs = cwd.to_string_lossy();
            if !cs.starts_with("/opt/") && !cs.starts_with("/usr/") && cs != "/" {
                return cwd.join(p);
            }
        }
        if let Some(home) = std::env::var_os("HOME") {
            return PathBuf::from(home)
                .join(".local/share/livox_mapping")
                .join(p);
        }
        std::env::temp_dir().join("livox_mapping").join(p)
    }

    pub fn profiles_dir_path(&self) -> PathBuf {
        self.resolve_path(&self.env.profiles_dir)
    }

    pub fn output_dir_path(&self) -> PathBuf {
        self.resolve_writable_dir(&self.env.export.output_dir)
    }

    pub fn log_dir_path(&self) -> PathBuf {
        self.resolve_writable_dir(&self.env.logging.log_dir)
    }

    /// Validate a profile filename strictly as a single basename (no `/` or `..`).
    fn validate_profile_basename(name: &str) -> Result<String, String> {
        let trimmed = name.trim();
        if trimmed.is_empty() {
            return Err("Profile name cannot be empty".to_string());
        }
        if trimmed.contains('/') || trimmed.contains('\\') || trimmed.contains("..") {
            return Err(format!(
                "Invalid profile name '{trimmed}': must be a filename inside profiles/ (no '/' or '..')"
            ));
        }
        Ok(trimmed.to_string())
    }

    /// Reload a profile strictly from inside `profiles_dir` (safe for untrusted ROS 2 topic input).
    pub fn reload_profile_safe(&mut self, profile_name: &str) -> Result<PathBuf, String> {
        let clean = Self::validate_profile_basename(profile_name)?;
        self.reload_profile(&clean)
    }

    /// Resolve and validate a target path for ROS 2 `~/cmd/save_map`.
    /// Rejects `..` traversal, requires a supported point-cloud extension (`.ply`/`.pcd`/`.xyz`),
    /// and restricts writes to `output_dir` or the OS temp dir unless `allow_arbitrary_save_paths` is true.
    pub fn resolve_safe_save_target(&self, raw: &str) -> Result<PathBuf, String> {
        use std::path::Component;
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return Err("Empty save target".to_string());
        }
        let req = PathBuf::from(trimmed);
        for comp in req.components() {
            if matches!(comp, Component::ParentDir) {
                return Err(format!("Rejected path traversal ('..') in save path '{trimmed}'"));
            }
        }
        let ext = req
            .extension()
            .and_then(|e| e.to_str())
            .map(|s| s.to_ascii_lowercase())
            .unwrap_or_default();
        if !matches!(ext.as_str(), "ply" | "pcd" | "xyz") {
            return Err(format!(
                "Unsupported map extension for '{trimmed}' (must end in .ply, .pcd, or .xyz)"
            ));
        }
        let out_dir = self.output_dir_path();
        let resolved = if req.is_absolute() {
            req
        } else {
            out_dir.join(req)
        };
        if !self.env.export.allow_arbitrary_save_paths {
            let tmp_dir = std::env::temp_dir();
            let in_out = resolved.starts_with(&out_dir);
            let in_tmp = resolved.starts_with(&tmp_dir);
            if !in_out && !in_tmp {
                return Err(format!(
                    "Save path '{}' is outside output_dir ({}) and temp dir (set export.allow_arbitrary_save_paths: true to allow)",
                    resolved.display(),
                    out_dir.display()
                ));
            }
        }
        Ok(resolved)
    }

    /// Load `config.yaml` (creating default if missing) and the selected profile from `profiles/`.
    pub fn load(config_path: Option<&Path>, profile_override: Option<&str>) -> Result<Self, String> {
        let cfg_path = config_path
            .map(Path::to_path_buf)
            .unwrap_or_else(Self::default_config_path);

        let mut env = if cfg_path.exists() {
            let txt = std::fs::read_to_string(&cfg_path)
                .map_err(|e| format!("Failed to read {}: {e}", cfg_path.display()))?;
            serde_yaml::from_str::<EnvConfig>(&txt)
                .map_err(|e| format!("Invalid YAML in {}: {e}", cfg_path.display()))?
        } else {
            let default_env = EnvConfig::default();
            // Create a starter config.yaml so the user can edit it immediately
            if let Ok(yaml) = serde_yaml::to_string(&default_env) {
                let _ = write_atomic_text(&cfg_path, &yaml);
            }
            default_env
        };

        if let Some(p_ovr) = profile_override {
            let trimmed = p_ovr.trim();
            if !trimmed.is_empty() {
                env.profile = trimmed.to_string();
            }
        }

        let mut app = Self {
            config_path: cfg_path,
            profile_path: PathBuf::new(),
            env,
            profile: ProfileConfig::default(),
        };

        let profile_name = app.env.profile.clone();
        app.reload_profile(&profile_name)?;
        Ok(app)
    }

    /// Load a profile by filename (inside `profiles_dir`) or explicit file path.
    pub fn reload_profile(&mut self, profile_name: &str) -> Result<PathBuf, String> {
        let name = profile_name.trim();
        if name.is_empty() {
            return Err("Profile name cannot be empty".to_string());
        }
        let candidate = PathBuf::from(name);
        let path = if candidate.is_absolute() || candidate.exists() {
            candidate
        } else {
            let dir = self.profiles_dir_path();
            let direct = dir.join(name);
            if direct.exists() {
                direct
            } else if !name.ends_with(".yaml") && !name.ends_with(".yml") {
                let with_ext = dir.join(format!("{name}.yaml"));
                if with_ext.exists() {
                    with_ext
                } else {
                    direct
                }
            } else {
                direct
            }
        };

        if !path.exists() {
            let avail = self.list_available_profiles().join(", ");
            return Err(format!(
                "Profile '{}' not found at {} (available in {}: [{}])",
                name,
                path.display(),
                self.profiles_dir_path().display(),
                avail
            ));
        }

        let txt = std::fs::read_to_string(&path)
            .map_err(|e| format!("Failed to read profile {}: {e}", path.display()))?;
        let prof = serde_yaml::from_str::<ProfileConfig>(&txt)
            .map_err(|e| format!("Invalid YAML in profile {}: {e}", path.display()))?;

        self.env.profile = path
            .file_name()
            .map(|s| s.to_string_lossy().to_string())
            .unwrap_or_else(|| name.to_string());
        self.profile_path = path.clone();
        self.profile = prof;
        Ok(path)
    }

    /// List all `.yaml` / `.yml` profile filenames in `profiles_dir`, sorted alphabetically.
    pub fn list_available_profiles(&self) -> Vec<String> {
        let dir = self.profiles_dir_path();
        let Ok(entries) = std::fs::read_dir(&dir) else {
            return Vec::new();
        };
        let mut names: Vec<String> = entries
            .flatten()
            .filter_map(|e| {
                let p = e.path();
                if !p.is_file() {
                    return None;
                }
                let ext = p.extension()?.to_str()?.to_ascii_lowercase();
                if ext == "yaml" || ext == "yml" {
                    p.file_name().map(|n| n.to_string_lossy().to_string())
                } else {
                    None
                }
            })
            .collect();
        names.sort();
        names
    }

    #[cfg_attr(not(feature = "gui"), allow(dead_code))]
    pub fn save_env(&self) -> Result<(), String> {
        let yaml =
            serde_yaml::to_string(&self.env).map_err(|e| format!("Serialize config.yaml: {e}"))?;
        write_atomic_text(&self.config_path, &yaml)
    }

    #[cfg_attr(not(feature = "gui"), allow(dead_code))]
    pub fn save_profile(&mut self, custom_filename: Option<&str>) -> Result<PathBuf, String> {
        let path = match custom_filename {
            Some(name) if !name.trim().is_empty() => {
                let mut fname = Self::validate_profile_basename(name)?;
                if !fname.ends_with(".yaml") && !fname.ends_with(".yml") {
                    fname.push_str(".yaml");
                }
                self.profiles_dir_path().join(fname)
            }
            _ => {
                if !self.profile_path.as_os_str().is_empty() {
                    self.profile_path.clone()
                } else {
                    self.profiles_dir_path().join(&self.env.profile)
                }
            }
        };
        let yaml = serde_yaml::to_string(&self.profile)
            .map_err(|e| format!("Serialize profile YAML: {e}"))?;
        write_atomic_text(&path, &yaml)?;
        self.profile_path = path.clone();
        if let Some(fname) = path.file_name() {
            self.env.profile = fname.to_string_lossy().to_string();
        }
        Ok(path)
    }

    /// Apply a flat `key: value` or nested YAML patch (used by ROS 2 `~/cmd/param`).
    /// Deep-merges nested mappings (never wiping sibling fields) and rejects unknown/typoed keys.
    pub fn apply_yaml_patch(&mut self, patch_yaml: &str) -> Result<String, String> {
        let val: serde_yaml::Value = serde_yaml::from_str(patch_yaml)
            .map_err(|e| format!("Invalid YAML patch: {e}"))?;
        let Some(map) = val.as_mapping() else {
            return Err("YAML patch must be a key: value mapping".to_string());
        };
        if map.is_empty() {
            return Err("YAML patch is empty".to_string());
        }

        let mut env_val =
            serde_yaml::to_value(&self.env).map_err(|e| format!("Internal env encode: {e}"))?;
        let mut prof_val = serde_yaml::to_value(&self.profile)
            .map_err(|e| format!("Internal profile encode: {e}"))?;

        let mut applied = Vec::new();
        for (k, v) in map {
            let Some(ks) = k.as_str() else {
                return Err("YAML patch keys must be strings".to_string());
            };
            let parts: Vec<&str> = ks.split('.').filter(|s| !s.is_empty()).collect();
            if parts.is_empty() {
                continue;
            }
            let target = match parts[0] {
                "sensor" | "lio" | "slam" | "dynamic_filter" | "name" | "description" => {
                    &mut prof_val
                }
                "runtime" | "network" | "export" | "logging" | "ros2" | "view" | "sim"
                | "profile" | "profiles_dir" => &mut env_val,
                other => {
                    return Err(format!("Unknown config section '{other}' in key '{ks}'"));
                }
            };
            merge_existing_yaml_path(target, &parts, v.clone(), &mut applied, "")?;
        }
        if applied.is_empty() {
            return Err("YAML patch contained no valid parameter keys".to_string());
        }

        let new_env: EnvConfig = serde_yaml::from_value(env_val)
            .map_err(|e| format!("Patched env config invalid: {e}"))?;
        let new_prof: ProfileConfig = serde_yaml::from_value(prof_val)
            .map_err(|e| format!("Patched profile config invalid: {e}"))?;
        self.env = new_env;
        self.profile = new_prof;
        Ok(format!("Updated keys: {}", applied.join(", ")))
    }
}

/// Deep-merge `new_val` into an EXISTING YAML key path, rejecting unknown/typoed keys.
fn merge_existing_yaml_path(
    root: &mut serde_yaml::Value,
    path: &[&str],
    new_val: serde_yaml::Value,
    applied: &mut Vec<String>,
    prefix: &str,
) -> Result<(), String> {
    if path.is_empty() {
        return Ok(());
    }
    let key_str = path[0];
    let full_key = if prefix.is_empty() {
        key_str.to_string()
    } else {
        format!("{prefix}.{key_str}")
    };
    let key = serde_yaml::Value::String(key_str.to_string());
    let Some(m) = root.as_mapping_mut() else {
        return Err(format!("Cannot index '{full_key}' on non-mapping"));
    };
    let Some(existing) = m.get_mut(&key) else {
        return Err(format!("Unknown parameter '{full_key}'"));
    };

    if path.len() == 1 {
        if let (Some(_), Some(new_map)) = (existing.as_mapping(), new_val.as_mapping()) {
            if new_map.is_empty() {
                return Err(format!("Empty mapping for '{full_key}'"));
            }
            for (nk, nv) in new_map {
                let Some(nks) = nk.as_str() else {
                    return Err(format!("Non-string subkey under '{full_key}'"));
                };
                merge_existing_yaml_path(existing, &[nks], nv.clone(), applied, &full_key)?;
            }
            return Ok(());
        }
        *existing = new_val;
        applied.push(full_key);
        return Ok(());
    }

    merge_existing_yaml_path(existing, &path[1..], new_val, applied, &full_key)
}

fn write_atomic_text(path: &Path, content: &str) -> Result<(), String> {
    use std::sync::atomic::{AtomicU64, Ordering};
    static TMP_SEQ: AtomicU64 = AtomicU64::new(0);
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("Create dir {}: {e}", parent.display()))?;
        }
    }
    let mut tmp_name = path
        .file_name()
        .map(|s| s.to_os_string())
        .unwrap_or_else(|| std::ffi::OsString::from("config.yaml"));
    let seq = TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    tmp_name.push(format!(".{}.{}.tmp", std::process::id(), seq));
    let tmp = path.with_file_name(tmp_name);
    std::fs::write(&tmp, content).map_err(|e| format!("Write {}: {e}", tmp.display()))?;
    std::fs::rename(&tmp, path).map_err(|e| {
        let _ = std::fs::remove_file(&tmp);
        format!("Rename to {}: {e}", path.display())
    })
}

/// Detect active (UP) local IPv4 addresses on Linux (`ip -4 -o addr show up`) for Host IP selection.
#[allow(dead_code)]
pub fn detect_local_ipv4s() -> Vec<(String, String)> {
    let mut out = Vec::new();
    let ip_bins = ["ip", "/usr/sbin/ip", "/sbin/ip"];
    let mut cmd_out = None;
    for bin in ip_bins {
        if let Ok(output) = std::process::Command::new(bin)
            .args(["-4", "-o", "addr", "show", "up"])
            .output()
        {
            if output.status.success() {
                cmd_out = Some(output);
                break;
            }
        }
    }
    if let Some(output) = cmd_out {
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
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn repo_yaml_config_and_all_profiles_parse_cleanly() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let cfg_path = root.join("config.yaml");
        let mut cfg = AppConfig::load(Some(&cfg_path), None).expect("load repo config.yaml");
        let profiles = cfg.list_available_profiles();
        assert!(profiles.len() >= 4, "expected >=4 default profiles, got {profiles:?}");
        assert!(
            profiles.contains(&cfg.env.profile),
            "active profile '{}' not found in {profiles:?}",
            cfg.env.profile
        );
        assert!(cfg.env.runtime.headless);
        assert!(cfg.env.runtime.auto_start);

        for p in &profiles {
            cfg.reload_profile(p).unwrap_or_else(|e| panic!("profile {p} failed: {e}"));
        }
        cfg.reload_profile("indoor_high_detail.yaml").expect("load indoor_high_detail.yaml");
        assert!((cfg.profile.lio.dense_map_voxel - 0.04).abs() < 1e-6);

        // Verify ROS 2 topic resolution (with and without namespace)
        assert_eq!(
            cfg.env.ros2.resolve_topic("~/cloud_registered"),
            "/livox_mapping/cloud_registered"
        );
        assert_eq!(cfg.env.ros2.resolve_topic("/livox/lidar"), "/livox/lidar");
        let mut ns_ros = cfg.env.ros2.clone();
        ns_ros.namespace = "/robot1".to_string();
        assert_eq!(
            ns_ros.resolve_topic("~/map_cloud"),
            "/robot1/livox_mapping/map_cloud"
        );

        // Verify live YAML patching (flat + nested deep-merge preserves sibling keys + rejects typos)
        let orig_blind = cfg.profile.lio.blind;
        cfg.apply_yaml_patch("dynamic_filter.enabled: false\nexport.auto_save_on_stop: false")
            .expect("apply flat patch");
        assert!(!cfg.profile.dynamic_filter.enabled);
        assert!(!cfg.env.export.auto_save_on_stop);

        cfg.apply_yaml_patch("lio:\n  dense_map_voxel: 0.05")
            .expect("apply nested deep merge");
        assert!((cfg.profile.lio.dense_map_voxel - 0.05).abs() < 1e-6);
        assert!(
            (cfg.profile.lio.blind - orig_blind).abs() < 1e-6,
            "nested patch must preserve sibling lio fields"
        );
        assert!(
            cfg.apply_yaml_patch("lio.dense_map_voxle: 0.05").is_err(),
            "typoed key must be rejected"
        );
        assert!(cfg.apply_yaml_patch("{}").is_err(), "empty patch must fail");

        // Verify path traversal guards for untrusted ROS 2 topic inputs
        assert!(cfg.reload_profile_safe("../config.yaml").is_err());
        assert!(cfg.resolve_safe_save_target("../evil.ply").is_err());
        assert!(cfg.resolve_safe_save_target("/etc/passwd").is_err());
        assert!(cfg.resolve_safe_save_target("/tmp/test_map.ply").is_ok());
    }
}
