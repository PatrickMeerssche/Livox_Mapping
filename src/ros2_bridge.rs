//! High-performance native ROS 2 Humble bridge powered by `r2r` (direct C `rcl` + DDS).
//!
//! - Publishes every data stream on its own configurable topic (`cloud_registered`,
//!   `cloud_raw`, `map_cloud`, `imu`, `odometry`, `pose`, `path`, `loop_closures`,
//!   `status`, `status_text`, `cmd_ack`, plus REP-105 `/tf` and `/tf_static`).
//! - Controls every engine action via ROS 2 topics (`~/cmd/control`, `~/cmd/profile`,
//!   `~/cmd/save_map`, `~/cmd/mode`, `~/cmd/param`) AND standard `std_srvs/Trigger` services
//!   (which await the real execution result asynchronously via `futures::channel::oneshot`).
//! - Supports optional ROS 2 topic sensor input (`in_cloud` PointCloud2 + `in_imu` Imu)
//!   for `ros2 bag` replay and external LiDAR drivers (with self-feedback loop prevention).
//! - Separates high-rate droppable sensor streams (`Imu`, `RawScan`, `RegisteredScan`) from
//!   critical low-rate/control messages (`Ack`, `StaticExtrinsic`, `OdometryAndTf`, `MapCloud`,
//!   `Path`, `LoopMarkers`, `Status`) so DDS backpressure never starves TF, acks, or final maps.

use std::sync::atomic::{AtomicBool, AtomicI8, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use fast_lio::types::{AviaMsg, AviaPointMsg, ImuRaw};
use nalgebra::{Isometry3, Matrix3, Rotation3, UnitQuaternion, Vector3 as NaVec3};

use crate::config::{AppConfig, InputSource, Ros2Config};
use crate::engine::{SessionMode, Telemetry, TrackingHealth};
use crate::io::PointGpu;

/// Control commands arriving from ROS 2 control topics or `std_srvs/Trigger` services.
#[derive(Clone, Debug)]
pub enum ControlCommand {
    Start,
    Stop,
    Pause,
    Resume,
    Clear,
    Optimize,
    Relocalize,
    CleanGhosts,
    ReloadConfig,
    Shutdown,
    SwitchProfile(String),
    SaveMap(String),
    SwitchMode(String),
    PatchParam(String),
}

/// Control request carrying an optional async reply channel (used by `std_srvs/Trigger` services
/// so callers receive the real `success` boolean and message instead of blind `"Dispatched"`).
pub struct ControlRequest {
    pub cmd: ControlCommand,
    #[cfg(feature = "ros2")]
    pub reply_tx: Option<futures::channel::oneshot::Sender<String>>,
    #[cfg(not(feature = "ros2"))]
    #[allow(dead_code)]
    pub reply_tx: Option<()>,
}

impl ControlRequest {
    pub fn fire_and_forget(cmd: ControlCommand) -> Self {
        Self {
            cmd,
            reply_tx: None,
        }
    }

    pub fn respond(self, ack: String) {
        #[cfg(feature = "ros2")]
        if let Some(tx) = self.reply_tx {
            let _ = tx.send(ack);
        }
        #[cfg(not(feature = "ros2"))]
        let _ = ack;
    }
}

/// Inbound sensor packet decoded from ROS 2 topics (`input_source: "ros2_topics"`).
#[derive(Clone, Debug)]
pub enum Ros2SensorPacket {
    Imu(ImuRaw),
    Lidar(AviaMsg, f32),
}

/// Outbound publish payload from mapping worker to ROS 2 thread.
#[allow(dead_code)]
pub enum Ros2OutMsg {
    Imu {
        stamp_sec: f64,
        acc: [f64; 3],
        gyr: [f64; 3],
    },
    RegisteredScan {
        stamp_sec: f64,
        points: Vec<PointGpu>,
    },
    RawScan {
        stamp_sec: f64,
        points: Vec<PointGpu>,
    },
    MapCloud {
        stamp_sec: f64,
        points: Vec<PointGpu>,
    },
    OdometryAndTf {
        stamp_sec: f64,
        odom_pose: Isometry3<f64>,
        odom_to_map: Isometry3<f64>,
        /// World/odom-frame linear velocity from FAST-LIO2 (rotated into `base_link` on publish).
        vel_world: [f64; 3],
        /// Unbiased body-frame angular velocity (rad/s) in `base_link`.
        ang_vel_body: [f64; 3],
        /// Mean point-to-plane ICP residual (m) for pose covariance diagonal.
        res_mean_m: f64,
    },
    Path {
        stamp_sec: f64,
        points: Vec<[f32; 3]>,
    },
    LoopMarkers {
        stamp_sec: f64,
        links: Vec<([f32; 3], [f32; 3])>,
        keyframes: Vec<[f32; 3]>,
    },
    ClearVisuals,
    Status {
        mode: SessionMode,
        profile_name: String,
        telemetry: Telemetry,
    },
    Ack(String),
    StaticExtrinsic {
        extrinsic_t: [f64; 3],
        extrinsic_r: [f64; 9],
    },
}

/// Shared live flags updated whenever profiles/configs change at runtime.
#[derive(Clone)]
struct LiveBridgeParams {
    publish_raw_cloud: Arc<AtomicBool>,
    acc_in_g: Arc<AtomicBool>,
    strict_tag_filter: Arc<AtomicBool>,
    n_scans: Arc<AtomicUsize>,
    /// Latched g-vs-SI auto-detector for inbound ROS 2 IMU: 0=undecided, 1=scale(*g), -1=SI.
    imu_g_latch: Arc<AtomicI8>,
}

impl LiveBridgeParams {
    fn from_cfg(cfg: &AppConfig) -> Self {
        Self {
            publish_raw_cloud: Arc::new(AtomicBool::new(cfg.env.ros2.rates.publish_raw_cloud)),
            acc_in_g: Arc::new(AtomicBool::new(cfg.profile.sensor.acc_in_g)),
            strict_tag_filter: Arc::new(AtomicBool::new(cfg.profile.sensor.strict_tag_filter)),
            n_scans: Arc::new(AtomicUsize::new(cfg.profile.lio.n_scans.max(1))),
            imu_g_latch: Arc::new(AtomicI8::new(0)),
        }
    }

    fn disabled() -> Self {
        Self {
            publish_raw_cloud: Arc::new(AtomicBool::new(false)),
            acc_in_g: Arc::new(AtomicBool::new(true)),
            strict_tag_filter: Arc::new(AtomicBool::new(true)),
            n_scans: Arc::new(AtomicUsize::new(4)),
            imu_g_latch: Arc::new(AtomicI8::new(0)),
        }
    }

    fn sync_from(&self, cfg: &AppConfig) {
        self.publish_raw_cloud
            .store(cfg.env.ros2.rates.publish_raw_cloud, Ordering::Relaxed);
        self.acc_in_g
            .store(cfg.profile.sensor.acc_in_g, Ordering::Relaxed);
        self.strict_tag_filter
            .store(cfg.profile.sensor.strict_tag_filter, Ordering::Relaxed);
        self.n_scans
            .store(cfg.profile.lio.n_scans.max(1), Ordering::Relaxed);
    }
}

/// Thread-safe handle shared between the mapping engine, main controller, and ROS 2 thread.
#[derive(Clone)]
pub struct Ros2Handle {
    /// Bounded lossy queue for high-rate sensor streams (Imu, RawScan, RegisteredScan).
    high_rate_tx: Option<mpsc::SyncSender<Ros2OutMsg>>,
    /// Dedicated reliable queue for TF/Odom, MapCloud, Path, LoopMarkers, Status, Ack, StaticTF.
    ctrl_tx: Option<mpsc::SyncSender<Ros2OutMsg>>,
    sensor_sink: Arc<Mutex<Option<mpsc::Sender<Ros2SensorPacket>>>>,
    live: LiveBridgeParams,
}

impl Ros2Handle {
    pub fn disabled() -> Self {
        Self {
            high_rate_tx: None,
            ctrl_tx: None,
            sensor_sink: Arc::new(Mutex::new(None)),
            live: LiveBridgeParams::disabled(),
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.ctrl_tx.is_some()
    }

    pub fn publish_raw_enabled(&self) -> bool {
        self.high_rate_tx.is_some() && self.live.publish_raw_cloud.load(Ordering::Relaxed)
    }

    /// Propagate live YAML/profile parameter updates to the ROS 2 bridge thread immediately.
    pub fn sync_runtime_config(&self, cfg: &AppConfig) {
        self.live.sync_from(cfg);
    }

    /// Attach or detach the active worker's sensor input channel (for `input_source: "ros2_topics"`).
    pub fn set_sensor_sink(&self, sink: Option<mpsc::Sender<Ros2SensorPacket>>) {
        self.live.imu_g_latch.store(0, Ordering::Relaxed);
        if let Ok(mut g) = self.sensor_sink.lock() {
            *g = sink;
        }
    }

    #[inline]
    pub fn send(&self, msg: Ros2OutMsg) {
        match msg {
            Ros2OutMsg::Imu { .. }
            | Ros2OutMsg::RawScan { .. }
            | Ros2OutMsg::RegisteredScan { .. } => {
                if let Some(tx) = &self.high_rate_tx {
                    let _ = tx.try_send(msg);
                }
            }
            other => {
                if let Some(tx) = &self.ctrl_tx {
                    let _ = tx.try_send(other);
                }
            }
        }
    }

    pub fn publish_ack(&self, msg: impl Into<String>) {
        self.send(Ros2OutMsg::Ack(msg.into()));
    }
}

/// Owned ROS 2 bridge lifecycle guard (stops spinner thread cleanly on drop).
pub struct Ros2Bridge {
    pub handle: Ros2Handle,
    pub cmd_rx: mpsc::Receiver<ControlRequest>,
    stop_flag: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Ros2Bridge {
    pub fn disabled() -> Self {
        let (_tx, rx) = mpsc::channel();
        Self {
            handle: Ros2Handle::disabled(),
            cmd_rx: rx,
            stop_flag: Arc::new(AtomicBool::new(true)),
            thread: None,
        }
    }

    #[cfg(not(feature = "ros2"))]
    pub fn start(cfg: &AppConfig) -> Result<Self, String> {
        if cfg.env.ros2.enabled {
            tracing::warn!(
                "ROS 2 is enabled in config.yaml, but this binary was compiled without the `ros2` feature."
            );
        }
        Ok(Self::disabled())
    }

    #[cfg(feature = "ros2")]
    pub fn start(cfg: &AppConfig) -> Result<Self, String> {
        if !cfg.env.ros2.enabled {
            tracing::info!("ROS 2 bridge disabled in config.yaml (ros2.enabled: false).");
            return Ok(Self::disabled());
        }

        let (cmd_tx, cmd_rx) = mpsc::channel::<ControlRequest>();
        let (high_rate_tx, high_rate_rx) = mpsc::sync_channel::<Ros2OutMsg>(256);
        let (ctrl_tx, ctrl_rx) = mpsc::sync_channel::<Ros2OutMsg>(256);
        let sensor_sink: Arc<Mutex<Option<mpsc::Sender<Ros2SensorPacket>>>> =
            Arc::new(Mutex::new(None));
        let stop_flag = Arc::new(AtomicBool::new(false));
        let live = LiveBridgeParams::from_cfg(cfg);

        let ros_cfg = cfg.env.ros2.clone();
        let extrinsic_t = cfg.profile.lio.extrinsic_t;
        let extrinsic_r = cfg.profile.lio.extrinsic_r;
        let subscribe_sensor_topics = cfg.env.runtime.input_source == InputSource::Ros2Topics;

        let (ready_tx, ready_rx) = mpsc::channel::<Result<(), String>>();
        let sink_clone = sensor_sink.clone();
        let stop_clone = stop_flag.clone();
        let live_clone = live.clone();

        let thread = std::thread::Builder::new()
            .name("livox-ros2-bridge".to_string())
            .spawn(move || {
                ros2_impl::run_ros2_thread(
                    ros_cfg,
                    extrinsic_t,
                    extrinsic_r,
                    subscribe_sensor_topics,
                    live_clone,
                    high_rate_rx,
                    ctrl_rx,
                    cmd_tx,
                    sink_clone,
                    stop_clone,
                    ready_tx,
                );
            })
            .map_err(|e| format!("Failed to spawn ROS 2 thread: {e}"))?;

        match ready_rx.recv_timeout(Duration::from_secs(10)) {
            Ok(Ok(())) => Ok(Self {
                handle: Ros2Handle {
                    high_rate_tx: Some(high_rate_tx),
                    ctrl_tx: Some(ctrl_tx),
                    sensor_sink,
                    live,
                },
                cmd_rx,
                stop_flag,
                thread: Some(thread),
            }),
            Ok(Err(e)) => {
                stop_flag.store(true, Ordering::SeqCst);
                let _ = thread.join();
                Err(e)
            }
            Err(_) => {
                stop_flag.store(true, Ordering::SeqCst);
                let _ = thread.join();
                Err(
                    "Timed out initializing ROS 2 Humble node (is /opt/ros/humble sourced?)"
                        .to_string(),
                )
            }
        }
    }

    pub fn shutdown(&mut self) {
        self.stop_flag.store(true, Ordering::SeqCst);
        if let Some(h) = self.thread.take() {
            let _ = h.join();
        }
    }
}

impl Drop for Ros2Bridge {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/// Current wall-clock time as ROS `(sec, nanosec)`.
#[allow(dead_code)]
pub fn wall_ros_time_sec() -> f64 {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    dur.as_secs() as f64 + dur.subsec_nanos() as f64 * 1e-9
}

#[allow(dead_code)]
fn wall_ros_time() -> (i32, u32) {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    (dur.as_secs() as i32, dur.subsec_nanos())
}

/// Parse a string command sent to `~/cmd/control`.
#[allow(dead_code)]
pub fn parse_control_string(raw: &str) -> Option<ControlCommand> {
    let s = raw.trim();
    if s.is_empty() {
        return None;
    }
    if let Some(rest) = s.strip_prefix("save:") {
        return Some(ControlCommand::SaveMap(rest.trim().to_string()));
    }
    if let Some(rest) = s.strip_prefix("profile:") {
        return Some(ControlCommand::SwitchProfile(rest.trim().to_string()));
    }
    if let Some(rest) = s.strip_prefix("mode:") {
        return Some(ControlCommand::SwitchMode(rest.trim().to_string()));
    }
    match s.to_ascii_lowercase().as_str() {
        "start" => Some(ControlCommand::Start),
        "stop" => Some(ControlCommand::Stop),
        "pause" => Some(ControlCommand::Pause),
        "resume" => Some(ControlCommand::Resume),
        "clear" | "reset" => Some(ControlCommand::Clear),
        "optimize" | "pgo" => Some(ControlCommand::Optimize),
        "relocalize" | "reloc" => Some(ControlCommand::Relocalize),
        "clean_ghosts" | "clean" | "carve" => Some(ControlCommand::CleanGhosts),
        "save" | "save_map" => Some(ControlCommand::SaveMap(String::new())),
        "reload" | "reload_config" => Some(ControlCommand::ReloadConfig),
        "shutdown" | "exit" | "quit" => Some(ControlCommand::Shutdown),
        _ => None,
    }
}

#[cfg(feature = "ros2")]
mod ros2_impl {
    use super::*;
    use futures::channel::oneshot;
    use futures::executor::LocalPool;
    use futures::stream::StreamExt;
    use futures::task::LocalSpawnExt;
    use r2r::builtin_interfaces::msg::Time;
    use r2r::diagnostic_msgs::msg::{DiagnosticArray, DiagnosticStatus, KeyValue};
    use r2r::geometry_msgs::msg::{
        Point, Pose, PoseStamped, Quaternion, Transform, TransformStamped, Twist, Vector3,
    };
    use r2r::nav_msgs::msg::{Odometry, Path as RosPath};
    use r2r::sensor_msgs::msg::{Imu, PointCloud2, PointField};
    use r2r::std_msgs::msg::{ColorRGBA, Header, String as RosString};
    use r2r::std_srvs::srv::Trigger;
    use r2r::tf2_msgs::msg::TFMessage;
    use r2r::visualization_msgs::msg::{Marker, MarkerArray};
    use r2r::QosProfile;

    fn now_stamp() -> Time {
        let (sec, nanosec) = wall_ros_time();
        Time { sec, nanosec }
    }

    /// Convert a ROS epoch timestamp (seconds) into `builtin_interfaces/Time`.
    /// Falls back to wall clock only if `stamp_sec` is zero, negative, or non-finite.
    fn stamp_from_sec(stamp_sec: f64) -> Time {
        if !stamp_sec.is_finite() || stamp_sec <= 0.0 {
            return now_stamp();
        }
        let sec_f = stamp_sec.floor();
        let nsec_f = ((stamp_sec - sec_f) * 1e9).round().clamp(0.0, 999_999_999.0);
        Time {
            sec: sec_f.clamp(0.0, i32::MAX as f64) as i32,
            nanosec: nsec_f as u32,
        }
    }

    fn make_header_at(frame_id: &str, stamp: Time) -> Header {
        Header {
            stamp,
            frame_id: frame_id.to_string(),
        }
    }

    fn make_header(frame_id: &str) -> Header {
        make_header_at(frame_id, now_stamp())
    }

    fn finite_iso(iso: &Isometry3<f64>) -> bool {
        let t = iso.translation.vector;
        let q = iso.rotation.as_ref();
        t.x.is_finite()
            && t.y.is_finite()
            && t.z.is_finite()
            && q.w.is_finite()
            && q.i.is_finite()
            && q.j.is_finite()
            && q.k.is_finite()
    }

    /// Fast packing of finite `PointGpu` (`[f32; 4]`) into `sensor_msgs/PointCloud2`.
    fn pack_pointcloud2(frame_id: &str, stamp: Time, pts: &[PointGpu]) -> PointCloud2 {
        let all_finite = pts
            .iter()
            .all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite() && p.intensity.is_finite());

        let clean_storage: Vec<PointGpu>;
        let slice: &[PointGpu] = if all_finite {
            pts
        } else {
            clean_storage = pts
                .iter()
                .copied()
                .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
                .map(|mut p| {
                    if !p.intensity.is_finite() {
                        p.intensity = 0.0;
                    }
                    p
                })
                .collect();
            &clean_storage
        };

        #[cfg(target_endian = "little")]
        let data: Vec<u8> = bytemuck::cast_slice(slice).to_vec();
        #[cfg(target_endian = "big")]
        let data: Vec<u8> = {
            let mut b = Vec::with_capacity(slice.len() * 16);
            for p in slice {
                b.extend_from_slice(&p.x.to_le_bytes());
                b.extend_from_slice(&p.y.to_le_bytes());
                b.extend_from_slice(&p.z.to_le_bytes());
                b.extend_from_slice(&p.intensity.to_le_bytes());
            }
            b
        };

        let fields = vec![
            PointField {
                name: "x".to_string(),
                offset: 0,
                datatype: 7, // FLOAT32
                count: 1,
            },
            PointField {
                name: "y".to_string(),
                offset: 4,
                datatype: 7,
                count: 1,
            },
            PointField {
                name: "z".to_string(),
                offset: 8,
                datatype: 7,
                count: 1,
            },
            PointField {
                name: "intensity".to_string(),
                offset: 12,
                datatype: 7,
                count: 1,
            },
        ];

        PointCloud2 {
            header: make_header_at(frame_id, stamp),
            height: 1,
            width: slice.len() as u32,
            fields,
            is_bigendian: false,
            point_step: 16,
            row_step: (slice.len() * 16) as u32,
            data,
            is_dense: true,
        }
    }

    fn iso_to_transform(iso: &Isometry3<f64>) -> Transform {
        let t = iso.translation.vector;
        let q = iso.rotation.as_ref();
        Transform {
            translation: Vector3 {
                x: t.x,
                y: t.y,
                z: t.z,
            },
            rotation: Quaternion {
                x: q.i,
                y: q.j,
                z: q.k,
                w: q.w,
            },
        }
    }

    fn iso_to_pose(iso: &Isometry3<f64>) -> Pose {
        let t = iso.translation.vector;
        let q = iso.rotation.as_ref();
        Pose {
            position: Point {
                x: t.x,
                y: t.y,
                z: t.z,
            },
            orientation: Quaternion {
                x: q.i,
                y: q.j,
                z: q.k,
                w: q.w,
            },
        }
    }

    fn build_static_extrinsic_tf(
        parent_frame: &str,
        child_frame: &str,
        extrinsic_t: [f64; 3],
        extrinsic_r: [f64; 9],
    ) -> TFMessage {
        let rot = if extrinsic_r.iter().all(|v| v.is_finite()) {
            let m = Matrix3::from_row_slice(&extrinsic_r);
            let svd = m.svd(true, true);
            match (svd.u, svd.v_t) {
                (Some(u), Some(vt)) => {
                    let mut r = u * vt;
                    if r.determinant() < 0.0 {
                        let mut u_fix = u;
                        u_fix.set_column(2, &(-u_fix.column(2)));
                        r = u_fix * vt;
                    }
                    if r.iter().all(|v| v.is_finite()) {
                        UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(r))
                    } else {
                        UnitQuaternion::identity()
                    }
                }
                _ => UnitQuaternion::identity(),
            }
        } else {
            UnitQuaternion::identity()
        };
        let tx = if extrinsic_t[0].is_finite() { extrinsic_t[0] } else { 0.0 };
        let ty = if extrinsic_t[1].is_finite() { extrinsic_t[1] } else { 0.0 };
        let tz = if extrinsic_t[2].is_finite() { extrinsic_t[2] } else { 0.0 };
        let iso = Isometry3::from_parts(nalgebra::Translation3::new(tx, ty, tz), rot);
        TFMessage {
            transforms: vec![TransformStamped {
                header: make_header(parent_frame),
                child_frame_id: child_frame.to_string(),
                transform: iso_to_transform(&iso),
            }],
        }
    }

    /// Decode an incoming ROS 2 `sensor_msgs/PointCloud2` (e.g. from `ros2 bag play` or
    /// `livox_ros_driver2`) into an `AviaMsg` for FAST-LIO2.
    ///
    /// Supports organized clouds (`height > 1` with `row_step` padding), ns/µs/ms/s per-point
    /// timestamps (scanning valid points for min/max instead of relying on index 0/N-1),
    /// Mid-360 noise tag filtering (`0x3F`), and multi-ring LiDAR bags (clamped to `n_scans`).
    pub(super) fn decode_pointcloud2(
        msg: &PointCloud2,
        strict_tag_filter: bool,
        n_scans: usize,
    ) -> Option<(AviaMsg, f32)> {
        let step = msg.point_step as usize;
        if step < 12 || msg.data.is_empty() {
            return None;
        }

        let find_field = |names: &[&str]| -> Option<(String, usize, u8)> {
            for f in &msg.fields {
                let low = f.name.to_ascii_lowercase();
                if names.iter().any(|&n| n == low) {
                    return Some((low, f.offset as usize, f.datatype));
                }
            }
            None
        };

        let (_, ox, tx) = find_field(&["x"])?;
        let (_, oy, ty) = find_field(&["y"])?;
        let (_, oz, tz) = find_field(&["z"])?;
        let oi = find_field(&["intensity", "reflectivity"]).map(|(_, o, d)| (o, d));
        let ot = find_field(&["offset_time", "time", "t", "timestamp"]);
        let otag = find_field(&["tag"]).map(|(_, o, d)| (o, d));
        let oline = find_field(&["line", "ring"]).map(|(_, o, d)| (o, d));

        let be = msg.is_bigendian;
        let read_scalar = |base: usize, off: usize, dt: u8| -> Option<f64> {
            let o = base + off;
            match dt {
                // INT8=1, UINT8=2, INT16=3, UINT16=4, INT32=5, UINT32=6, FLOAT32=7, FLOAT64=8
                1 if o < msg.data.len() => Some((msg.data[o] as i8) as f64),
                2 if o < msg.data.len() => Some(msg.data[o] as f64),
                3 if o + 2 <= msg.data.len() => {
                    let b = [msg.data[o], msg.data[o + 1]];
                    Some((if be { i16::from_be_bytes(b) } else { i16::from_le_bytes(b) }) as f64)
                }
                4 if o + 2 <= msg.data.len() => {
                    let b = [msg.data[o], msg.data[o + 1]];
                    Some((if be { u16::from_be_bytes(b) } else { u16::from_le_bytes(b) }) as f64)
                }
                5 if o + 4 <= msg.data.len() => {
                    let b = [msg.data[o], msg.data[o + 1], msg.data[o + 2], msg.data[o + 3]];
                    Some((if be { i32::from_be_bytes(b) } else { i32::from_le_bytes(b) }) as f64)
                }
                6 if o + 4 <= msg.data.len() => {
                    let b = [msg.data[o], msg.data[o + 1], msg.data[o + 2], msg.data[o + 3]];
                    Some((if be { u32::from_be_bytes(b) } else { u32::from_le_bytes(b) }) as f64)
                }
                7 if o + 4 <= msg.data.len() => {
                    let b = [msg.data[o], msg.data[o + 1], msg.data[o + 2], msg.data[o + 3]];
                    Some((if be { f32::from_be_bytes(b) } else { f32::from_le_bytes(b) }) as f64)
                }
                8 if o + 8 <= msg.data.len() => {
                    let b: [u8; 8] = msg.data[o..o + 8].try_into().ok()?;
                    Some(if be { f64::from_be_bytes(b) } else { f64::from_le_bytes(b) })
                }
                _ => None,
            }
        };

        // Compute exact byte offsets honoring `row_step` for organized clouds (`height > 1`).
        let height = msg.height.max(1) as usize;
        let width = msg.width as usize;
        let row_step = msg.row_step as usize;
        let mut bases: Vec<usize> = Vec::new();
        if height > 1 && width > 0 && row_step >= width.saturating_mul(step) {
            bases.reserve(height.saturating_mul(width).min(msg.data.len() / step));
            for r in 0..height {
                let row_off = r * row_step;
                if row_off + width * step > msg.data.len() {
                    break;
                }
                for c in 0..width {
                    bases.push(row_off + c * step);
                }
            }
        } else {
            let n_pts = msg.data.len() / step;
            bases.reserve(n_pts);
            for i in 0..n_pts {
                bases.push(i * step);
            }
        }
        if bases.is_empty() {
            return None;
        }

        // Pass 1: find true min/max per-point timestamp across finite non-zero points.
        let mut t_min = f64::INFINITY;
        let mut t_max = f64::NEG_INFINITY;
        if let Some((_, to, td)) = &ot {
            for &base in &bases {
                if let (Some(x), Some(y), Some(z), Some(tv)) = (
                    read_scalar(base, ox, tx),
                    read_scalar(base, oy, ty),
                    read_scalar(base, oz, tz),
                    read_scalar(base, *to, *td),
                ) {
                    if x.is_finite()
                        && y.is_finite()
                        && z.is_finite()
                        && tv.is_finite()
                        && (x * x + y * y + z * z) > 1e-6
                    {
                        if tv < t_min {
                            t_min = tv;
                        }
                        if tv > t_max {
                            t_max = tv;
                        }
                    }
                }
            }
        }
        let t_span = if t_min.is_finite() && t_max.is_finite() {
            (t_max - t_min).max(0.0)
        } else {
            0.0
        };

        // Determine scale from per-point time field -> nanoseconds:
        //   - Field-name/type hints for livox_ros_driver2 (`offset_time` UINT32 = ns, `timestamp` FLOAT64 = ns)
        //   - 4-tier span heuristic covering s (~0.1), ms (~100), us (~100_000), ns (~100_000_000)
        let to_ns_scale: f64 = if t_span <= 1e-9 {
            0.0
        } else if let Some((ref tname, _, tdt)) = ot {
            if tname == "offset_time" && tdt == 6 && t_span > 1e6 {
                1.0
            } else if tname == "timestamp" && tdt == 8 && t_min > 1e15 {
                1.0
            } else if t_span > 1e6 {
                1.0 // nanoseconds (~1e8 for 100ms)
            } else if t_span > 1e3 {
                1e3 // microseconds (~1e5 for 100ms)
            } else if t_span > 1.5 {
                1e6 // milliseconds (~100 for 100ms)
            } else if t_span > 1e-4 {
                1e9 // seconds (~0.1 for 100ms)
            } else {
                0.0
            }
        } else {
            0.0
        };

        let stamp = (msg.header.stamp.sec as f64) + (msg.header.stamp.nanosec as f64) * 1e-9;
        let max_line = n_scans.max(1).min(256) as u8;
        let total_bases = bases.len().max(1);
        let mut points = Vec::with_capacity(bases.len());
        let mut max_off_ns: u32 = 0;

        for (i, &base) in bases.iter().enumerate() {
            let (Some(x), Some(y), Some(z)) = (
                read_scalar(base, ox, tx),
                read_scalar(base, oy, ty),
                read_scalar(base, oz, tz),
            ) else {
                continue;
            };
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            let r2 = x * x + y * y + z * z;
            if r2 <= 1e-6 {
                continue;
            }
            let tag = otag
                .and_then(|(o, d)| read_scalar(base, o, d))
                .unwrap_or(0.0)
                .clamp(0.0, u16::MAX as f64) as u16;
            if strict_tag_filter && otag.is_some() && (tag & 0x3F) != 0 {
                continue;
            }
            let refl = oi
                .and_then(|(o, d)| read_scalar(base, o, d))
                .unwrap_or(100.0)
                .clamp(0.0, 255.0) as u8;
            let raw_line = oline
                .and_then(|(o, d)| read_scalar(base, o, d))
                .unwrap_or(0.0)
                .clamp(0.0, 255.0) as u8;
            // Ensure multi-ring bags (e.g. Velodyne 16/32/64) don't silently drop rings >= n_scans
            let line = raw_line % max_line;

            let off_ns: u32 = if to_ns_scale > 0.0 {
                if let Some((_, to, td)) = &ot {
                    let tv = read_scalar(base, *to, *td).unwrap_or(t_min);
                    ((tv - t_min).max(0.0) * to_ns_scale).clamp(0.0, 500_000_000.0) as u32
                } else {
                    ((i as f64 / total_bases as f64) * 100_000_000.0) as u32
                }
            } else {
                // Synthetic uniform 100ms scan interpolation if topic lacks per-point timestamps
                ((i as f64 / total_bases as f64) * 100_000_000.0) as u32
            };
            if off_ns > max_off_ns {
                max_off_ns = off_ns;
            }
            points.push(AviaPointMsg {
                x: x as f32,
                y: y as f32,
                z: z as f32,
                reflectivity: refl,
                tag,
                line,
                offset_time: off_ns,
            });
        }

        if points.is_empty() {
            return None;
        }
        Some((AviaMsg { stamp, points }, max_off_ns as f32 / 1_000_000.0))
    }

    #[allow(clippy::too_many_arguments)]
    pub fn run_ros2_thread(
        cfg: Ros2Config,
        extrinsic_t: [f64; 3],
        extrinsic_r: [f64; 9],
        subscribe_sensor_topics: bool,
        live: LiveBridgeParams,
        high_rate_rx: mpsc::Receiver<Ros2OutMsg>,
        ctrl_rx: mpsc::Receiver<Ros2OutMsg>,
        cmd_tx: mpsc::Sender<ControlRequest>,
        sensor_sink: Arc<Mutex<Option<mpsc::Sender<Ros2SensorPacket>>>>,
        stop_flag: Arc<AtomicBool>,
        ready_tx: mpsc::Sender<Result<(), String>>,
    ) {
        let ctx = match r2r::Context::create() {
            Ok(c) => c,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("ROS 2 Context::create failed: {e}")));
                return;
            }
        };

        let ns = cfg.namespace.trim().trim_end_matches('/');
        let mut node = match r2r::Node::create(ctx, &cfg.node_name, ns) {
            Ok(n) => n,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("ROS 2 Node::create failed: {e}")));
                return;
            }
        };

        let qos_sensor = QosProfile::sensor_data();
        let qos_default = QosProfile::default();
        let qos_latched = QosProfile::default()
            .transient_local()
            .reliable()
            .keep_last(1);

        let resolved_imu_pub = cfg.resolve_topic(&cfg.topics.imu);
        let resolved_raw_pub = cfg.resolve_topic(&cfg.topics.cloud_raw);
        let resolved_in_imu = cfg.resolve_topic(&cfg.topics.in_imu);
        let resolved_in_cloud = cfg.resolve_topic(&cfg.topics.in_cloud);

        // Prevent DDS self-feedback storms when replaying bags recorded from Livox_Mapping
        let suppress_imu_pub = subscribe_sensor_topics && resolved_imu_pub == resolved_in_imu;
        let suppress_raw_pub = subscribe_sensor_topics && resolved_raw_pub == resolved_in_cloud;
        if suppress_imu_pub {
            tracing::warn!(
                topic = %resolved_imu_pub,
                "in_imu equals outbound imu topic in ros2_topics mode — suppressing IMU re-publish to prevent DDS feedback loop"
            );
        }
        if suppress_raw_pub {
            tracing::warn!(
                topic = %resolved_raw_pub,
                "in_cloud equals outbound cloud_raw topic in ros2_topics mode — suppressing cloud_raw re-publish to prevent DDS feedback loop"
            );
        }

        // ---- Publishers ----
        let pub_reg = match node.create_publisher::<PointCloud2>(
            &cfg.resolve_topic(&cfg.topics.cloud_registered),
            qos_sensor.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create cloud_registered pub: {e}")));
                return;
            }
        };
        let pub_raw = if suppress_raw_pub {
            None
        } else {
            match node.create_publisher::<PointCloud2>(&resolved_raw_pub, qos_sensor.clone()) {
                Ok(p) => Some(p),
                Err(e) => {
                    let _ = ready_tx.send(Err(format!("create cloud_raw pub: {e}")));
                    return;
                }
            }
        };
        let pub_map = match node.create_publisher::<PointCloud2>(
            &cfg.resolve_topic(&cfg.topics.map_cloud),
            qos_latched.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create map_cloud pub: {e}")));
                return;
            }
        };
        let pub_imu = if suppress_imu_pub {
            None
        } else {
            match node.create_publisher::<Imu>(&resolved_imu_pub, qos_sensor.clone()) {
                Ok(p) => Some(p),
                Err(e) => {
                    let _ = ready_tx.send(Err(format!("create imu pub: {e}")));
                    return;
                }
            }
        };
        let pub_odom = match node.create_publisher::<Odometry>(
            &cfg.resolve_topic(&cfg.topics.odometry),
            qos_default.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create odometry pub: {e}")));
                return;
            }
        };
        let pub_pose = match node.create_publisher::<PoseStamped>(
            &cfg.resolve_topic(&cfg.topics.pose),
            qos_default.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create pose pub: {e}")));
                return;
            }
        };
        let pub_path = match node.create_publisher::<RosPath>(
            &cfg.resolve_topic(&cfg.topics.path),
            qos_default.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create path pub: {e}")));
                return;
            }
        };
        let pub_loops = match node.create_publisher::<MarkerArray>(
            &cfg.resolve_topic(&cfg.topics.loop_closures),
            qos_latched.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create loop_closures pub: {e}")));
                return;
            }
        };
        let pub_status = match node.create_publisher::<DiagnosticArray>(
            &cfg.resolve_topic(&cfg.topics.status),
            qos_default.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create status pub: {e}")));
                return;
            }
        };
        let pub_status_txt = match node.create_publisher::<RosString>(
            &cfg.resolve_topic(&cfg.topics.status_text),
            qos_default.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create status_text pub: {e}")));
                return;
            }
        };
        let pub_ack = match node.create_publisher::<RosString>(
            &cfg.resolve_topic(&cfg.topics.cmd_ack),
            qos_default.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create cmd_ack pub: {e}")));
                return;
            }
        };
        let pub_tf = match node.create_publisher::<TFMessage>("/tf", qos_default.clone()) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create /tf pub: {e}")));
                return;
            }
        };
        let pub_tf_static =
            match node.create_publisher::<TFMessage>("/tf_static", qos_latched.clone()) {
                Ok(p) => p,
                Err(e) => {
                    let _ = ready_tx.send(Err(format!("create /tf_static pub: {e}")));
                    return;
                }
            };

        if cfg.frames.publish_static_extrinsic_tf {
            let static_tf = build_static_extrinsic_tf(
                &cfg.frames.base_link,
                &cfg.frames.lidar,
                extrinsic_t,
                extrinsic_r,
            );
            let _ = pub_tf_static.publish(&static_tf);
        }

        // ---- LocalPool for zero-overhead single-threaded subscriber & service polling ----
        let mut pool = LocalPool::new();
        let spawner = pool.spawner();

        // Topic control subscribers (with explicit error logging if a topic name is invalid)
        let t_ctrl = cfg.resolve_topic(&cfg.topics.cmd_control);
        match node.subscribe::<RosString>(&t_ctrl, qos_default.clone()) {
            Ok(mut sub) => {
                let tx = cmd_tx.clone();
                let _ = spawner.spawn_local(async move {
                    while let Some(msg) = sub.next().await {
                        if let Some(cmd) = parse_control_string(&msg.data) {
                            let _ = tx.send(ControlRequest::fire_and_forget(cmd));
                        } else {
                            tracing::warn!(
                                "ROS 2 cmd/control ignored unknown command: '{}'",
                                msg.data
                            );
                        }
                    }
                });
            }
            Err(e) => tracing::error!("Failed to subscribe to '{t_ctrl}': {e}"),
        }

        let t_prof = cfg.resolve_topic(&cfg.topics.cmd_profile);
        match node.subscribe::<RosString>(&t_prof, qos_default.clone()) {
            Ok(mut sub) => {
                let tx = cmd_tx.clone();
                let _ = spawner.spawn_local(async move {
                    while let Some(msg) = sub.next().await {
                        let s = msg.data.trim().to_string();
                        if !s.is_empty() {
                            let _ = tx.send(ControlRequest::fire_and_forget(
                                ControlCommand::SwitchProfile(s),
                            ));
                        }
                    }
                });
            }
            Err(e) => tracing::error!("Failed to subscribe to '{t_prof}': {e}"),
        }

        let t_save = cfg.resolve_topic(&cfg.topics.cmd_save_map);
        match node.subscribe::<RosString>(&t_save, qos_default.clone()) {
            Ok(mut sub) => {
                let tx = cmd_tx.clone();
                let _ = spawner.spawn_local(async move {
                    while let Some(msg) = sub.next().await {
                        let _ = tx.send(ControlRequest::fire_and_forget(
                            ControlCommand::SaveMap(msg.data.trim().to_string()),
                        ));
                    }
                });
            }
            Err(e) => tracing::error!("Failed to subscribe to '{t_save}': {e}"),
        }

        let t_mode = cfg.resolve_topic(&cfg.topics.cmd_mode);
        match node.subscribe::<RosString>(&t_mode, qos_default.clone()) {
            Ok(mut sub) => {
                let tx = cmd_tx.clone();
                let _ = spawner.spawn_local(async move {
                    while let Some(msg) = sub.next().await {
                        let s = msg.data.trim().to_string();
                        if !s.is_empty() {
                            let _ = tx.send(ControlRequest::fire_and_forget(
                                ControlCommand::SwitchMode(s),
                            ));
                        }
                    }
                });
            }
            Err(e) => tracing::error!("Failed to subscribe to '{t_mode}': {e}"),
        }

        let t_param = cfg.resolve_topic(&cfg.topics.cmd_param);
        match node.subscribe::<RosString>(&t_param, qos_default.clone()) {
            Ok(mut sub) => {
                let tx = cmd_tx.clone();
                let _ = spawner.spawn_local(async move {
                    while let Some(msg) = sub.next().await {
                        let s = msg.data.trim().to_string();
                        if !s.is_empty() {
                            let _ = tx.send(ControlRequest::fire_and_forget(
                                ControlCommand::PatchParam(s),
                            ));
                        }
                    }
                });
            }
            Err(e) => tracing::error!("Failed to subscribe to '{t_param}': {e}"),
        }

        // Standard `std_srvs/Trigger` services mirroring topic controls (await actual engine result!)
        let trigger_services: [(&str, ControlCommand); 9] = [
            ("~/start", ControlCommand::Start),
            ("~/stop", ControlCommand::Stop),
            ("~/pause", ControlCommand::Pause),
            ("~/resume", ControlCommand::Resume),
            ("~/clear", ControlCommand::Clear),
            ("~/optimize", ControlCommand::Optimize),
            ("~/relocalize", ControlCommand::Relocalize),
            ("~/clean_ghosts", ControlCommand::CleanGhosts),
            ("~/save_map", ControlCommand::SaveMap(String::new())),
        ];
        for (srv_raw, cmd) in trigger_services {
            let srv_name = cfg.resolve_topic(srv_raw);
            match node.create_service::<Trigger::Service>(&srv_name, qos_default.clone()) {
                Ok(mut srv) => {
                    let tx = cmd_tx.clone();
                    let _ = spawner.spawn_local(async move {
                        while let Some(req) = srv.next().await {
                            let (reply_tx, reply_rx) = oneshot::channel::<String>();
                            let send_res = tx.send(ControlRequest {
                                cmd: cmd.clone(),
                                reply_tx: Some(reply_tx),
                            });
                            let resp = if send_res.is_err() {
                                Trigger::Response {
                                    success: false,
                                    message: "Engine command loop disconnected".to_string(),
                                }
                            } else {
                                match reply_rx.await {
                                    Ok(ack) => {
                                        let ok = !ack.starts_with("err:");
                                        Trigger::Response {
                                            success: ok,
                                            message: ack,
                                        }
                                    }
                                    Err(_) => Trigger::Response {
                                        success: false,
                                        message: "Command canceled before completion".to_string(),
                                    },
                                }
                            };
                            let _ = req.respond(resp);
                        }
                    });
                }
                Err(e) => tracing::error!("Failed to create service '{srv_name}': {e}"),
            }
        }

        // Optional ROS 2 topic sensor input subscribers — only created in `ros2_topics` mode,
        // with deep IMU queue (200 samples = 1 s at 200 Hz) so large MapCloud publishes never drop IMU!
        if subscribe_sensor_topics {
            let qos_in_cloud = QosProfile::sensor_data().keep_last(20);
            let qos_in_imu = QosProfile::sensor_data().keep_last(200);

            match node.subscribe::<PointCloud2>(&resolved_in_cloud, qos_in_cloud) {
                Ok(mut sub_pc) => {
                    let sink = sensor_sink.clone();
                    let live_pc = live.clone();
                    let _ = spawner.spawn_local(async move {
                        while let Some(msg) = sub_pc.next().await {
                            let maybe_tx = sink.lock().ok().and_then(|g| g.clone());
                            if let Some(tx) = maybe_tx {
                                let strict = live_pc.strict_tag_filter.load(Ordering::Relaxed);
                                let n_scans = live_pc.n_scans.load(Ordering::Relaxed);
                                if let Some((avia, span_ms)) =
                                    decode_pointcloud2(&msg, strict, n_scans)
                                {
                                    let _ = tx.send(Ros2SensorPacket::Lidar(avia, span_ms));
                                }
                            }
                        }
                    });
                }
                Err(e) => tracing::error!("Failed to subscribe to '{resolved_in_cloud}': {e}"),
            }

            match node.subscribe::<Imu>(&resolved_in_imu, qos_in_imu) {
                Ok(mut sub_imu) => {
                    let sink = sensor_sink.clone();
                    let live_imu = live.clone();
                    let _ = spawner.spawn_local(async move {
                        let mut sample_norms = Vec::with_capacity(16);
                        while let Some(msg) = sub_imu.next().await {
                            let maybe_tx = sink.lock().ok().and_then(|g| g.clone());
                            let Some(tx) = maybe_tx else {
                                sample_norms.clear();
                                continue;
                            };
                            let stamp = (msg.header.stamp.sec as f64)
                                + (msg.header.stamp.nanosec as f64) * 1e-9;
                            let mut ax = msg.linear_acceleration.x;
                            let mut ay = msg.linear_acceleration.y;
                            let mut az = msg.linear_acceleration.z;
                            if !ax.is_finite() || !ay.is_finite() || !az.is_finite() {
                                continue;
                            }
                            let mut latch = live_imu.imu_g_latch.load(Ordering::Relaxed);
                            if latch == 0 {
                                if !live_imu.acc_in_g.load(Ordering::Relaxed) {
                                    latch = -1;
                                    live_imu.imu_g_latch.store(latch, Ordering::Relaxed);
                                } else {
                                    let norm = (ax * ax + ay * ay + az * az).sqrt();
                                    if norm > 0.1 {
                                        sample_norms.push(norm);
                                    }
                                    if sample_norms.len() >= 15 {
                                        let mean = sample_norms.iter().sum::<f64>()
                                            / sample_norms.len() as f64;
                                        latch = if mean > 0.4 && mean < 2.5 { 1 } else { -1 };
                                        live_imu.imu_g_latch.store(latch, Ordering::Relaxed);
                                        sample_norms.clear();
                                        tracing::info!(
                                            mean_norm = format!("{mean:.3}"),
                                            scale_by_g = (latch == 1),
                                            "Latched ROS 2 inbound IMU acceleration units"
                                        );
                                    } else if norm > 0.4 && norm < 2.5 {
                                        ax *= 9.80665;
                                        ay *= 9.80665;
                                        az *= 9.80665;
                                    }
                                }
                            }
                            if latch == 1 {
                                ax *= 9.80665;
                                ay *= 9.80665;
                                az *= 9.80665;
                            }
                            let raw = ImuRaw {
                                stamp,
                                acc: [ax, ay, az],
                                gyr: [
                                    msg.angular_velocity.x,
                                    msg.angular_velocity.y,
                                    msg.angular_velocity.z,
                                ],
                            };
                            let _ = tx.send(Ros2SensorPacket::Imu(raw));
                        }
                    });
                }
                Err(e) => tracing::error!("Failed to subscribe to '{resolved_in_imu}': {e}"),
            }
        }

        let dispatch_out = |out: Ros2OutMsg| match out {
            Ros2OutMsg::Imu {
                stamp_sec,
                acc,
                gyr,
            } => {
                if let Some(ref p) = pub_imu {
                    let msg = Imu {
                        // FAST-LIO2's `odom_pose` is in the IMU frame (`base_link`), with
                        // `base_link -> livox_frame` carrying the LiDAR-to-IMU extrinsic `T_{I,L}`.
                        header: make_header_at(&cfg.frames.base_link, stamp_from_sec(stamp_sec)),
                        orientation: Quaternion {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                            w: 1.0,
                        },
                        orientation_covariance: vec![-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        angular_velocity: Vector3 {
                            x: gyr[0],
                            y: gyr[1],
                            z: gyr[2],
                        },
                        angular_velocity_covariance: vec![
                            1e-3, 0.0, 0.0, 0.0, 1e-3, 0.0, 0.0, 0.0, 1e-3,
                        ],
                        linear_acceleration: Vector3 {
                            x: acc[0],
                            y: acc[1],
                            z: acc[2],
                        },
                        linear_acceleration_covariance: vec![
                            1e-2, 0.0, 0.0, 0.0, 1e-2, 0.0, 0.0, 0.0, 1e-2,
                        ],
                    };
                    let _ = p.publish(&msg);
                }
            }
            Ros2OutMsg::RegisteredScan { stamp_sec, points } => {
                let pc = pack_pointcloud2(&cfg.frames.map, stamp_from_sec(stamp_sec), &points);
                let _ = pub_reg.publish(&pc);
            }
            Ros2OutMsg::RawScan { stamp_sec, points } => {
                if let Some(ref p) = pub_raw {
                    let pc =
                        pack_pointcloud2(&cfg.frames.lidar, stamp_from_sec(stamp_sec), &points);
                    let _ = p.publish(&pc);
                }
            }
            Ros2OutMsg::MapCloud { stamp_sec, points } => {
                let pc = pack_pointcloud2(&cfg.frames.map, stamp_from_sec(stamp_sec), &points);
                let _ = pub_map.publish(&pc);
            }
            Ros2OutMsg::OdometryAndTf {
                stamp_sec,
                odom_pose,
                odom_to_map,
                vel_world,
                ang_vel_body,
                res_mean_m,
            } => {
                if !finite_iso(&odom_pose) || !finite_iso(&odom_to_map) {
                    return;
                }
                let map_pose = odom_to_map * odom_pose;
                if !finite_iso(&map_pose) {
                    return;
                }
                let hdr = make_header_at(&cfg.frames.map, stamp_from_sec(stamp_sec));

                // REP-105 / nav_msgs/Odometry spec: twist MUST be expressed in `child_frame_id` (`base_link`).
                let v_world = NaVec3::new(vel_world[0], vel_world[1], vel_world[2]);
                let v_body = odom_pose.rotation.inverse() * v_world;
                let (vx, vy, vz) = if v_body.iter().all(|v| v.is_finite()) {
                    (v_body.x, v_body.y, v_body.z)
                } else {
                    (0.0, 0.0, 0.0)
                };
                let (wx, wy, wz) = if ang_vel_body.iter().all(|v| v.is_finite()) {
                    (ang_vel_body[0], ang_vel_body[1], ang_vel_body[2])
                } else {
                    (0.0, 0.0, 0.0)
                };

                let pos_var = (res_mean_m.clamp(0.01, 0.50)).powi(2);
                let rot_var = 0.0025; // ~(3 deg)^2
                let mut pose_cov = vec![0.0; 36];
                pose_cov[0] = pos_var;
                pose_cov[7] = pos_var;
                pose_cov[14] = pos_var;
                pose_cov[21] = rot_var;
                pose_cov[28] = rot_var;
                pose_cov[35] = rot_var;

                let mut twist_cov = vec![0.0; 36];
                twist_cov[0] = 0.02;
                twist_cov[7] = 0.02;
                twist_cov[14] = 0.02;
                twist_cov[21] = 0.01;
                twist_cov[28] = 0.01;
                twist_cov[35] = 0.01;

                let odom_msg = Odometry {
                    header: hdr.clone(),
                    child_frame_id: cfg.frames.base_link.clone(),
                    pose: r2r::geometry_msgs::msg::PoseWithCovariance {
                        pose: iso_to_pose(&map_pose),
                        covariance: pose_cov,
                    },
                    twist: r2r::geometry_msgs::msg::TwistWithCovariance {
                        twist: Twist {
                            linear: Vector3 {
                                x: vx,
                                y: vy,
                                z: vz,
                            },
                            angular: Vector3 {
                                x: wx,
                                y: wy,
                                z: wz,
                            },
                        },
                        covariance: twist_cov,
                    },
                };
                let _ = pub_odom.publish(&odom_msg);

                let pose_msg = PoseStamped {
                    header: hdr.clone(),
                    pose: iso_to_pose(&map_pose),
                };
                let _ = pub_pose.publish(&pose_msg);

                if cfg.frames.publish_tf {
                    let tf_msg = TFMessage {
                        transforms: vec![
                            TransformStamped {
                                header: hdr.clone(),
                                child_frame_id: cfg.frames.odom.clone(),
                                transform: iso_to_transform(&odom_to_map),
                            },
                            TransformStamped {
                                header: Header {
                                    stamp: hdr.stamp,
                                    frame_id: cfg.frames.odom.clone(),
                                },
                                child_frame_id: cfg.frames.base_link.clone(),
                                transform: iso_to_transform(&odom_pose),
                            },
                        ],
                    };
                    let _ = pub_tf.publish(&tf_msg);
                }
            }
            Ros2OutMsg::Path { stamp_sec, points } => {
                let hdr = make_header_at(&cfg.frames.map, stamp_from_sec(stamp_sec));
                let poses: Vec<PoseStamped> = points
                    .iter()
                    .filter(|p| p[0].is_finite() && p[1].is_finite() && p[2].is_finite())
                    .map(|p| PoseStamped {
                        header: hdr.clone(),
                        pose: Pose {
                            position: Point {
                                x: p[0] as f64,
                                y: p[1] as f64,
                                z: p[2] as f64,
                            },
                            orientation: Quaternion {
                                x: 0.0,
                                y: 0.0,
                                z: 0.0,
                                w: 1.0,
                            },
                        },
                    })
                    .collect();
                let path_msg = RosPath { header: hdr, poses };
                let _ = pub_path.publish(&path_msg);
            }
            Ros2OutMsg::LoopMarkers {
                stamp_sec,
                links,
                keyframes,
            } => {
                let hdr = make_header_at(&cfg.frames.map, stamp_from_sec(stamp_sec));
                let id_pose = Pose {
                    position: Point {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                    },
                    orientation: Quaternion {
                        x: 0.0,
                        y: 0.0,
                        z: 0.0,
                        w: 1.0,
                    },
                };
                let mut markers = Vec::with_capacity(2);
                let mut link_pts = Vec::with_capacity(links.len() * 2);
                for (a, b) in links {
                    if a.iter().all(|v| v.is_finite()) && b.iter().all(|v| v.is_finite()) {
                        link_pts.push(Point {
                            x: a[0] as f64,
                            y: a[1] as f64,
                            z: a[2] as f64,
                        });
                        link_pts.push(Point {
                            x: b[0] as f64,
                            y: b[1] as f64,
                            z: b[2] as f64,
                        });
                    }
                }
                markers.push(Marker {
                    header: hdr.clone(),
                    ns: "loop_closures".to_string(),
                    id: 0,
                    type_: 5, // LINE_LIST
                    action: if link_pts.is_empty() { 2 } else { 0 }, // DELETE vs ADD
                    pose: id_pose.clone(),
                    scale: Vector3 {
                        x: 0.06,
                        y: 0.0,
                        z: 0.0,
                    },
                    color: ColorRGBA {
                        r: 0.1,
                        g: 0.96,
                        b: 0.55,
                        a: 1.0,
                    },
                    points: link_pts,
                    ..Default::default()
                });

                let kf_pts: Vec<Point> = keyframes
                    .into_iter()
                    .filter(|p| p.iter().all(|v| v.is_finite()))
                    .map(|p| Point {
                        x: p[0] as f64,
                        y: p[1] as f64,
                        z: p[2] as f64,
                    })
                    .collect();
                markers.push(Marker {
                    header: hdr,
                    ns: "keyframes".to_string(),
                    id: 1,
                    type_: 7, // SPHERE_LIST
                    action: if kf_pts.is_empty() { 2 } else { 0 }, // DELETE vs ADD
                    pose: id_pose,
                    scale: Vector3 {
                        x: 0.12,
                        y: 0.12,
                        z: 0.12,
                    },
                    color: ColorRGBA {
                        r: 1.0,
                        g: 0.72,
                        b: 0.15,
                        a: 0.9,
                    },
                    points: kf_pts,
                    ..Default::default()
                });
                let _ = pub_loops.publish(&MarkerArray { markers });
            }
            Ros2OutMsg::ClearVisuals => {
                let stamp = now_stamp();
                let empty_pc = pack_pointcloud2(&cfg.frames.map, stamp.clone(), &[]);
                let _ = pub_map.publish(&empty_pc);
                let empty_path = RosPath {
                    header: make_header_at(&cfg.frames.map, stamp.clone()),
                    poses: Vec::new(),
                };
                let _ = pub_path.publish(&empty_path);
                let del_all = Marker {
                    header: make_header_at(&cfg.frames.map, stamp),
                    action: 3, // DELETEALL
                    pose: Pose {
                        position: Point {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                        },
                        orientation: Quaternion {
                            x: 0.0,
                            y: 0.0,
                            z: 0.0,
                            w: 1.0,
                        },
                    },
                    ..Default::default()
                };
                let _ = pub_loops.publish(&MarkerArray {
                    markers: vec![del_all],
                });
            }
            Ros2OutMsg::Status {
                mode,
                profile_name,
                telemetry: t,
            } => {
                let level: u8 = match t.health {
                    TrackingHealth::Good | TrackingHealth::Idle => 0, // OK
                    TrackingHealth::Initializing | TrackingHealth::Relocalizing => 1, // WARN
                    TrackingHealth::Degraded | TrackingHealth::LinkLost => 2, // ERROR
                };
                let diag = DiagnosticArray {
                    header: make_header(&cfg.frames.map),
                    status: vec![DiagnosticStatus {
                        level,
                        name: cfg.node_name.clone(),
                        message: format!("{} | {}", mode.label(), t.health.label()),
                        hardware_id: "Livox Mid-360".to_string(),
                        values: vec![
                            KeyValue {
                                key: "profile".into(),
                                value: profile_name.clone(),
                            },
                            KeyValue {
                                key: "mode".into(),
                                value: mode.label().into(),
                            },
                            KeyValue {
                                key: "health".into(),
                                value: t.health.label().into(),
                            },
                            KeyValue {
                                key: "map_points".into(),
                                value: t.map_points.to_string(),
                            },
                            KeyValue {
                                key: "keyframes".into(),
                                value: t.keyframes.to_string(),
                            },
                            KeyValue {
                                key: "loop_closures".into(),
                                value: t.loop_closures.to_string(),
                            },
                            KeyValue {
                                key: "optimizations".into(),
                                value: t.optimizations.to_string(),
                            },
                            KeyValue {
                                key: "relocalizations".into(),
                                value: t.relocalizations.to_string(),
                            },
                            KeyValue {
                                key: "cleaned_points".into(),
                                value: t.cleaned_points.to_string(),
                            },
                            KeyValue {
                                key: "lidar_frames".into(),
                                value: t.lidar_frames.to_string(),
                            },
                            KeyValue {
                                key: "imu_samples".into(),
                                value: t.imu_samples.to_string(),
                            },
                            KeyValue {
                                key: "link_drops".into(),
                                value: t.link_drops.to_string(),
                            },
                            KeyValue {
                                key: "res_mean_m".into(),
                                value: format!("{:.4}", t.res_mean),
                            },
                            KeyValue {
                                key: "points_per_sec".into(),
                                value: format!("{:.0}", t.points_per_sec),
                            },
                            KeyValue {
                                key: "pos_xyz".into(),
                                value: format!("{:.3},{:.3},{:.3}", t.pos[0], t.pos[1], t.pos[2]),
                            },
                        ],
                    }],
                };
                let _ = pub_status.publish(&diag);

                let summary = serde_json::json!({
                    "mode": mode.label(),
                    "health": t.health.label(),
                    "profile": profile_name,
                    "elapsed_s": (t.elapsed_secs * 10.0).round() / 10.0,
                    "map_points": t.map_points,
                    "keyframes": t.keyframes,
                    "loop_closures": t.loop_closures,
                    "relocalizations": t.relocalizations,
                    "cleaned_points": t.cleaned_points,
                    "lidar_frames": t.lidar_frames,
                    "imu_samples": t.imu_samples,
                    "link_drops": t.link_drops,
                    "res_mean": (t.res_mean * 10000.0).round() / 10000.0,
                    "pos": [t.pos[0], t.pos[1], t.pos[2]],
                });
                let _ = pub_status_txt.publish(&RosString {
                    data: summary.to_string(),
                });
            }
            Ros2OutMsg::Ack(text) => {
                let _ = pub_ack.publish(&RosString { data: text });
            }
            Ros2OutMsg::StaticExtrinsic {
                extrinsic_t: et,
                extrinsic_r: er,
            } => {
                if cfg.frames.publish_static_extrinsic_tf {
                    let tf = build_static_extrinsic_tf(
                        &cfg.frames.base_link,
                        &cfg.frames.lidar,
                        et,
                        er,
                    );
                    let _ = pub_tf_static.publish(&tf);
                }
            }
        };

        tracing::info!(
            node = %cfg.node_name,
            namespace = %cfg.namespace,
            cloud_registered = %cfg.resolve_topic(&cfg.topics.cloud_registered),
            map_cloud = %cfg.resolve_topic(&cfg.topics.map_cloud),
            odometry = %cfg.resolve_topic(&cfg.topics.odometry),
            cmd_control = %cfg.resolve_topic(&cfg.topics.cmd_control),
            subscribe_sensor_topics,
            "ROS 2 Humble node initialized (native C rcl + DDS)"
        );
        let _ = ready_tx.send(Ok(()));

        // ---- Main ROS 2 spin + dual-queue outbound publish loop ----
        while !stop_flag.load(Ordering::Relaxed) {
            let mut processed = 0usize;
            // Always prioritize control / TF / MapCloud / Ack queue first
            for _ in 0..64 {
                let Ok(out) = ctrl_rx.try_recv() else {
                    break;
                };
                dispatch_out(out);
                processed += 1;
            }
            for _ in 0..128 {
                let Ok(out) = high_rate_rx.try_recv() else {
                    break;
                };
                dispatch_out(out);
                processed += 1;
            }

            let spin_wait = if processed > 0 {
                Duration::from_millis(0)
            } else {
                Duration::from_millis(2)
            };
            node.spin_once(spin_wait);
            pool.run_until_stalled();
        }

        // Flush pending critical outbound messages (final PGO MapCloud, shutdown Ack) before teardown
        let flush_deadline = Instant::now() + Duration::from_millis(250);
        while Instant::now() < flush_deadline {
            let Ok(out) = ctrl_rx.try_recv() else {
                break;
            };
            dispatch_out(out);
        }
        node.spin_once(Duration::from_millis(10));
        pool.run_until_stalled();

        tracing::info!("ROS 2 bridge shut down cleanly.");
    }
}

#[cfg(all(test, feature = "ros2"))]
mod tests {
    use super::ros2_impl::decode_pointcloud2;
    use r2r::builtin_interfaces::msg::Time;
    use r2r::sensor_msgs::msg::{PointCloud2, PointField};
    use r2r::std_msgs::msg::Header;

    #[test]
    fn decode_pointcloud2_handles_microseconds_and_row_padding() {
        // 2 rows x 2 cols organized cloud with row_step padding (row_step = 48 > 2*20 = 40)
        // Per-point layout: x(f32@0), y(f32@4), z(f32@8), intensity(f32@12), offset_time(f32@16) in microseconds (0..99500 us)
        let mut data = vec![0u8; 96];
        let pts = [
            (0usize, 1.0f32, 0.0f32, 0.5f32, 50.0f32, 0.0f32),
            (20usize, 2.0, 0.0, 0.5, 60.0, 33_000.0),
            (48usize, 3.0, 0.0, 0.5, 70.0, 66_000.0),
            (68usize, 4.0, 0.0, 0.5, 80.0, 99_500.0),
        ];
        for (off, x, y, z, i, t) in pts {
            data[off..off + 4].copy_from_slice(&x.to_le_bytes());
            data[off + 4..off + 8].copy_from_slice(&y.to_le_bytes());
            data[off + 8..off + 12].copy_from_slice(&z.to_le_bytes());
            data[off + 12..off + 16].copy_from_slice(&i.to_le_bytes());
            data[off + 16..off + 20].copy_from_slice(&t.to_le_bytes());
        }
        let pc = PointCloud2 {
            header: Header {
                stamp: Time { sec: 100, nanosec: 0 },
                frame_id: "livox_frame".into(),
            },
            height: 2,
            width: 2,
            fields: vec![
                PointField { name: "x".into(), offset: 0, datatype: 7, count: 1 },
                PointField { name: "y".into(), offset: 4, datatype: 7, count: 1 },
                PointField { name: "z".into(), offset: 8, datatype: 7, count: 1 },
                PointField { name: "intensity".into(), offset: 12, datatype: 7, count: 1 },
                PointField { name: "offset_time".into(), offset: 16, datatype: 7, count: 1 },
            ],
            is_bigendian: false,
            point_step: 20,
            row_step: 48,
            data,
            is_dense: true,
        };
        let (avia, span_ms) = decode_pointcloud2(&pc, true, 4).expect("decode organized us cloud");
        assert_eq!(avia.points.len(), 4);
        assert!((span_ms - 99.5).abs() < 0.2, "expected ~99.5 ms span, got {span_ms}");
    }
}
