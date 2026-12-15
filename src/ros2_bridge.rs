//! High-performance native ROS 2 Humble bridge powered by `r2r` (direct C `rcl` + DDS).
//!
//! - Publishes every data stream on its own configurable topic (`cloud_registered`,
//!   `cloud_raw`, `map_cloud`, `imu`, `odometry`, `pose`, `path`, `loop_closures`,
//!   `status`, `status_text`, `cmd_ack`, plus REP-105 `/tf` and `/tf_static`).
//! - Controls every engine action via ROS 2 topics (`~/cmd/control`, `~/cmd/profile`,
//!   `~/cmd/save_map`, `~/cmd/mode`, `~/cmd/param`) AND standard `std_srvs/Trigger` services.
//! - Supports optional ROS 2 topic sensor input (`in_cloud` PointCloud2 + `in_imu` Imu)
//!   for `ros2 bag` replay and external LiDAR drivers.
//! - Never blocks the 10 Hz FAST-LIO2 mapping thread: outbound messages travel through a
//!   bounded `try_send` channel to the dedicated ROS 2 spin/publish thread.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use fast_lio::types::{AviaMsg, AviaPointMsg, ImuRaw};
use nalgebra::{Isometry3, Matrix3, Rotation3, UnitQuaternion};

use crate::config::{AppConfig, Ros2Config};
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
        points: Vec<PointGpu>,
    },
    OdometryAndTf {
        stamp_sec: f64,
        odom_pose: Isometry3<f64>,
        odom_to_map: Isometry3<f64>,
        vel: [f64; 3],
    },
    Path {
        points: Vec<[f32; 3]>,
    },
    LoopMarkers {
        links: Vec<([f32; 3], [f32; 3])>,
        keyframes: Vec<[f32; 3]>,
    },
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

/// Thread-safe handle shared between the mapping engine, main controller, and ROS 2 thread.
#[derive(Clone)]
pub struct Ros2Handle {
    out_tx: Option<mpsc::SyncSender<Ros2OutMsg>>,
    sensor_sink: Arc<Mutex<Option<mpsc::Sender<Ros2SensorPacket>>>>,
    publish_raw_cloud: bool,
}

impl Ros2Handle {
    pub fn disabled() -> Self {
        Self {
            out_tx: None,
            sensor_sink: Arc::new(Mutex::new(None)),
            publish_raw_cloud: false,
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.out_tx.is_some()
    }

    pub fn publish_raw_enabled(&self) -> bool {
        self.out_tx.is_some() && self.publish_raw_cloud
    }

    /// Attach or detach the active worker's sensor input channel (for `input_source: "ros2_topics"`).
    pub fn set_sensor_sink(&self, sink: Option<mpsc::Sender<Ros2SensorPacket>>) {
        if let Ok(mut g) = self.sensor_sink.lock() {
            *g = sink;
        }
    }

    #[inline]
    pub fn send(&self, msg: Ros2OutMsg) {
        if let Some(tx) = &self.out_tx {
            // Non-blocking try_send: never stall the 10 Hz SLAM thread if DDS is congested!
            let _ = tx.try_send(msg);
        }
    }

    pub fn publish_ack(&self, msg: impl Into<String>) {
        let s = msg.into();
        self.send(Ros2OutMsg::Ack(s));
    }
}

/// Owned ROS 2 bridge lifecycle guard (stops spinner thread cleanly on drop).
pub struct Ros2Bridge {
    pub handle: Ros2Handle,
    pub cmd_rx: mpsc::Receiver<ControlCommand>,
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

        let (cmd_tx, cmd_rx) = mpsc::channel::<ControlCommand>();
        let (out_tx, out_rx) = mpsc::sync_channel::<Ros2OutMsg>(512);
        let sensor_sink: Arc<Mutex<Option<mpsc::Sender<Ros2SensorPacket>>>> =
            Arc::new(Mutex::new(None));
        let stop_flag = Arc::new(AtomicBool::new(false));

        let ros_cfg = cfg.env.ros2.clone();
        let extrinsic_t = cfg.profile.lio.extrinsic_t;
        let extrinsic_r = cfg.profile.lio.extrinsic_r;
        let acc_in_g = cfg.profile.sensor.acc_in_g;
        let publish_raw_cloud = ros_cfg.rates.publish_raw_cloud;

        let (ready_tx, ready_rx) = mpsc::channel::<Result<(), String>>();
        let sink_clone = sensor_sink.clone();
        let stop_clone = stop_flag.clone();

        let thread = std::thread::Builder::new()
            .name("livox-ros2-bridge".to_string())
            .spawn(move || {
                ros2_impl::run_ros2_thread(
                    ros_cfg,
                    extrinsic_t,
                    extrinsic_r,
                    acc_in_g,
                    out_rx,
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
                    out_tx: Some(out_tx),
                    sensor_sink,
                    publish_raw_cloud,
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
                Err("Timed out initializing ROS 2 Humble node (is /opt/ros/humble sourced?)".to_string())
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

/// Helper: convert wall-clock `SystemTime` to `(sec, nanosec)` for ROS 2 `builtin_interfaces/Time`.
#[allow(dead_code)]
fn wall_ros_time() -> (i32, u32) {
    let dur = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default();
    (dur.as_secs() as i32, dur.subsec_nanos())
}

#[allow(dead_code)]
fn parse_control_string(raw: &str) -> Option<ControlCommand> {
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

    fn make_header(frame_id: &str) -> Header {
        Header {
            stamp: now_stamp(),
            frame_id: frame_id.to_string(),
        }
    }

    /// Ultra-fast zero-loop packing of `PointGpu` (`[f32; 4]`) into `sensor_msgs/PointCloud2`.
    fn pack_pointcloud2(frame_id: &str, pts: &[PointGpu]) -> PointCloud2 {
        #[cfg(target_endian = "little")]
        let data: Vec<u8> = bytemuck::cast_slice(pts).to_vec();
        #[cfg(target_endian = "big")]
        let data: Vec<u8> = {
            let mut b = Vec::with_capacity(pts.len() * 16);
            for p in pts {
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
            header: make_header(frame_id),
            height: 1,
            width: pts.len() as u32,
            fields,
            is_bigendian: false,
            point_step: 16,
            row_step: (pts.len() * 16) as u32,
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
        let m = Matrix3::from_row_slice(&extrinsic_r);
        let svd = m.svd(true, true);
        let rot = match (svd.u, svd.v_t) {
            (Some(u), Some(vt)) => {
                let mut r = u * vt;
                if r.determinant() < 0.0 {
                    let mut u_fix = u;
                    u_fix.set_column(2, &(-u_fix.column(2)));
                    r = u_fix * vt;
                }
                UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(r))
            }
            _ => UnitQuaternion::identity(),
        };
        let iso = Isometry3::from_parts(
            nalgebra::Translation3::new(extrinsic_t[0], extrinsic_t[1], extrinsic_t[2]),
            rot,
        );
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
    fn decode_pointcloud2(msg: &PointCloud2) -> Option<(AviaMsg, f32)> {
        let step = msg.point_step as usize;
        if step < 12 || msg.data.is_empty() {
            return None;
        }
        let n_pts = msg.data.len() / step;
        if n_pts == 0 {
            return None;
        }

        let find_field = |names: &[&str]| -> Option<(usize, u8)> {
            for f in &msg.fields {
                let low = f.name.to_ascii_lowercase();
                if names.iter().any(|&n| n == low) {
                    return Some((f.offset as usize, f.datatype));
                }
            }
            None
        };

        let (ox, tx) = find_field(&["x"])?;
        let (oy, ty) = find_field(&["y"])?;
        let (oz, tz) = find_field(&["z"])?;
        let oi = find_field(&["intensity", "reflectivity"]);
        let ot = find_field(&["offset_time", "time", "t", "timestamp"]);
        let otag = find_field(&["tag"]);
        let oline = find_field(&["line", "ring"]);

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

        let stamp = (msg.header.stamp.sec as f64) + (msg.header.stamp.nanosec as f64) * 1e-9;
        let mut points = Vec::with_capacity(n_pts);
        let mut max_off_ns: u32 = 0;

        // First sample check for timestamp unit auto-detection (seconds vs ms vs ns)
        let mut t_first: Option<f64> = None;
        let mut t_last: f64 = 0.0;
        if let Some((to, td)) = ot {
            t_first = read_scalar(0, to, td);
            t_last = read_scalar((n_pts - 1) * step, to, td).unwrap_or(0.0);
        }
        let t_span = t_first.map(|f| (t_last - f).abs()).unwrap_or(0.0);
        // Heuristic: if span is ~0.05..0.5 -> seconds; ~10..500 -> ms; > 1e5 -> ns
        let to_ns_scale: f64 = if t_span > 1e5 {
            1.0
        } else if t_span > 5.0 {
            1e6
        } else if t_span > 1e-4 {
            1e9
        } else {
            0.0
        };

        for i in 0..n_pts {
            let base = i * step;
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
            let refl = oi
                .and_then(|(o, d)| read_scalar(base, o, d))
                .unwrap_or(100.0)
                .clamp(0.0, 255.0) as u8;
            let tag = otag
                .and_then(|(o, d)| read_scalar(base, o, d))
                .unwrap_or(0.0)
                .clamp(0.0, u16::MAX as f64) as u16;
            let line = oline
                .and_then(|(o, d)| read_scalar(base, o, d))
                .unwrap_or(0.0)
                .clamp(0.0, 255.0) as u8;

            let off_ns: u32 = if to_ns_scale > 0.0 {
                if let (Some((to, td)), Some(t0)) = (ot, t_first) {
                    let tv = read_scalar(base, to, td).unwrap_or(t0);
                    ((tv - t0).max(0.0) * to_ns_scale).clamp(0.0, u32::MAX as f64) as u32
                } else {
                    ((i as f64 / n_pts.max(1) as f64) * 100_000_000.0) as u32
                }
            } else {
                // Synthetic uniform 100ms scan interpolation if topic lacks per-point timestamps
                ((i as f64 / n_pts.max(1) as f64) * 100_000_000.0) as u32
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
        acc_in_g: bool,
        out_rx: mpsc::Receiver<Ros2OutMsg>,
        cmd_tx: mpsc::Sender<ControlCommand>,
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
        let pub_raw = match node.create_publisher::<PointCloud2>(
            &cfg.resolve_topic(&cfg.topics.cloud_raw),
            qos_sensor.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create cloud_raw pub: {e}")));
                return;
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
        let pub_imu = match node.create_publisher::<Imu>(
            &cfg.resolve_topic(&cfg.topics.imu),
            qos_sensor.clone(),
        ) {
            Ok(p) => p,
            Err(e) => {
                let _ = ready_tx.send(Err(format!("create imu pub: {e}")));
                return;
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

        // Topic control subscribers
        if let Ok(mut sub) = node.subscribe::<RosString>(
            &cfg.resolve_topic(&cfg.topics.cmd_control),
            qos_default.clone(),
        ) {
            let tx = cmd_tx.clone();
            let _ = spawner.spawn_local(async move {
                while let Some(msg) = sub.next().await {
                    if let Some(cmd) = parse_control_string(&msg.data) {
                        let _ = tx.send(cmd);
                    } else {
                        tracing::warn!("ROS 2 cmd/control ignored unknown command: '{}'", msg.data);
                    }
                }
            });
        }

        if let Ok(mut sub) = node.subscribe::<RosString>(
            &cfg.resolve_topic(&cfg.topics.cmd_profile),
            qos_default.clone(),
        ) {
            let tx = cmd_tx.clone();
            let _ = spawner.spawn_local(async move {
                while let Some(msg) = sub.next().await {
                    let s = msg.data.trim().to_string();
                    if !s.is_empty() {
                        let _ = tx.send(ControlCommand::SwitchProfile(s));
                    }
                }
            });
        }

        if let Ok(mut sub) = node.subscribe::<RosString>(
            &cfg.resolve_topic(&cfg.topics.cmd_save_map),
            qos_default.clone(),
        ) {
            let tx = cmd_tx.clone();
            let _ = spawner.spawn_local(async move {
                while let Some(msg) = sub.next().await {
                    let _ = tx.send(ControlCommand::SaveMap(msg.data.trim().to_string()));
                }
            });
        }

        if let Ok(mut sub) = node.subscribe::<RosString>(
            &cfg.resolve_topic(&cfg.topics.cmd_mode),
            qos_default.clone(),
        ) {
            let tx = cmd_tx.clone();
            let _ = spawner.spawn_local(async move {
                while let Some(msg) = sub.next().await {
                    let s = msg.data.trim().to_string();
                    if !s.is_empty() {
                        let _ = tx.send(ControlCommand::SwitchMode(s));
                    }
                }
            });
        }

        if let Ok(mut sub) = node.subscribe::<RosString>(
            &cfg.resolve_topic(&cfg.topics.cmd_param),
            qos_default.clone(),
        ) {
            let tx = cmd_tx.clone();
            let _ = spawner.spawn_local(async move {
                while let Some(msg) = sub.next().await {
                    let s = msg.data.trim().to_string();
                    if !s.is_empty() {
                        let _ = tx.send(ControlCommand::PatchParam(s));
                    }
                }
            });
        }

        // Standard `std_srvs/Trigger` services mirroring topic controls (for Nav2 / lifecycle callers)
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
            if let Ok(mut srv) = node.create_service::<Trigger::Service>(&srv_name, qos_default.clone()) {
                let tx = cmd_tx.clone();
                let _ = spawner.spawn_local(async move {
                    while let Some(req) = srv.next().await {
                        let _ = tx.send(cmd.clone());
                        let resp = Trigger::Response {
                            success: true,
                            message: format!("Dispatched {cmd:?}"),
                        };
                        let _ = req.respond(resp);
                    }
                });
            }
        }

        // Optional ROS 2 topic sensor input subscribers (for `ros2 bag play` / external drivers)
        if let Ok(mut sub_pc) = node.subscribe::<PointCloud2>(
            &cfg.resolve_topic(&cfg.topics.in_cloud),
            qos_sensor.clone(),
        ) {
            let sink = sensor_sink.clone();
            let _ = spawner.spawn_local(async move {
                while let Some(msg) = sub_pc.next().await {
                    let maybe_tx = sink.lock().ok().and_then(|g| g.clone());
                    if let Some(tx) = maybe_tx {
                        if let Some((avia, span_ms)) = decode_pointcloud2(&msg) {
                            let _ = tx.send(Ros2SensorPacket::Lidar(avia, span_ms));
                        }
                    }
                }
            });
        }

        if let Ok(mut sub_imu) = node.subscribe::<Imu>(
            &cfg.resolve_topic(&cfg.topics.in_imu),
            qos_sensor.clone(),
        ) {
            let sink = sensor_sink.clone();
            let _ = spawner.spawn_local(async move {
                while let Some(msg) = sub_imu.next().await {
                    let maybe_tx = sink.lock().ok().and_then(|g| g.clone());
                    if let Some(tx) = maybe_tx {
                        let stamp = (msg.header.stamp.sec as f64)
                            + (msg.header.stamp.nanosec as f64) * 1e-9;
                        let mut ax = msg.linear_acceleration.x;
                        let mut ay = msg.linear_acceleration.y;
                        let mut az = msg.linear_acceleration.z;
                        // Auto-detect g vs m/s^2 if user plays a Livox rosbag with g-scaled IMU
                        let norm = (ax * ax + ay * ay + az * az).sqrt();
                        if acc_in_g && norm > 0.3 && norm < 3.0 {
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
                }
            });
        }

        tracing::info!(
            node = %cfg.node_name,
            namespace = %cfg.namespace,
            cloud_registered = %cfg.resolve_topic(&cfg.topics.cloud_registered),
            map_cloud = %cfg.resolve_topic(&cfg.topics.map_cloud),
            odometry = %cfg.resolve_topic(&cfg.topics.odometry),
            cmd_control = %cfg.resolve_topic(&cfg.topics.cmd_control),
            "ROS 2 Humble node initialized (native C rcl + DDS)"
        );
        let _ = ready_tx.send(Ok(()));

        // ---- Main ROS 2 spin + outbound publish loop ----
        while !stop_flag.load(Ordering::Relaxed) {
            node.spin_once(Duration::from_millis(4));
            pool.run_until_stalled();

            // Drain up to 128 outbound messages per spin tick
            for _ in 0..128 {
                let Ok(out) = out_rx.try_recv() else {
                    break;
                };
                match out {
                    Ros2OutMsg::Imu { acc, gyr, .. } => {
                        let msg = Imu {
                            header: make_header(&cfg.frames.lidar),
                            orientation: Quaternion { x: 0.0, y: 0.0, z: 0.0, w: 1.0 },
                            orientation_covariance: vec![-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                            angular_velocity: Vector3 { x: gyr[0], y: gyr[1], z: gyr[2] },
                            angular_velocity_covariance: vec![0.0; 9],
                            linear_acceleration: Vector3 { x: acc[0], y: acc[1], z: acc[2] },
                            linear_acceleration_covariance: vec![0.0; 9],
                        };
                        let _ = pub_imu.publish(&msg);
                    }
                    Ros2OutMsg::RegisteredScan { points, .. } => {
                        let pc = pack_pointcloud2(&cfg.frames.map, &points);
                        let _ = pub_reg.publish(&pc);
                    }
                    Ros2OutMsg::RawScan { points, .. } => {
                        let pc = pack_pointcloud2(&cfg.frames.lidar, &points);
                        let _ = pub_raw.publish(&pc);
                    }
                    Ros2OutMsg::MapCloud { points } => {
                        let pc = pack_pointcloud2(&cfg.frames.map, &points);
                        let _ = pub_map.publish(&pc);
                    }
                    Ros2OutMsg::OdometryAndTf {
                        odom_pose,
                        odom_to_map,
                        vel,
                        ..
                    } => {
                        let map_pose = odom_to_map * odom_pose;
                        let hdr = make_header(&cfg.frames.map);
                        let odom_msg = Odometry {
                            header: hdr.clone(),
                            child_frame_id: cfg.frames.base_link.clone(),
                            pose: r2r::geometry_msgs::msg::PoseWithCovariance {
                                pose: iso_to_pose(&map_pose),
                                covariance: vec![0.0; 36],
                            },
                            twist: r2r::geometry_msgs::msg::TwistWithCovariance {
                                twist: Twist {
                                    linear: Vector3 {
                                        x: vel[0],
                                        y: vel[1],
                                        z: vel[2],
                                    },
                                    angular: Vector3 { x: 0.0, y: 0.0, z: 0.0 },
                                },
                                covariance: vec![0.0; 36],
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
                    Ros2OutMsg::Path { points } => {
                        let hdr = make_header(&cfg.frames.map);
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
                    Ros2OutMsg::LoopMarkers { links, keyframes } => {
                        let hdr = make_header(&cfg.frames.map);
                        let mut markers = Vec::with_capacity(2);
                        // Loop-closure links as bright green LineList
                        let mut link_pts = Vec::with_capacity(links.len() * 2);
                        for (a, b) in links {
                            link_pts.push(Point { x: a[0] as f64, y: a[1] as f64, z: a[2] as f64 });
                            link_pts.push(Point { x: b[0] as f64, y: b[1] as f64, z: b[2] as f64 });
                        }
                        markers.push(Marker {
                            header: hdr.clone(),
                            ns: "loop_closures".to_string(),
                            id: 0,
                            type_: 5, // LINE_LIST
                            action: 0, // ADD
                            scale: Vector3 { x: 0.06, y: 0.06, z: 0.06 },
                            color: ColorRGBA { r: 0.1, g: 0.96, b: 0.55, a: 1.0 },
                            points: link_pts,
                            ..Default::default()
                        });
                        // Keyframe spheres
                        let kf_pts: Vec<Point> = keyframes
                            .into_iter()
                            .map(|p| Point { x: p[0] as f64, y: p[1] as f64, z: p[2] as f64 })
                            .collect();
                        markers.push(Marker {
                            header: hdr,
                            ns: "keyframes".to_string(),
                            id: 1,
                            type_: 7, // SPHERE_LIST
                            action: 0,
                            scale: Vector3 { x: 0.12, y: 0.12, z: 0.12 },
                            color: ColorRGBA { r: 1.0, g: 0.72, b: 0.15, a: 0.9 },
                            points: kf_pts,
                            ..Default::default()
                        });
                        let _ = pub_loops.publish(&MarkerArray { markers });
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
                                    KeyValue { key: "profile".into(), value: profile_name.clone() },
                                    KeyValue { key: "mode".into(), value: mode.label().into() },
                                    KeyValue { key: "health".into(), value: t.health.label().into() },
                                    KeyValue { key: "map_points".into(), value: t.map_points.to_string() },
                                    KeyValue { key: "keyframes".into(), value: t.keyframes.to_string() },
                                    KeyValue { key: "loop_closures".into(), value: t.loop_closures.to_string() },
                                    KeyValue { key: "optimizations".into(), value: t.optimizations.to_string() },
                                    KeyValue { key: "relocalizations".into(), value: t.relocalizations.to_string() },
                                    KeyValue { key: "cleaned_points".into(), value: t.cleaned_points.to_string() },
                                    KeyValue { key: "lidar_frames".into(), value: t.lidar_frames.to_string() },
                                    KeyValue { key: "imu_samples".into(), value: t.imu_samples.to_string() },
                                    KeyValue { key: "link_drops".into(), value: t.link_drops.to_string() },
                                    KeyValue { key: "res_mean_m".into(), value: format!("{:.4}", t.res_mean) },
                                    KeyValue { key: "points_per_sec".into(), value: format!("{:.0}", t.points_per_sec) },
                                    KeyValue { key: "pos_xyz".into(), value: format!("{:.3},{:.3},{:.3}", t.pos[0], t.pos[1], t.pos[2]) },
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
                }
            }
        }

        tracing::info!("ROS 2 bridge shut down cleanly.");
    }
}
