use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc};
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, CornerRadius, FontId, RichText, Stroke, Vec2};

use crate::config::{detect_local_ipv4s, AppConfig, ColorMode, MapFormat};
use crate::engine::{MappingEngine, SessionMode, TrackingHealth};
use crate::io::{export_map, export_trajectory, load_map, quat_to_euler_deg, PointGpu};
use crate::renderer::{make_paint_callback, Camera3D, VulkanPointCloudRenderer};
use crate::ros2_bridge::Ros2Bridge;

enum IoTaskResult {
    Saved {
        msg: String,
        path: String,
    },
    Loaded {
        pts: Vec<PointGpu>,
        label: String,
        short_name: String,
    },
    Error(String),
}

const ACCENT_CYAN: Color32 = Color32::from_rgb(0, 209, 178);
const ACCENT_GREEN: Color32 = Color32::from_rgb(34, 197, 94);
const ACCENT_AMBER: Color32 = Color32::from_rgb(245, 158, 11);
const ACCENT_RED: Color32 = Color32::from_rgb(239, 68, 68);
const ACCENT_BLUE: Color32 = Color32::from_rgb(56, 189, 248);
const PANEL_BG: Color32 = Color32::from_rgb(20, 24, 31);
const CARD_BG: Color32 = Color32::from_rgb(28, 34, 44);
const TEXT_MUTED: Color32 = Color32::from_rgb(148, 163, 184);

pub struct LivoxMappingApp {
    cfg: AppConfig,
    engine: MappingEngine,
    ros2: Ros2Bridge,
    camera: Camera3D,
    gpu_info: String,
    local_ips: Vec<(String, String)>,
    available_profiles: Vec<String>,
    new_profile_name: String,
    show_left_panel: bool,
    show_logs: bool,
    toast_msg: Option<(String, Color32, Instant)>,
    io_rx: Option<mpsc::Receiver<IoTaskResult>>,
    io_busy_label: Option<String>,
    last_ros_status: Instant,
    shutdown_signal: Arc<AtomicBool>,
}

impl LivoxMappingApp {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        cfg: AppConfig,
        ros2: Ros2Bridge,
        shutdown_signal: Arc<AtomicBool>,
    ) -> Self {
        apply_zed_dark_theme(&cc.egui_ctx);
        let render_state = cc
            .wgpu_render_state
            .as_ref()
            .expect("eframe must be launched with wgpu/Vulkan backend");
        let adapter_info = render_state.adapter.get_info();
        let gpu_info = format!("{} ({:?})", adapter_info.name, adapter_info.backend);

        let renderer = VulkanPointCloudRenderer::new(
            &render_state.adapter,
            &render_state.device,
            render_state.target_format,
        );
        let msaa = renderer.sample_count();
        render_state
            .renderer
            .write()
            .callback_resources
            .insert(renderer);

        let available_profiles = cfg.list_available_profiles();
        let mut engine = MappingEngine::new(ros2.handle.clone());
        engine.update_live_export(&cfg);
        if let Ok(mut s) = engine.shared.lock() {
            s.push_log(format!(
                "3D GPU Renderer: {gpu_info} ({msaa}x MSAA, Depth32Float)"
            ));
            s.push_log(format!(
                "Loaded config '{}' + profile '{}' ({})",
                cfg.config_path.display(),
                cfg.env.profile,
                cfg.profile.name
            ));
        }
        if cfg.env.runtime.auto_start {
            engine.start_configured_mode(cfg.clone());
        }
        let local_ips = detect_local_ipv4s();

        Self {
            cfg,
            engine,
            ros2,
            camera: Camera3D::default(),
            gpu_info,
            local_ips,
            available_profiles,
            new_profile_name: String::new(),
            show_left_panel: true,
            show_logs: true,
            toast_msg: None,
            io_rx: None,
            io_busy_label: None,
            last_ros_status: Instant::now(),
            shutdown_signal,
        }
    }

    fn set_toast(&mut self, msg: impl Into<String>, color: Color32) {
        self.toast_msg = Some((msg.into(), color, Instant::now()));
    }

    fn save_map_interactive(&mut self) {
        if self.io_rx.is_some() {
            self.set_toast("A file save/load is already in progress.", ACCENT_AMBER);
            return;
        }
        let (pts, poses) = {
            let s = self.engine.shared.lock().unwrap_or_else(|e| e.into_inner());
            (s.points.clone(), s.poses.clone())
        };
        if pts.is_empty() {
            self.set_toast("No points in map yet to save.", ACCENT_AMBER);
            return;
        }
        let ts = chrono::Local::now().format("%Y-%m-%d_%H-%M-%S");
        let default_name = format!("livox_map_{ts}.{}", self.cfg.env.export.format.extension());
        let file = rfd::FileDialog::new()
            .set_title("Save 3D Point Cloud Map")
            .set_directory(self.cfg.output_dir_path())
            .set_file_name(&default_name)
            .add_filter("Point Cloud", &["ply", "pcd", "xyz"])
            .save_file();

        if let Some(path) = file {
            let fmt = MapFormat::from_path_ext(&path, self.cfg.env.export.format);
            let z_clip = if self.cfg.env.export.apply_z_clip_on_export {
                Some((
                    self.cfg.env.view.z_clip_min.min(self.cfg.env.view.z_clip_max),
                    self.cfg.env.view.z_clip_max.max(self.cfg.env.view.z_clip_min),
                ))
            } else {
                None
            };
            let save_traj = self.cfg.env.export.save_trajectory;
            let (tx, rx) = mpsc::channel();
            self.io_rx = Some(rx);
            self.io_busy_label = Some("Saving map...".to_string());
            self.set_toast("Exporting point cloud in background...", ACCENT_CYAN);
            std::thread::spawn(move || {
                let res = match export_map(&path, &pts, fmt, z_clip) {
                    Ok(n) => {
                        let mut log_msg = format!("Exported {n} points -> {}", path.display());
                        if save_traj && !poses.is_empty() {
                            let stem = path
                                .file_stem()
                                .and_then(|s| s.to_str())
                                .unwrap_or("map");
                            let traj_name = format!("{stem}_pos_log.txt");
                            let traj_path = path.with_file_name(&traj_name);
                            if let Ok(np) = export_trajectory(&traj_path, &poses) {
                                log_msg.push_str(&format!(" (+ {np} poses in {traj_name})"));
                            }
                        }
                        IoTaskResult::Saved {
                            msg: log_msg,
                            path: path.to_string_lossy().to_string(),
                        }
                    }
                    Err(e) => IoTaskResult::Error(format!("Export failed: {e}")),
                };
                let _ = tx.send(res);
            });
        }
    }

    fn open_map_interactive(&mut self) {
        if self.io_rx.is_some() {
            self.set_toast("A file save/load is already in progress.", ACCENT_AMBER);
            return;
        }
        let file = rfd::FileDialog::new()
            .set_title("Open 3D Point Cloud (.pcd / .ply / .xyz)")
            .set_directory(self.cfg.output_dir_path())
            .add_filter("Point Clouds", &["ply", "pcd", "xyz", "txt"])
            .pick_file();
        if let Some(path) = file {
            let (tx, rx) = mpsc::channel();
            self.io_rx = Some(rx);
            self.io_busy_label = Some("Loading map...".to_string());
            self.set_toast("Loading point cloud in background...", ACCENT_CYAN);
            std::thread::spawn(move || {
                let res = match load_map(&path) {
                    Ok(pts) => {
                        let label = path.display().to_string();
                        let short_name = path
                            .file_name()
                            .unwrap_or_default()
                            .to_string_lossy()
                            .to_string();
                        IoTaskResult::Loaded {
                            pts,
                            label,
                            short_name,
                        }
                    }
                    Err(e) => IoTaskResult::Error(format!("Open failed: {e}")),
                };
                let _ = tx.send(res);
            });
        }
    }

    fn launch_livox_viewer2(&mut self) {
        let root = crate::config::app_root_dir();
        let candidates = [
            root.join("LivoxViewer2/LivoxViewer2.sh"),
            root.join("../LivoxViewer2/LivoxViewer2.sh"),
        ];
        let Some(script) = candidates.into_iter().find(|p| p.exists()) else {
            self.set_toast(
                "LivoxViewer2.sh not found (optional: place LivoxViewer2/ next to or inside this repo).",
                ACCENT_AMBER,
            );
            return;
        };
        match std::process::Command::new(&script).spawn() {
            Ok(_) => self.set_toast("Launched Livox Viewer 2.", ACCENT_CYAN),
            Err(e) => self.set_toast(format!("Failed to launch Livox Viewer 2: {e}"), ACCENT_RED),
        }
    }
}

impl eframe::App for LivoxMappingApp {
    fn on_exit(&mut self) {
        // Do NOT auto-overwrite config.yaml on exit: temporary CLI overrides (--gui, --mode,
        // --profile) should not mutate the user's commented YAML file. Use the Save Config button.
        self.engine.stop();
        self.ros2.shutdown();
    }

    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let running = self.engine.is_running();
        let stopping = self.engine.is_stopping();
        let paused = self.engine.is_paused();

        if self.shutdown_signal.load(Ordering::Relaxed) {
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }

        // Drain ROS 2 topic/service commands live even in GUI mode
        while let Ok(req) = self.ros2.cmd_rx.try_recv() {
            let (should_exit, ack) = self
                .engine
                .dispatch_control_command(&mut self.cfg, req.cmd.clone());
            let col = if ack.starts_with("err:") {
                ACCENT_RED
            } else {
                ACCENT_CYAN
            };
            self.available_profiles = self.cfg.list_available_profiles();
            self.set_toast(format!("ROS 2: {ack}"), col);
            req.respond(ack);
            if should_exit {
                ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }

        // Sync live export settings & publish periodic ROS 2 status at configured status_hz
        let status_dt = Duration::from_secs_f64(
            (1.0 / self.cfg.env.ros2.rates.status_hz.clamp(0.2, 10.0)).max(0.1),
        );
        if self.last_ros_status.elapsed() >= status_dt {
            self.last_ros_status = Instant::now();
            self.engine.update_live_export(&self.cfg);
            self.engine.publish_ros2_status(&self.cfg.env.profile);
        }

        // Poll background file save/load task without blocking the UI thread
        if let Some(rx) = &self.io_rx {
            match rx.try_recv() {
                Ok(result) => {
                    self.io_rx = None;
                    self.io_busy_label = None;
                    match result {
                        IoTaskResult::Saved { msg, path } => {
                            if let Ok(mut s) = self.engine.shared.lock() {
                                s.last_saved_info = Some(path);
                                s.push_log(msg.clone());
                            }
                            self.set_toast(msg, ACCENT_GREEN);
                        }
                        IoTaskResult::Loaded {
                            pts,
                            label,
                            short_name,
                        } => {
                            let count = pts.len();
                            self.camera.fit_points(&pts);
                            self.engine.load_external_points(pts, &label);
                            self.set_toast(
                                format!("Loaded {count} points from {short_name}"),
                                ACCENT_CYAN,
                            );
                        }
                        IoTaskResult::Error(e) => {
                            if let Ok(mut s) = self.engine.shared.lock() {
                                s.push_log(format!("ERROR: {e}"));
                            }
                            self.set_toast(e, ACCENT_RED);
                        }
                    }
                }
                Err(mpsc::TryRecvError::Disconnected) => {
                    self.io_rx = None;
                    self.io_busy_label = None;
                }
                Err(mpsc::TryRecvError::Empty) => {}
            }
        }

        // Expire old toast so `Last saved:` becomes visible again after 8 seconds
        if let Some((_, _, at)) = &self.toast_msg {
            if at.elapsed().as_secs() >= 8 {
                self.toast_msg = None;
            }
        }

        // Keep redrawing smoothly while running, ROS 2 active, or background I/O is active
        if running || self.io_rx.is_some() {
            ctx.request_repaint_after(Duration::from_millis(16));
        } else if self.ros2.handle.is_enabled() {
            ctx.request_repaint_after(Duration::from_millis(100));
        }

        // Snapshot lightweight UI state
        let (mode, tel, devices, logs, last_saved) = {
            let s = self.engine.shared.lock().unwrap_or_else(|e| e.into_inner());
            (
                s.mode,
                s.telemetry.clone(),
                s.devices.clone(),
                s.logs.clone(),
                s.last_saved_info.clone(),
            )
        };

        // Follow sensor camera if enabled
        if self.cfg.env.view.follow_sensor && running && mode != SessionMode::LivePreview {
            self.camera.target = [
                tel.pos[0] as f32,
                tel.pos[1] as f32,
                tel.pos[2] as f32,
            ];
        }

        // =====================================================================
        // TOP ZED-STYLE TOOLBAR
        // =====================================================================
        egui::TopBottomPanel::top("top_toolbar")
            .exact_height(52.0)
            .frame(
                egui::Frame::new()
                    .fill(PANEL_BG)
                    .inner_margin(egui::Margin::symmetric(12, 8))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(38, 46, 58))),
            )
            .show(ctx, |ui| {
                ui.horizontal_centered(|ui| {
                    // Sidebar toggle
                    let toggle_lbl = if self.show_left_panel { "◧" } else { "☰" };
                    if ui
                        .add(egui::Button::new(RichText::new(toggle_lbl).size(16.0)).min_size(Vec2::new(30.0, 32.0)))
                        .on_hover_text("Toggle Configuration Panel")
                        .clicked()
                    {
                        self.show_left_panel = !self.show_left_panel;
                    }

                    ui.add_space(4.0);
                    ui.label(
                        RichText::new("LIVOX_MAPPING")
                            .font(FontId::proportional(17.0))
                            .strong()
                            .color(ACCENT_CYAN),
                    );

                    // Status pill
                    let (pill_col, pill_txt) = if paused && running {
                        (ACCENT_AMBER, "PAUSED")
                    } else {
                        match mode {
                            SessionMode::Idle => (Color32::from_rgb(71, 85, 105), mode.label()),
                            SessionMode::LivePreview => (ACCENT_BLUE, mode.label()),
                            SessionMode::LiveMapping => (ACCENT_GREEN, mode.label()),
                            SessionMode::SimDemo => (Color32::from_rgb(168, 85, 247), mode.label()),
                            SessionMode::Stopping => (ACCENT_AMBER, mode.label()),
                        }
                    };
                    egui::Frame::new()
                        .fill(pill_col.gamma_multiply(0.22))
                        .stroke(Stroke::new(1.0_f32, pill_col))
                        .corner_radius(CornerRadius::same(12))
                        .inner_margin(egui::Margin::symmetric(10, 3))
                        .show(ui, |ui| {
                            ui.label(
                                RichText::new(format!("● {pill_txt}"))
                                    .size(11.5)
                                    .strong()
                                    .color(pill_col),
                            );
                        });

                    ui.separator();

                    // Primary Action Buttons
                    if !running {
                        let start_btn = egui::Button::new(
                            RichText::new("▶  Start Mapping")
                                .strong()
                                .size(13.5)
                                .color(Color32::from_rgb(10, 18, 16)),
                        )
                        .fill(ACCENT_CYAN)
                        .corner_radius(CornerRadius::same(6))
                        .min_size(Vec2::new(136.0, 32.0));
                        if ui
                            .add(start_btn)
                            .on_hover_text("Connect to Livox Mid-360 via SDK2 (or ROS 2 topics) and start FAST-LIO2 3D mapping")
                            .clicked()
                        {
                            self.engine.start_live_mapping(self.cfg.clone());
                        }

                        let preview_btn = egui::Button::new(
                            RichText::new("👁 Live Preview").size(13.0),
                        )
                        .corner_radius(CornerRadius::same(6))
                        .min_size(Vec2::new(112.0, 32.0));
                        if ui
                            .add(preview_btn)
                            .on_hover_text("Stream live raw point cloud from Mid-360 without SLAM to check alignment/connection")
                            .clicked()
                        {
                            self.engine.start_live_preview(self.cfg.clone());
                        }

                        let sim_btn = egui::Button::new(
                            RichText::new("🧪 Sim Demo").size(13.0),
                        )
                        .corner_radius(CornerRadius::same(6))
                        .min_size(Vec2::new(96.0, 32.0));
                        if ui
                            .add(sim_btn)
                            .on_hover_text("Run synthetic FAST-LIO2 demo to test 3D mapping & export without hardware")
                            .clicked()
                        {
                            self.engine.start_sim_demo(self.cfg.clone());
                        }
                    } else {
                        let stop_lbl = if stopping { "⏳ Stopping..." } else { "⏹  Stop" };
                        let stop_btn = egui::Button::new(
                            RichText::new(stop_lbl)
                                .strong()
                                .size(13.5)
                                .color(Color32::WHITE),
                        )
                        .fill(if stopping { ACCENT_AMBER } else { ACCENT_RED })
                        .corner_radius(CornerRadius::same(6))
                        .min_size(Vec2::new(96.0, 32.0));
                        if ui.add_enabled(!stopping, stop_btn).clicked() {
                            self.engine.request_stop();
                        }

                        let pause_lbl = if paused { "▶ Resume" } else { "⏸ Pause" };
                        let pause_btn = egui::Button::new(RichText::new(pause_lbl).size(13.0))
                            .fill(if paused { ACCENT_AMBER.gamma_multiply(0.35) } else { CARD_BG })
                            .corner_radius(CornerRadius::same(6))
                            .min_size(Vec2::new(88.0, 32.0));
                        if ui.add_enabled(!stopping, pause_btn).clicked() {
                            self.engine.toggle_pause();
                        }

                        if mode != SessionMode::LivePreview && !stopping {
                            if ui
                                .add(
                                    egui::Button::new(RichText::new("✨ Optimize").size(12.5))
                                        .corner_radius(CornerRadius::same(6))
                                        .min_size(Vec2::new(86.0, 32.0)),
                                )
                                .on_hover_text("Run SE(3) Pose-Graph Optimization and rebuild 3D map from loop-closed keyframes")
                                .clicked()
                            {
                                self.engine.request_optimize_now();
                            }

                            if mode == SessionMode::LiveMapping {
                                if ui
                                    .add(
                                        egui::Button::new(RichText::new("🔍 Relocalize").size(12.5))
                                            .corner_radius(CornerRadius::same(6))
                                            .min_size(Vec2::new(92.0, 32.0)),
                                    )
                                    .on_hover_text("Match live Mid-360 scan against existing map to recover from lost tracking")
                                    .clicked()
                                {
                                    self.engine.request_relocalize_now();
                                }

                                if ui
                                    .add(
                                        egui::Button::new(RichText::new("🧹 Clean Ghosts").size(12.5))
                                            .corner_radius(CornerRadius::same(6))
                                            .min_size(Vec2::new(102.0, 32.0)),
                                    )
                                    .on_hover_text("Run multi-keyframe free-space ray-carving to erase moving people/objects from the map")
                                    .clicked()
                                {
                                    self.engine.request_clean_dynamic_now();
                                }
                            }
                        }
                    }

                    ui.separator();

                    let io_busy = self.io_rx.is_some();
                    if ui
                        .add_enabled(
                            !io_busy,
                            egui::Button::new("💾 Save Map").min_size(Vec2::new(88.0, 32.0)),
                        )
                        .on_hover_text("Export current 3D point cloud map (.ply / .pcd / .xyz) and trajectory")
                        .clicked()
                    {
                        self.save_map_interactive();
                    }

                    if ui
                        .add_enabled(
                            !running && !io_busy,
                            egui::Button::new("📂 Open").min_size(Vec2::new(72.0, 32.0)),
                        )
                        .on_hover_text("Load an existing .ply, .pcd, or .xyz point cloud into the 3D viewer (stop mapping first)")
                        .clicked()
                    {
                        self.open_map_interactive();
                    }

                    if ui
                        .add_enabled(
                            !running && !io_busy,
                            egui::Button::new("🗑 Clear").min_size(Vec2::new(68.0, 32.0)),
                        )
                        .on_hover_text("Clear map points and trajectory (stop mapping first)")
                        .clicked()
                    {
                        self.engine.clear_map();
                    }

                    // Right-aligned hardware & Livox Viewer 2 shortcut
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui
                            .add(egui::Button::new("Livox Viewer 2").min_size(Vec2::new(105.0, 30.0)))
                            .on_hover_text("Launch official Livox Viewer 2 GUI")
                            .clicked()
                        {
                            self.launch_livox_viewer2();
                        }

                        if let Some(dev) = devices.first() {
                            ui.label(
                                RichText::new(format!(
                                    "📡 {} @ {} ({})",
                                    dev.type_name, dev.lidar_ip, dev.sn
                                ))
                                .size(12.0)
                                .color(ACCENT_GREEN),
                            );
                        } else {
                            ui.label(
                                RichText::new(format!(
                                    "Profile: {}  |  Host IP: {}",
                                    self.cfg.env.profile, self.cfg.env.network.host_ip
                                ))
                                .size(12.0)
                                .color(TEXT_MUTED),
                            );
                        }
                    });
                });
            });

        // =====================================================================
        // BOTTOM COLLAPSIBLE LOGS & STATUS BAR
        // =====================================================================
        egui::TopBottomPanel::bottom("bottom_status")
            .resizable(self.show_logs)
            .default_height(if self.show_logs { 118.0 } else { 28.0 })
            .min_height(28.0)
            .max_height(260.0)
            .frame(
                egui::Frame::new()
                    .fill(PANEL_BG)
                    .inner_margin(egui::Margin::symmetric(10, 4))
                    .stroke(Stroke::new(1.0_f32, Color32::from_rgb(38, 46, 58))),
            )
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    let lbl = if self.show_logs {
                        "▼ Console & Diagnostics"
                    } else {
                        "▶ Console & Diagnostics"
                    };
                    if ui.selectable_label(false, RichText::new(lbl).strong().size(12.0)).clicked() {
                        self.show_logs = !self.show_logs;
                    }

                    if let Some(busy) = &self.io_busy_label {
                        ui.separator();
                        ui.label(RichText::new(format!("⏳ {busy}")).color(ACCENT_CYAN).size(12.0));
                    } else if let Some((msg, col, _at)) = &self.toast_msg {
                        ui.separator();
                        ui.label(RichText::new(msg).color(*col).size(12.0));
                    } else if let Some(saved) = &last_saved {
                        ui.separator();
                        ui.label(
                            RichText::new(format!("Last saved: {saved}"))
                                .color(ACCENT_GREEN)
                                .size(11.5),
                        );
                    }

                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            RichText::new(format!(
                                "GPU: {}  |  Points: {}  |  Frames: {}  |  IMU: {}  |  {:.1}k pts/s",
                                self.gpu_info,
                                tel.map_points,
                                tel.lidar_frames,
                                tel.imu_samples,
                                tel.points_per_sec / 1000.0
                            ))
                            .size(11.5)
                            .color(TEXT_MUTED),
                        );
                    });
                });

                if self.show_logs {
                    ui.separator();
                    egui::ScrollArea::vertical()
                        .stick_to_bottom(true)
                        .show(ui, |ui| {
                            for line in &logs {
                                let col = if line.contains("ERROR") {
                                    ACCENT_RED
                                } else if line.contains("Saved")
                                    || line.contains("Exported")
                                    || line.contains("Discovered")
                                    || line.contains("Connected")
                                {
                                    ACCENT_GREEN
                                } else {
                                    Color32::from_rgb(203, 213, 225)
                                };
                                ui.label(
                                    RichText::new(line)
                                        .font(FontId::monospace(11.5))
                                        .color(col),
                                );
                            }
                        });
                }
            });

        // =====================================================================
        // LEFT CONFIGURATION SIDEBAR (ALL CONFIG OPTIONS)
        // =====================================================================
        if self.show_left_panel {
            egui::SidePanel::left("config_sidebar")
                .resizable(true)
                .default_width(345.0)
                .min_width(290.0)
                .max_width(480.0)
                .frame(
                    egui::Frame::new()
                        .fill(PANEL_BG)
                        .inner_margin(egui::Margin::symmetric(10, 10))
                        .stroke(Stroke::new(1.0_f32, Color32::from_rgb(38, 46, 58))),
                )
                .show(ctx, |ui| {
                    egui::ScrollArea::vertical().show(ui, |ui| {
                        // 1. YAML PROFILES (`profiles/*.yaml` + `config.yaml`)
                        egui::CollapsingHeader::new(
                            RichText::new("⚡ YAML Profiles & Config").strong().size(13.5),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.add_enabled_ui(!running, |ui| {
                                ui.horizontal(|ui| {
                                    ui.label("Profile:");
                                    let mut selected = self.cfg.env.profile.clone();
                                    egui::ComboBox::from_id_salt("profile_yaml_cb")
                                        .selected_text(&selected)
                                        .width(175.0)
                                        .show_ui(ui, |ui| {
                                            for name in &self.available_profiles {
                                                ui.selectable_value(&mut selected, name.clone(), name);
                                            }
                                        });
                                    if selected != self.cfg.env.profile {
                                        match self.cfg.reload_profile(&selected) {
                                            Ok(_) => {
                                                self.set_toast(
                                                    format!("Loaded profile '{}'", self.cfg.env.profile),
                                                    ACCENT_CYAN,
                                                );
                                            }
                                            Err(e) => self.set_toast(e, ACCENT_RED),
                                        }
                                    }
                                    if ui
                                        .small_button("↻")
                                        .on_hover_text("Rescan profiles/ folder")
                                        .clicked()
                                    {
                                        self.available_profiles = self.cfg.list_available_profiles();
                                    }
                                });
                                if !self.cfg.profile.description.is_empty() {
                                    ui.label(
                                        RichText::new(&self.cfg.profile.description)
                                            .size(11.0)
                                            .color(TEXT_MUTED),
                                    );
                                }
                            });
                            ui.add_space(4.0);
                            ui.horizontal_wrapped(|ui| {
                                if ui.button("Save config.yaml").clicked() {
                                    match self.cfg.save_env() {
                                        Ok(()) => self.set_toast("Saved config.yaml", ACCENT_GREEN),
                                        Err(e) => self.set_toast(format!("Save error: {e}"), ACCENT_RED),
                                    }
                                }
                                if ui.button("Save Profile").clicked() {
                                    match self.cfg.save_profile(None) {
                                        Ok(p) => self.set_toast(
                                            format!("Saved profile {}", p.file_name().unwrap_or_default().to_string_lossy()),
                                            ACCENT_GREEN,
                                        ),
                                        Err(e) => self.set_toast(format!("Save error: {e}"), ACCENT_RED),
                                    }
                                }
                            });
                            ui.add_space(2.0);
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut self.new_profile_name)
                                        .hint_text("new_profile.yaml")
                                        .desired_width(155.0),
                                );
                                if ui
                                    .add_enabled(
                                        !self.new_profile_name.trim().is_empty(),
                                        egui::Button::new("Save As"),
                                    )
                                    .clicked()
                                {
                                    let target = self.new_profile_name.clone();
                                    match self.cfg.save_profile(Some(&target)) {
                                        Ok(p) => {
                                            self.available_profiles = self.cfg.list_available_profiles();
                                            self.new_profile_name.clear();
                                            self.set_toast(
                                                format!("Created profile {}", p.file_name().unwrap_or_default().to_string_lossy()),
                                                ACCENT_GREEN,
                                            );
                                        }
                                        Err(e) => self.set_toast(e, ACCENT_RED),
                                    }
                                }
                            });
                        });

                        ui.add_space(6.0);

                        // 2. LIVOX-SDK2 NETWORK & DEVICE CONFIG
                        egui::CollapsingHeader::new(
                            RichText::new("📡 Livox-SDK2 Network & Sensor").strong().size(13.5),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.add_enabled_ui(!running, |ui| {
                                egui::Grid::new("livox_net_grid")
                                    .num_columns(2)
                                    .spacing([8.0, 5.0])
                                    .show(ui, |ui| {
                                        ui.label("Host IP (PC Ethernet):");
                                        ui.horizontal(|ui| {
                                            ui.add(
                                                egui::TextEdit::singleline(&mut self.cfg.env.network.host_ip)
                                                    .desired_width(115.0),
                                            );
                                            if ui.small_button("↻").on_hover_text("Refresh local IPs").clicked() {
                                                self.local_ips = detect_local_ipv4s();
                                            }
                                        });
                                        ui.end_row();

                                        if !self.local_ips.is_empty() {
                                            ui.label("Detected Local IPs:");
                                            egui::ComboBox::from_id_salt("local_ip_picker")
                                                .selected_text("Pick interface...")
                                                .width(155.0)
                                                .show_ui(ui, |ui| {
                                                    for (iface, ip) in &self.local_ips {
                                                        if ui
                                                            .selectable_label(
                                                                self.cfg.env.network.host_ip == *ip,
                                                                format!("{iface}: {ip}"),
                                                            )
                                                            .clicked()
                                                        {
                                                            self.cfg.env.network.host_ip = ip.clone();
                                                        }
                                                    }
                                                });
                                            ui.end_row();
                                        }

                                        ui.label("Multicast IP:");
                                        ui.add(
                                            egui::TextEdit::singleline(&mut self.cfg.env.network.multicast_ip)
                                                .desired_width(135.0),
                                        );
                                        ui.end_row();

                                        ui.label("Scan Frame Period (ms):");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.sensor.scan_period_ms)
                                                .range(20.0..=500.0)
                                                .speed(2.0)
                                                .suffix(" ms"),
                                        );
                                        ui.end_row();

                                        ui.label("IMU Accel Units:");
                                        ui.checkbox(
                                            &mut self.cfg.profile.sensor.acc_in_g,
                                            "Convert g → m/s² (Mid-360 default)",
                                        );
                                        ui.end_row();

                                        ui.label("Hardware Clock Sync:")
                                            .on_hover_text("Use Mid-360 internal nanosecond timestamps for exact LiDAR↔IMU undistortion");
                                        ui.checkbox(
                                            &mut self.cfg.profile.sensor.use_hardware_timestamps,
                                            "Mid-360 HW ns timestamps",
                                        );
                                        ui.end_row();

                                        ui.label("Noise / Fly-Point Filter:")
                                            .on_hover_text("Discard Mid-360 spatial, atmosphere & low-confidence tags (0x3F)");
                                        ui.checkbox(
                                            &mut self.cfg.profile.sensor.strict_tag_filter,
                                            "Strict Mid-360 tag filter",
                                        );
                                        ui.end_row();

                                        ui.label("Auto-Stop Timer:");
                                        ui.horizontal(|ui| {
                                            ui.checkbox(&mut self.cfg.profile.sensor.auto_stop_enabled, "");
                                            ui.add_enabled(
                                                self.cfg.profile.sensor.auto_stop_enabled,
                                                egui::DragValue::new(&mut self.cfg.profile.sensor.auto_stop_secs)
                                                    .range(5.0..=3600.0)
                                                    .speed(1.0)
                                                    .suffix(" s"),
                                            );
                                        });
                                        ui.end_row();
                                    });

                                egui::CollapsingHeader::new("UDP Ports (LiDAR & Host)")
                                    .default_open(false)
                                    .show(ui, |ui| {
                                        egui::Grid::new("udp_ports_grid")
                                            .num_columns(3)
                                            .spacing([8.0, 4.0])
                                            .show(ui, |ui| {
                                                ui.label(RichText::new("Channel").strong());
                                                ui.label(RichText::new("LiDAR").strong());
                                                ui.label(RichText::new("Host").strong());
                                                ui.end_row();

                                                ui.label("Cmd:");
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.lidar_ports.cmd));
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.host_ports.cmd));
                                                ui.end_row();

                                                ui.label("Push:");
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.lidar_ports.push));
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.host_ports.push));
                                                ui.end_row();

                                                ui.label("Point:");
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.lidar_ports.point));
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.host_ports.point));
                                                ui.end_row();

                                                ui.label("IMU:");
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.lidar_ports.imu));
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.host_ports.imu));
                                                ui.end_row();

                                                ui.label("Log:");
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.lidar_ports.log));
                                                ui.add(egui::DragValue::new(&mut self.cfg.env.network.host_ports.log));
                                                ui.end_row();
                                            });
                                    });
                            });
                        });

                        ui.add_space(6.0);

                        // 3. FAST-LIO MAPPING & PREPROCESSING
                        egui::CollapsingHeader::new(
                            RichText::new("🗺 FAST-LIO Mapping & Resolution").strong().size(13.5),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.add_enabled_ui(!running, |ui| {
                                egui::Grid::new("lio_core_grid")
                                    .num_columns(2)
                                    .spacing([8.0, 5.0])
                                    .show(ui, |ui| {
                                        ui.label("Dense Output Map:")
                                            .on_hover_text("Accumulate a high-density map separately from the ikd-Tree so tracking stays stable while the saved map stays sharp");
                                        ui.checkbox(
                                            &mut self.cfg.profile.lio.use_dense_map,
                                            "Decoupled high-res map",
                                        );
                                        ui.end_row();

                                        if self.cfg.profile.lio.use_dense_map {
                                            ui.label("Output Map Voxel (m):")
                                                .on_hover_text("Resolution of the displayed & saved 3D map (0.04 indoor, 0.08 balanced, 0.15 outdoor)");
                                            ui.add(
                                                egui::Slider::new(&mut self.cfg.profile.lio.dense_map_voxel, 0.02..=0.50)
                                                    .fixed_decimals(2)
                                                    .suffix(" m"),
                                            );
                                            ui.end_row();
                                        }

                                        ui.label("Tracking Map Voxel:")
                                            .on_hover_text("ikd-Tree voxel size for SLAM plane fitting. Keep >= 0.20 m so Mid-360 2cm noise doesn't corrupt plane normals");
                                        ui.add(
                                            egui::Slider::new(&mut self.cfg.profile.lio.filter_size_map, 0.10..=1.0)
                                                .fixed_decimals(2)
                                                .suffix(" m"),
                                        );
                                        ui.end_row();

                                        ui.label("Scan Surface Voxel:")
                                            .on_hover_text("Per-frame voxel downsampling for odometry registration (recommended 0.20-0.50 m)");
                                        ui.add(
                                            egui::Slider::new(&mut self.cfg.profile.lio.filter_size_surf, 0.10..=1.0)
                                                .fixed_decimals(2)
                                                .suffix(" m"),
                                        );
                                        ui.end_row();

                                        ui.label("Divergence Guard:")
                                            .on_hover_text("Skip adding frames with high residuals or sudden pose jumps into the dense map");
                                        ui.checkbox(
                                            &mut self.cfg.profile.lio.divergence_guard,
                                            "Protect map from bad frames",
                                        );
                                        ui.end_row();

                                        ui.label("Point Filter (keep 1/N):")
                                            .on_hover_text("1 = keep all points, 2-3 = recommended for real-time Mid-360");
                                        ui.add(egui::Slider::new(&mut self.cfg.profile.lio.point_filter_num, 1..=8));
                                        ui.end_row();

                                        ui.label("Blind Zone Min Range:")
                                            .on_hover_text("Discard points closer than this radius (keep >= 0.7 m when handheld so your body doesn't corrupt tracking)");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.blind)
                                                .range(0.01..=10.0)
                                                .speed(0.05)
                                                .suffix(" m"),
                                        );
                                        ui.end_row();

                                        ui.label("Detection Range (m):");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.det_range)
                                                .range(10.0..=400.0)
                                                .speed(2.0)
                                                .suffix(" m"),
                                        );
                                        ui.end_row();

                                        ui.label("Local Map Cube (m):")
                                            .on_hover_text("Auto-clamped to >= 3.5x Detection Range to prevent sliding-box wipes");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.cube_len)
                                                .range(100.0..=3000.0)
                                                .speed(25.0)
                                                .suffix(" m"),
                                        );
                                        ui.end_row();

                                        ui.label("Live Sensor Mode:");
                                        ui.label(
                                            RichText::new("Mid-360 Direct (Avia, 10 Hz)")
                                                .color(TEXT_MUTED)
                                                .size(12.0),
                                        );
                                        ui.end_row();
                                    });
                            });
                        });

                        ui.add_space(6.0);

                        // 4. AUTO-CORRECTION (LOOP CLOSURE, PGO & RELOCALIZATION)
                        egui::CollapsingHeader::new(
                            RichText::new("🔁 Auto-Correction (Loop Closure & Reloc)")
                                .strong()
                                .size(13.5),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.add_enabled_ui(!running, |ui| {
                                ui.checkbox(
                                    &mut self.cfg.profile.slam.enabled,
                                    "Enable Keyframe SLAM Backend",
                                );
                                ui.add_enabled_ui(self.cfg.profile.slam.enabled, |ui| {
                                    ui.checkbox(
                                        &mut self.cfg.profile.slam.loop_closure_enabled,
                                        "Live Loop Closure + Pose-Graph Opt",
                                    );
                                    ui.checkbox(
                                        &mut self.cfg.profile.slam.auto_relocalize,
                                        "Auto-Relocalize on Lost Tracking / Drop",
                                    );
                                    egui::Grid::new("slam_backend_grid")
                                        .num_columns(2)
                                        .spacing([8.0, 4.0])
                                        .show(ui, |ui| {
                                            ui.label("Keyframe Dist / Angle:");
                                            ui.horizontal(|ui| {
                                                ui.add(
                                                    egui::DragValue::new(&mut self.cfg.profile.slam.keyframe_dist_m)
                                                        .range(0.15..=5.0)
                                                        .speed(0.05)
                                                        .suffix(" m"),
                                                );
                                                ui.add(
                                                    egui::DragValue::new(&mut self.cfg.profile.slam.keyframe_angle_deg)
                                                        .range(5.0..=60.0)
                                                        .speed(1.0)
                                                        .suffix("°"),
                                                );
                                            });
                                            ui.end_row();

                                            ui.label("Loop Search Radius:");
                                            ui.add(
                                                egui::Slider::new(&mut self.cfg.profile.slam.loop_search_radius_m, 2.0..=25.0)
                                                    .suffix(" m"),
                                            );
                                            ui.end_row();

                                            ui.label("Min Keyframe Gap:");
                                            ui.add(egui::Slider::new(&mut self.cfg.profile.slam.loop_min_kf_gap, 8..=60));
                                            ui.end_row();

                                            ui.label("Max ICP RMSE (m):");
                                            ui.add(
                                                egui::DragValue::new(&mut self.cfg.profile.slam.loop_max_icp_rmse)
                                                    .range(0.02..=0.25)
                                                    .speed(0.005)
                                                    .fixed_decimals(3)
                                                    .suffix(" m"),
                                            );
                                            ui.end_row();

                                            ui.label("Min ICP Fitness:");
                                            ui.add(
                                                egui::Slider::new(&mut self.cfg.profile.slam.loop_min_fitness, 0.25..=0.85)
                                                    .fixed_decimals(2),
                                            );
                                            ui.end_row();
                                        });
                                });
                            });
                        });

                        ui.add_space(6.0);

                        // 5. MOVING OBJECT / GHOST CLEANUP (FREE-SPACE RAY-CARVING)
                        egui::CollapsingHeader::new(
                            RichText::new("🧹 Moving Object Cleanup (Ray-Carving)")
                                .strong()
                                .size(13.5),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            ui.add_enabled_ui(!running, |ui| {
                                ui.checkbox(
                                    &mut self.cfg.profile.dynamic_filter.enabled,
                                    "Auto-erase moving people/objects",
                                )
                                .on_hover_text("Erases ghost smears when later scans see empty space behind them");
                                ui.add_enabled_ui(self.cfg.profile.dynamic_filter.enabled, |ui| {
                                    ui.checkbox(
                                        &mut self.cfg.profile.dynamic_filter.live_carving,
                                        "Real-time live carving while mapping",
                                    );
                                    egui::Grid::new("dyn_clean_grid")
                                        .num_columns(2)
                                        .spacing([8.0, 4.0])
                                        .show(ui, |ui| {
                                            ui.label("Clear Obs Needed:")
                                                .on_hover_text("Separate frames that must see through a voxel before erasing it");
                                            ui.add(egui::Slider::new(
                                                &mut self.cfg.profile.dynamic_filter.min_clear_obs,
                                                1..=12,
                                            ));
                                            ui.end_row();

                                            ui.label("Miss / Hit Ratio:")
                                                .on_hover_text("Erase when pass-through rays >= hits * ratio (lower = more aggressive)");
                                            ui.add(
                                                egui::Slider::new(
                                                    &mut self.cfg.profile.dynamic_filter.clear_ratio,
                                                    0.5..=4.0,
                                                )
                                                .fixed_decimals(1),
                                            );
                                            ui.end_row();

                                            ui.label("Max Carve Range:")
                                                .on_hover_text("Maximum distance (m) along rays to carve ghosts");
                                            ui.add(
                                                egui::Slider::new(
                                                    &mut self.cfg.profile.dynamic_filter.max_carve_range_m,
                                                    3.0..=40.0,
                                                )
                                                .suffix(" m"),
                                            );
                                            ui.end_row();

                                            ui.label("Wall Safety Margin:")
                                                .on_hover_text("Stop carving this far before wall hits so static walls are never damaged");
                                            ui.add(
                                                egui::Slider::new(
                                                    &mut self.cfg.profile.dynamic_filter.stop_margin_m,
                                                    0.15..=0.80,
                                                )
                                                .fixed_decimals(2)
                                                .suffix(" m"),
                                            );
                                            ui.end_row();

                                            ui.label("Carve Rays / Frame:");
                                            ui.add(egui::Slider::new(
                                                &mut self.cfg.profile.dynamic_filter.rays_per_frame,
                                                200..=3000,
                                            ));
                                            ui.end_row();
                                        });
                                });
                            });
                        });

                        ui.add_space(6.0);

                        // 5. IMU, IEKF & EXTRINSICS (ADVANCED)
                        egui::CollapsingHeader::new(
                            RichText::new("🧭 IMU, IEKF & Extrinsics").strong().size(13.5),
                        )
                        .default_open(false)
                        .show(ui, |ui| {
                            ui.add_enabled_ui(!running, |ui| {
                                egui::Grid::new("imu_iekf_grid")
                                    .num_columns(2)
                                    .spacing([8.0, 5.0])
                                    .show(ui, |ui| {
                                        ui.label("IEKF Max Iterations:");
                                        ui.add(egui::Slider::new(&mut self.cfg.profile.lio.max_iteration, 1..=10));
                                        ui.end_row();

                                        ui.label("Gyro Cov:");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.gyr_cov)
                                                .range(1e-5..=10.0)
                                                .speed(0.005)
                                                .fixed_decimals(4),
                                        );
                                        ui.end_row();

                                        ui.label("Accel Cov:");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.acc_cov)
                                                .range(1e-5..=10.0)
                                                .speed(0.005)
                                                .fixed_decimals(4),
                                        );
                                        ui.end_row();

                                        ui.label("Gyro Bias Cov:");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.b_gyr_cov)
                                                .range(1e-7..=1.0)
                                                .speed(0.00005)
                                                .fixed_decimals(6),
                                        );
                                        ui.end_row();

                                        ui.label("Accel Bias Cov:");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.b_acc_cov)
                                                .range(1e-7..=1.0)
                                                .speed(0.00005)
                                                .fixed_decimals(6),
                                        );
                                        ui.end_row();

                                        ui.label("Online Extrinsic Est:")
                                            .on_hover_text("Keep OFF for Mid-360's rigid built-in IMU to prevent extrinsic drift");
                                        ui.checkbox(&mut self.cfg.profile.lio.extrinsic_est_en, "Off for Mid-360 (recommended)");
                                        ui.end_row();

                                        ui.label("IMU Time Offset (s):")
                                            .on_hover_text("Fixed offset subtracted from IMU timestamps relative to LiDAR");
                                        ui.add(
                                            egui::DragValue::new(&mut self.cfg.profile.lio.time_offset_lidar_to_imu)
                                                .speed(0.001)
                                                .fixed_decimals(4)
                                                .suffix(" s"),
                                        );
                                        ui.end_row();
                                    });

                                ui.add_space(4.0);
                                ui.horizontal(|ui| {
                                    ui.label(RichText::new("Extrinsic T (m):").strong());
                                    if ui.small_button("Mid-360 Factory").clicked() {
                                        self.cfg.profile.lio.set_mid360_factory_extrinsics();
                                    }
                                    if ui.small_button("Identity").clicked() {
                                        self.cfg.profile.lio.set_identity_extrinsics();
                                    }
                                });
                                ui.horizontal(|ui| {
                                    for (lbl, v) in ["X", "Y", "Z"].iter().zip(self.cfg.profile.lio.extrinsic_t.iter_mut()) {
                                        ui.label(*lbl);
                                        ui.add(egui::DragValue::new(v).speed(0.001).fixed_decimals(5));
                                    }
                                });

                                ui.label(RichText::new("Extrinsic R (3×3):").strong());
                                egui::Grid::new("extrinsic_r_grid")
                                    .num_columns(3)
                                    .spacing([4.0, 3.0])
                                    .show(ui, |ui| {
                                        for row in 0..3 {
                                            for col in 0..3 {
                                                ui.add(
                                                    egui::DragValue::new(&mut self.cfg.profile.lio.extrinsic_r[row * 3 + col])
                                                        .speed(0.01)
                                                        .fixed_decimals(4),
                                                );
                                            }
                                            ui.end_row();
                                        }
                                    });
                            });
                        });

                        ui.add_space(6.0);

                        // 5. 3D VIEWPORT & VISUALIZATION
                        egui::CollapsingHeader::new(
                            RichText::new("🎨 3D View & Z-Slice Filter").strong().size(13.5),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            egui::Grid::new("view_grid")
                                .num_columns(2)
                                .spacing([8.0, 5.0])
                                .show(ui, |ui| {
                                    ui.label("Color Mode:");
                                    egui::ComboBox::from_id_salt("color_mode_cb")
                                        .selected_text(self.cfg.env.view.color_mode.label())
                                        .width(160.0)
                                        .show_ui(ui, |ui| {
                                            for m in ColorMode::ALL {
                                                ui.selectable_value(&mut self.cfg.env.view.color_mode, m, m.label());
                                            }
                                        });
                                    ui.end_row();

                                    ui.label("Point Size:");
                                    ui.add(egui::Slider::new(&mut self.cfg.env.view.point_size, 1.0..=8.0).suffix(" px"));
                                    ui.end_row();

                                    ui.label("Color Z Range:");
                                    ui.checkbox(&mut self.cfg.env.view.auto_color_range, "Auto Z bounds");
                                    ui.end_row();

                                    if !self.cfg.env.view.auto_color_range {
                                        ui.label("Z Min / Max:");
                                        ui.horizontal(|ui| {
                                            ui.add(egui::DragValue::new(&mut self.cfg.env.view.color_z_min).speed(0.1).suffix("m"));
                                            ui.add(egui::DragValue::new(&mut self.cfg.env.view.color_z_max).speed(0.1).suffix("m"));
                                        });
                                        ui.end_row();
                                    }

                                    ui.label("Live Z-Slice Cut:");
                                    ui.checkbox(&mut self.cfg.env.view.z_clip_enabled, "Hide ceiling/floor");
                                    ui.end_row();

                                    if self.cfg.env.view.z_clip_enabled {
                                        ui.label("Clip Z Min:");
                                        if ui
                                            .add(egui::Slider::new(&mut self.cfg.env.view.z_clip_min, -20.0..=20.0).suffix(" m"))
                                            .changed()
                                            && self.cfg.env.view.z_clip_min > self.cfg.env.view.z_clip_max
                                        {
                                            self.cfg.env.view.z_clip_max = self.cfg.env.view.z_clip_min;
                                        }
                                        ui.end_row();

                                        ui.label("Clip Z Max:");
                                        if ui
                                            .add(egui::Slider::new(&mut self.cfg.env.view.z_clip_max, -20.0..=20.0).suffix(" m"))
                                            .changed()
                                            && self.cfg.env.view.z_clip_max < self.cfg.env.view.z_clip_min
                                        {
                                            self.cfg.env.view.z_clip_min = self.cfg.env.view.z_clip_max;
                                        }
                                        ui.end_row();
                                    }

                                    ui.label("Grid Radius:");
                                    ui.add(egui::Slider::new(&mut self.cfg.env.view.grid_extent, 5..=80).suffix(" m"));
                                    ui.end_row();
                                });

                            ui.horizontal_wrapped(|ui| {
                                ui.checkbox(&mut self.cfg.env.view.show_grid, "Grid");
                                ui.checkbox(&mut self.cfg.env.view.show_axes, "Axes");
                                ui.checkbox(&mut self.cfg.env.view.show_trajectory, "Trajectory");
                                ui.checkbox(&mut self.cfg.env.view.show_loop_closures, "Loop Links");
                                ui.checkbox(&mut self.cfg.env.view.show_sensor_pose, "LiDAR Pose");
                                ui.checkbox(&mut self.cfg.env.view.follow_sensor, "Follow LiDAR");
                            });
                        });

                        ui.add_space(6.0);

                        // 6. EXPORT SETTINGS
                        egui::CollapsingHeader::new(
                            RichText::new("💾 Export Settings").strong().size(13.5),
                        )
                        .default_open(true)
                        .show(ui, |ui| {
                            egui::Grid::new("export_grid")
                                .num_columns(2)
                                .spacing([8.0, 5.0])
                                .show(ui, |ui| {
                                    ui.label("Output Folder:");
                                    ui.horizontal(|ui| {
                                        ui.add(
                                            egui::TextEdit::singleline(&mut self.cfg.env.export.output_dir)
                                                .desired_width(130.0),
                                        );
                                        if ui.small_button("…").on_hover_text("Choose output folder").clicked() {
                                            if let Some(d) = rfd::FileDialog::new()
                                                .set_directory(self.cfg.output_dir_path())
                                                .pick_folder()
                                            {
                                                self.cfg.env.export.output_dir = d.to_string_lossy().to_string();
                                            }
                                        }
                                    });
                                    ui.end_row();

                                    ui.label("Map Format:");
                                    egui::ComboBox::from_id_salt("map_fmt_cb")
                                        .selected_text(self.cfg.env.export.format.label())
                                        .width(160.0)
                                        .show_ui(ui, |ui| {
                                            for f in MapFormat::ALL {
                                                ui.selectable_value(&mut self.cfg.env.export.format, f, f.label());
                                            }
                                        });
                                    ui.end_row();
                                });

                            ui.checkbox(&mut self.cfg.env.export.auto_save_on_stop, "Auto-save map when stopping");
                            ui.checkbox(&mut self.cfg.env.export.save_trajectory, "Also save trajectory (pos_log.txt)");
                            ui.checkbox(
                                &mut self.cfg.env.export.apply_z_clip_on_export,
                                "Apply active Z-Slice filter when exporting",
                            );
                        });

                        ui.add_space(6.0);

                        // 7. SIMULATION DEMO SETTINGS
                        egui::CollapsingHeader::new(
                            RichText::new("🧪 Simulation Demo Options").strong().size(13.5),
                        )
                        .default_open(false)
                        .show(ui, |ui| {
                            ui.add_enabled_ui(!running, |ui| {
                                egui::Grid::new("sim_grid")
                                    .num_columns(2)
                                    .spacing([8.0, 4.0])
                                    .show(ui, |ui| {
                                        ui.label("Duration (s):");
                                        ui.add(egui::DragValue::new(&mut self.cfg.env.sim.duration).range(5.0..=180.0));
                                        ui.end_row();
                                        ui.label("Orbit Radius (m):");
                                        ui.add(egui::DragValue::new(&mut self.cfg.env.sim.radius).range(1.0..=30.0).speed(0.2));
                                        ui.end_row();
                                        ui.label("Points / Scan:");
                                        ui.add(egui::DragValue::new(&mut self.cfg.env.sim.points_per_scan).range(400..=6000).speed(100));
                                        ui.end_row();
                                    });
                                ui.checkbox(&mut self.cfg.env.sim.realtime_pacing, "Smooth real-time playback");
                            });
                        });

                        ui.add_space(6.0);

                        // 8. ROS 2 TOPICS & CONTROL STATUS
                        egui::CollapsingHeader::new(
                            RichText::new("🤖 ROS 2 Node & Topics").strong().size(13.5),
                        )
                        .default_open(false)
                        .show(ui, |ui| {
                            let ros_active = self.ros2.handle.is_enabled();
                            ui.horizontal(|ui| {
                                ui.label("Bridge:");
                                ui.label(
                                    RichText::new(if ros_active {
                                        "● Active (r2r / DDS)"
                                    } else {
                                        "○ Disabled / Offline"
                                    })
                                    .strong()
                                    .color(if ros_active { ACCENT_GREEN } else { TEXT_MUTED }),
                                );
                            });
                            let r = &self.cfg.env.ros2;
                            ui.label(
                                RichText::new(format!(
                                    "Node: {}   NS: {}   Frames: {} -> {} -> {} -> {}",
                                    r.node_name,
                                    if r.namespace.is_empty() { "/" } else { &r.namespace },
                                    r.frames.map,
                                    r.frames.odom,
                                    r.frames.base_link,
                                    r.frames.lidar,
                                ))
                                .font(FontId::monospace(10.5))
                                .color(TEXT_MUTED),
                            );
                            ui.add_space(3.0);
                            ui.label(RichText::new("Data Topics:").strong().size(11.5));
                            for (label, topic) in [
                                ("Map", &r.topics.map_cloud),
                                ("Scan", &r.topics.cloud_registered),
                                ("Raw", &r.topics.cloud_raw),
                                ("IMU", &r.topics.imu),
                                ("Odom", &r.topics.odometry),
                                ("Pose", &r.topics.pose),
                                ("Path", &r.topics.path),
                                ("Status", &r.topics.status_text),
                                ("Diag", &r.topics.status),
                            ] {
                                ui.label(
                                    RichText::new(format!(
                                        "  {:6} {}",
                                        label,
                                        r.resolve_topic(topic)
                                    ))
                                    .font(FontId::monospace(10.0))
                                    .color(Color32::from_rgb(160, 185, 210)),
                                );
                            }
                            ui.add_space(3.0);
                            ui.label(RichText::new("Control Topics:").strong().size(11.5));
                            for (label, topic) in [
                                ("Ctrl", &r.topics.cmd_control),
                                ("Prof", &r.topics.cmd_profile),
                                ("Save", &r.topics.cmd_save_map),
                                ("Mode", &r.topics.cmd_mode),
                                ("Param", &r.topics.cmd_param),
                                ("Ack", &r.topics.cmd_ack),
                            ] {
                                ui.label(
                                    RichText::new(format!(
                                        "  {:6} {}",
                                        label,
                                        r.resolve_topic(topic)
                                    ))
                                    .font(FontId::monospace(10.0))
                                    .color(Color32::from_rgb(140, 210, 185)),
                                );
                            }
                        });
                    });
                });
        }

        // =====================================================================
        // CENTER 3D VULKAN VIEWPORT + ZED-STYLE FLOATING HUDS
        // =====================================================================
        egui::CentralPanel::default()
            .frame(egui::Frame::new().fill(Color32::from_rgb(15, 19, 25)))
            .show(ctx, |ui| {
                let rect = ui.available_rect_before_wrap();
                let response = ui.allocate_rect(rect, egui::Sense::click_and_drag());

                // Mouse controls: Left drag = orbit, Right/Middle or Shift+Left = pan, Scroll = zoom
                if response.dragged_by(egui::PointerButton::Primary) {
                    let d = response.drag_delta();
                    if ui.input(|i| i.modifiers.shift) {
                        self.camera.pan(d.x, d.y);
                    } else {
                        self.camera.orbit(d.x, d.y);
                    }
                }
                if response.dragged_by(egui::PointerButton::Secondary)
                    || response.dragged_by(egui::PointerButton::Middle)
                {
                    let d = response.drag_delta();
                    self.camera.pan(d.x, d.y);
                }
                if response.hovered() {
                    let scroll = ui.input(|i| i.raw_scroll_delta.y);
                    if scroll.abs() > 0.0 {
                        self.camera.zoom(scroll);
                    }
                }
                if response.double_clicked() {
                    self.camera.reset();
                }

                // Render 3D Vulkan point cloud + grid + trajectory + loop links + pose
                let aspect = (rect.width() / rect.height().max(1.0)).max(0.1);
                let mvp = self.camera.mvp(aspect);
                let cb = make_paint_callback(
                    rect,
                    ctx.pixels_per_point(),
                    self.engine.shared.clone(),
                    mvp,
                    self.cfg.env.view.clone(),
                );
                ui.painter().add(cb);

                // Floating Camera Presets Bar (Top-Right of 3D Viewport, pivot-anchored)
                egui::Area::new(egui::Id::new("camera_hud"))
                    .pivot(egui::Align2::RIGHT_TOP)
                    .fixed_pos(rect.right_top() + Vec2::new(-12.0, 10.0))
                    .show(ctx, |ui| {
                        egui::Frame::new()
                            .fill(Color32::from_rgba_unmultiplied(18, 22, 30, 215))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(51, 65, 85)))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(egui::Margin::symmetric(6, 4))
                            .show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    if ui.small_button("3D").clicked() {
                                        self.camera.set_perspective();
                                    }
                                    if ui.small_button("Top").clicked() {
                                        self.camera.set_top_down();
                                    }
                                    if ui.small_button("Side").clicked() {
                                        self.camera.set_side_view();
                                    }
                                    if ui.small_button("Fit Map").clicked() {
                                        let s = self
                                            .engine
                                            .shared
                                            .lock()
                                            .unwrap_or_else(|e| e.into_inner());
                                        self.camera.fit_points(&s.points);
                                    }
                                    if ui.small_button("Reset").clicked() {
                                        self.camera.reset();
                                    }
                                });
                            });
                    });

                // Floating Live Telemetry HUD (Top-Left of 3D Viewport)
                let rpy = quat_to_euler_deg(&tel.quat);
                let speed = (tel.vel[0].powi(2) + tel.vel[1].powi(2) + tel.vel[2].powi(2)).sqrt();
                egui::Area::new(egui::Id::new("telemetry_hud"))
                    .fixed_pos(rect.left_top() + Vec2::new(12.0, 10.0))
                    .show(ctx, |ui| {
                        egui::Frame::new()
                            .fill(Color32::from_rgba_unmultiplied(16, 20, 28, 210))
                            .stroke(Stroke::new(1.0_f32, Color32::from_rgb(45, 58, 74)))
                            .corner_radius(CornerRadius::same(8))
                            .inner_margin(egui::Margin::symmetric(10, 8))
                            .show(ui, |ui| {
                                if running && mode != SessionMode::LivePreview {
                                    let h_col = match tel.health {
                                        TrackingHealth::Good => ACCENT_GREEN,
                                        TrackingHealth::Initializing => ACCENT_AMBER,
                                        TrackingHealth::Relocalizing => ACCENT_BLUE,
                                        TrackingHealth::Degraded | TrackingHealth::LinkLost => ACCENT_RED,
                                        TrackingHealth::Idle => TEXT_MUTED,
                                    };
                                    ui.label(
                                        RichText::new(format!("● {}", tel.health.label()))
                                            .strong()
                                            .size(12.0)
                                            .color(h_col),
                                    );
                                }
                                ui.label(
                                    RichText::new(format!(
                                        "Map: {} pts   |   Time: {:.1}s",
                                        tel.map_points, tel.elapsed_secs
                                    ))
                                    .strong()
                                    .size(12.5)
                                    .color(ACCENT_CYAN),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "Pos:  X {:+.2}  Y {:+.2}  Z {:+.2} m",
                                        tel.pos[0], tel.pos[1], tel.pos[2]
                                    ))
                                    .font(FontId::monospace(11.5))
                                    .color(Color32::from_rgb(226, 232, 240)),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "RPY:  R {:+.1}° P {:+.1}° Y {:+.1}°",
                                        rpy[0], rpy[1], rpy[2]
                                    ))
                                    .font(FontId::monospace(11.5))
                                    .color(Color32::from_rgb(203, 213, 225)),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "Vel:  {:.2} m/s   |   Res: {:.2} cm   |   Feats: {}",
                                        speed,
                                        tel.res_mean * 100.0,
                                        tel.effct_feat_num
                                    ))
                                    .font(FontId::monospace(11.0))
                                    .color(TEXT_MUTED),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "KF: {}  |  Loops: {}  |  Reloc: {}  |  Cleaned: {}",
                                        tel.keyframes,
                                        tel.loop_closures,
                                        tel.relocalizations,
                                        tel.cleaned_points
                                    ))
                                    .font(FontId::monospace(10.5))
                                    .color(if tel.loop_closures > 0 || tel.relocalizations > 0 || tel.cleaned_points > 0 {
                                        ACCENT_GREEN
                                    } else {
                                        Color32::from_rgb(138, 156, 178)
                                    }),
                                );
                                ui.label(
                                    RichText::new(format!(
                                        "Scan: {:.1} ms  |  Clock: {}  |  Rej: {}  |  Drops: {}",
                                        tel.last_scan_span_ms,
                                        if tel.using_hw_clock { "HW ns" } else { "Host" },
                                        tel.rejected_frames,
                                        tel.link_drops
                                    ))
                                    .font(FontId::monospace(10.5))
                                    .color(if tel.link_drops > 0 {
                                        ACCENT_RED
                                    } else {
                                        Color32::from_rgb(125, 145, 168)
                                    }),
                                );
                                if tel.imu_samples > 0 {
                                    ui.label(
                                        RichText::new(format!(
                                            "IMU:  a=({:+.2},{:+.2},{:+.2})  g=({:+.2},{:+.2},{:+.2})",
                                            tel.last_imu_acc[0],
                                            tel.last_imu_acc[1],
                                            tel.last_imu_acc[2],
                                            tel.last_imu_gyr[0],
                                            tel.last_imu_gyr[1],
                                            tel.last_imu_gyr[2],
                                        ))
                                        .font(FontId::monospace(10.5))
                                        .color(Color32::from_rgb(125, 145, 168)),
                                    );
                                }
                            });
                    });

                // Subtle bottom-left navigation hint inside 3D viewport
                egui::Area::new(egui::Id::new("nav_hint_hud"))
                    .fixed_pos(rect.left_bottom() + Vec2::new(12.0, -28.0))
                    .show(ctx, |ui| {
                        egui::Frame::new()
                            .fill(Color32::from_rgba_unmultiplied(16, 20, 28, 175))
                            .corner_radius(CornerRadius::same(6))
                            .inner_margin(egui::Margin::symmetric(8, 3))
                            .show(ui, |ui| {
                                ui.label(
                                    RichText::new(
                                        "LMB: Orbit  •  RMB / Shift+LMB: Pan  •  Scroll: Zoom  •  Double-Click: Reset",
                                    )
                                    .size(11.0)
                                    .color(TEXT_MUTED),
                                );
                            });
                    });
            });
    }
}

fn apply_zed_dark_theme(ctx: &egui::Context) {
    let mut visuals = egui::Visuals::dark();
    visuals.panel_fill = PANEL_BG;
    visuals.window_fill = CARD_BG;
    visuals.extreme_bg_color = Color32::from_rgb(13, 16, 22);
    visuals.faint_bg_color = Color32::from_rgb(24, 30, 40);
    visuals.widgets.inactive.bg_fill = Color32::from_rgb(33, 41, 54);
    visuals.widgets.inactive.weak_bg_fill = Color32::from_rgb(33, 41, 54);
    visuals.widgets.inactive.corner_radius = CornerRadius::same(5);
    visuals.widgets.hovered.bg_fill = Color32::from_rgb(45, 56, 73);
    visuals.widgets.hovered.weak_bg_fill = Color32::from_rgb(45, 56, 73);
    visuals.widgets.hovered.corner_radius = CornerRadius::same(5);
    visuals.widgets.active.bg_fill = Color32::from_rgb(0, 150, 136);
    visuals.widgets.active.corner_radius = CornerRadius::same(5);
    visuals.selection.bg_fill = ACCENT_CYAN.gamma_multiply(0.32);
    visuals.selection.stroke = Stroke::new(1.0_f32, ACCENT_CYAN);
    ctx.set_visuals(visuals);
}
