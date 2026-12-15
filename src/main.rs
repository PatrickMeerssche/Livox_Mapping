mod config;
mod dynamic_filter;
mod engine;
mod io;
mod logging;
#[cfg(feature = "gui")]
mod renderer;
mod ros2_bridge;
mod slam_backend;
#[cfg(feature = "gui")]
mod ui;

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use crate::config::{AppConfig, InputSource, RunMode};
use crate::engine::MappingEngine;
use crate::io::quat_to_euler_deg;
use crate::ros2_bridge::Ros2Bridge;

struct CliArgs {
    config_path: Option<PathBuf>,
    profile_override: Option<String>,
    headless_override: Option<bool>,
    mode_override: Option<RunMode>,
    input_override: Option<InputSource>,
    ros2_override: Option<bool>,
    diag: bool,
    list_profiles: bool,
}

fn print_usage() {
    println!("Livox_Mapping — ROS 2 Humble & Headless/Vulkan 3D Spatial Mapping Studio (Livox Mid-360)");
    println!();
    println!("USAGE:");
    println!("  Livox_Mapping [OPTIONS]");
    println!();
    println!("OPTIONS:");
    println!("  -c, --config <FILE>     Path to master YAML config (default: ./config.yaml)");
    println!("  -p, --profile <NAME>    Override profile YAML in profiles/ (e.g. indoor_high_detail.yaml)");
    println!("      --headless          Run without GUI (headless ROS 2 / robot mode)");
    println!("      --gui               Launch Vulkan 3D GUI alongside ROS 2");
    println!("      --mode <MODE>       Override runtime.mode: mapping | preview | sim");
    println!("      --input <SRC>       Override runtime.input_source: livox_sdk2 | ros2_topics");
    println!("      --no-ros2           Disable ROS 2 node for this run");
    println!("      --list-profiles     List available YAML profiles and exit");
    println!("      --diag              Run a 5-second headless Mid-360 hardware diagnostic");
    println!("  -h, --help              Show this help message");
}

fn parse_cli() -> CliArgs {
    let mut out = CliArgs {
        config_path: None,
        profile_override: None,
        headless_override: None,
        mode_override: None,
        input_override: None,
        ros2_override: None,
        diag: false,
        list_profiles: false,
    };

    let raw: Vec<String> = std::env::args().skip(1).collect();
    let mut i = 0usize;
    while i < raw.len() {
        let arg = &raw[i];
        // Ignore empty strings (e.g. from ROS 2 launch substitutions) and standard `--ros-args ...`
        if arg.trim().is_empty() {
            i += 1;
            continue;
        }
        // Skip standard ROS 2 launch remapping arguments (`--ros-args ... --`) without dropping trailing flags
        if arg == "--ros-args" {
            i += 1;
            while i < raw.len() && raw[i] != "--" {
                i += 1;
            }
            if i < raw.len() && raw[i] == "--" {
                i += 1;
            }
            continue;
        }
        match arg.as_str() {
            "-h" | "--help" => {
                print_usage();
                std::process::exit(0);
            }
            "--diag" => out.diag = true,
            "--list-profiles" => out.list_profiles = true,
            "--headless" => out.headless_override = Some(true),
            "--gui" => out.headless_override = Some(false),
            "--no-ros2" => out.ros2_override = Some(false),
            "-c" | "--config" => {
                i += 1;
                let Some(val) = raw.get(i) else {
                    eprintln!("Error: {arg} requires a file path");
                    std::process::exit(2);
                };
                out.config_path = Some(PathBuf::from(val));
            }
            "-p" | "--profile" => {
                i += 1;
                let Some(val) = raw.get(i) else {
                    eprintln!("Error: {arg} requires a profile filename");
                    std::process::exit(2);
                };
                out.profile_override = Some(val.clone());
            }
            "--mode" => {
                i += 1;
                let Some(val) = raw.get(i) else {
                    eprintln!("Error: --mode requires mapping | preview | sim");
                    std::process::exit(2);
                };
                let Some(m) = RunMode::parse_str(val) else {
                    eprintln!("Error: invalid mode '{val}' (use mapping | preview | sim)");
                    std::process::exit(2);
                };
                out.mode_override = Some(m);
            }
            "--input" => {
                i += 1;
                let Some(val) = raw.get(i) else {
                    eprintln!("Error: --input requires livox_sdk2 | ros2_topics");
                    std::process::exit(2);
                };
                out.input_override = match val.to_ascii_lowercase().as_str() {
                    "livox_sdk2" | "sdk2" | "udp" => Some(InputSource::LivoxSdk2),
                    "ros2_topics" | "ros2" | "bag" => Some(InputSource::Ros2Topics),
                    _ => {
                        eprintln!("Error: invalid input '{val}' (use livox_sdk2 | ros2_topics)");
                        std::process::exit(2);
                    }
                };
            }
            other => {
                if let Some(val) = other.strip_prefix("--config=") {
                    out.config_path = Some(PathBuf::from(val));
                } else if let Some(val) = other.strip_prefix("--profile=") {
                    out.profile_override = Some(val.to_string());
                } else if let Some(val) = other.strip_prefix("profile=") {
                    out.profile_override = Some(val.to_string());
                } else if let Some(val) = other.strip_prefix("--mode=") {
                    let Some(m) = RunMode::parse_str(val) else {
                        eprintln!("Error: invalid mode '{val}' (use mapping | preview | sim)");
                        std::process::exit(2);
                    };
                    out.mode_override = Some(m);
                } else if let Some(val) = other.strip_prefix("--input=") {
                    out.input_override = match val.to_ascii_lowercase().as_str() {
                        "livox_sdk2" | "sdk2" | "udp" => Some(InputSource::LivoxSdk2),
                        "ros2_topics" | "ros2" | "bag" => Some(InputSource::Ros2Topics),
                        _ => {
                            eprintln!(
                                "Error: invalid input '{val}' (use livox_sdk2 | ros2_topics)"
                            );
                            std::process::exit(2);
                        }
                    };
                } else {
                    eprintln!("Unknown argument: {other}");
                    print_usage();
                    std::process::exit(2);
                }
            }
        }
        i += 1;
    }
    out
}

fn run_headless(mut cfg: AppConfig, mut ros2: Ros2Bridge, shutdown: Arc<AtomicBool>) {
    let mut engine = MappingEngine::new(ros2.handle.clone());
    let mut auto_started = false;
    if cfg.env.runtime.auto_start {
        engine.start_configured_mode(cfg.clone());
        auto_started = true;
    } else {
        tracing::info!(
            "Headless node ready (auto_start=false). Publish 'start' to {} to begin mapping.",
            cfg.env.ros2.resolve_topic(&cfg.env.ros2.topics.cmd_control)
        );
    }

    let mut last_status = Instant::now();
    let mut last_telem = Instant::now();

    while !shutdown.load(Ordering::Relaxed) {
        let running = engine.is_running();

        // Exit cleanly after a timed capture (`auto_stop_enabled: true`) finishes in headless mode
        if auto_started && !running && cfg.profile.sensor.auto_stop_enabled {
            tracing::info!("Timed auto-stop session completed — exiting headless node cleanly.");
            break;
        }

        // Drain ROS 2 control commands (topics + std_srvs/Trigger services)
        while let Ok(req) = ros2.cmd_rx.try_recv() {
            let (stop_app, ack) = engine.dispatch_control_command(&mut cfg, req.cmd.clone());
            tracing::info!("Command result: {ack}");
            req.respond(ack);
            if stop_app {
                shutdown.store(true, Ordering::SeqCst);
                break;
            }
        }

        let status_interval = Duration::from_secs_f64(
            (1.0 / cfg.env.ros2.rates.status_hz.clamp(0.2, 10.0)).max(0.1),
        );
        if last_status.elapsed() >= status_interval {
            last_status = Instant::now();
            engine.publish_ros2_status(&cfg.env.profile);
        }

        let telem_interval = Duration::from_secs_f64(
            cfg.env.logging.telemetry_interval_secs.clamp(0.5, 60.0),
        );
        if last_telem.elapsed() >= telem_interval {
            last_telem = Instant::now();
            let (mode, t) = {
                let s = engine.shared.lock().unwrap_or_else(|e| e.into_inner());
                (s.mode, s.telemetry.clone())
            };
            let rpy = quat_to_euler_deg(&t.quat);
            tracing::info!(
                "TELEM mode={} health={} t={:.1}s pts={} kf={} loops={} reloc={} clean={} frames={} imu={} res={:.2}cm drops={} pos=({:+.2},{:+.2},{:+.2}) rpy=({:+.1},{:+.1},{:+.1})",
                mode.label(),
                t.health.label(),
                t.elapsed_secs,
                t.map_points,
                t.keyframes,
                t.loop_closures,
                t.relocalizations,
                t.cleaned_points,
                t.lidar_frames,
                t.imu_samples,
                t.res_mean * 100.0,
                t.link_drops,
                t.pos[0],
                t.pos[1],
                t.pos[2],
                rpy[0],
                rpy[1],
                rpy[2],
            );
        }

        std::thread::sleep(Duration::from_millis(20));
    }

    tracing::info!("Stopping mapping engine (final PGO + auto-save if enabled)...");
    engine.stop();
    ros2.shutdown();
    tracing::info!("Livox_Mapping headless shutdown complete.");
}

#[cfg(feature = "gui")]
fn run_gui(
    cfg: AppConfig,
    ros2: Ros2Bridge,
    shutdown: Arc<AtomicBool>,
) -> Result<(), String> {
    use eframe::egui;
    use eframe::egui_wgpu::{wgpu, WgpuConfiguration, WgpuSetup, WgpuSetupCreateNew};

    let wgpu_options = WgpuConfiguration {
        wgpu_setup: WgpuSetup::CreateNew(WgpuSetupCreateNew {
            instance_descriptor: wgpu::InstanceDescriptor {
                backends: wgpu::Backends::from_env()
                    .unwrap_or(wgpu::Backends::VULKAN | wgpu::Backends::GL),
                ..Default::default()
            },
            power_preference: wgpu::PowerPreference::HighPerformance,
            device_descriptor: Arc::new(|adapter| wgpu::DeviceDescriptor {
                label: Some("Livox_Mapping Vulkan Device"),
                required_features: wgpu::Features::empty(),
                required_limits: adapter.limits(),
                memory_hints: wgpu::MemoryHints::Performance,
            }),
            ..Default::default()
        }),
        ..Default::default()
    };

    let options = eframe::NativeOptions {
        renderer: eframe::Renderer::Wgpu,
        wgpu_options,
        viewport: egui::ViewportBuilder::default()
            .with_title("Livox_Mapping — Mid-360 3D Spatial Mapping Studio (ROS 2 + Vulkan + FAST-LIO2)")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([960.0, 620.0]),
        ..Default::default()
    };

    eframe::run_native(
        "Livox_Mapping",
        options,
        Box::new(move |cc| Ok(Box::new(ui::LivoxMappingApp::new(cc, cfg, ros2, shutdown)))),
    )
    .map_err(|e| format!("GUI error: {e}"))
}

fn main() {
    let cli = parse_cli();

    let mut cfg = match AppConfig::load(
        cli.config_path.as_deref(),
        cli.profile_override.as_deref(),
    ) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("Configuration error: {e}");
            std::process::exit(1);
        }
    };

    if cli.list_profiles {
        println!(
            "Profiles directory: {}",
            cfg.profiles_dir_path().display()
        );
        for name in cfg.list_available_profiles() {
            let marker = if name == cfg.env.profile { "*" } else { " " };
            println!(" {marker} {name}");
        }
        return;
    }

    if let Some(h) = cli.headless_override {
        cfg.env.runtime.headless = h;
    }
    if let Some(m) = cli.mode_override {
        cfg.env.runtime.mode = m;
    }
    if let Some(inp) = cli.input_override {
        cfg.env.runtime.input_source = inp;
    }
    if let Some(r) = cli.ros2_override {
        cfg.env.ros2.enabled = r;
    }

    // Initialize dual terminal + logs/ file logging before anything else
    let log_dir = cfg.log_dir_path();
    match logging::init_logging(&log_dir, &cfg.env.logging) {
        Ok(log_file) => {
            tracing::info!("Session log file: {}", log_file.display());
        }
        Err(e) => {
            eprintln!("Warning: could not initialize file logging: {e}");
        }
    }

    tracing::info!(
        config = %cfg.config_path.display(),
        profile = %cfg.env.profile,
        profile_name = %cfg.profile.name,
        headless = cfg.env.runtime.headless,
        mode = cfg.env.runtime.mode.as_str(),
        input = cfg.env.runtime.input_source.as_str(),
        ros2_enabled = cfg.env.ros2.enabled,
        "Loaded YAML configuration"
    );

    if cli.diag {
        engine::run_live_diag(cfg);
        return;
    }

    let shutdown = Arc::new(AtomicBool::new(false));
    let sh_sig = shutdown.clone();
    if let Err(e) = ctrlc::set_handler(move || {
        tracing::warn!("Signal received (SIGINT/SIGTERM) — finalizing map and shutting down...");
        sh_sig.store(true, Ordering::SeqCst);
    }) {
        tracing::warn!("Could not install SIGINT/SIGTERM handler: {e}");
    }

    let ros2 = match Ros2Bridge::start(&cfg) {
        Ok(b) => b,
        Err(e) => {
            tracing::error!("ROS 2 initialization failed: {e}");
            tracing::warn!("Continuing without ROS 2 bridge (source /opt/ros/humble/setup.bash to enable).");
            Ros2Bridge::disabled()
        }
    };

    if cfg.env.runtime.headless {
        run_headless(cfg, ros2, shutdown);
    } else {
        #[cfg(feature = "gui")]
        {
            if let Err(e) = run_gui(cfg, ros2, shutdown) {
                tracing::error!("{e}");
                std::process::exit(1);
            }
        }
        #[cfg(not(feature = "gui"))]
        {
            tracing::warn!("Binary compiled without `gui` feature — running in headless mode.");
            run_headless(cfg, ros2, shutdown);
        }
    }
}
