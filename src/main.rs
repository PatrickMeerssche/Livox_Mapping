mod config;
mod dynamic_filter;
mod engine;
mod io;
mod renderer;
mod slam_backend;
mod ui;

use std::sync::Arc;

use eframe::egui;
use eframe::egui_wgpu::{wgpu, WgpuConfiguration, WgpuSetup, WgpuSetupCreateNew};

fn print_usage() {
    println!("Livox_Mapping — Standalone 3D LiDAR-Inertial Mapping Studio (Livox Mid-360, no ROS)");
    println!();
    println!("USAGE:");
    println!("  Livox_Mapping            Launch the Vulkan 3D mapping GUI");
    println!("  Livox_Mapping --diag     Run a 5-second headless Mid-360 hardware diagnostic");
    println!("  Livox_Mapping --help     Show this help message");
}

fn main() -> eframe::Result<()> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    for arg in &args {
        match arg.as_str() {
            "-h" | "--help" => {
                print_usage();
                return Ok(());
            }
            "--diag" => {
                let cfg = config::AppConfig::load_or_default();
                engine::run_live_diag(cfg);
                return Ok(());
            }
            other => {
                eprintln!("Unknown argument: {other}");
                print_usage();
                std::process::exit(2);
            }
        }
    }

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
            .with_title("Livox_Mapping — Mid-360 3D Spatial Mapping Studio (Vulkan + FAST-LIO2)")
            .with_inner_size([1440.0, 900.0])
            .with_min_inner_size([960.0, 620.0]),
        ..Default::default()
    };

    eframe::run_native(
        "Livox_Mapping",
        options,
        Box::new(|cc| Ok(Box::new(ui::LivoxMappingApp::new(cc)))),
    )
}
