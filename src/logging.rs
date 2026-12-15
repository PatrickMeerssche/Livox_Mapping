use std::fs::{File, OpenOptions};
use std::io::{self, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

use tracing_subscriber::filter::EnvFilter;
use tracing_subscriber::fmt::writer::MakeWriter;
use tracing_subscriber::layer::SubscriberExt;
use tracing_subscriber::util::SubscriberInitExt;
use tracing_subscriber::Layer;

use crate::config::LoggingConfig;

/// Thread-safe, auto-flushing shared log file writer so crashes or signals never drop log lines.
#[derive(Clone)]
struct SharedFileWriter {
    file: Arc<Mutex<File>>,
}

struct LockedFileGuard {
    file: Arc<Mutex<File>>,
}

impl Write for LockedFileGuard {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        let mut f = self.file.lock().unwrap_or_else(|e| e.into_inner());
        f.write(buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        let mut f = self.file.lock().unwrap_or_else(|e| e.into_inner());
        f.flush()
    }
}

impl<'a> MakeWriter<'a> for SharedFileWriter {
    type Writer = LockedFileGuard;

    fn make_writer(&'a self) -> Self::Writer {
        LockedFileGuard {
            file: self.file.clone(),
        }
    }
}

/// Prune old `livox_mapping_*.log` files beyond `max_files` (keeping newest).
fn prune_old_logs(log_dir: &Path, max_files: usize) {
    if max_files == 0 {
        return;
    }
    let Ok(entries) = std::fs::read_dir(log_dir) else {
        return;
    };
    let mut log_files: Vec<(std::time::SystemTime, PathBuf)> = entries
        .flatten()
        .filter_map(|e| {
            let p = e.path();
            let name = p.file_name()?.to_str()?;
            if name.starts_with("livox_mapping_") && name.ends_with(".log") {
                let mtime = e.metadata().ok()?.modified().ok()?;
                Some((mtime, p))
            } else {
                None
            }
        })
        .collect();

    if log_files.len() <= max_files {
        return;
    }
    log_files.sort_by_key(|(t, _)| *t);
    let to_remove = log_files.len().saturating_sub(max_files);
    for (_, path) in log_files.into_iter().take(to_remove) {
        let _ = std::fs::remove_file(path);
    }
}

fn build_filter(level: &str) -> EnvFilter {
    let lvl = level.trim().to_ascii_lowercase();
    let lvl = match lvl.as_str() {
        "trace" | "debug" | "info" | "warn" | "error" => lvl.as_str(),
        _ => "info",
    };
    // Silence noisy third-party GPU/windowing internals while keeping our app + fast_lio verbose
    let directive = format!(
        "{lvl},wgpu_core=warn,wgpu_hal=warn,naga=warn,winit=warn,eframe=warn,egui_wgpu=warn,calloop=warn,zbus=warn"
    );
    EnvFilter::try_new(&directive).unwrap_or_else(|_| EnvFilter::new("info"))
}

/// Initialize dual logging: colored terminal output + detailed per-session file in `log_dir`.
/// Returns the created log file path.
pub fn init_logging(log_dir: &Path, cfg: &LoggingConfig) -> Result<PathBuf, String> {
    std::fs::create_dir_all(log_dir)
        .map_err(|e| format!("Failed to create log directory {}: {e}", log_dir.display()))?;

    prune_old_logs(log_dir, cfg.max_log_files.saturating_sub(1));

    let ts = chrono::Local::now().format("%Y-%m-%d_%H-%M-%S");
    let log_path = log_dir.join(format!("livox_mapping_{ts}.log"));
    let file = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&log_path)
        .map_err(|e| format!("Failed to open log file {}: {e}", log_path.display()))?;

    let file_writer = SharedFileWriter {
        file: Arc::new(Mutex::new(file)),
    };

    let term_filter = EnvFilter::try_from_default_env()
        .unwrap_or_else(|_| build_filter(&cfg.terminal_level));
    let file_filter = build_filter(&cfg.file_level);

    let term_layer = tracing_subscriber::fmt::layer()
        .with_ansi(true)
        .with_target(true)
        .with_timer(tracing_subscriber::fmt::time::ChronoLocal::new(
            "%H:%M:%S%.3f".to_string(),
        ))
        .with_filter(term_filter);

    let file_layer = tracing_subscriber::fmt::layer()
        .with_ansi(false)
        .with_target(true)
        .with_file(true)
        .with_line_number(true)
        .with_timer(tracing_subscriber::fmt::time::ChronoLocal::new(
            "%Y-%m-%d %H:%M:%S%.3f".to_string(),
        ))
        .with_writer(file_writer)
        .with_filter(file_filter);

    let _ = tracing_subscriber::registry()
        .with(term_layer)
        .with(file_layer)
        .try_init();

    Ok(log_path)
}
