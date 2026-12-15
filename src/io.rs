use std::fs::File;
use std::io::{BufRead, BufReader, BufWriter, Read, Seek, Write};
use std::path::{Path, PathBuf};

use bytemuck::{Pod, Zeroable};

use crate::config::MapFormat;

/// Compact GPU-ready point vertex: x, y, z (meters), intensity (0..255).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, Pod, Zeroable)]
pub struct PointGpu {
    pub x: f32,
    pub y: f32,
    pub z: f32,
    pub intensity: f32,
}

#[derive(Clone, Debug)]
pub struct PoseSample {
    pub time: f64,
    pub pos: [f64; 3],
    /// Quaternion (w, x, y, z)
    pub quat: [f64; 4],
    pub vel: [f64; 3],
    pub bg: [f64; 3],
    pub ba: [f64; 3],
    pub effct_feat_num: usize,
    pub res_mean: f64,
}

/// Convert quaternion (w, x, y, z) to Euler roll/pitch/yaw in degrees.
pub fn quat_to_euler_deg(q: &[f64; 4]) -> [f64; 3] {
    let (w, x, y, z) = (q[0], q[1], q[2], q[3]);
    let sqw = w * w;
    let sqx = x * x;
    let sqy = y * y;
    let sqz = z * z;
    let unit = sqx + sqy + sqz + sqw;
    if unit < 1e-12 || !unit.is_finite() {
        return [0.0; 3];
    }
    let test = w * y - z * x;
    let rad2deg = 180.0 / std::f64::consts::PI;
    if test > 0.49999 * unit {
        return [2.0 * x.atan2(w) * rad2deg, 90.0, 0.0];
    }
    if test < -0.49999 * unit {
        return [-2.0 * x.atan2(w) * rad2deg, -90.0, 0.0];
    }
    [
        (2.0 * x * w + 2.0 * y * z).atan2(-sqx - sqy + sqz + sqw) * rad2deg,
        (2.0 * test / unit).clamp(-1.0, 1.0).asin() * rad2deg,
        (2.0 * z * w + 2.0 * y * x).atan2(sqx - sqy - sqz + sqw) * rad2deg,
    ]
}

fn temp_sibling_path(path: &Path) -> PathBuf {
    use std::sync::atomic::{AtomicU64, Ordering};
    static IO_TMP_SEQ: AtomicU64 = AtomicU64::new(0);
    let mut name = path
        .file_name()
        .map(|s| s.to_os_string())
        .unwrap_or_else(|| std::ffi::OsString::from("output"));
    let seq = IO_TMP_SEQ.fetch_add(1, Ordering::Relaxed);
    name.push(format!(".{}.{}.tmp", std::process::id(), seq));
    path.with_file_name(name)
}

fn write_points_le(w: &mut BufWriter<File>, slice: &[PointGpu]) -> Result<(), String> {
    #[cfg(target_endian = "little")]
    {
        let bytes: &[u8] = bytemuck::cast_slice(slice);
        w.write_all(bytes)
            .map_err(|e| format!("Write binary error: {e}"))
    }
    #[cfg(target_endian = "big")]
    {
        for p in slice {
            w.write_all(&p.x.to_le_bytes())
                .and_then(|_| w.write_all(&p.y.to_le_bytes()))
                .and_then(|_| w.write_all(&p.z.to_le_bytes()))
                .and_then(|_| w.write_all(&p.intensity.to_le_bytes()))
                .map_err(|e| format!("Write binary error: {e}"))?;
        }
        Ok(())
    }
}

/// Export points atomically to PCD (ASCII/Binary), PLY (ASCII/Binary), or XYZ.
/// Filters out any non-finite coordinates and sanitizes intensity.
pub fn export_map(
    path: &Path,
    points: &[PointGpu],
    fmt: MapFormat,
    z_clip: Option<(f32, f32)>,
) -> Result<usize, String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("Failed to create directory {}: {e}", parent.display()))?;
        }
    }

    let cleaned: Vec<PointGpu> = points
        .iter()
        .copied()
        .filter(|p| {
            p.x.is_finite()
                && p.y.is_finite()
                && p.z.is_finite()
                && z_clip.is_none_or(|(zmin, zmax)| p.z >= zmin && p.z <= zmax)
        })
        .map(|p| PointGpu {
            x: p.x,
            y: p.y,
            z: p.z,
            intensity: if p.intensity.is_finite() {
                p.intensity
            } else {
                0.0
            },
        })
        .collect();
    let slice = cleaned.as_slice();

    let tmp_path = temp_sibling_path(path);
    let write_result = (|| -> Result<(), String> {
        let f = File::create(&tmp_path)
            .map_err(|e| format!("Failed to create {}: {e}", tmp_path.display()))?;
        let mut w = BufWriter::new(f);

        match fmt {
            MapFormat::Xyz => {
                for p in slice {
                    writeln!(w, "{:.6} {:.6} {:.6} {:.2}", p.x, p.y, p.z, p.intensity)
                        .map_err(|e| format!("Write error: {e}"))?;
                }
            }
            MapFormat::PcdAscii => {
                writeln!(w, "# .PCD v0.7 - Point Cloud Data file format")
                    .and_then(|_| writeln!(w, "VERSION 0.7"))
                    .and_then(|_| writeln!(w, "FIELDS x y z intensity"))
                    .and_then(|_| writeln!(w, "SIZE 4 4 4 4"))
                    .and_then(|_| writeln!(w, "TYPE F F F F"))
                    .and_then(|_| writeln!(w, "COUNT 1 1 1 1"))
                    .and_then(|_| writeln!(w, "WIDTH {}", slice.len()))
                    .and_then(|_| writeln!(w, "HEIGHT 1"))
                    .and_then(|_| writeln!(w, "VIEWPOINT 0 0 0 1 0 0 0"))
                    .and_then(|_| writeln!(w, "POINTS {}", slice.len()))
                    .and_then(|_| writeln!(w, "DATA ascii"))
                    .map_err(|e| format!("Write header error: {e}"))?;
                for p in slice {
                    writeln!(w, "{} {} {} {}", p.x, p.y, p.z, p.intensity)
                        .map_err(|e| format!("Write error: {e}"))?;
                }
            }
            MapFormat::PcdBinary => {
                writeln!(w, "# .PCD v0.7 - Point Cloud Data file format")
                    .and_then(|_| writeln!(w, "VERSION 0.7"))
                    .and_then(|_| writeln!(w, "FIELDS x y z intensity"))
                    .and_then(|_| writeln!(w, "SIZE 4 4 4 4"))
                    .and_then(|_| writeln!(w, "TYPE F F F F"))
                    .and_then(|_| writeln!(w, "COUNT 1 1 1 1"))
                    .and_then(|_| writeln!(w, "WIDTH {}", slice.len()))
                    .and_then(|_| writeln!(w, "HEIGHT 1"))
                    .and_then(|_| writeln!(w, "VIEWPOINT 0 0 0 1 0 0 0"))
                    .and_then(|_| writeln!(w, "POINTS {}", slice.len()))
                    .and_then(|_| writeln!(w, "DATA binary"))
                    .map_err(|e| format!("Write header error: {e}"))?;
                write_points_le(&mut w, slice)?;
            }
            MapFormat::PlyAscii => {
                writeln!(w, "ply")
                    .and_then(|_| writeln!(w, "format ascii 1.0"))
                    .and_then(|_| writeln!(w, "comment Generated by Livox_Mapping (FAST-LIO2)"))
                    .and_then(|_| writeln!(w, "element vertex {}", slice.len()))
                    .and_then(|_| writeln!(w, "property float x"))
                    .and_then(|_| writeln!(w, "property float y"))
                    .and_then(|_| writeln!(w, "property float z"))
                    .and_then(|_| writeln!(w, "property float intensity"))
                    .and_then(|_| writeln!(w, "end_header"))
                    .map_err(|e| format!("Write header error: {e}"))?;
                for p in slice {
                    writeln!(w, "{} {} {} {}", p.x, p.y, p.z, p.intensity)
                        .map_err(|e| format!("Write error: {e}"))?;
                }
            }
            MapFormat::PlyBinary => {
                writeln!(w, "ply")
                    .and_then(|_| writeln!(w, "format binary_little_endian 1.0"))
                    .and_then(|_| writeln!(w, "comment Generated by Livox_Mapping (FAST-LIO2)"))
                    .and_then(|_| writeln!(w, "element vertex {}", slice.len()))
                    .and_then(|_| writeln!(w, "property float x"))
                    .and_then(|_| writeln!(w, "property float y"))
                    .and_then(|_| writeln!(w, "property float z"))
                    .and_then(|_| writeln!(w, "property float intensity"))
                    .and_then(|_| writeln!(w, "end_header"))
                    .map_err(|e| format!("Write header error: {e}"))?;
                write_points_le(&mut w, slice)?;
            }
        }

        w.flush().map_err(|e| format!("Flush error: {e}"))?;
        w.get_ref()
            .sync_all()
            .map_err(|e| format!("Sync error: {e}"))?;
        Ok(())
    })();

    if let Err(e) = write_result {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e);
    }

    std::fs::rename(&tmp_path, path).map_err(|e| {
        let _ = std::fs::remove_file(&tmp_path);
        format!("Failed to finalize {}: {e}", path.display())
    })?;

    Ok(slice.len())
}

/// Export trajectory in FAST-LIO `pos_log.txt` format (atomic write).
pub fn export_trajectory(path: &Path, poses: &[PoseSample]) -> Result<usize, String> {
    if poses.is_empty() {
        return Ok(0);
    }
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("Failed to create dir: {e}"))?;
        }
    }
    let tmp_path = temp_sibling_path(path);
    let write_res = (|| -> Result<(), String> {
        let f = File::create(&tmp_path)
            .map_err(|e| format!("Failed to create {}: {e}", tmp_path.display()))?;
        let mut w = BufWriter::new(f);
        let t0 = poses[0].time;
        for r in poses {
            let rot = quat_to_euler_deg(&r.quat);
            writeln!(
                w,
                "{:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6} {:.6}",
                r.time - t0,
                rot[0], rot[1], rot[2],
                r.pos[0], r.pos[1], r.pos[2],
                0.0, 0.0, 0.0,
                r.vel[0], r.vel[1], r.vel[2],
                r.bg[0], r.bg[1], r.bg[2],
                r.ba[0], r.ba[1], r.ba[2],
            )
            .map_err(|e| format!("Write trajectory error: {e}"))?;
        }
        w.flush()
            .map_err(|e| format!("Flush trajectory error: {e}"))?;
        Ok(())
    })();

    if let Err(e) = write_res {
        let _ = std::fs::remove_file(&tmp_path);
        return Err(e);
    }
    std::fs::rename(&tmp_path, path).map_err(|e| {
        let _ = std::fs::remove_file(&tmp_path);
        format!("Failed to finalize {}: {e}", path.display())
    })?;
    Ok(poses.len())
}

/// Load a `.pcd`, `.ply`, or `.xyz` file back into the 3D viewport.
#[cfg_attr(not(feature = "gui"), allow(dead_code))]
pub fn load_map(path: &Path) -> Result<Vec<PointGpu>, String> {
    let ext = path
        .extension()
        .and_then(|s| s.to_str())
        .unwrap_or("")
        .to_ascii_lowercase();
    match ext.as_str() {
        "pcd" => load_pcd(path),
        "ply" => load_ply(path),
        "xyz" | "txt" | "pts" => load_xyz(path),
        other => Err(format!(
            "Unsupported point cloud extension '.{other}' (use .pcd, .ply, or .xyz)"
        )),
    }
}

#[cfg_attr(not(feature = "gui"), allow(dead_code))]
#[derive(Clone, Copy, Debug)]
enum ScalarKind {
    I8,
    U8,
    I16,
    U16,
    I32,
    U32,
    I64,
    U64,
    F32,
    F64,
}

#[cfg_attr(not(feature = "gui"), allow(dead_code))]
impl ScalarKind {
    fn byte_size(self) -> usize {
        match self {
            Self::I8 | Self::U8 => 1,
            Self::I16 | Self::U16 => 2,
            Self::I32 | Self::U32 | Self::F32 => 4,
            Self::I64 | Self::U64 | Self::F64 => 8,
        }
    }

    fn decode(self, slice: &[u8], little_endian: bool) -> Option<f32> {
        let sz = self.byte_size();
        if slice.len() < sz {
            return None;
        }
        let val = match self {
            Self::I8 => (slice[0] as i8) as f32,
            Self::U8 => slice[0] as f32,
            Self::I16 => {
                let b = [slice[0], slice[1]];
                (if little_endian {
                    i16::from_le_bytes(b)
                } else {
                    i16::from_be_bytes(b)
                }) as f32
            }
            Self::U16 => {
                let b = [slice[0], slice[1]];
                (if little_endian {
                    u16::from_le_bytes(b)
                } else {
                    u16::from_be_bytes(b)
                }) as f32
            }
            Self::I32 => {
                let b = [slice[0], slice[1], slice[2], slice[3]];
                (if little_endian {
                    i32::from_le_bytes(b)
                } else {
                    i32::from_be_bytes(b)
                }) as f32
            }
            Self::U32 => {
                let b = [slice[0], slice[1], slice[2], slice[3]];
                (if little_endian {
                    u32::from_le_bytes(b)
                } else {
                    u32::from_be_bytes(b)
                }) as f32
            }
            Self::F32 => {
                let b = [slice[0], slice[1], slice[2], slice[3]];
                if little_endian {
                    f32::from_le_bytes(b)
                } else {
                    f32::from_be_bytes(b)
                }
            }
            Self::I64 => {
                let b: [u8; 8] = slice[..8].try_into().ok()?;
                (if little_endian {
                    i64::from_le_bytes(b)
                } else {
                    i64::from_be_bytes(b)
                }) as f32
            }
            Self::U64 => {
                let b: [u8; 8] = slice[..8].try_into().ok()?;
                (if little_endian {
                    u64::from_le_bytes(b)
                } else {
                    u64::from_be_bytes(b)
                }) as f32
            }
            Self::F64 => {
                let b: [u8; 8] = slice[..8].try_into().ok()?;
                (if little_endian {
                    f64::from_le_bytes(b)
                } else {
                    f64::from_be_bytes(b)
                }) as f32
            }
        };
        Some(val)
    }
}

#[cfg_attr(not(feature = "gui"), allow(dead_code))]
fn load_xyz(path: &Path) -> Result<Vec<PointGpu>, String> {
    let f = File::open(path).map_err(|e| format!("Open error: {e}"))?;
    let reader = BufReader::new(f);
    let mut pts = Vec::new();
    for line in reader.lines() {
        let line = line.map_err(|e| format!("Read error: {e}"))?;
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let mut it = trimmed.split_whitespace();
        let (Some(xs), Some(ys), Some(zs)) = (it.next(), it.next(), it.next()) else {
            continue;
        };
        if let (Ok(x), Ok(y), Ok(z)) = (xs.parse::<f32>(), ys.parse::<f32>(), zs.parse::<f32>()) {
            let intensity = it
                .next()
                .and_then(|s| s.parse::<f32>().ok())
                .filter(|v| v.is_finite())
                .unwrap_or(100.0);
            if x.is_finite() && y.is_finite() && z.is_finite() {
                pts.push(PointGpu { x, y, z, intensity });
            }
        }
    }
    Ok(pts)
}

#[cfg_attr(not(feature = "gui"), allow(dead_code))]
fn load_pcd(path: &Path) -> Result<Vec<PointGpu>, String> {
    let f = File::open(path).map_err(|e| format!("Open error: {e}"))?;
    let file_len = f.metadata().map(|m| m.len()).unwrap_or(0);
    let mut reader = BufReader::new(f);
    let mut fields: Vec<String> = Vec::new();
    let mut sizes: Vec<usize> = Vec::new();
    let mut types: Vec<char> = Vec::new();
    let mut counts: Vec<usize> = Vec::new();
    let mut width: usize = 0;
    let mut height: usize = 1;
    let mut num_points: Option<usize> = None;
    let mut data_mode = String::new();

    loop {
        let mut line = String::new();
        let n = reader
            .read_line(&mut line)
            .map_err(|e| format!("Read header: {e}"))?;
        if n == 0 {
            break;
        }
        let trimmed = line.trim();
        if trimmed.is_empty() || trimmed.starts_with('#') {
            continue;
        }
        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0].to_ascii_uppercase().as_str() {
            "FIELDS" => fields = parts[1..].iter().map(|s| s.to_ascii_lowercase()).collect(),
            "SIZE" => {
                sizes = parts[1..]
                    .iter()
                    .filter_map(|s| s.parse::<usize>().ok())
                    .collect();
            }
            "TYPE" => {
                types = parts[1..]
                    .iter()
                    .filter_map(|s| s.chars().next().map(|c| c.to_ascii_uppercase()))
                    .collect();
            }
            "COUNT" => {
                counts = parts[1..]
                    .iter()
                    .filter_map(|s| s.parse::<usize>().ok())
                    .collect();
            }
            "WIDTH" => {
                if let Some(w) = parts.get(1).and_then(|s| s.parse::<usize>().ok()) {
                    width = w;
                }
            }
            "HEIGHT" => {
                if let Some(h) = parts.get(1).and_then(|s| s.parse::<usize>().ok()) {
                    height = h;
                }
            }
            "POINTS" => {
                if let Some(p) = parts.get(1).and_then(|s| s.parse::<usize>().ok()) {
                    num_points = Some(p);
                }
            }
            "DATA" => {
                data_mode = parts.get(1).copied().unwrap_or("").to_ascii_lowercase();
                break;
            }
            _ => {}
        }
    }

    if fields.is_empty() {
        return Err("Invalid PCD header: missing FIELDS".to_string());
    }
    let ix = fields
        .iter()
        .position(|f| f == "x")
        .ok_or_else(|| "Invalid PCD header: missing 'x' field".to_string())?;
    let iy = fields
        .iter()
        .position(|f| f == "y")
        .ok_or_else(|| "Invalid PCD header: missing 'y' field".to_string())?;
    let iz = fields
        .iter()
        .position(|f| f == "z")
        .ok_or_else(|| "Invalid PCD header: missing 'z' field".to_string())?;
    let ii = fields
        .iter()
        .position(|f| f == "intensity" || f == "reflectivity");

    let point_count = num_points.unwrap_or_else(|| width.saturating_mul(height));

    // Build per-field (scalar kind, count, ascii column offset, binary byte offset)
    let mut field_kinds: Vec<ScalarKind> = Vec::with_capacity(fields.len());
    let mut bin_offsets: Vec<usize> = Vec::with_capacity(fields.len());
    let mut ascii_cols: Vec<usize> = Vec::with_capacity(fields.len());
    let mut byte_off = 0usize;
    let mut col_off = 0usize;
    for i in 0..fields.len() {
        let sz = sizes.get(i).copied().unwrap_or(4);
        let ty = types.get(i).copied().unwrap_or('F');
        let cnt = counts.get(i).copied().unwrap_or(1).max(1);
        let kind = match (ty, sz) {
            ('F', 4) => ScalarKind::F32,
            ('F', 8) => ScalarKind::F64,
            ('I', 1) => ScalarKind::I8,
            ('I', 2) => ScalarKind::I16,
            ('I', 4) => ScalarKind::I32,
            ('I', 8) => ScalarKind::I64,
            ('U', 1) => ScalarKind::U8,
            ('U', 2) => ScalarKind::U16,
            ('U', 4) => ScalarKind::U32,
            ('U', 8) => ScalarKind::U64,
            _ => return Err(format!("Unsupported PCD field type '{ty}' size {sz}")),
        };
        field_kinds.push(kind);
        bin_offsets.push(byte_off);
        ascii_cols.push(col_off);
        let field_bytes = sz
            .checked_mul(cnt)
            .ok_or_else(|| "PCD field size overflow".to_string())?;
        byte_off = byte_off
            .checked_add(field_bytes)
            .ok_or_else(|| "PCD stride overflow".to_string())?;
        col_off = col_off.saturating_add(cnt);
    }
    let stride = byte_off;

    let pos = reader.stream_position().unwrap_or(0);
    let remaining_bytes = file_len.saturating_sub(pos);

    if data_mode == "ascii" {
        let cap = point_count.min((remaining_bytes / 6).max(16) as usize);
        let mut pts = Vec::with_capacity(cap);
        let max_col = ascii_cols[ix].max(ascii_cols[iy]).max(ascii_cols[iz]);
        for line in reader.lines() {
            let line = line.map_err(|e| format!("Read error: {e}"))?;
            let cols: Vec<&str> = line.split_whitespace().collect();
            if cols.len() <= max_col {
                continue;
            }
            if let (Ok(x), Ok(y), Ok(z)) = (
                cols[ascii_cols[ix]].parse::<f32>(),
                cols[ascii_cols[iy]].parse::<f32>(),
                cols[ascii_cols[iz]].parse::<f32>(),
            ) {
                let intensity = ii
                    .and_then(|idx| cols.get(ascii_cols[idx]))
                    .and_then(|s| s.parse::<f32>().ok())
                    .filter(|v| v.is_finite())
                    .unwrap_or(100.0);
                if x.is_finite() && y.is_finite() && z.is_finite() {
                    pts.push(PointGpu { x, y, z, intensity });
                }
            }
        }
        Ok(pts)
    } else if data_mode == "binary" {
        if stride == 0 {
            return Err("Invalid PCD binary stride 0".to_string());
        }
        let total_bytes = stride
            .checked_mul(point_count)
            .ok_or_else(|| "PCD binary payload size overflow".to_string())?;
        if (total_bytes as u64) > remaining_bytes {
            return Err(format!(
                "Truncated binary PCD: header declares {point_count} points ({total_bytes} bytes) but only {remaining_bytes} bytes remain"
            ));
        }
        let mut buf = vec![0u8; total_bytes];
        reader
            .read_exact(&mut buf)
            .map_err(|e| format!("Read binary PCD error: {e}"))?;

        let mut pts = Vec::with_capacity(point_count);
        for p_idx in 0..point_count {
            let base = p_idx * stride;
            let x = field_kinds[ix]
                .decode(&buf[base + bin_offsets[ix]..], true)
                .unwrap_or(f32::NAN);
            let y = field_kinds[iy]
                .decode(&buf[base + bin_offsets[iy]..], true)
                .unwrap_or(f32::NAN);
            let z = field_kinds[iz]
                .decode(&buf[base + bin_offsets[iz]..], true)
                .unwrap_or(f32::NAN);
            let intensity = ii
                .and_then(|idx| field_kinds[idx].decode(&buf[base + bin_offsets[idx]..], true))
                .filter(|v| v.is_finite())
                .unwrap_or(100.0);
            if x.is_finite() && y.is_finite() && z.is_finite() {
                pts.push(PointGpu { x, y, z, intensity });
            }
        }
        Ok(pts)
    } else {
        Err(format!("Unsupported PCD DATA format '{data_mode}'"))
    }
}

#[cfg_attr(not(feature = "gui"), allow(dead_code))]
fn load_ply(path: &Path) -> Result<Vec<PointGpu>, String> {
    let f = File::open(path).map_err(|e| format!("Open error: {e}"))?;
    let file_len = f.metadata().map(|m| m.len()).unwrap_or(0);
    let mut reader = BufReader::new(f);
    let mut is_binary_le = false;
    let mut is_binary_be = false;
    let mut is_ascii = false;
    let mut vertex_count = 0usize;
    let mut in_vertex = false;
    let mut props: Vec<(String, ScalarKind)> = Vec::new();

    loop {
        let mut line = String::new();
        let n = reader
            .read_line(&mut line)
            .map_err(|e| format!("Read PLY header: {e}"))?;
        if n == 0 {
            break;
        }
        let trimmed = line.trim();
        let parts: Vec<&str> = trimmed.split_whitespace().collect();
        if parts.is_empty() {
            continue;
        }
        match parts[0] {
            "format" => {
                if let Some(fmt) = parts.get(1) {
                    if *fmt == "ascii" {
                        is_ascii = true;
                    } else if *fmt == "binary_little_endian" {
                        is_binary_le = true;
                    } else if *fmt == "binary_big_endian" {
                        is_binary_be = true;
                    }
                }
            }
            "element" => {
                if parts.get(1) == Some(&"vertex") {
                    in_vertex = true;
                    vertex_count = parts
                        .get(2)
                        .and_then(|s| s.parse::<usize>().ok())
                        .unwrap_or(0);
                } else {
                    in_vertex = false;
                }
            }
            "property" if in_vertex => {
                if parts.get(1) == Some(&"list") {
                    return Err("Unsupported PLY list property in vertex element".to_string());
                }
                if parts.len() < 3 {
                    return Err(format!("Malformed PLY property line: '{trimmed}'"));
                }
                let kind = match parts[1] {
                    "char" | "int8" => ScalarKind::I8,
                    "uchar" | "uint8" => ScalarKind::U8,
                    "short" | "int16" => ScalarKind::I16,
                    "ushort" | "uint16" => ScalarKind::U16,
                    "int" | "int32" => ScalarKind::I32,
                    "uint" | "uint32" => ScalarKind::U32,
                    "float" | "float32" => ScalarKind::F32,
                    "double" | "float64" => ScalarKind::F64,
                    other => return Err(format!("Unsupported PLY property type '{other}'")),
                };
                props.push((parts[2].to_ascii_lowercase(), kind));
            }
            "end_header" => break,
            _ => {}
        }
    }

    let ix = props
        .iter()
        .position(|(n, _)| n == "x")
        .ok_or_else(|| "Invalid PLY header: missing 'x' vertex property".to_string())?;
    let iy = props
        .iter()
        .position(|(n, _)| n == "y")
        .ok_or_else(|| "Invalid PLY header: missing 'y' vertex property".to_string())?;
    let iz = props
        .iter()
        .position(|(n, _)| n == "z")
        .ok_or_else(|| "Invalid PLY header: missing 'z' vertex property".to_string())?;
    let ii = props
        .iter()
        .position(|(n, _)| n == "intensity" || n == "reflectivity" || n == "scalar_intensity");

    let pos = reader.stream_position().unwrap_or(0);
    let remaining_bytes = file_len.saturating_sub(pos);

    if is_ascii {
        let cap = vertex_count.min((remaining_bytes / 6).max(16) as usize);
        let mut pts = Vec::with_capacity(cap);
        for _ in 0..vertex_count {
            let mut line = String::new();
            if reader
                .read_line(&mut line)
                .map_err(|e| format!("Read PLY: {e}"))?
                == 0
            {
                break;
            }
            let cols: Vec<&str> = line.split_whitespace().collect();
            if cols.len() <= ix.max(iy).max(iz) {
                continue;
            }
            if let (Ok(x), Ok(y), Ok(z)) = (
                cols[ix].parse::<f32>(),
                cols[iy].parse::<f32>(),
                cols[iz].parse::<f32>(),
            ) {
                let intensity = ii
                    .and_then(|idx| cols.get(idx))
                    .and_then(|s| s.parse::<f32>().ok())
                    .filter(|v| v.is_finite())
                    .unwrap_or(100.0);
                if x.is_finite() && y.is_finite() && z.is_finite() {
                    pts.push(PointGpu { x, y, z, intensity });
                }
            }
        }
        Ok(pts)
    } else if is_binary_le || is_binary_be {
        let mut offsets = Vec::with_capacity(props.len());
        let mut stride = 0usize;
        for (_, kind) in &props {
            offsets.push(stride);
            stride = stride
                .checked_add(kind.byte_size())
                .ok_or_else(|| "PLY vertex stride overflow".to_string())?;
        }
        if stride == 0 {
            return Err("Invalid PLY binary stride 0".to_string());
        }
        let total_bytes = stride
            .checked_mul(vertex_count)
            .ok_or_else(|| "PLY binary payload size overflow".to_string())?;
        if (total_bytes as u64) > remaining_bytes {
            return Err(format!(
                "Truncated binary PLY: header declares {vertex_count} vertices ({total_bytes} bytes) but only {remaining_bytes} bytes remain"
            ));
        }
        let mut buf = vec![0u8; total_bytes];
        reader
            .read_exact(&mut buf)
            .map_err(|e| format!("Read binary PLY: {e}"))?;

        let mut pts = Vec::with_capacity(vertex_count);
        for v in 0..vertex_count {
            let base = v * stride;
            let x = props[ix]
                .1
                .decode(&buf[base + offsets[ix]..], is_binary_le)
                .unwrap_or(f32::NAN);
            let y = props[iy]
                .1
                .decode(&buf[base + offsets[iy]..], is_binary_le)
                .unwrap_or(f32::NAN);
            let z = props[iz]
                .1
                .decode(&buf[base + offsets[iz]..], is_binary_le)
                .unwrap_or(f32::NAN);
            let intensity = ii
                .and_then(|idx| props[idx].1.decode(&buf[base + offsets[idx]..], is_binary_le))
                .filter(|v| v.is_finite())
                .unwrap_or(100.0);
            if x.is_finite() && y.is_finite() && z.is_finite() {
                pts.push(PointGpu { x, y, z, intensity });
            }
        }
        Ok(pts)
    } else {
        Err("Unsupported PLY format (expected ascii, binary_little_endian, or binary_big_endian)"
            .to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ply_and_pcd_roundtrip_and_reject_malformed() {
        let dir = std::env::temp_dir().join("livox_mapping_io_test");
        let _ = std::fs::create_dir_all(&dir);

        let pts = vec![
            PointGpu { x: 1.5, y: -2.25, z: 0.75, intensity: 42.0 },
            PointGpu { x: f32::NAN, y: 0.0, z: 0.0, intensity: 1.0 },
            PointGpu { x: -3.0, y: 4.5, z: 1.25, intensity: 200.0 },
        ];

        for (name, fmt) in [
            ("test_bin.ply", MapFormat::PlyBinary),
            ("test_asc.ply", MapFormat::PlyAscii),
            ("test_bin.pcd", MapFormat::PcdBinary),
            ("test_asc.pcd", MapFormat::PcdAscii),
            ("test.xyz", MapFormat::Xyz),
        ] {
            let p = dir.join(name);
            let n = export_map(&p, &pts, fmt, None).expect("export");
            assert_eq!(n, 2, "NaN point must be filtered on export for {name}");
            let loaded = load_map(&p).expect("load");
            assert_eq!(loaded.len(), 2, "roundtrip count mismatch for {name}");
            assert!((loaded[0].x - 1.5).abs() < 1e-4);
            assert!((loaded[1].z - 1.25).abs() < 1e-4);
        }

        // Malformed binary PLY with huge vertex count must return Err, never panic/OOM
        let bad_ply = dir.join("bad.ply");
        std::fs::write(
            &bad_ply,
            "ply\nformat binary_little_endian 1.0\nelement vertex 999999999\nproperty float x\nproperty float y\nproperty float z\nend_header\n\x00\x00",
        )
        .unwrap();
        assert!(load_map(&bad_ply).is_err());

        // Malformed PCD missing z field must return Err, never panic
        let bad_pcd = dir.join("bad.pcd");
        std::fs::write(
            &bad_pcd,
            "VERSION 0.7\nFIELDS x y\nSIZE 4 4\nTYPE F F\nCOUNT 1 1\nPOINTS 1\nDATA binary\n\x00\x00\x00\x00\x00\x00\x00\x00",
        )
        .unwrap();
        assert!(load_map(&bad_pcd).is_err());

        let _ = std::fs::remove_dir_all(&dir);
    }
}
