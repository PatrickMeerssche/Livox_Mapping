//! Pure-Rust SLAM Auto-Correction Backend for Livox_Mapping:
//! - Keyframe storage with sensor-frame undistorted scans
//! - Scan Context (ring-key + polar height/density descriptor) for place recognition & 360° yaw
//! - Fast voxel-hashed 3D Point-to-Plane ICP with Huber robust kernel
//! - SE(3) Levenberg-Marquardt Pose-Graph Optimization (Block-6x6 PCG, O(N + E) memory)
//! - Global Lost-Tracking Relocalization against existing keyframes

use std::collections::HashMap;
use std::f64::consts::PI;

use fast_lio::types::PointType;
use nalgebra::{
    Isometry3, Matrix3, Matrix6, Quaternion, Rotation3, SymmetricEigen, Translation3,
    UnitQuaternion, Vector3, Vector6,
};

use crate::config::DynamicFilterConfig;
use crate::dynamic_filter::DynamicVoxelMap;
use crate::io::PointGpu;

// ============================================================================
// Scan Context (20 rings x 60 sectors = 6 deg yaw resolution)
// ============================================================================

const SC_RINGS: usize = 20;
const SC_SECTORS: usize = 60;
const SC_MAX_RANGE: f32 = 30.0;
const SC_MIN_Z: f32 = -2.0;

#[derive(Clone, Debug)]
pub struct ScanContext {
    /// Flattened [ring * SC_SECTORS + sector] height signature (shifted above SC_MIN_Z)
    grid: [f32; SC_RINGS * SC_SECTORS],
    /// Rotation-invariant per-ring mean height (used for fast top-K screening)
    ring_key: [f32; SC_RINGS],
}

impl ScanContext {
    pub fn from_body_points(pts: &[PointGpu], roll_pitch_rot: &Rotation3<f64>) -> Self {
        let mut grid = [0.0f32; SC_RINGS * SC_SECTORS];
        for p in pts {
            // Level the scan using known gravity roll/pitch so Scan Context is tilt-invariant!
            let v = roll_pitch_rot * Vector3::new(p.x as f64, p.y as f64, p.z as f64);
            let x = v.x as f32;
            let y = v.y as f32;
            let z = v.z as f32;
            let r = (x * x + y * y).sqrt();
            if r < 0.4 || r >= SC_MAX_RANGE {
                continue;
            }
            let ring = ((r / SC_MAX_RANGE) * SC_RINGS as f32) as usize;
            if ring >= SC_RINGS {
                continue;
            }
            let mut ang = y.atan2(x); // -pi .. pi
            if ang < 0.0 {
                ang += std::f32::consts::TAU;
            }
            let sector = ((ang / std::f32::consts::TAU) * SC_SECTORS as f32) as usize % SC_SECTORS;
            let val = (z - SC_MIN_Z).max(0.01);
            let idx = ring * SC_SECTORS + sector;
            if val > grid[idx] {
                grid[idx] = val;
            }
        }
        let mut ring_key = [0.0f32; SC_RINGS];
        for r in 0..SC_RINGS {
            let mut sum = 0.0f32;
            let base = r * SC_SECTORS;
            for s in 0..SC_SECTORS {
                sum += grid[base + s];
            }
            ring_key[r] = sum / SC_SECTORS as f32;
        }
        Self { grid, ring_key }
    }

    pub fn ring_key_dist(&self, other: &Self) -> f32 {
        let mut d2 = 0.0f32;
        for r in 0..SC_RINGS {
            let d = self.ring_key[r] - other.ring_key[r];
            d2 += d * d;
        }
        d2.sqrt()
    }

    /// Compute best cosine distance (0 = identical, 1 = orthogonal) and best yaw shift (radians)
    /// that aligns `self` onto `other` (`yaw_delta` rotates `self` into `other`'s heading).
    pub fn best_distance_and_yaw(&self, other: &Self) -> (f32, f64) {
        let mut best_dist = 1.0f32;
        let mut best_shift = 0usize;

        for shift in 0..SC_SECTORS {
            let mut sum_cos = 0.0f32;
            let mut valid_cols = 0u32;
            for s in 0..SC_SECTORS {
                let s_other = (s + shift) % SC_SECTORS;
                let mut dot = 0.0f32;
                let mut na = 0.0f32;
                let mut nb = 0.0f32;
                for r in 0..SC_RINGS {
                    let a = self.grid[r * SC_SECTORS + s];
                    let b = other.grid[r * SC_SECTORS + s_other];
                    dot += a * b;
                    na += a * a;
                    nb += b * b;
                }
                if na > 1e-4 && nb > 1e-4 {
                    sum_cos += dot / (na.sqrt() * nb.sqrt());
                    valid_cols += 1;
                }
            }
            if valid_cols >= 10 {
                let dist = 1.0 - (sum_cos / valid_cols as f32);
                if dist < best_dist {
                    best_dist = dist;
                    best_shift = shift;
                }
            }
        }

        let yaw_rad = (best_shift as f64) * (2.0 * PI / SC_SECTORS as f64);
        (best_dist, yaw_rad)
    }
}

// ============================================================================
// SE(3) Lie Group Helpers
// ============================================================================

pub fn so3_exp(w: &Vector3<f64>) -> UnitQuaternion<f64> {
    let theta = w.norm();
    if theta < 1e-10 {
        UnitQuaternion::identity()
    } else {
        UnitQuaternion::from_axis_angle(&nalgebra::Unit::new_normalize(*w), theta)
    }
}

pub fn so3_log(q: &UnitQuaternion<f64>) -> Vector3<f64> {
    let mut qq = *q.as_ref();
    if qq.w < 0.0 {
        qq = -qq;
    }
    let v = Vector3::new(qq.i, qq.j, qq.k);
    let nv = v.norm();
    if nv < 1e-10 {
        2.0 * v
    } else {
        let theta = 2.0 * nv.atan2(qq.w);
        v * (theta / nv)
    }
}

/// Apply left tangent perturbation xi = [omega(3), trans(3)] to an Isometry3.
pub fn se3_left_mul(xi: &Vector6<f64>, iso: &Isometry3<f64>) -> Isometry3<f64> {
    let dw = Vector3::new(xi[0], xi[1], xi[2]);
    let dt = Vector3::new(xi[3], xi[4], xi[5]);
    let dq = so3_exp(&dw);
    let new_r = dq * iso.rotation;
    let new_t = dq * iso.translation.vector + dt;
    Isometry3::from_parts(Translation3::from(new_t), new_r)
}

/// Compute 6-DOF pose error log(T_meas^{-1} * (T_i^{-1} * T_j)) as [rot_err(3), trans_err(3)].
fn pose_edge_error(
    ti: &Isometry3<f64>,
    tj: &Isometry3<f64>,
    meas_ij: &Isometry3<f64>,
) -> Vector6<f64> {
    let pred_ij = ti.inverse() * tj;
    let err = meas_ij.inverse() * pred_ij;
    let rot_e = so3_log(&err.rotation);
    let trans_e = err.translation.vector;
    Vector6::new(rot_e.x, rot_e.y, rot_e.z, trans_e.x, trans_e.y, trans_e.z)
}

pub fn iso_from_pos_quat(pos: [f64; 3], quat_wxyz: [f64; 4]) -> Isometry3<f64> {
    let px = if pos[0].is_finite() { pos[0] } else { 0.0 };
    let py = if pos[1].is_finite() { pos[1] } else { 0.0 };
    let pz = if pos[2].is_finite() { pos[2] } else { 0.0 };
    let norm_sq = quat_wxyz.iter().map(|v| v * v).sum::<f64>();
    let q = if norm_sq.is_finite() && norm_sq > 1e-12 {
        UnitQuaternion::from_quaternion(Quaternion::new(
            quat_wxyz[0],
            quat_wxyz[1],
            quat_wxyz[2],
            quat_wxyz[3],
        ))
    } else {
        UnitQuaternion::identity()
    };
    Isometry3::from_parts(Translation3::new(px, py, pz), q)
}

pub fn pos_quat_from_iso(iso: &Isometry3<f64>) -> ([f64; 3], [f64; 4]) {
    let t = iso.translation.vector;
    let q = iso.rotation.as_ref();
    ([t.x, t.y, t.z], [q.w, q.i, q.j, q.k])
}

/// Compute rotation `R_{level, world}` that aligns FAST-LIO's world up vector (`-grav`)
/// to `+Z`, so Scan Contexts stay gravity-leveled even if mapping starts on a slope.
pub fn world_to_gravity_level(world_grav: Option<Vector3<f64>>) -> UnitQuaternion<f64> {
    let Some(g) = world_grav else {
        return UnitQuaternion::identity();
    };
    let n = g.norm();
    if !n.is_finite() || n < 1.0 {
        return UnitQuaternion::identity();
    }
    let up_world = -g / n;
    UnitQuaternion::rotation_between(&up_world, &Vector3::z())
        .unwrap_or_else(UnitQuaternion::identity)
}

/// Gimbal-lock-free rotation that aligns `up_body` (direction of +Z world up expressed in body frame)
/// directly to `+Z`. Works at ANY sensor mounting tilt (0°, 45°, 90° sideways, or upside-down 180°)!
pub fn level_rotation_from_up(up_body: Vector3<f64>) -> Rotation3<f64> {
    let n = up_body.norm();
    if !n.is_finite() || n < 1e-6 {
        return Rotation3::identity();
    }
    let u = up_body / n;
    if let Some(q) = UnitQuaternion::rotation_between(&u, &Vector3::z()) {
        q.to_rotation_matrix()
    } else if u.z < 0.0 {
        // Anti-parallel (upside-down): 180 deg around X
        Rotation3::from_axis_angle(&Vector3::x_axis(), PI)
    } else {
        Rotation3::identity()
    }
}

/// Extract gimbal-lock-free gravity-leveling rotation from a gravity-leveled body orientation `q_level`.
pub fn roll_pitch_only(q_level: &UnitQuaternion<f64>) -> Rotation3<f64> {
    let up_body = q_level.inverse() * Vector3::z();
    level_rotation_from_up(up_body)
}

/// Build a gimbal-lock-free gravity-aligned rotation matrix from a raw accelerometer reading.
pub fn roll_pitch_from_accel(acc: [f64; 3]) -> Rotation3<f64> {
    let g_up = Vector3::new(acc[0], acc[1], acc[2]);
    if g_up.norm() < 1.0 {
        return Rotation3::identity();
    }
    level_rotation_from_up(g_up)
}

// ============================================================================
// Fast Voxel-Hashed 3D Point-to-Plane ICP (with Huber Robust Weighting)
// ============================================================================

#[derive(Clone, Debug)]
pub struct IcpResult {
    pub pose: Isometry3<f64>,
    pub rmse: f64,
    pub fitness: f64,
    pub inliers: usize,
    /// Smallest eigenvalue of translational normal information `sum(n * n^T)`.
    /// Near-zero in corridors/flat walls (unconstrained slide axis!).
    pub min_trans_eig: f64,
    /// Ratio `min_trans_eig / max_trans_eig` (0..1); rejects corridor/1D degeneracy.
    pub trans_cond_ratio: f64,
}

struct TargetPoint {
    pos: Vector3<f64>,
    normal: Vector3<f64>,
    valid_normal: bool,
}

struct SpatialPointGrid {
    inv_cell: f64,
    cells: HashMap<(i32, i32, i32), Vec<usize>>,
    pts: Vec<TargetPoint>,
}

impl SpatialPointGrid {
    fn build(world_pts: &[Vector3<f64>], cell_size: f64) -> Self {
        let inv_cell = 1.0 / cell_size.max(0.1);
        let mut cells: HashMap<(i32, i32, i32), Vec<usize>> =
            HashMap::with_capacity(world_pts.len() / 2 + 1);
        let mut pts = Vec::with_capacity(world_pts.len());
        for (idx, p) in world_pts.iter().enumerate() {
            let key = (
                (p.x * inv_cell).floor() as i32,
                (p.y * inv_cell).floor() as i32,
                (p.z * inv_cell).floor() as i32,
            );
            cells.entry(key).or_default().push(idx);
            pts.push(TargetPoint {
                pos: *p,
                normal: Vector3::z(),
                valid_normal: false,
            });
        }

        // Estimate crisp local planar normals via 3x3 PCA using a tight 0.45m radius
        // so wall/floor corners don't blend perpendicular planes together.
        let max_nbr_sq = 0.45f64.powi(2);
        let mut nbr_buf: Vec<Vector3<f64>> = Vec::with_capacity(24);
        for i in 0..pts.len() {
            let p = pts[i].pos;
            let cx = (p.x * inv_cell).floor() as i32;
            let cy = (p.y * inv_cell).floor() as i32;
            let cz = (p.z * inv_cell).floor() as i32;
            nbr_buf.clear();
            for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        if let Some(list) = cells.get(&(cx + dx, cy + dy, cz + dz)) {
                            for &j in list {
                                let q = pts[j].pos;
                                if (q - p).norm_squared() <= max_nbr_sq {
                                    nbr_buf.push(q);
                                }
                            }
                        }
                    }
                }
            }
            if nbr_buf.len() >= 5 {
                if nbr_buf.len() > 16 {
                    nbr_buf.sort_by(|a, b| {
                        (a - p)
                            .norm_squared()
                            .partial_cmp(&(b - p).norm_squared())
                            .unwrap_or(std::cmp::Ordering::Equal)
                    });
                    nbr_buf.truncate(16);
                }
                let mut mean = Vector3::zeros();
                for q in &nbr_buf {
                    mean += q;
                }
                mean /= nbr_buf.len() as f64;
                let mut cov = Matrix3::zeros();
                for q in &nbr_buf {
                    let d = q - mean;
                    cov += d * d.transpose();
                }
                let eig = SymmetricEigen::new(cov);
                let mut order = [0usize, 1, 2];
                order.sort_by(|&a, &b| {
                    eig.eigenvalues[a]
                        .partial_cmp(&eig.eigenvalues[b])
                        .unwrap_or(std::cmp::Ordering::Equal)
                });
                let l0 = eig.eigenvalues[order[0]].max(0.0);
                let l1 = eig.eigenvalues[order[1]].max(0.0);
                // Require genuine 2D planar spread (l1 > 1e-3 rejects 1D edges/poles and coincident clumps)
                if l1 > 1e-3 && (l0 / l1) < 0.12 {
                    let normal = eig.eigenvectors.column(order[0]).into_owned();
                    let nn = normal.norm();
                    if nn.is_finite() && nn > 1e-9 {
                        pts[i].normal = normal / nn;
                        pts[i].valid_normal = true;
                    }
                }
            }
        }

        Self {
            inv_cell,
            cells,
            pts,
        }
    }

    fn nearest_planar(&self, query: &Vector3<f64>, max_dist_sq: f64) -> Option<&TargetPoint> {
        let cx = (query.x * self.inv_cell).floor() as i32;
        let cy = (query.y * self.inv_cell).floor() as i32;
        let cz = (query.z * self.inv_cell).floor() as i32;
        let mut best_d2 = max_dist_sq;
        let mut best_idx: Option<usize> = None;
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(list) = self.cells.get(&(cx + dx, cy + dy, cz + dz)) {
                        for &idx in list {
                            let tp = &self.pts[idx];
                            if !tp.valid_normal {
                                continue;
                            }
                            let d2 = (tp.pos - query).norm_squared();
                            if d2 < best_d2 {
                                best_d2 = d2;
                                best_idx = Some(idx);
                            }
                        }
                    }
                }
            }
        }
        best_idx.map(|i| &self.pts[i])
    }
}

/// Align `src_body` points onto `target_world` submap starting from `init_pose`.
pub fn align_icp_point_to_plane(
    src_body: &[Vector3<f64>],
    target_world: &[Vector3<f64>],
    init_pose: Isometry3<f64>,
    max_corr_dist: f64,
    max_iters: usize,
) -> Option<IcpResult> {
    if src_body.len() < 40 || target_world.len() < 80 {
        return None;
    }

    let grid = SpatialPointGrid::build(target_world, (max_corr_dist * 0.65).clamp(0.35, 1.2));
    let mut pose = init_pose;
    let huber_delta = 0.12f64;

    for iter in 0..max_iters {
        // Coarse-to-fine correspondence radius
        let cur_max_d = if iter < 5 {
            max_corr_dist
        } else {
            (max_corr_dist * 0.5).max(0.35)
        };
        let cur_max_d2 = cur_max_d * cur_max_d;

        let mut h = Matrix6::<f64>::zeros();
        let mut g = Vector6::<f64>::zeros();
        let mut inliers = 0usize;

        for p_b in src_body {
            let p_w = pose.rotation * p_b + pose.translation.vector;
            let Some(tp) = grid.nearest_planar(&p_w, cur_max_d2) else {
                continue;
            };
            let n = tp.normal;
            let res = n.dot(&(p_w - tp.pos));
            let abs_r = res.abs();
            if abs_r > cur_max_d {
                continue;
            }
            let w = if abs_r <= huber_delta {
                1.0
            } else {
                huber_delta / abs_r
            };

            // Left SE(3) Jacobian: d(n^T (Exp(dw)*p_w + dt - q)) / d[dw, dt]
            // = [ (p_w x n)^T, n^T ]
            let pxn = p_w.cross(&n);
            let j = Vector6::new(pxn.x, pxn.y, pxn.z, n.x, n.y, n.z);

            h += (j * j.transpose()) * w;
            g += j * (w * res);
            inliers += 1;
        }

        if inliers < 35 {
            return None;
        }

        // Levenberg-Marquardt damping for numerical stability
        let damp = Matrix6::identity() * 1e-3;
        let Some(dx) = (h + damp).lu().solve(&(-g)) else {
            break;
        };
        pose = se3_left_mul(&dx, &pose);

        if dx.norm() < 1e-4 {
            break;
        }
    }

    // Recompute clean post-convergence inlier RMSE + 3D translational observability (corridor degeneracy check!).
    // Reject immediately if post-convergence inliers drop below threshold (never fall back to coarse metrics!).
    let eval_d2 = 0.25f64.powi(2);
    let mut final_inliers = 0usize;
    let mut final_sq_sum = 0.0f64;
    let mut h_tt = Matrix3::<f64>::zeros();
    for p_b in src_body {
        let p_w = pose.rotation * p_b + pose.translation.vector;
        if let Some(tp) = grid.nearest_planar(&p_w, eval_d2) {
            let r = tp.normal.dot(&(p_w - tp.pos)).abs();
            if r <= 0.15 {
                final_sq_sum += r * r;
                h_tt += tp.normal * tp.normal.transpose();
                final_inliers += 1;
            }
        }
    }
    if final_inliers < 35 {
        return None;
    }
    let last_inliers = final_inliers;
    let last_rmse = (final_sq_sum / final_inliers as f64).sqrt();
    if !last_rmse.is_finite() {
        return None;
    }

    let eig_tt = SymmetricEigen::new(h_tt);
    let min_trans_eig = eig_tt.eigenvalues.min().max(0.0);
    let max_trans_eig = eig_tt.eigenvalues.max().max(1e-9);
    let trans_cond_ratio = min_trans_eig / max_trans_eig;

    let fitness = last_inliers as f64 / src_body.len() as f64;
    Some(IcpResult {
        pose,
        rmse: last_rmse,
        fitness,
        inliers: last_inliers,
        min_trans_eig,
        trans_cond_ratio,
    })
}

// ============================================================================
// SE(3) Pose-Graph Optimizer (Sparse Block-6x6 Preconditioned Conjugate Gradient)
// ============================================================================

#[derive(Clone, Debug)]
pub struct LoopEdge {
    pub from: usize,
    pub to: usize,
    pub rel_pose: Isometry3<f64>,
    pub rmse: f64,
}

#[allow(dead_code)]
#[derive(Clone, Debug)]
pub struct Keyframe {
    pub id: usize,
    pub time: f64,
    /// Cumulative traveled distance (meters) along the odometry path up to this keyframe.
    pub cum_dist_m: f64,
    pub odom_pose: Isometry3<f64>,
    pub opt_pose: Isometry3<f64>,
    /// Gimbal-lock-free leveling rotation used when constructing `sc` for this keyframe.
    pub level_rot: Rotation3<f64>,
    /// True if this keyframe starts a new odometry chain (e.g. right after relocalization),
    /// so PGO must NOT create an odometry edge from `id - 1 -> id`.
    pub odom_broken_from_prev: bool,
    /// Multi-scan accumulated local submap in this keyframe's IMU frame (at dense output voxel resolution!)
    pub scan_body: Vec<PointGpu>,
    /// Single-origin initial scan captured exactly at `opt_pose` (used for safe free-space ray-carving
    /// without shooting rays through corners/doorways from folded walking subscans).
    pub ray_scan_body: Vec<PointGpu>,
    /// Voxel set for fast O(1) incremental accumulation of 10 Hz inter-keyframe scans (cleared once sealed)
    voxel_set: std::collections::HashSet<(i32, i32, i32)>,
    /// Coarser 0.22m IMU-frame points for fast ICP alignment
    pub scan_icp: Vec<Vector3<f64>>,
    pub sc: ScanContext,
}

#[derive(Clone, Debug)]
pub struct SlamBackendConfig {
    pub enabled: bool,
    pub keyframe_dist_m: f64,
    pub keyframe_angle_deg: f64,
    pub loop_closure_enabled: bool,
    pub loop_search_radius_m: f64,
    pub loop_min_kf_gap: usize,
    pub loop_max_icp_rmse: f64,
    pub loop_min_fitness: f64,
    pub auto_relocalize: bool,
    pub dense_voxel_m: f32,
}

impl Default for SlamBackendConfig {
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
            dense_voxel_m: 0.06,
        }
    }
}

pub struct SlamBackend {
    pub cfg: SlamBackendConfig,
    pub keyframes: Vec<Keyframe>,
    pub loop_edges: Vec<LoopEdge>,
    /// Correction from FAST-LIO odom frame to optimized global map frame: T_map = odom_to_map * T_odom
    pub odom_to_map: Isometry3<f64>,
    pub optimization_count: u64,
    world_grav: Option<Vector3<f64>>,
    last_kf_time: f64,
    last_loop_kf: Option<usize>,
}

impl SlamBackend {
    pub fn new(cfg: SlamBackendConfig) -> Self {
        Self {
            cfg,
            keyframes: Vec::with_capacity(512),
            loop_edges: Vec::new(),
            odom_to_map: Isometry3::identity(),
            optimization_count: 0,
            world_grav: None,
            last_kf_time: f64::NEG_INFINITY,
            last_loop_kf: None,
        }
    }

    pub fn set_world_gravity(&mut self, grav: Vector3<f64>) {
        if grav.iter().all(|v| v.is_finite()) && grav.norm() > 1.0 {
            self.world_grav = Some(grav);
        }
    }

    /// Immediately create a relocalized keyframe at the exact matched `reloc_pose` & scan,
    /// breaking the stale odometry chain and anchoring it cleanly to `matched_kf`.
    pub fn add_relocalized_keyframe(
        &mut self,
        time: f64,
        reloc_pose: Isometry3<f64>,
        matched_kf: usize,
        rmse: f64,
        imu_pts: &[PointType],
    ) {
        if let Some(prev) = self.keyframes.last_mut() {
            prev.voxel_set.clear();
            prev.voxel_set.shrink_to_fit();
        }
        let id = self.keyframes.len();
        self.odom_to_map = Isometry3::identity();
        let leaf = self.cfg.dense_voxel_m.max(0.02);
        let (scan_body, voxel_set) = voxel_downsample_gpu_with_set(imu_pts, leaf);
        let ray_scan_body = scan_body.clone();
        let scan_icp = voxel_downsample_vec3(&scan_body, 0.22);
        let r_w2l = world_to_gravity_level(self.world_grav);
        let level_rot = roll_pitch_only(&(r_w2l * reloc_pose.rotation));
        let sc = ScanContext::from_body_points(&scan_body, &level_rot);
        let cum_dist_m = self.keyframes.last().map(|k| k.cum_dist_m).unwrap_or(0.0);

        let rel_anchor = self
            .keyframes
            .get(matched_kf)
            .map(|mkf| mkf.opt_pose.inverse() * reloc_pose);

        self.keyframes.push(Keyframe {
            id,
            time,
            cum_dist_m,
            odom_pose: reloc_pose,
            opt_pose: reloc_pose,
            level_rot,
            odom_broken_from_prev: true,
            scan_body,
            ray_scan_body,
            voxel_set,
            scan_icp,
            sc,
        });
        self.last_kf_time = time;
        if let Some(rel_pose) = rel_anchor {
            self.loop_edges.push(LoopEdge {
                from: matched_kf,
                to: id,
                rel_pose,
                rmse,
            });
            self.last_loop_kf = Some(id);
        }
    }

    /// Accumulate a 10 Hz inter-keyframe scan (in IMU frame) into the latest keyframe's local cloud
    /// (preserving 100% of full dense resolution across loop-closure rebuilds!).
    pub fn accumulate_scan_into_active_keyframe(
        &mut self,
        cur_odom_pose: &Isometry3<f64>,
        body_pts: &[PointType],
    ) {
        let Some(kf) = self.keyframes.last_mut() else {
            return;
        };
        let rel = kf.odom_pose.inverse() * cur_odom_pose;
        // Safety: only fold scans that are close to the active keyframe
        if rel.translation.vector.norm() > 1.5 {
            return;
        }
        let inv_leaf = 1.0 / self.cfg.dense_voxel_m.max(0.02);
        // Cap per-keyframe storage at 120k voxels (~2 MB) to keep rebuilds snappy
        if kf.scan_body.len() >= 120_000 {
            return;
        }
        for p in body_pts {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                continue;
            }
            let pl = rel.rotation * Vector3::new(p.x as f64, p.y as f64, p.z as f64)
                + rel.translation.vector;
            let x = pl.x as f32;
            let y = pl.y as f32;
            let z = pl.z as f32;
            let key = (
                (x * inv_leaf).floor() as i32,
                (y * inv_leaf).floor() as i32,
                (z * inv_leaf).floor() as i32,
            );
            if kf.voxel_set.insert(key) {
                kf.scan_body.push(PointGpu {
                    x,
                    y,
                    z,
                    intensity: p.intensity,
                });
            }
        }
    }

    pub fn should_add_keyframe(&self, odom_pose: &Isometry3<f64>, time: f64) -> bool {
        let Some(last) = self.keyframes.last() else {
            return true;
        };
        let dp = (odom_pose.translation.vector - last.odom_pose.translation.vector).norm();
        let dq = last.odom_pose.rotation.inverse() * odom_pose.rotation;
        let dang_deg = so3_log(&dq).norm().to_degrees();
        let dt = time - self.last_kf_time;
        dp >= self.cfg.keyframe_dist_m
            || dang_deg >= self.cfg.keyframe_angle_deg
            || dt >= 2.5
    }

    /// Record a new keyframe (points in IMU frame) and optionally detect a loop closure + run PGO.
    /// Returns `Some(loop_summary)` ONLY when a meaningful correction (>= 3cm or >= 1.2°)
    /// triggers a global map re-optimization!
    pub fn add_keyframe(
        &mut self,
        time: f64,
        odom_pose: Isometry3<f64>,
        body_pts: &[PointType],
    ) -> Option<String> {
        // Free the previous keyframe's temporary voxel HashSet to avoid ~3-5 MB/KF leak
        if let Some(prev) = self.keyframes.last_mut() {
            prev.voxel_set.clear();
            prev.voxel_set.shrink_to_fit();
        }
        let id = self.keyframes.len();
        let opt_pose = self.odom_to_map * odom_pose;
        let leaf = self.cfg.dense_voxel_m.max(0.02);
        let (scan_body, voxel_set) = voxel_downsample_gpu_with_set(body_pts, leaf);
        let ray_scan_body = scan_body.clone();
        let scan_icp = voxel_downsample_vec3(&scan_body, 0.22);
        let cum_dist_m = match self.keyframes.last() {
            Some(prev) => {
                prev.cum_dist_m
                    + (odom_pose.translation.vector - prev.odom_pose.translation.vector).norm()
            }
            None => 0.0,
        };
        let r_w2l = world_to_gravity_level(self.world_grav);
        let level_rot = roll_pitch_only(&(r_w2l * opt_pose.rotation));
        let sc = ScanContext::from_body_points(&scan_body, &level_rot);

        self.keyframes.push(Keyframe {
            id,
            time,
            cum_dist_m,
            odom_pose,
            opt_pose,
            level_rot,
            odom_broken_from_prev: false,
            scan_body,
            ray_scan_body,
            voxel_set,
            scan_icp,
            sc,
        });
        self.last_kf_time = time;

        // Loop closure cooldown: wait at least 8 keyframes between loop closures
        let cooldown_ok = self.last_loop_kf.is_none_or(|last| id.saturating_sub(last) >= 8);
        if self.cfg.loop_closure_enabled && cooldown_ok {
            if let Some((edge, pos_drift, rot_drift_deg)) = self.try_detect_loop_closure(id) {
                self.last_loop_kf = Some(id);
                // Only add & rebuild if drift is meaningful (>= 3 cm or >= 1.2 deg);
                // avoids constant unnecessary rebuilds when already well-aligned!
                if pos_drift < 0.03 && rot_drift_deg < 1.2 {
                    return None;
                }
                let msg = format!(
                    "Loop closure: KF #{} <-> KF #{} (drift {:.1} cm / {:.1}°, RMSE {:.1} cm) — correcting map...",
                    edge.from,
                    edge.to,
                    pos_drift * 100.0,
                    rot_drift_deg,
                    edge.rmse * 100.0
                );
                self.loop_edges.push(edge);
                self.optimize_pose_graph();
                return Some(msg);
            }
        }
        None
    }

    fn build_local_submap(&self, center_kf: usize, half_window: usize) -> Vec<Vector3<f64>> {
        let start = center_kf.saturating_sub(half_window);
        let end = (center_kf + half_window + 1).min(self.keyframes.len());
        let mut raw = Vec::new();
        for kf in &self.keyframes[start..end] {
            let t = &kf.opt_pose;
            for p in &kf.scan_icp {
                raw.push(t.rotation * p + t.translation.vector);
            }
        }
        voxel_downsample_vec3_raw(&raw, 0.20)
    }

    /// Build voxel-downsampled world-frame `PointType` points around `center_pos`
    /// for cleanly rebuilding FAST-LIO's `ikd-Tree` after relocalization.
    pub fn build_world_submap_around(
        &self,
        center_pos: &Vector3<f64>,
        radius: f64,
        leaf: f32,
    ) -> Vec<PointType> {
        let mut nearby: Vec<(f64, usize)> = self
            .keyframes
            .iter()
            .enumerate()
            .map(|(i, kf)| ((kf.opt_pose.translation.vector - center_pos).norm(), i))
            .filter(|(d, _)| *d <= radius)
            .collect();
        nearby.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
        nearby.truncate(20);

        let inv = 1.0 / leaf.max(0.10);
        let mut seen = std::collections::HashSet::with_capacity(16_000);
        let mut pts = Vec::with_capacity(16_000);
        for (_, idx) in nearby {
            let kf = &self.keyframes[idx];
            let t = &kf.opt_pose;
            for p in &kf.scan_body {
                let pw = t.rotation * Vector3::new(p.x as f64, p.y as f64, p.z as f64)
                    + t.translation.vector;
                let x = pw.x as f32;
                let y = pw.y as f32;
                let z = pw.z as f32;
                let key = (
                    (x * inv).floor() as i32,
                    (y * inv).floor() as i32,
                    (z * inv).floor() as i32,
                );
                if seen.insert(key) {
                    pts.push(PointType {
                        x,
                        y,
                        z,
                        intensity: p.intensity,
                        ..Default::default()
                    });
                }
            }
        }
        pts
    }

    /// Detect a physically verified, non-degenerate loop closure for `cur_idx`.
    /// Never uses unbounded global matching during healthy walking (that belongs only in relocalization).
    /// Enforces:
    /// 1) Spatial radius + minimum traveled path (>= 5.0 m)
    /// 2) 3D translational observability (rejects degenerate straight corridors!)
    /// 3) Physical drift budget relative to traveled path + gravity-tilt consistency (< 12 deg)
    /// 4) 2-keyframe temporal consistency (PCM: `cur_idx - 1` must also match cleanly at predicted pose!)
    fn try_detect_loop_closure(&self, cur_idx: usize) -> Option<(LoopEdge, f64, f64)> {
        let gap = self.cfg.loop_min_kf_gap.max(12);
        if cur_idx < gap || cur_idx < 2 {
            return None;
        }
        let cur = &self.keyframes[cur_idx];
        let prev = &self.keyframes[cur_idx - 1];
        if cur.odom_broken_from_prev {
            return None;
        }
        let search_limit = cur_idx - gap;

        // Collect strictly local spatial candidates within loop_search_radius_m
        // that have enough actual traveled path length (>= 5.0 m) between them.
        let mut candidates: Vec<(usize, f32)> = Vec::new();
        for j in 0..=search_limit {
            let path_len = (cur.cum_dist_m - self.keyframes[j].cum_dist_m).max(0.0);
            if path_len < 5.0 {
                continue;
            }
            let dist = (self.keyframes[j].opt_pose.translation.vector
                - cur.opt_pose.translation.vector)
                .norm();
            if dist <= self.cfg.loop_search_radius_m {
                let rk = cur.sc.ring_key_dist(&self.keyframes[j].sc);
                candidates.push((j, rk));
            }
        }

        if candidates.is_empty() {
            return None;
        }
        candidates.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
        candidates.truncate(3);

        let r_w2l = world_to_gravity_level(self.world_grav);
        let world_up = r_w2l.inverse() * Vector3::z();
        let rel_cur_to_prev = cur.odom_pose.inverse() * prev.odom_pose;

        for (cand_idx, _rk) in candidates {
            let cand = &self.keyframes[cand_idx];
            let (sc_dist, _sc_yaw) = cur.sc.best_distance_and_yaw(&cand.sc);
            if sc_dist > 0.40 {
                continue;
            }

            let submap = self.build_local_submap(cand_idx, 3);
            let Some(icp) = align_icp_point_to_plane(&cur.scan_icp, &submap, cur.opt_pose, 1.2, 18) else {
                continue;
            };

            // 1) Basic ICP quality + 3D translational observability (rejects corridor slides!)
            if icp.inliers < 120
                || icp.fitness < self.cfg.loop_min_fitness
                || icp.rmse > self.cfg.loop_max_icp_rmse
                || icp.min_trans_eig < 15.0
                || icp.trans_cond_ratio < 0.02
            {
                continue;
            }

            // 2) Physical drift budget relative to traveled path length
            let path_len = (cur.cum_dist_m - cand.cum_dist_m).max(1.0);
            let max_allowed_pos_drift = (0.15 * path_len).clamp(0.45, 2.5);
            let max_allowed_rot_drift_deg = (3.0 * path_len).clamp(15.0, 35.0);

            let pos_drift =
                (icp.pose.translation.vector - cur.opt_pose.translation.vector).norm();
            let rot_drift_deg = so3_log(&(cur.opt_pose.rotation.inverse() * icp.pose.rotation))
                .norm()
                .to_degrees();
            if pos_drift > max_allowed_pos_drift || rot_drift_deg > max_allowed_rot_drift_deg {
                continue;
            }

            // 3) Gravity-tilt consistency: IMU gravity is observable, so a real loop NEVER tilts > 12 deg!
            let up_cur = cur.opt_pose.rotation.inverse() * world_up;
            let up_icp = icp.pose.rotation.inverse() * world_up;
            let tilt_err_deg = up_cur.dot(&up_icp).clamp(-1.0, 1.0).acos().to_degrees();
            if tilt_err_deg > 12.0 {
                continue;
            }

            // 4) 2-Keyframe Temporal Consistency Check (PCM):
            //    verify that `cur_idx - 1` ALSO aligns tightly onto `cand`'s submap at the odometry-predicted pose!
            let pred_prev = icp.pose * rel_cur_to_prev;
            let Some(prev_icp) =
                align_icp_point_to_plane(&prev.scan_icp, &submap, pred_prev, 0.8, 12)
            else {
                continue;
            };
            let pcm_dp = (prev_icp.pose.translation.vector - pred_prev.translation.vector).norm();
            let pcm_drot = so3_log(&(pred_prev.rotation.inverse() * prev_icp.pose.rotation))
                .norm()
                .to_degrees();
            if prev_icp.inliers < 80
                || prev_icp.fitness < (self.cfg.loop_min_fitness * 0.80).max(0.40)
                || prev_icp.rmse > (self.cfg.loop_max_icp_rmse * 1.4).max(0.07)
                || pcm_dp > 0.18
                || pcm_drot > 6.0
            {
                continue;
            }

            let rel = cand.opt_pose.inverse() * icp.pose;
            return Some((
                LoopEdge {
                    from: cand_idx,
                    to: cur_idx,
                    rel_pose: rel,
                    rmse: icp.rmse,
                },
                pos_drift,
                rot_drift_deg,
            ));
        }

        None
    }

    /// Global 6-DoF relocalization when tracking is lost or degraded!
    /// Uses gimbal-lock-free gravity leveling + Scan Context 360° yaw search + Point-to-Plane ICP.
    pub fn relocalize_scan(
        &self,
        body_pts: &[PointType],
        imu_acc: [f64; 3],
    ) -> Option<(Isometry3<f64>, usize, f64, f64)> {
        if self.keyframes.len() < 3 || body_pts.len() < 80 {
            return None;
        }
        let scan_gpu = voxel_downsample_gpu(body_pts, 0.08);
        let scan_icp = voxel_downsample_vec3(&scan_gpu, 0.22);
        let level_cur = roll_pitch_from_accel(imu_acc);
        let sc = ScanContext::from_body_points(&scan_gpu, &level_cur);

        let mut ranked: Vec<(usize, f32)> = self
            .keyframes
            .iter()
            .enumerate()
            .map(|(i, kf)| (i, sc.ring_key_dist(&kf.sc)))
            .collect();
        ranked.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));
        ranked.truncate(6);

        let r_w2l = world_to_gravity_level(self.world_grav);
        let world_up = r_w2l.inverse() * Vector3::z();
        let acc_up = {
            let v = Vector3::new(imu_acc[0], imu_acc[1], imu_acc[2]);
            let n = v.norm();
            if n > 1.0 { Some(v / n) } else { None }
        };

        let mut best: Option<(Isometry3<f64>, usize, f64, f64)> = None;
        for (kf_idx, _) in ranked {
            let kf = &self.keyframes[kf_idx];
            let (sc_dist, sc_yaw) = sc.best_distance_and_yaw(&kf.sc);
            if sc_dist > 0.50 {
                continue;
            }
            let submap = self.build_local_submap(kf_idx, 3);

            // Gimbal-lock-free 3D rotation recovery:
            // R_world_cur = R_world_kf * R_level_kf^T * R_z(sc_yaw) * R_level_cur
            let level_kf_inv = kf.level_rot.inverse();
            let rot_sc = kf.opt_pose.rotation
                * UnitQuaternion::from_rotation_matrix(
                    &(level_kf_inv
                        * Rotation3::from_axis_angle(&Vector3::z_axis(), sc_yaw)
                        * level_cur),
                );
            let rot_sc_opp = kf.opt_pose.rotation
                * UnitQuaternion::from_rotation_matrix(
                    &(level_kf_inv
                        * Rotation3::from_axis_angle(&Vector3::z_axis(), sc_yaw + PI)
                        * level_cur),
                );
            let guesses = [
                Isometry3::from_parts(kf.opt_pose.translation, rot_sc),
                Isometry3::from_parts(kf.opt_pose.translation, rot_sc_opp),
                kf.opt_pose,
            ];
            for guess in guesses {
                if let Some(icp) = align_icp_point_to_plane(&scan_icp, &submap, guess, 2.0, 22) {
                    if icp.inliers >= 120
                        && icp.fitness >= 0.50
                        && icp.rmse <= 0.06
                        && icp.min_trans_eig >= 12.0
                        && icp.trans_cond_ratio >= 0.015
                    {
                        // Verify gravity consistency with live accelerometer
                        if let Some(u_acc) = acc_up {
                            let u_pred = icp.pose.rotation.inverse() * world_up;
                            let tilt_deg = u_acc.dot(&u_pred).clamp(-1.0, 1.0).acos().to_degrees();
                            if tilt_deg > 18.0 {
                                continue;
                            }
                        }
                        let better = best.is_none_or(|(_, _, b_rmse, _)| icp.rmse < b_rmse);
                        if better {
                            best = Some((icp.pose, kf_idx, icp.rmse, icp.fitness));
                        }
                    }
                }
            }
        }
        best
    }

    /// Optimize all keyframe poses using SE(3) Levenberg-Marquardt with Sparse Block-6x6 PCG.
    pub fn optimize_pose_graph(&mut self) -> bool {
        let n = self.keyframes.len();
        if n < 2 || self.loop_edges.is_empty() {
            return false;
        }

        // Build edge list: (i, j, measured_T_ij, info_matrix_6x6, robust_huber_delta)
        struct Edge {
            i: usize,
            j: usize,
            meas: Isometry3<f64>,
            info: Matrix6<f64>,
            huber: f64,
        }

        let mut edges = Vec::with_capacity(n + self.loop_edges.len());
        let odom_info = Matrix6::from_diagonal(&Vector6::new(
            400.0, 400.0, 150.0, // roll, pitch (IMU-locked), yaw
            100.0, 100.0, 100.0, // x, y, z
        ));
        for k in 0..(n - 1) {
            // Skip broken odometry transitions caused by relocalization jumps!
            if self.keyframes[k + 1].odom_broken_from_prev {
                continue;
            }
            let meas = self.keyframes[k].odom_pose.inverse() * self.keyframes[k + 1].odom_pose;
            edges.push(Edge {
                i: k,
                j: k + 1,
                meas,
                info: odom_info,
                huber: 10.0,
            });
        }
        let loop_info = Matrix6::from_diagonal(&Vector6::new(
            600.0, 600.0, 600.0,
            500.0, 500.0, 500.0,
        ));
        for le in &self.loop_edges {
            if le.from < n && le.to < n {
                edges.push(Edge {
                    i: le.from,
                    j: le.to,
                    meas: le.rel_pose,
                    info: loop_info,
                    huber: 0.5,
                });
            }
        }

        let mut poses: Vec<Isometry3<f64>> = self.keyframes.iter().map(|k| k.opt_pose).collect();
        let eval_cost = |ps: &[Isometry3<f64>]| -> f64 {
            let mut total = 0.0f64;
            for e in &edges {
                let err = pose_edge_error(&ps[e.i], &ps[e.j], &e.meas);
                let en = err.norm();
                let w = if en <= e.huber { 1.0 } else { e.huber / en };
                total += 0.5 * w * err.dot(&(e.info * err));
            }
            total
        };

        let mut cur_cost = eval_cost(&poses);
        if !cur_cost.is_finite() {
            return false;
        }
        let mut lambda = 1e-3f64;

        for _lm_iter in 0..16 {
            // Compute per-edge residuals and numerical 6x6 Jacobians (Ji, Jj)
            let mut diag_h = vec![Matrix6::<f64>::zeros(); n];
            let mut rhs_b = vec![Vector6::<f64>::zeros(); n];
            let mut edge_blocks: Vec<(usize, usize, Matrix6<f64>)> = Vec::with_capacity(edges.len());

            // Anchor KF 0 tightly
            diag_h[0] += Matrix6::identity() * 1e6;

            for e in &edges {
                let err = pose_edge_error(&poses[e.i], &poses[e.j], &e.meas);
                let en = err.norm();
                let w = if en <= e.huber { 1.0 } else { e.huber / en };
                let info_w = e.info * w;

                // Finite-difference 6x6 Jacobians w.r.t. left perturbation on Ti and Tj
                let eps = 1e-6;
                let mut ji = Matrix6::<f64>::zeros();
                let mut jj = Matrix6::<f64>::zeros();
                for col in 0..6 {
                    let mut d = Vector6::zeros();
                    d[col] = eps;
                    let ti_p = se3_left_mul(&d, &poses[e.i]);
                    let tj_p = se3_left_mul(&d, &poses[e.j]);
                    let ei = (pose_edge_error(&ti_p, &poses[e.j], &e.meas) - err) / eps;
                    let ej = (pose_edge_error(&poses[e.i], &tj_p, &e.meas) - err) / eps;
                    ji.set_column(col, &ei);
                    jj.set_column(col, &ej);
                }

                let jti = ji.transpose() * info_w;
                let jtj = jj.transpose() * info_w;

                diag_h[e.i] += jti * ji;
                diag_h[e.j] += jtj * jj;
                let hij = jti * jj;
                edge_blocks.push((e.i, e.j, hij));

                rhs_b[e.i] -= jti * err;
                rhs_b[e.j] -= jtj * err;
            }

            for h_ii in &mut diag_h {
                *h_ii += Matrix6::identity() * lambda;
            }

            // Block-Jacobi preconditioner (invert each 6x6 diagonal block)
            let inv_diag: Vec<Matrix6<f64>> = diag_h
                .iter()
                .map(|m| m.try_inverse().unwrap_or_else(Matrix6::identity))
                .collect();

            // Sparse matvec: y = H * x
            let matvec = |x: &[Vector6<f64>]| -> Vec<Vector6<f64>> {
                let mut y = vec![Vector6::<f64>::zeros(); n];
                for k in 0..n {
                    y[k] = diag_h[k] * x[k];
                }
                for &(i, j, hij) in &edge_blocks {
                    y[i] += hij * x[j];
                    y[j] += hij.transpose() * x[i];
                }
                y
            };

            // Preconditioned Conjugate Gradient (PCG) with strict SPD & finiteness guards
            let mut dx = vec![Vector6::<f64>::zeros(); n];
            let mut r = rhs_b.clone();
            let mut z: Vec<Vector6<f64>> = (0..n).map(|k| inv_diag[k] * r[k]).collect();
            let mut p = z.clone();
            let mut rz_old: f64 = (0..n).map(|k| r[k].dot(&z[k])).sum();

            if !rz_old.is_finite() || rz_old <= 1e-14 {
                break;
            }

            for _cg in 0..80 {
                let ap = matvec(&p);
                let pap: f64 = (0..n).map(|k| p[k].dot(&ap[k])).sum();
                if !pap.is_finite() || pap <= 1e-16 {
                    break;
                }
                let alpha = rz_old / pap;
                let mut r_norm2 = 0.0f64;
                for k in 0..n {
                    dx[k] += p[k] * alpha;
                    r[k] -= ap[k] * alpha;
                    r_norm2 += r[k].norm_squared();
                }
                if !r_norm2.is_finite() || r_norm2 < 1e-10 {
                    break;
                }
                for k in 0..n {
                    z[k] = inv_diag[k] * r[k];
                }
                let rz_new: f64 = (0..n).map(|k| r[k].dot(&z[k])).sum();
                if !rz_new.is_finite() || rz_new <= 1e-16 {
                    break;
                }
                let beta = rz_new / rz_old.max(1e-20);
                for k in 0..n {
                    p[k] = z[k] + p[k] * beta;
                }
                rz_old = rz_new;
            }

            // Evaluate trial step — accept ONLY if finite and cost strictly decreases (true LM!)
            let mut all_finite = true;
            let mut max_step = 0.0f64;
            let mut trial_poses = poses.clone();
            for k in 1..n {
                if !dx[k].iter().all(|v| v.is_finite()) {
                    all_finite = false;
                    break;
                }
                max_step = max_step.max(dx[k].norm());
                trial_poses[k] = se3_left_mul(&dx[k], &poses[k]);
            }

            let trial_cost = if all_finite {
                eval_cost(&trial_poses)
            } else {
                f64::INFINITY
            };

            if all_finite && trial_cost.is_finite() && trial_cost < cur_cost {
                poses = trial_poses;
                cur_cost = trial_cost;
                lambda = (lambda * 0.5).max(1e-6);
                if max_step < 1e-4 {
                    break;
                }
            } else {
                lambda = (lambda * 5.0).min(1e4);
                if lambda >= 1e4 {
                    break;
                }
            }
        }

        // Commit optimized poses and update odom_to_map drift correction
        for (kf, p) in self.keyframes.iter_mut().zip(poses.into_iter()) {
            kf.opt_pose = p;
        }
        if let Some(last) = self.keyframes.last() {
            self.odom_to_map = last.opt_pose * last.odom_pose.inverse();
        }
        self.optimization_count += 1;
        true
    }

    /// Rebuild the full global 3D map (voxel-deduplicated + multi-keyframe dynamic object
    /// free-space ray-carving) and trajectory from all optimized keyframes!
    pub fn rebuild_global_map(
        &self,
        dyn_cfg: &DynamicFilterConfig,
    ) -> (Vec<PointGpu>, Vec<[f32; 3]>, Vec<([f32; 3], [f32; 3])>, u64) {
        let leaf = self.cfg.dense_voxel_m.clamp(0.02, 2.0);
        let mut traj = Vec::with_capacity(self.keyframes.len());
        let mut kf_world_scans: Vec<([f32; 3], Vec<PointGpu>, Vec<[f32; 3]>)> =
            Vec::with_capacity(self.keyframes.len());

        for kf in &self.keyframes {
            let t = &kf.opt_pose;
            let p_kf = t.translation.vector;
            let origin = [p_kf.x as f32, p_kf.y as f32, p_kf.z as f32];
            if kf.odom_broken_from_prev && !traj.is_empty() {
                // NaN separator breaks rendered trajectory line across relocalization jumps
                traj.push([f32::NAN, f32::NAN, f32::NAN]);
            }
            traj.push(origin);

            let mut w_pts = Vec::with_capacity(kf.scan_body.len());
            for p in &kf.scan_body {
                let pw = t.rotation * Vector3::new(p.x as f64, p.y as f64, p.z as f64)
                    + t.translation.vector;
                w_pts.push(PointGpu {
                    x: pw.x as f32,
                    y: pw.y as f32,
                    z: pw.z as f32,
                    intensity: p.intensity,
                });
            }
            // Ray-carve ONLY along rays from this keyframe's single-origin initial scan
            // so folded walking subscans never shoot rays through walls/doorways!
            let mut ray_pts = Vec::with_capacity(kf.ray_scan_body.len());
            for p in &kf.ray_scan_body {
                let pw = t.rotation * Vector3::new(p.x as f64, p.y as f64, p.z as f64)
                    + t.translation.vector;
                ray_pts.push([pw.x as f32, pw.y as f32, pw.z as f32]);
            }
            kf_world_scans.push((origin, w_pts, ray_pts));
        }

        let (out_pts, cleaned) =
            DynamicVoxelMap::rebuild_from_keyframes_with_cleanup(leaf, &kf_world_scans, dyn_cfg);

        let loop_links: Vec<([f32; 3], [f32; 3])> = self
            .loop_edges
            .iter()
            .filter_map(|e| {
                let a = self.keyframes.get(e.from)?.opt_pose.translation.vector;
                let b = self.keyframes.get(e.to)?.opt_pose.translation.vector;
                Some((
                    [a.x as f32, a.y as f32, a.z as f32],
                    [b.x as f32, b.y as f32, b.z as f32],
                ))
            })
            .collect();

        (out_pts, traj, loop_links, cleaned)
    }
}

fn voxel_downsample_gpu_with_set(
    pts: &[PointType],
    leaf: f32,
) -> (Vec<PointGpu>, std::collections::HashSet<(i32, i32, i32)>) {
    let inv = 1.0 / leaf.max(0.02);
    let mut set = std::collections::HashSet::with_capacity(pts.len() / 2 + 1);
    let mut out = Vec::with_capacity(pts.len() / 2 + 1);
    for p in pts {
        if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
            continue;
        }
        let key = (
            (p.x * inv).floor() as i32,
            (p.y * inv).floor() as i32,
            (p.z * inv).floor() as i32,
        );
        if set.insert(key) {
            out.push(PointGpu {
                x: p.x,
                y: p.y,
                z: p.z,
                intensity: p.intensity,
            });
        }
    }
    (out, set)
}

fn voxel_downsample_gpu(pts: &[PointType], leaf: f32) -> Vec<PointGpu> {
    voxel_downsample_gpu_with_set(pts, leaf).0
}

fn voxel_downsample_vec3(pts: &[PointGpu], leaf: f32) -> Vec<Vector3<f64>> {
    let inv = 1.0 / leaf.max(0.05);
    let mut map: HashMap<(i32, i32, i32), Vector3<f64>> = HashMap::with_capacity(pts.len() / 3 + 1);
    for p in pts {
        let key = (
            (p.x * inv).floor() as i32,
            (p.y * inv).floor() as i32,
            (p.z * inv).floor() as i32,
        );
        map.entry(key)
            .or_insert_with(|| Vector3::new(p.x as f64, p.y as f64, p.z as f64));
    }
    map.into_values().collect()
}

fn voxel_downsample_vec3_raw(pts: &[Vector3<f64>], leaf: f64) -> Vec<Vector3<f64>> {
    let inv = 1.0 / leaf.max(0.05);
    let mut map: HashMap<(i32, i32, i32), Vector3<f64>> = HashMap::with_capacity(pts.len() / 2 + 1);
    for p in pts {
        let key = (
            (p.x * inv).floor() as i32,
            (p.y * inv).floor() as i32,
            (p.z * inv).floor() as i32,
        );
        map.entry(key).or_insert(*p);
    }
    map.into_values().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn synthetic_room_points() -> Vec<Vector3<f64>> {
        let mut pts = Vec::new();
        // Floor (z=0), ceiling (z=3), and 4 walls of a 6m x 5m room
        for ix in 0..=24 {
            let x = -3.0 + ix as f64 * 0.25;
            for iy in 0..=20 {
                let y = -2.5 + iy as f64 * 0.25;
                pts.push(Vector3::new(x, y, 0.0));
                pts.push(Vector3::new(x, y, 3.0));
            }
            for iz in 0..=12 {
                let z = iz as f64 * 0.25;
                pts.push(Vector3::new(x, -2.5, z));
                pts.push(Vector3::new(x, 2.5, z));
            }
        }
        for iy in 0..=20 {
            let y = -2.5 + iy as f64 * 0.25;
            for iz in 0..=12 {
                let z = iz as f64 * 0.25;
                pts.push(Vector3::new(-3.0, y, z));
                pts.push(Vector3::new(3.0, y, z));
            }
        }
        // Add an asymmetric corner desk / pillar so the room isn't 180°-symmetric
        for ix in 0..=8 {
            let x = 1.0 + ix as f64 * 0.2;
            for iz in 0..=8 {
                let z = iz as f64 * 0.25;
                pts.push(Vector3::new(x, 1.2, z));
            }
        }
        pts
    }

    #[test]
    fn icp_recovers_6dof_offset() {
        let room = synthetic_room_points();
        let true_pose = Isometry3::from_parts(
            Translation3::new(0.45, -0.35, 0.18),
            UnitQuaternion::from_euler_angles(0.04, -0.05, 0.16),
        );
        let inv = true_pose.inverse();
        let body: Vec<Vector3<f64>> = room
            .iter()
            .step_by(2)
            .map(|p| inv.rotation * p + inv.translation.vector)
            .collect();

        let res = align_icp_point_to_plane(&body, &room, Isometry3::identity(), 1.5, 25)
            .expect("ICP should converge");
        let pos_err = (res.pose.translation.vector - true_pose.translation.vector).norm();
        let rot_err = so3_log(&(true_pose.rotation.inverse() * res.pose.rotation))
            .norm()
            .to_degrees();
        assert!(pos_err < 0.03, "pos_err={pos_err}");
        assert!(rot_err < 1.0, "rot_err={rot_err}");
        assert!(res.rmse < 0.02, "rmse={}", res.rmse);
    }

    #[test]
    fn relocalizer_recovers_from_lost_140_deg_yaw() {
        let room = synthetic_room_points();
        let mut backend = SlamBackend::new(SlamBackendConfig {
            loop_closure_enabled: false,
            dense_voxel_m: 0.10,
            ..Default::default()
        });
        // Build 4 keyframes inside the room
        for k in 0..4 {
            let p = Isometry3::from_parts(
                Translation3::new(-0.8 + k as f64 * 0.5, 0.2, 1.0),
                UnitQuaternion::identity(),
            );
            let inv = p.inverse();
            let body: Vec<PointType> = room
                .iter()
                .map(|q| {
                    let b = inv.rotation * q + inv.translation.vector;
                    PointType::new(b.x as f32, b.y as f32, b.z as f32)
                })
                .collect();
            backend.add_keyframe(k as f64, p, &body);
        }

        // Lost sensor at a totally unknown 135-deg yaw and shifted position!
        let true_lost_pose = Isometry3::from_parts(
            Translation3::new(0.15, -0.25, 1.1),
            UnitQuaternion::from_euler_angles(0.02, -0.03, 135.0_f64.to_radians()),
        );
        let inv = true_lost_pose.inverse();
        let lost_body: Vec<PointType> = room
            .iter()
            .step_by(2)
            .map(|q| {
                let b = inv.rotation * q + inv.translation.vector;
                PointType::new(b.x as f32, b.y as f32, b.z as f32)
            })
            .collect();
        // Simulated gravity-aligned accelerometer reading in the tilted sensor frame
        let acc_body = true_lost_pose.rotation.inverse() * Vector3::new(0.0, 0.0, 9.81);
        let (rec_pose, _kf, rmse, fit) = backend
            .relocalize_scan(&lost_body, [acc_body.x, acc_body.y, acc_body.z])
            .expect("Relocalizer should lock onto room from 135 deg yaw");

        let pos_err = (rec_pose.translation.vector - true_lost_pose.translation.vector).norm();
        let rot_err = so3_log(&(true_lost_pose.rotation.inverse() * rec_pose.rotation))
            .norm()
            .to_degrees();
        assert!(pos_err < 0.10, "reloc pos_err={pos_err}");
        assert!(rot_err < 3.0, "reloc rot_err={rot_err}");
        assert!(rmse < 0.05 && fit > 0.5, "rmse={rmse}, fit={fit}");
    }

    #[test]
    fn pose_graph_closes_drifted_loop() {
        let mut backend = SlamBackend::new(SlamBackendConfig {
            loop_closure_enabled: false,
            ..Default::default()
        });
        // 20 keyframes walking in a square with 1.2m accumulated drift by KF 19 (which returns to origin)
        let n = 20usize;
        for k in 0..n {
            let frac = k as f64 / (n - 1) as f64;
            let ang = frac * 2.0 * PI;
            let true_x = 3.0 * (ang.cos() - 1.0);
            let true_y = 3.0 * ang.sin();
            // Inject gradual linear drift along X & Y
            let drifted = Isometry3::from_parts(
                Translation3::new(true_x + 1.0 * frac, true_y - 0.6 * frac, 0.3 * frac),
                UnitQuaternion::identity(),
            );
            backend.keyframes.push(Keyframe {
                id: k,
                time: k as f64,
                cum_dist_m: k as f64,
                odom_pose: drifted,
                opt_pose: drifted,
                level_rot: Rotation3::identity(),
                odom_broken_from_prev: false,
                scan_body: Vec::new(),
                ray_scan_body: Vec::new(),
                voxel_set: std::collections::HashSet::new(),
                scan_icp: Vec::new(),
                sc: ScanContext {
                    grid: [0.0; SC_RINGS * SC_SECTORS],
                    ring_key: [0.0; SC_RINGS],
                },
            });
        }
        // Loop closure says KF 19 is actually back at KF 0 (identity relative pose)
        backend.loop_edges.push(LoopEdge {
            from: 0,
            to: n - 1,
            rel_pose: Isometry3::identity(),
            rmse: 0.01,
        });
        assert!(backend.optimize_pose_graph());
        let final_pos = backend.keyframes[n - 1].opt_pose.translation.vector;
        assert!(
            final_pos.norm() < 0.08,
            "Loop did not close: final_pos = {final_pos:?}"
        );
    }

    #[test]
    fn corridor_walk_never_triggers_false_loop_closure() {
        // Long straight featureless hallway (parallel Y walls at +/-1.5m + floor z=0 + ceiling z=2.8m)
        let mut hallway = Vec::new();
        for ix in -10..=140 {
            let x = ix as f64 * 0.20;
            for iy in -7..=7 {
                let y = iy as f64 * 0.20;
                hallway.push(Vector3::new(x, y, 0.0));
                hallway.push(Vector3::new(x, y, 2.8));
            }
            for iz in 0..=14 {
                let z = iz as f64 * 0.20;
                hallway.push(Vector3::new(x, -1.5, z));
                hallway.push(Vector3::new(x, 1.5, z));
            }
        }

        let mut backend = SlamBackend::new(SlamBackendConfig {
            loop_closure_enabled: true,
            loop_min_kf_gap: 12,
            loop_search_radius_m: 6.0,
            dense_voxel_m: 0.12,
            ..Default::default()
        });
        // Walk straight 12 meters down the hallway (25 keyframes spaced 0.5 m apart)
        for k in 0..25 {
            let pos = Vector3::new(k as f64 * 0.5, 0.0, 1.2);
            let p = Isometry3::from_parts(Translation3::from(pos), UnitQuaternion::identity());
            let body: Vec<PointType> = hallway
                .iter()
                .filter(|q| (q.x - pos.x).abs() <= 5.0)
                .map(|q| {
                    let b = q - pos;
                    PointType::new(b.x as f32, b.y as f32, b.z as f32)
                })
                .collect();
            let loop_msg = backend.add_keyframe(k as f64 * 0.5, p, &body);
            assert!(
                loop_msg.is_none(),
                "Straight hallway walk must NEVER trigger a false loop closure, got: {loop_msg:?}"
            );
        }
        assert!(backend.loop_edges.is_empty());
    }
}
