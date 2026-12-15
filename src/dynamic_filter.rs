//! Real-time & multi-keyframe Dynamic Object Removal via 3D Free-Space Ray-Carving.
//!
//! When a moving object (e.g., a person walking in front of the Mid-360) leaves
//! a ghost smear in the map, later scans whose rays pass cleanly through those
//! voxels to hit a static wall behind them accumulate `misses`. Once a voxel has
//! enough free-space pass-through observations (`misses >= min_clear_obs` and
//! `misses > hits * clear_ratio`), it is evicted in O(1) via `swap_remove`,
//! while static walls/floors/furniture remain untouched.

use std::collections::HashMap;

use fast_lio::types::PointType;
use nalgebra::{Isometry3, Vector3};

use crate::config::DynamicFilterConfig;
use crate::io::PointGpu;

#[derive(Clone, Copy, Debug)]
struct VoxelMeta {
    idx: usize,
    hits: u16,
    misses: u16,
    last_hit_frame: u32,
    last_miss_frame: u32,
}

pub struct DynamicVoxelMap {
    leaf: f32,
    inv_leaf: f32,
    voxels: HashMap<(i32, i32, i32), VoxelMeta>,
    keys: Vec<(i32, i32, i32)>,
    pub points: Vec<PointGpu>,
    pub live_cleaned: u64,
    pub batch_cleaned: u64,
    frame_counter: u32,
    z_min: f32,
    z_max: f32,
}

impl DynamicVoxelMap {
    pub fn new(leaf: f32) -> Self {
        let safe_leaf = leaf.clamp(0.02, 2.0);
        Self {
            leaf: safe_leaf,
            inv_leaf: 1.0 / safe_leaf,
            voxels: HashMap::with_capacity(120_000),
            keys: Vec::with_capacity(120_000),
            points: Vec::with_capacity(120_000),
            live_cleaned: 0,
            batch_cleaned: 0,
            frame_counter: 0,
            z_min: f32::INFINITY,
            z_max: f32::NEG_INFINITY,
        }
    }

    #[inline]
    fn key_of(&self, x: f32, y: f32, z: f32) -> (i32, i32, i32) {
        (
            (x * self.inv_leaf).floor() as i32,
            (y * self.inv_leaf).floor() as i32,
            (z * self.inv_leaf).floor() as i32,
        )
    }

    pub fn total_cleaned(&self) -> u64 {
        self.live_cleaned + self.batch_cleaned
    }

    pub fn clear(&mut self) {
        self.voxels.clear();
        self.keys.clear();
        self.points.clear();
        self.frame_counter = 0;
        self.z_min = f32::INFINITY;
        self.z_max = f32::NEG_INFINITY;
    }

    pub fn reset_from_points(&mut self, pts: &[PointGpu]) {
        self.clear();
        self.frame_counter = 1;
        for &p in pts {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                continue;
            }
            let key = self.key_of(p.x, p.y, p.z);
            if let std::collections::hash_map::Entry::Vacant(e) = self.voxels.entry(key) {
                let idx = self.points.len();
                e.insert(VoxelMeta {
                    idx,
                    hits: 1,
                    misses: 0,
                    last_hit_frame: 1,
                    last_miss_frame: 0,
                });
                self.keys.push(key);
                self.points.push(p);
                self.z_min = self.z_min.min(p.z);
                self.z_max = self.z_max.max(p.z);
            }
        }
    }

    /// Insert a scan (transformed by `corr`) and optionally carve dynamic ghosts along
    /// free-space rays from `sensor_origin`.
    /// Returns `(added_count, removed_count)`.
    pub fn integrate_scan(
        &mut self,
        world_pts: &[PointType],
        corr: &Isometry3<f64>,
        sensor_origin: [f32; 3],
        dyn_cfg: &DynamicFilterConfig,
    ) -> (usize, usize) {
        self.frame_counter = self.frame_counter.wrapping_add(1).max(1);
        let cur_frame = self.frame_counter;

        let is_ident = corr.translation.vector.norm_squared() < 1e-10
            && corr.rotation.angle().abs() < 1e-8;

        let mut added = 0usize;
        let mut transformed_pts: Vec<[f32; 3]> = if dyn_cfg.enabled && dyn_cfg.live_carving {
            Vec::with_capacity(world_pts.len())
        } else {
            Vec::new()
        };

        // 1) Mark hits (at most +1 hit per voxel per frame so one scan can't over-weight a moving object)
        for p in world_pts {
            if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                continue;
            }
            let (x, y, z) = if is_ident {
                (p.x, p.y, p.z)
            } else {
                let v = corr.rotation * Vector3::new(p.x as f64, p.y as f64, p.z as f64)
                    + corr.translation.vector;
                (v.x as f32, v.y as f32, v.z as f32)
            };

            if dyn_cfg.enabled && dyn_cfg.live_carving {
                transformed_pts.push([x, y, z]);
            }

            let key = self.key_of(x, y, z);
            match self.voxels.get_mut(&key) {
                Some(meta) => {
                    if meta.last_hit_frame != cur_frame {
                        meta.hits = meta.hits.saturating_add(1);
                        meta.last_hit_frame = cur_frame;
                    }
                }
                None => {
                    let idx = self.points.len();
                    self.voxels.insert(
                        key,
                        VoxelMeta {
                            idx,
                            hits: 1,
                            misses: 0,
                            last_hit_frame: cur_frame,
                            last_miss_frame: 0,
                        },
                    );
                    self.keys.push(key);
                    self.points.push(PointGpu {
                        x,
                        y,
                        z,
                        intensity: p.intensity,
                    });
                    self.z_min = self.z_min.min(z);
                    self.z_max = self.z_max.max(z);
                    added += 1;
                }
            }
        }

        // 2) Free-space ray-carving: trace rays from sensor_origin toward endpoints and
        //    increment `misses` on any previously occupied voxels the ray passes cleanly through.
        let mut removed = 0usize;
        if dyn_cfg.enabled && dyn_cfg.live_carving && !transformed_pts.is_empty() {
            removed = self.carve_rays(sensor_origin, &transformed_pts, cur_frame, dyn_cfg, None);
            self.live_cleaned += removed as u64;
        }

        (added, removed)
    }

    /// Trace subsampled rays from `origin` to `endpoints` and evict voxels proven to be empty free space.
    /// When `skip_keys` is `Some`, any voxel present in that set (e.g., hit by the same keyframe) is never carved.
    pub fn carve_rays(
        &mut self,
        origin: [f32; 3],
        endpoints: &[[f32; 3]],
        cur_frame: u32,
        cfg: &DynamicFilterConfig,
        skip_keys: Option<&std::collections::HashSet<(i32, i32, i32)>>,
    ) -> usize {
        if endpoints.is_empty() || self.points.is_empty() {
            return 0;
        }
        let max_rays = cfg.rays_per_frame.clamp(100, 5000);
        let stride = (endpoints.len() / max_rays).max(1);
        let step_len = (self.leaf * 0.75).max(0.025);
        let start_dist = 0.45f32;
        let stop_margin = cfg.stop_margin_m.max(self.leaf * 3.0).max(0.22);
        let max_range = cfg.max_carve_range_m.clamp(2.0, 60.0);
        let min_clear = cfg.min_clear_obs.max(1);
        let clear_ratio = cfg.clear_ratio.max(0.5);

        let mut to_evict: Vec<(i32, i32, i32)> = Vec::new();

        for ep in endpoints.iter().step_by(stride) {
            let dx = ep[0] - origin[0];
            let dy = ep[1] - origin[1];
            let dz = ep[2] - origin[2];
            let dist = (dx * dx + dy * dy + dz * dz).sqrt();
            if dist <= start_dist + stop_margin + step_len {
                continue;
            }
            let march_end = (dist - stop_margin).min(max_range);
            if march_end <= start_dist {
                continue;
            }

            let inv_d = 1.0 / dist;
            let ux = dx * inv_d;
            let uy = dy * inv_d;
            let uz = dz * inv_d;

            let mut t = start_dist;
            let mut prev_key = (i32::MAX, i32::MAX, i32::MAX);
            while t < march_end {
                let px = origin[0] + ux * t;
                let py = origin[1] + uy * t;
                let pz = origin[2] + uz * t;
                let key = self.key_of(px, py, pz);
                if key != prev_key {
                    prev_key = key;
                    if skip_keys.is_some_and(|s| s.contains(&key)) {
                        t += step_len;
                        continue;
                    }
                    if let Some(meta) = self.voxels.get_mut(&key) {
                        // Never carve a voxel that was just hit in this or the immediately previous frame
                        // (prevents grazing-angle self-carving on walls).
                        let age_ok = skip_keys.is_some()
                            || cur_frame.saturating_sub(meta.last_hit_frame) >= 2;
                        if age_ok && meta.last_miss_frame != cur_frame {
                            meta.misses = meta.misses.saturating_add(1);
                            meta.last_miss_frame = cur_frame;
                            if meta.misses >= min_clear
                                && (meta.misses as f32) >= (meta.hits as f32) * clear_ratio
                            {
                                to_evict.push(key);
                            }
                        }
                    }
                }
                t += step_len;
            }
        }

        let mut removed = 0usize;
        let mut extrema_evicted = false;
        for key in to_evict {
            if let Some(meta) = self.voxels.get(&key) {
                let z = self.points[meta.idx].z;
                if (z - self.z_min).abs() < 1e-4 || (z - self.z_max).abs() < 1e-4 {
                    extrema_evicted = true;
                }
            }
            if self.evict_voxel(key) {
                removed += 1;
            }
        }
        if extrema_evicted {
            if self.points.is_empty() {
                self.z_min = f32::INFINITY;
                self.z_max = f32::NEG_INFINITY;
            } else {
                let (mut mn, mut mx) = (f32::INFINITY, f32::NEG_INFINITY);
                for p in &self.points {
                    if p.z < mn {
                        mn = p.z;
                    }
                    if p.z > mx {
                        mx = p.z;
                    }
                }
                self.z_min = mn;
                self.z_max = mx;
            }
        }
        removed
    }

    /// O(1) voxel removal via swap_remove while keeping the hash index in sync.
    fn evict_voxel(&mut self, key: (i32, i32, i32)) -> bool {
        let Some(meta) = self.voxels.remove(&key) else {
            return false;
        };
        let idx = meta.idx;
        self.points.swap_remove(idx);
        self.keys.swap_remove(idx);
        if idx < self.keys.len() {
            let moved_key = self.keys[idx];
            if let Some(moved_meta) = self.voxels.get_mut(&moved_key) {
                moved_meta.idx = idx;
            }
        }
        true
    }

    /// Batch multi-keyframe rebuild + free-space ray-carving!
    /// Pass 1: accumulate all keyframes' dense voxel hits at their optimized poses.
    /// Pass 2: carve free-space rays strictly along each keyframe's single-origin initial scan
    ///         (`ray_endpoints`), skipping any voxel observed by that same keyframe to prevent
    ///         grazing-angle wall/doorway erosion.
    pub fn rebuild_from_keyframes_with_cleanup(
        leaf: f32,
        kf_scans: &[([f32; 3], Vec<PointGpu>, Vec<[f32; 3]>)],
        dyn_cfg: &DynamicFilterConfig,
    ) -> (Vec<PointGpu>, u64) {
        let mut map = Self::new(leaf);
        let mut per_kf_hits: Vec<std::collections::HashSet<(i32, i32, i32)>> =
            if dyn_cfg.enabled && kf_scans.len() >= 2 {
                Vec::with_capacity(kf_scans.len())
            } else {
                Vec::new()
            };

        // Pass 1: register all voxel hits across all keyframes
        for (kf_idx, (_origin, world_pts, _ray_pts)) in kf_scans.iter().enumerate() {
            let fid = (kf_idx as u32) + 1;
            map.frame_counter = fid;
            let mut kf_set = if dyn_cfg.enabled && kf_scans.len() >= 2 {
                std::collections::HashSet::with_capacity(world_pts.len())
            } else {
                std::collections::HashSet::new()
            };
            for &p in world_pts {
                if !p.x.is_finite() || !p.y.is_finite() || !p.z.is_finite() {
                    continue;
                }
                let key = map.key_of(p.x, p.y, p.z);
                if dyn_cfg.enabled && kf_scans.len() >= 2 {
                    kf_set.insert(key);
                }
                match map.voxels.get_mut(&key) {
                    Some(meta) => {
                        if meta.last_hit_frame != fid {
                            meta.hits = meta.hits.saturating_add(1);
                            meta.last_hit_frame = fid;
                        }
                    }
                    None => {
                        let idx = map.points.len();
                        map.voxels.insert(
                            key,
                            VoxelMeta {
                                idx,
                                hits: 1,
                                misses: 0,
                                last_hit_frame: fid,
                                last_miss_frame: 0,
                            },
                        );
                        map.keys.push(key);
                        map.points.push(p);
                    }
                }
            }
            if dyn_cfg.enabled && kf_scans.len() >= 2 {
                per_kf_hits.push(kf_set);
            }
        }

        // Pass 2: ray-carving across all keyframes using single-origin ray scans + self-hit exclusion
        let mut cleaned = 0u64;
        if dyn_cfg.enabled && kf_scans.len() >= 2 {
            let base = (kf_scans.len() as u32) + 100;
            for (kf_idx, (origin, _world_pts, ray_pts)) in kf_scans.iter().enumerate() {
                if ray_pts.is_empty() {
                    continue;
                }
                let removed = map.carve_rays(
                    *origin,
                    ray_pts,
                    base + kf_idx as u32,
                    dyn_cfg,
                    Some(&per_kf_hits[kf_idx]),
                );
                cleaned += removed as u64;
            }
        }

        (map.points, cleaned)
    }

    pub fn z_bounds(&self) -> (f32, f32) {
        if self.points.is_empty() || !self.z_min.is_finite() || !self.z_max.is_finite() {
            return (-1.0, 3.0);
        }
        if (self.z_max - self.z_min).abs() < 0.05 {
            return (self.z_min - 0.5, self.z_min + 1.5);
        }
        (self.z_min, self.z_max)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dynamic_person_removed_while_static_wall_survives() {
        let mut map = DynamicVoxelMap::new(0.10);
        let cfg = DynamicFilterConfig {
            enabled: true,
            live_carving: true,
            min_clear_obs: 3,
            clear_ratio: 1.5,
            max_carve_range_m: 15.0,
            stop_margin_m: 0.30,
            rays_per_frame: 2000,
        };
        let ident = Isometry3::identity();
        let origin = [0.0f32, 0.0, 1.0];

        // Build a static back wall at x = 5.0m tall enough to lie behind the full person silhouette
        let mut wall = Vec::new();
        for iy in -25..=25 {
            for iz in -15..=35 {
                wall.push(PointType::new(5.0, iy as f32 * 0.1, iz as f32 * 0.1));
            }
        }

        // Frame 1: a person walks right in front of the sensor at x = 2.0m (y in -0.4..0.4, z in 0.2..1.8)
        let mut scan_with_person = wall.clone();
        for iy in -4..=4 {
            for iz in 2..=18 {
                scan_with_person.push(PointType::new(2.0, iy as f32 * 0.1, iz as f32 * 0.1));
            }
        }
        map.integrate_scan(&scan_with_person, &ident, origin, &cfg);
        let ghost_before = map.points.iter().filter(|p| (p.x - 2.0).abs() < 0.25).count();
        let wall_before = map.points.iter().filter(|p| (p.x - 5.0).abs() < 0.25).count();
        assert!(ghost_before > 100);
        assert!(wall_before > 2000);

        // Frames 2..8: person has walked away; sensor sees the static wall at x = 5.0m through empty space!
        for _ in 0..7 {
            map.integrate_scan(&wall, &ident, origin, &cfg);
        }

        let ghost_after = map.points.iter().filter(|p| (p.x - 2.0).abs() < 0.25).count();
        let wall_after = map.points.iter().filter(|p| (p.x - 5.0).abs() < 0.25).count();

        assert_eq!(
            ghost_after, 0,
            "Expected moving person ghost to be completely removed, got {ghost_after} / {ghost_before}"
        );
        assert_eq!(
            wall_after, wall_before,
            "Static wall should be 100% preserved, got {wall_after} / {wall_before}"
        );
        assert_eq!(map.total_cleaned(), ghost_before as u64);
    }
}
