//! Generative thermal-protection "Firewall" walls for Farsoon build platforms.
//!
//! When parts are placed close to the edges of the allowed build area on a
//! Farsoon machine, radiant heating elements along the chamber walls can cause
//! uneven thermal gradients. This module discretizes each of the four bed edges
//! into a 2D `(U, Z)` voxel grid (`10 × 10 mm` default), detects where visible parts
//! come within `edge_proximity_mm` of the allowed build area boundary, enforces
//! a minimum `50 × 50 mm` wall size per connected segment, excludes any active
//! [`NoBuildZone`](crate::model::NoBuildZone), and extrudes `1 mm` thick
//! watertight rectilinear polygon walls just outside the allowed build area
//! (inside the wall-margin zone).

use std::collections::VecDeque;
use std::sync::Arc;

use crate::model::{
    Aabb, BuildJob, GroupId, IDENTITY_TRANSFORM, InstanceId, PartId, TriMesh, transform_point,
};
use crate::voxel::{MeshBvh, tri_overlaps_aabb};
use crate::{NestCraftError, Result};

/// Which chamber wall edge a firewall segment protects.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FirewallWall {
    /// Left wall (`-X` edge of allowed build area).
    LeftNegX,
    /// Right wall (`+X` edge of allowed build area).
    RightPosX,
    /// Front wall (`-Y` edge of allowed build area).
    FrontNegY,
    /// Back wall (`+Y` edge of allowed build area).
    BackPosY,
}

impl FirewallWall {
    /// All four chamber walls in deterministic order.
    pub const ALL: [Self; 4] = [
        Self::LeftNegX,
        Self::RightPosX,
        Self::FrontNegY,
        Self::BackPosY,
    ];

    /// Human-readable label for UI display.
    pub fn display_name(self) -> &'static str {
        match self {
            Self::LeftNegX => "Left (-X)",
            Self::RightPosX => "Right (+X)",
            Self::FrontNegY => "Front (-Y)",
            Self::BackPosY => "Back (+Y)",
        }
    }

    /// Index in `0..4` for per-wall configuration arrays.
    pub fn index(self) -> usize {
        match self {
            Self::LeftNegX => 0,
            Self::RightPosX => 1,
            Self::FrontNegY => 2,
            Self::BackPosY => 3,
        }
    }
}

/// Configuration for generative firewall creation.
#[derive(Debug, Clone)]
pub struct FirewallConfig {
    /// Wall thickness in millimetres (default `1.0 mm`).
    pub thickness_mm: f32,
    /// Distance from the allowed build area edge within which parts trigger a firewall (default `20.0 mm`).
    pub edge_proximity_mm: f32,
    /// 2D voxel cell size along `(U, Z)` in millimetres (default `10.0 mm`).
    pub voxel_size_mm: f32,
    /// Minimum wall width along the edge in millimetres (default `50.0 mm`).
    pub min_width_mm: f32,
    /// Minimum wall height along Z in millimetres (default `50.0 mm`).
    pub min_height_mm: f32,
    /// Extra Z padding above and below nearby part geometry in millimetres (default `2.0 mm`).
    pub z_padding_mm: f32,
    /// Optional per-wall outward distance (mm) from the allowed build area edge toward the chamber wall
    /// (`[Left -X, Right +X, Front -Y, Back +Y]`). `None` places each wall at the chamber wall edge.
    pub wall_distances_mm: Option<[f32; 4]>,
    /// Project tree group name for committed firewall instances (default `"Firewall"`).
    pub group_name: String,
}

impl Default for FirewallConfig {
    fn default() -> Self {
        Self {
            thickness_mm: 1.0,
            edge_proximity_mm: 20.0,
            voxel_size_mm: 10.0,
            min_width_mm: 50.0,
            min_height_mm: 50.0,
            z_padding_mm: 2.0,
            wall_distances_mm: None,
            group_name: "Firewall".to_owned(),
        }
    }
}

/// Per-wall 2D `(U, Z)` voxel grid retained for interactive voxel-level preview editing.
#[derive(Debug, Clone)]
pub struct FirewallWallGrid {
    /// Which chamber edge this grid belongs to.
    pub wall: FirewallWall,
    /// Number of cells along the wall edge (`U`).
    pub nu: usize,
    /// Number of cells along vertical axis (`Z`).
    pub nz: usize,
    /// Lower coordinate along `U` (mm).
    pub u_min: f32,
    /// Cell width along `U` (mm).
    pub du: f32,
    /// Lower coordinate along `Z` (mm).
    pub z_min: f32,
    /// Cell height along `Z` (mm).
    pub dz: f32,
    /// Lower wall-thickness coordinate (mm).
    pub t0: f32,
    /// Upper wall-thickness coordinate (mm).
    pub t1: f32,
    /// `true` for `-X`/`+X` walls (thickness along X, edge along Y); `false` for `-Y`/`+Y` walls.
    pub axis_is_x: bool,
    /// Currently occupied voxels (`len == nu * nz`, indexed `iz * nu + iu`).
    pub occupied: Vec<bool>,
    /// Cells excluded by an active [`NoBuildZone`](crate::model::NoBuildZone) (`len == nu * nz`).
    pub blocked: Vec<bool>,
}

impl FirewallWallGrid {
    #[inline]
    fn idx(&self, iu: usize, iz: usize) -> Option<usize> {
        if iu < self.nu && iz < self.nz {
            Some(iz * self.nu + iu)
        } else {
            None
        }
    }

    /// Return `true` if cell `(iu, iz)` is currently occupied.
    pub fn is_occupied(&self, iu: usize, iz: usize) -> bool {
        self.idx(iu, iz)
            .and_then(|i| self.occupied.get(i).copied())
            .unwrap_or(false)
    }

    /// Return `true` if cell `(iu, iz)` is excluded by a `NoBuildZone`.
    pub fn is_blocked(&self, iu: usize, iz: usize) -> bool {
        self.idx(iu, iz)
            .and_then(|i| self.blocked.get(i).copied())
            .unwrap_or(false)
    }

    /// Set occupancy of cell `(iu, iz)`. Setting `true` on a `blocked` cell is refused.
    /// Returns `true` only when the cell's occupancy actually changed.
    pub fn set_occupied(&mut self, iu: usize, iz: usize, occ: bool) -> bool {
        let Some(i) = self.idx(iu, iz) else {
            return false;
        };
        if occ && self.blocked.get(i).copied().unwrap_or(false) {
            return false;
        }
        let Some(slot) = self.occupied.get_mut(i) else {
            return false;
        };
        if *slot == occ {
            return false;
        }
        *slot = occ;
        true
    }

    /// Total number of currently occupied voxel cells on this wall.
    pub fn occupied_count(&self) -> usize {
        self.occupied.iter().filter(|&&v| v).count()
    }

    /// Upper coordinate along `U` (mm).
    pub fn u_max(&self) -> f32 {
        self.u_min + self.nu as f32 * self.du
    }

    /// Upper coordinate along `Z` (mm).
    pub fn z_max(&self) -> f32 {
        self.z_min + self.nz as f32 * self.dz
    }

    /// Mid-plane coordinate along the wall's thickness axis (mm).
    pub fn plane_t(&self) -> f32 {
        0.5 * (self.t0 + self.t1)
    }

    /// Unit normal pointing inward toward the center of the build chamber.
    pub fn inward_normal(&self) -> [f32; 3] {
        match self.wall {
            FirewallWall::LeftNegX => [1.0, 0.0, 0.0],
            FirewallWall::RightPosX => [-1.0, 0.0, 0.0],
            FirewallWall::FrontNegY => [0.0, 1.0, 0.0],
            FirewallWall::BackPosY => [0.0, -1.0, 0.0],
        }
    }

    /// World-space bounding box of voxel `(iu, iz)`.
    pub fn cell_bounds(&self, iu: usize, iz: usize) -> Aabb {
        let u0 = self.u_min + iu as f32 * self.du;
        let u1 = u0 + self.du;
        let z0 = self.z_min + iz as f32 * self.dz;
        let z1 = z0 + self.dz;
        if self.axis_is_x {
            [[self.t0, u0, z0], [self.t1, u1, z1]]
        } else {
            [[u0, self.t0, z0], [u1, self.t1, z1]]
        }
    }

    /// World-space center point of voxel `(iu, iz)`.
    pub fn cell_center(&self, iu: usize, iz: usize) -> [f32; 3] {
        let [bmin, bmax] = self.cell_bounds(iu, iz);
        [
            0.5 * (bmin[0] + bmax[0]),
            0.5 * (bmin[1] + bmax[1]),
            0.5 * (bmin[2] + bmax[2]),
        ]
    }

    /// World-space corners (CCW in `(u, z)`) of voxel `(iu, iz)` on face `layer` (`0 = t0`, `1 = t1`).
    pub fn cell_face_corners(&self, iu: usize, iz: usize, layer: u8) -> [[f32; 3]; 4] {
        let t = if layer == 0 { self.t0 } else { self.t1 };
        let u0 = self.u_min + iu as f32 * self.du;
        let u1 = u0 + self.du;
        let z0 = self.z_min + iz as f32 * self.dz;
        let z1 = z0 + self.dz;
        if self.axis_is_x {
            [[t, u0, z0], [t, u1, z0], [t, u1, z1], [t, u0, z1]]
        } else {
            [[u0, t, z0], [u1, t, z0], [u1, t, z1], [u0, t, z1]]
        }
    }

    /// Convert a world-space point on this wall plane to `(iu, iz)` if within wall bounds.
    pub fn point_to_cell(&self, pt: [f32; 3]) -> Option<(usize, usize)> {
        let u = if self.axis_is_x { pt[1] } else { pt[0] };
        let z = pt[2];
        let u_max = self.u_max();
        let z_max = self.z_max();
        if self.nu == 0 || self.nz == 0 || u < self.u_min || u > u_max || z < self.z_min || z > z_max {
            return None;
        }
        let iu = (((u - self.u_min) / self.du).floor() as isize).clamp(0, self.nu as isize - 1) as usize;
        let iz = (((z - self.z_min) / self.dz).floor() as isize).clamp(0, self.nz as isize - 1) as usize;
        Some((iu, iz))
    }
}

/// A single generated firewall wall candidate for live 3D preview and optional deletion.
#[derive(Debug, Clone)]
pub struct FirewallCandidate {
    /// Unique preview identifier (used for click-to-delete).
    pub id: usize,
    /// Which chamber edge this wall sits on.
    pub wall: FirewallWall,
    /// Part name when committed (`"firewall"`).
    pub name: String,
    /// Generated 1 mm thick watertight triangle mesh in world coordinates.
    pub mesh: Arc<TriMesh>,
    /// World-space bounding box of this firewall segment.
    pub bounds: Aabb,
    /// Wall face area (`width × height`) in `mm²` (from occupied voxel cells).
    pub area_mm2: f64,
    /// Occupied `(iu, iz)` voxel coordinates belonging to this connected segment.
    pub cells: Vec<(usize, usize)>,
}

/// Result of generating firewall preview candidates for a build job.
#[derive(Debug, Clone, Default)]
pub struct FirewallPreview {
    /// Generated firewall wall candidates across all four chamber edges.
    pub candidates: Vec<FirewallCandidate>,
    /// Retained per-wall voxel grids (indexed by [`FirewallWall::index`]) for brush editing.
    pub wall_grids: [Option<FirewallWallGrid>; 4],
}

/// Result of committing surviving firewall candidates into a [`BuildJob`].
#[derive(Debug, Clone)]
pub struct FirewallApplyResult {
    /// Created project-tree group ID.
    pub group_id: GroupId,
    /// Created prototype IDs.
    pub part_ids: Vec<PartId>,
    /// Created instance IDs.
    pub instance_ids: Vec<InstanceId>,
}

/// Generate live preview firewall candidates for `job` using `cfg`.
pub fn generate_firewall_preview(job: &BuildJob, cfg: &FirewallConfig) -> Result<FirewallPreview> {
    if !job.machine.is_farsoon() {
        return Err(NestCraftError::InvalidInput(
            "Firewall generation is only available on Farsoon build platforms".to_owned(),
        ));
    }

    let thickness = cfg.thickness_mm.clamp(0.4, 10.0);
    let proximity = cfg.edge_proximity_mm.clamp(1.0, 200.0);
    let voxel = cfg.voxel_size_mm.clamp(2.0, 50.0);
    let min_width = cfg.min_width_mm.max(voxel);
    let min_height = cfg.min_height_mm.max(voxel);
    let z_pad = cfg.z_padding_mm.max(0.0);

    let ([bed_min_x, bed_min_y], [bed_max_x, bed_max_y]) = job.bed_xy_bounds();
    let margin = job.wall_margin_mm.max(0.0);
    let allowed_min_x = (bed_min_x + margin).min(bed_max_x);
    let allowed_max_x = (bed_max_x - margin).max(bed_min_x);
    let allowed_min_y = (bed_min_y + margin).min(bed_max_y);
    let allowed_max_y = (bed_max_y - margin).max(bed_min_y);

    let bed_min_z = job.min_z_mm.max(0.0);
    let bed_max_z = job.machine.size_mm()[2].max(bed_min_z + 1.0);

    // Collect visible instances overlapping the machine envelope.
    let mut visible_parts = Vec::new();
    for inst in &job.instances {
        if !job.is_instance_visible(inst) {
            continue;
        }
        let Some(proto) = job.part(inst.part_id) else {
            continue;
        };
        let wb = inst.mesh_world_bounds(&proto.mesh);
        if !job.bounds_overlap_machine(wb) {
            continue;
        }
        visible_parts.push((inst, proto, wb));
    }

    // Precompute active NoBuildZone world triangles and local BVH for exclusion.
    let nbz_data = job.no_build_zone.as_ref().filter(|z| z.enabled).map(|zone| {
        let tf = zone.transform();
        let pad = zone.clearance_mm.max(0.0);
        let zb = zone.world_bounds();
        let zb_pad = [
            [zb[0][0] - pad, zb[0][1] - pad, zb[0][2] - pad],
            [zb[1][0] + pad, zb[1][1] + pad, zb[1][2] + pad],
        ];
        let world_tris: Vec<[f32; 3]> = zone
            .mesh
            .indices
            .iter()
            .flat_map(|&[ia, ib, ic]| {
                [
                    transform_point(&tf, zone.mesh.positions[ia as usize]),
                    transform_point(&tf, zone.mesh.positions[ib as usize]),
                    transform_point(&tf, zone.mesh.positions[ic as usize]),
                ]
            })
            .collect();
        let bvh = MeshBvh::build(&zone.mesh);
        (zone, tf, pad, zb_pad, world_tris, bvh)
    });

    let mut candidates = Vec::new();
    let mut wall_grids: [Option<FirewallWallGrid>; 4] = [None, None, None, None];
    let mut next_id = 1usize;

    let max_out_dist = (margin - thickness).max(0.0);

    for wall in FirewallWall::ALL {
        let dist = cfg
            .wall_distances_mm
            .map_or(max_out_dist, |d| d[wall.index()].clamp(0.0, max_out_dist));
        let (u_min, u_max, t0, t1, axis_is_x) = match wall {
            FirewallWall::LeftNegX => {
                let t1 = (allowed_min_x - dist).max(bed_min_x + thickness).min(bed_max_x);
                let t0 = (t1 - thickness).max(bed_min_x);
                (allowed_min_y, allowed_max_y, t0, t1, true)
            }
            FirewallWall::RightPosX => {
                let t0 = (allowed_max_x + dist).min(bed_max_x - thickness).max(bed_min_x);
                let t1 = (t0 + thickness).min(bed_max_x);
                (allowed_min_y, allowed_max_y, t0, t1, true)
            }
            FirewallWall::FrontNegY => {
                let t1 = (allowed_min_y - dist).max(bed_min_y + thickness).min(bed_max_y);
                let t0 = (t1 - thickness).max(bed_min_y);
                (allowed_min_x, allowed_max_x, t0, t1, false)
            }
            FirewallWall::BackPosY => {
                let t0 = (allowed_max_y + dist).min(bed_max_y - thickness).max(bed_min_y);
                let t1 = (t0 + thickness).min(bed_max_y);
                (allowed_min_x, allowed_max_x, t0, t1, false)
            }
        };

        if (t1 - t0) < 0.1 || (u_max - u_min) < 1.0 {
            continue;
        }

        let u_span = u_max - u_min;
        let z_span = bed_max_z - bed_min_z;
        let nu = ((u_span / voxel).ceil() as usize).clamp(1, 256);
        let nz = ((z_span / voxel).ceil() as usize).clamp(1, 256);
        let du = u_span / nu as f32;
        let dz = z_span / nz as f32;

        let mut grid = vec![false; nu * nz];
        let mut blocked = vec![false; nu * nz];

        if let Some((zone, z_tf, pad, zb_pad, world_tris, bvh)) = &nbz_data {
            for iz in 0..nz {
                let z0 = bed_min_z + iz as f32 * dz;
                let z1 = z0 + dz;
                for iu in 0..nu {
                    let u0 = u_min + iu as f32 * du;
                    let u1 = u0 + du;
                    let (cmin, cmax) = if axis_is_x {
                        ([t0 - pad, u0 - pad, z0 - pad], [t1 + pad, u1 + pad, z1 + pad])
                    } else {
                        ([u0 - pad, t0 - pad, z0 - pad], [u1 + pad, t1 + pad, z1 + pad])
                    };
                    if cmax[0] < zb_pad[0][0]
                        || cmin[0] > zb_pad[1][0]
                        || cmax[1] < zb_pad[0][1]
                        || cmin[1] > zb_pad[1][1]
                        || cmax[2] < zb_pad[0][2]
                        || cmin[2] > zb_pad[1][2]
                    {
                        continue;
                    }
                    let center = [
                        0.5 * (cmin[0] + cmax[0]),
                        0.5 * (cmin[1] + cmax[1]),
                        0.5 * (cmin[2] + cmax[2]),
                    ];
                    let half = [
                        0.5 * (cmax[0] - cmin[0]),
                        0.5 * (cmax[1] - cmin[1]),
                        0.5 * (cmax[2] - cmin[2]),
                    ];
                    let local_center = crate::model::inv_rigid_point(z_tf, center);
                    let mut hit = bvh.point_inside_3ray(&zone.mesh, local_center);
                    if !hit {
                        for tri in world_tris.as_chunks::<3>().0 {
                            if tri_overlaps_aabb(tri[0], tri[1], tri[2], center, half) {
                                hit = true;
                                break;
                            }
                        }
                    }
                    if hit {
                        blocked[iz * nu + iu] = true;
                    }
                }
            }
        }

        for &(inst, proto, wb) in &visible_parts {
            // Quick AABB proximity reject measured from this wall's inner face.
            let near_wall = match wall {
                FirewallWall::LeftNegX => wb[0][0] <= t1 + proximity,
                FirewallWall::RightPosX => wb[1][0] >= t0 - proximity,
                FirewallWall::FrontNegY => wb[0][1] <= t1 + proximity,
                FirewallWall::BackPosY => wb[1][1] >= t0 - proximity,
            };
            if !near_wall {
                continue;
            }

            let verts = &proto.mesh.positions;
            let tf = &inst.transform;
            for tri in &proto.mesh.indices {
                let a = transform_point(tf, verts[tri[0] as usize]);
                let b = transform_point(tf, verts[tri[1] as usize]);
                let c = transform_point(tf, verts[tri[2] as usize]);

                let tri_min_x = a[0].min(b[0]).min(c[0]);
                let tri_max_x = a[0].max(b[0]).max(c[0]);
                let tri_min_y = a[1].min(b[1]).min(c[1]);
                let tri_max_y = a[1].max(b[1]).max(c[1]);
                let tri_min_z = a[2].min(b[2]).min(c[2]);
                let tri_max_z = a[2].max(b[2]).max(c[2]);

                let tri_near = match wall {
                    FirewallWall::LeftNegX => tri_min_x <= t1 + proximity,
                    FirewallWall::RightPosX => tri_max_x >= t0 - proximity,
                    FirewallWall::FrontNegY => tri_min_y <= t1 + proximity,
                    FirewallWall::BackPosY => tri_max_y >= t0 - proximity,
                };
                if !tri_near {
                    continue;
                }

                let (tri_u0, tri_u1) = if axis_is_x {
                    (tri_min_y, tri_max_y)
                } else {
                    (tri_min_x, tri_max_x)
                };
                let (tri_z0, tri_z1) = (tri_min_z - z_pad, tri_max_z + z_pad);

                if tri_u1 < u_min || tri_u0 > u_max || tri_z1 < bed_min_z || tri_z0 > bed_max_z {
                    continue;
                }

                let iu0 = (((tri_u0 - u_min) / du).floor() as isize).clamp(0, nu as isize - 1) as usize;
                let iu1 = (((tri_u1 - u_min) / du).floor() as isize).clamp(0, nu as isize - 1) as usize;
                let iz0 = (((tri_z0 - bed_min_z) / dz).floor() as isize).clamp(0, nz as isize - 1) as usize;
                let iz1 = (((tri_z1 - bed_min_z) / dz).floor() as isize).clamp(0, nz as isize - 1) as usize;

                for iz in iz0..=iz1 {
                    for iu in iu0..=iu1 {
                        if !blocked[iz * nu + iu] {
                            grid[iz * nu + iu] = true;
                        }
                    }
                }
            }
        }

        let mut occupied = vec![false; nu * nz];

        if grid.iter().any(|&v| v) {
            // Enforce minimum width (along U) and minimum height (along Z) per connected component.
            let min_cells_u = ((min_width / du).ceil() as usize).clamp(1, nu);
            let min_cells_z = ((min_height / dz).ceil() as usize).clamp(1, nz);

            let components = connected_components(&grid, nu, nz);
            for comp in components {
                let (mut iu0, mut iu1, mut iz0, mut iz1) = (nu, 0usize, nz, 0usize);
                for &(iu, iz) in &comp {
                    occupied[iz * nu + iu] = true;
                    iu0 = iu0.min(iu);
                    iu1 = iu1.max(iu);
                    iz0 = iz0.min(iz);
                    iz1 = iz1.max(iz);
                }

                (iu0, iu1) = expand_cell_range(iu0, iu1, min_cells_u, nu);
                (iz0, iz1) = expand_cell_range(iz0, iz1, min_cells_z, nz);

                // Fill any new cells needed to guarantee the bounding rectangle reaches min_width × min_height
                // while preserving the stepped silhouette where parts are taller/wider and respecting NoBuildZone.
                for iz in iz0..=iz1 {
                    for iu in iu0..=iu1 {
                        if !blocked[iz * nu + iu] {
                            occupied[iz * nu + iu] = true;
                        }
                    }
                }
            }
        }

        let wall_grid = FirewallWallGrid {
            wall,
            nu,
            nz,
            u_min,
            du,
            z_min: bed_min_z,
            dz,
            t0,
            t1,
            axis_is_x,
            occupied,
            blocked,
        };
        let wall_cands = rebuild_wall_candidates(&wall_grid, &mut next_id)?;
        candidates.extend(wall_cands);
        wall_grids[wall.index()] = Some(wall_grid);
    }

    Ok(FirewallPreview {
        candidates,
        wall_grids,
    })
}

/// Rebuild watertight connected-component [`FirewallCandidate`]s from `grid`
/// without re-expanding segments to the minimum wall size.
pub fn rebuild_wall_candidates(
    grid: &FirewallWallGrid,
    next_id: &mut usize,
) -> Result<Vec<FirewallCandidate>> {
    let mut out = Vec::new();
    if grid.nu == 0 || grid.nz == 0 || !grid.occupied.iter().any(|&v| v) {
        return Ok(out);
    }
    let merged_components = connected_components(&grid.occupied, grid.nu, grid.nz);
    for comp in merged_components {
        let mut local_grid = vec![false; grid.nu * grid.nz];
        for &(iu, iz) in &comp {
            local_grid[iz * grid.nu + iu] = true;
        }
        let mesh = build_wall_mesh_from_grid(
            &local_grid,
            grid.nu,
            grid.nz,
            grid.u_min,
            grid.du,
            grid.z_min,
            grid.dz,
            grid.t0,
            grid.t1,
            grid.axis_is_x,
        )?;
        let bounds = mesh.bounds;
        let area_mm2 = comp.len() as f64 * f64::from(grid.du) * f64::from(grid.dz);
        out.push(FirewallCandidate {
            id: *next_id,
            wall: grid.wall,
            name: "firewall".to_owned(),
            mesh: Arc::new(mesh),
            bounds,
            area_mm2,
            cells: comp,
        });
        *next_id += 1;
    }
    Ok(out)
}

/// Commit surviving firewall `candidates` into `job`, named `"firewall"` and grouped under `group_name`.
pub fn apply_firewall_candidates(
    job: &mut BuildJob,
    candidates: &[FirewallCandidate],
    group_name: &str,
) -> Result<FirewallApplyResult> {
    if candidates.is_empty() {
        return Err(NestCraftError::InvalidInput(
            "No firewall segments remain to add".to_owned(),
        ));
    }

    let trimmed = group_name.trim();
    let final_group_name = if trimmed.is_empty() {
        "Firewall".to_owned()
    } else {
        trimmed.to_owned()
    };
    let group_id = job.create_group(final_group_name);

    let mut part_ids = Vec::with_capacity(candidates.len());
    let mut instance_ids = Vec::with_capacity(candidates.len());

    for cand in candidates {
        let part_name = if cand.name.trim().is_empty() {
            "firewall"
        } else {
            cand.name.trim()
        };
        let pid = job.add_part(part_name, cand.mesh.clone());
        let iid = job.add_instance(pid, IDENTITY_TRANSFORM)?;
        job.set_instance_group(iid, Some(group_id));
        job.set_instance_transparent(iid, true);
        part_ids.push(pid);
        instance_ids.push(iid);
    }

    Ok(FirewallApplyResult {
        group_id,
        part_ids,
        instance_ids,
    })
}

fn connected_components(grid: &[bool], nu: usize, nz: usize) -> Vec<Vec<(usize, usize)>> {
    let mut visited = vec![false; nu * nz];
    let mut components = Vec::new();
    let mut queue = VecDeque::new();

    for iz in 0..nz {
        for iu in 0..nu {
            let idx = iz * nu + iu;
            if !grid[idx] || visited[idx] {
                continue;
            }
            visited[idx] = true;
            queue.push_back((iu, iz));
            let mut comp = Vec::new();

            while let Some((cu, cz)) = queue.pop_front() {
                comp.push((cu, cz));
                let neighbors = [
                    cu.checked_sub(1).map(|u| (u, cz)),
                    (cu + 1 < nu).then_some((cu + 1, cz)),
                    cz.checked_sub(1).map(|z| (cu, z)),
                    (cz + 1 < nz).then_some((cu, cz + 1)),
                ];
                for n in neighbors.into_iter().flatten() {
                    let nidx = n.1 * nu + n.0;
                    if grid[nidx] && !visited[nidx] {
                        visited[nidx] = true;
                        queue.push_back(n);
                    }
                }
            }
            components.push(comp);
        }
    }

    components
}

/// Build a watertight wall mesh from an occupied `(U, Z)` cell grid.
///
/// Front/back faces are greedily merged into maximal rectangles (clean single planar walls),
/// while every vertex lives on the shared lattice so neighbouring faces share exact vertices
/// (no T-junction gaps, no per-quad duplicate vertices).
#[allow(clippy::too_many_arguments)]
fn build_wall_mesh_from_grid(
    grid: &[bool],
    nu: usize,
    nz: usize,
    u_min: f32,
    du: f32,
    z_min: f32,
    dz: f32,
    t0: f32,
    t1: f32,
    axis_is_x: bool,
) -> Result<TriMesh> {
    use std::collections::HashMap;

    let mut positions: Vec<[f32; 3]> = Vec::new();
    let mut indices: Vec<[u32; 3]> = Vec::new();
    let mut lattice: HashMap<(usize, usize, u8), u32> = HashMap::new();

    let pt = |t: f32, u: f32, z: f32| -> [f32; 3] {
        if axis_is_x { [t, u, z] } else { [u, t, z] }
    };
    let n_t = |layer: u8| -> [f32; 3] {
        let s = if layer == 0 { -1.0 } else { 1.0 };
        if axis_is_x { [s, 0.0, 0.0] } else { [0.0, s, 0.0] }
    };
    let n_u_neg = if axis_is_x { [0.0, -1.0, 0.0] } else { [-1.0, 0.0, 0.0] };
    let n_u_pos = if axis_is_x { [0.0, 1.0, 0.0] } else { [1.0, 0.0, 0.0] };

    let mut vert = |positions: &mut Vec<[f32; 3]>, iu: usize, iz: usize, layer: u8| -> u32 {
        *lattice.entry((iu, iz, layer)).or_insert_with(|| {
            let t = if layer == 0 { t0 } else { t1 };
            positions.push(pt(t, u_min + iu as f32 * du, z_min + iz as f32 * dz));
            (positions.len() - 1) as u32
        })
    };

    fn push_tri(positions: &[[f32; 3]], indices: &mut Vec<[u32; 3]>, a: u32, b: u32, c: u32, n: [f32; 3]) {
        let (pa, pb, pc) = (positions[a as usize], positions[b as usize], positions[c as usize]);
        let e1 = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
        let e2 = [pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]];
        let cx = e1[1] * e2[2] - e1[2] * e2[1];
        let cy = e1[2] * e2[0] - e1[0] * e2[2];
        let cz = e1[0] * e2[1] - e1[1] * e2[0];
        if cx * n[0] + cy * n[1] + cz * n[2] >= 0.0 {
            indices.push([a, b, c]);
        } else {
            indices.push([a, c, b]);
        }
    }

    let occ = |iu: usize, iz: usize| grid[iz * nu + iu];

    // Greedy rectangle merge for the two large planar faces.
    let mut used = vec![false; nu * nz];
    for iz in 0..nz {
        for iu in 0..nu {
            if !occ(iu, iz) || used[iz * nu + iu] {
                continue;
            }
            let mut w = 1;
            while iu + w < nu && occ(iu + w, iz) && !used[iz * nu + iu + w] {
                w += 1;
            }
            let mut h = 1;
            'grow: while iz + h < nz {
                for k in 0..w {
                    if !occ(iu + k, iz + h) || used[(iz + h) * nu + iu + k] {
                        break 'grow;
                    }
                }
                h += 1;
            }
            for jz in iz..iz + h {
                for ju in iu..iu + w {
                    used[jz * nu + ju] = true;
                }
            }
            // Perimeter lattice points (CCW in (u, z)), including every intermediate lattice
            // point so edges match the neighbouring faces exactly.
            let mut ring: Vec<(usize, usize)> = Vec::with_capacity(2 * (w + h));
            ring.extend((iu..iu + w).map(|u| (u, iz)));
            ring.extend((iz..iz + h).map(|z| (iu + w, z)));
            ring.extend((iu + 1..=iu + w).rev().map(|u| (u, iz + h)));
            ring.extend((iz + 1..=iz + h).rev().map(|z| (iu, z)));
            for layer in 0..2u8 {
                let centre_idx = {
                    let t = if layer == 0 { t0 } else { t1 };
                    let uc = u_min + (iu as f32 + w as f32 * 0.5) * du;
                    let zc = z_min + (iz as f32 + h as f32 * 0.5) * dz;
                    positions.push(pt(t, uc, zc));
                    (positions.len() - 1) as u32
                };
                for k in 0..ring.len() {
                    let (au, az) = ring[k];
                    let (bu, bz) = ring[(k + 1) % ring.len()];
                    let a = vert(&mut positions, au, az, layer);
                    let b = vert(&mut positions, bu, bz, layer);
                    push_tri(&positions, &mut indices, centre_idx, a, b, n_t(layer));
                }
            }
        }
    }

    // Exposed perimeter faces (unit quads on shared lattice vertices).
    for iz in 0..nz {
        for iu in 0..nu {
            if !occ(iu, iz) {
                continue;
            }
            let mut quad = |positions: &mut Vec<[f32; 3]>, c: [(usize, usize, u8); 4], n: [f32; 3]| {
                let v: Vec<u32> = c.iter().map(|&(u, z, l)| vert(positions, u, z, l)).collect();
                push_tri(positions, &mut indices, v[0], v[1], v[2], n);
                push_tri(positions, &mut indices, v[0], v[2], v[3], n);
            };
            if iu == 0 || !occ(iu - 1, iz) {
                quad(&mut positions, [(iu, iz, 0), (iu, iz, 1), (iu, iz + 1, 1), (iu, iz + 1, 0)], n_u_neg);
            }
            if iu + 1 == nu || !occ(iu + 1, iz) {
                quad(
                    &mut positions,
                    [(iu + 1, iz, 0), (iu + 1, iz, 1), (iu + 1, iz + 1, 1), (iu + 1, iz + 1, 0)],
                    n_u_pos,
                );
            }
            if iz == 0 || !occ(iu, iz - 1) {
                quad(&mut positions, [(iu, iz, 0), (iu, iz, 1), (iu + 1, iz, 1), (iu + 1, iz, 0)], [0.0, 0.0, -1.0]);
            }
            if iz + 1 == nz || !occ(iu, iz + 1) {
                quad(
                    &mut positions,
                    [(iu, iz + 1, 0), (iu, iz + 1, 1), (iu + 1, iz + 1, 1), (iu + 1, iz + 1, 0)],
                    [0.0, 0.0, 1.0],
                );
            }
        }
    }

    TriMesh::from_indexed(positions, indices)
}
fn expand_cell_range(lo: usize, hi: usize, min_cells: usize, max_cells: usize) -> (usize, usize) {
    let cur = hi - lo + 1;
    if cur >= min_cells {
        return (lo, hi);
    }
    let need = min_cells - cur;
    let add_lo = need / 2;
    let add_hi = need - add_lo;
    let new_lo = lo.saturating_sub(add_lo);
    let leftover_lo = add_lo - (lo - new_lo);
    let new_hi = (hi + add_hi + leftover_lo).min(max_cells - 1);
    let leftover_hi = (hi + add_hi + leftover_lo).saturating_sub(max_cells - 1);
    (new_lo.saturating_sub(leftover_hi), new_hi)
}

#[cfg(test)]
#[path = "tests/firewall.rs"]
mod tests;

