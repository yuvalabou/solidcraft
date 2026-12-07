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
}

/// Result of generating firewall preview candidates for a build job.
#[derive(Debug, Clone, Default)]
pub struct FirewallPreview {
    /// Generated firewall wall candidates across all four chamber edges.
    pub candidates: Vec<FirewallCandidate>,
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

    if visible_parts.is_empty() {
        return Ok(FirewallPreview::default());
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
                    let local_center = inverse_transform_point(z_tf, center);
                    let mut hit = bvh.point_inside_3ray(&zone.mesh, local_center);
                    if !hit {
                        for tri in world_tris.chunks_exact(3) {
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

        if !grid.iter().any(|&v| v) {
            continue;
        }

        // Enforce minimum width (along U) and minimum height (along Z) per connected component.
        let min_cells_u = ((min_width / du).ceil() as usize).clamp(1, nu);
        let min_cells_z = ((min_height / dz).ceil() as usize).clamp(1, nz);

        let components = connected_components(&grid, nu, nz);
        let mut expanded_grid = vec![false; nu * nz];
        for comp in components {
            let (mut iu0, mut iu1, mut iz0, mut iz1) = (nu, 0usize, nz, 0usize);
            for &(iu, iz) in &comp {
                expanded_grid[iz * nu + iu] = true;
                iu0 = iu0.min(iu);
                iu1 = iu1.max(iu);
                iz0 = iz0.min(iz);
                iz1 = iz1.max(iz);
            }

            // Expand U range symmetrically to meet min_cells_u.
            let cur_u = iu1 - iu0 + 1;
            if cur_u < min_cells_u {
                let need = min_cells_u - cur_u;
                let add_left = need / 2;
                let add_right = need - add_left;
                let new_u0 = iu0.saturating_sub(add_left);
                let leftover_left = add_left - (iu0 - new_u0);
                let new_u1 = (iu1 + add_right + leftover_left).min(nu - 1);
                let leftover_right = (iu1 + add_right + leftover_left).saturating_sub(nu - 1);
                let final_u0 = new_u0.saturating_sub(leftover_right);
                iu0 = final_u0;
                iu1 = new_u1;
            }

            // Expand Z range (preferring downward toward floor first, then upward) to meet min_cells_z.
            let cur_z = iz1 - iz0 + 1;
            if cur_z < min_cells_z {
                let need = min_cells_z - cur_z;
                let add_down = need / 2;
                let add_up = need - add_down;
                let new_z0 = iz0.saturating_sub(add_down);
                let leftover_down = add_down - (iz0 - new_z0);
                let new_z1 = (iz1 + add_up + leftover_down).min(nz - 1);
                let leftover_up = (iz1 + add_up + leftover_down).saturating_sub(nz - 1);
                let final_z0 = new_z0.saturating_sub(leftover_up);
                iz0 = final_z0;
                iz1 = new_z1;
            }

            // Fill any new cells needed to guarantee the bounding rectangle reaches min_width × min_height
            // while preserving the stepped silhouette where parts are taller/wider and respecting NoBuildZone.
            for iz in iz0..=iz1 {
                for iu in iu0..=iu1 {
                    if !blocked[iz * nu + iu] {
                        expanded_grid[iz * nu + iu] = true;
                    }
                }
            }
        }

        // Re-extract connected components after expansion so touching walls merge cleanly.
        let merged_components = connected_components(&expanded_grid, nu, nz);
        for comp in merged_components {
            let mut local_grid = vec![false; nu * nz];
            for &(iu, iz) in &comp {
                local_grid[iz * nu + iu] = true;
            }
            let mesh = build_wall_mesh_from_grid(
                &local_grid,
                nu,
                nz,
                u_min,
                du,
                bed_min_z,
                dz,
                t0,
                t1,
                axis_is_x,
            )?;
            let bounds = mesh.bounds;
            let area_mm2 = comp.len() as f64 * f64::from(du) * f64::from(dz);
            candidates.push(FirewallCandidate {
                id: next_id,
                wall,
                name: "firewall".to_owned(),
                mesh: Arc::new(mesh),
                bounds,
                area_mm2,
            });
            next_id += 1;
        }
    }

    Ok(FirewallPreview { candidates })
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
    let mut positions = Vec::new();
    let mut indices = Vec::new();

    let pt = |t: f32, u: f32, z: f32| -> [f32; 3] {
        if axis_is_x { [t, u, z] } else { [u, t, z] }
    };
    let n_t_neg = if axis_is_x { [-1.0, 0.0, 0.0] } else { [0.0, -1.0, 0.0] };
    let n_t_pos = if axis_is_x { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
    let n_u_neg = if axis_is_x { [0.0, -1.0, 0.0] } else { [-1.0, 0.0, 0.0] };
    let n_u_pos = if axis_is_x { [0.0, 1.0, 0.0] } else { [1.0, 0.0, 0.0] };
    let n_z_neg = [0.0, 0.0, -1.0];
    let n_z_pos = [0.0, 0.0, 1.0];

    for iz in 0..nz {
        let z0 = z_min + iz as f32 * dz;
        let z1 = z0 + dz;
        for iu in 0..nu {
            if !grid[iz * nu + iu] {
                continue;
            }
            let u0 = u_min + iu as f32 * du;
            let u1 = u0 + du;

            // Front (-T) and Back (+T) wall faces.
            push_oriented_quad(&mut positions, &mut indices, pt(t0, u0, z0), pt(t0, u1, z0), pt(t0, u1, z1), pt(t0, u0, z1), n_t_neg);
            push_oriented_quad(&mut positions, &mut indices, pt(t1, u0, z0), pt(t1, u1, z0), pt(t1, u1, z1), pt(t1, u0, z1), n_t_pos);

            // Exposed perimeter faces along -U, +U, -Z, +Z.
            if iu == 0 || !grid[iz * nu + (iu - 1)] {
                push_oriented_quad(&mut positions, &mut indices, pt(t0, u0, z0), pt(t1, u0, z0), pt(t1, u0, z1), pt(t0, u0, z1), n_u_neg);
            }
            if iu + 1 == nu || !grid[iz * nu + (iu + 1)] {
                push_oriented_quad(&mut positions, &mut indices, pt(t0, u1, z0), pt(t1, u1, z0), pt(t1, u1, z1), pt(t0, u1, z1), n_u_pos);
            }
            if iz == 0 || !grid[(iz - 1) * nu + iu] {
                push_oriented_quad(&mut positions, &mut indices, pt(t0, u0, z0), pt(t1, u0, z0), pt(t1, u1, z0), pt(t0, u1, z0), n_z_neg);
            }
            if iz + 1 == nz || !grid[(iz + 1) * nu + iu] {
                push_oriented_quad(&mut positions, &mut indices, pt(t0, u0, z1), pt(t1, u0, z1), pt(t1, u1, z1), pt(t0, u1, z1), n_z_pos);
            }
        }
    }

    TriMesh::from_indexed(positions, indices)
}

fn push_oriented_quad(
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
    p00: [f32; 3],
    p10: [f32; 3],
    p11: [f32; 3],
    p01: [f32; 3],
    expected_normal: [f32; 3],
) {
    let base = positions.len() as u32;
    positions.extend_from_slice(&[p00, p10, p11, p01]);
    let e1 = [p10[0] - p00[0], p10[1] - p00[1], p10[2] - p00[2]];
    let e2 = [p01[0] - p00[0], p01[1] - p00[1], p01[2] - p00[2]];
    let cx = e1[1] * e2[2] - e1[2] * e2[1];
    let cy = e1[2] * e2[0] - e1[0] * e2[2];
    let cz = e1[0] * e2[1] - e1[1] * e2[0];
    let dot = cx * expected_normal[0] + cy * expected_normal[1] + cz * expected_normal[2];
    if dot >= 0.0 {
        indices.push([base, base + 1, base + 2]);
        indices.push([base, base + 2, base + 3]);
    } else {
        indices.push([base, base + 2, base + 1]);
        indices.push([base, base + 3, base + 2]);
    }
}

fn inverse_transform_point(tf: &crate::model::Transform3x4, p: [f32; 3]) -> [f32; 3] {
    let dx = p[0] - tf[0][3];
    let dy = p[1] - tf[1][3];
    let dz = p[2] - tf[2][3];
    [
        tf[0][0] * dx + tf[1][0] * dy + tf[2][0] * dz,
        tf[0][1] * dx + tf[1][1] * dy + tf[2][1] * dz,
        tf[0][2] * dx + tf[1][2] * dy + tf[2][2] * dz,
    ]
}

#[cfg(test)]
#[path = "tests/firewall.rs"]
mod tests;

