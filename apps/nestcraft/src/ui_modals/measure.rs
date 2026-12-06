//! Measure Studio: isolated single/multi-part inspection viewport with Point-to-Point,
//! Edge-to-Edge, Circular/Diameter (1-click auto-detect + 3-point fallback), 1-click
//! Wall Thickness probe, Face-to-Face distance & dihedral angle, and Full-Part SLS
//! Wall Thickness Heatmap.

use std::collections::HashMap;

use crate::app::NestCraftApp;
use crate::viewport;
use nestcraft_core::measure::{
    CircularMeasurement, CircularMethod, EdgeToEdgeMeasurement, FaceToFaceMeasurement,
    FeatureEdgeIndex, PointToPointMeasurement, SnapCandidate, ThicknessProbeMeasurement,
    WallThicknessConfig, WallThicknessReport, analyze_wall_thickness, circle_from_three_points,
    collect_coplanar_face, detect_circular_feature, measure_edge_to_edge, measure_face_to_face,
    measure_point_to_point, probe_wall_thickness,
};
use nestcraft_core::model::{InstanceId, PartId};
use nestcraft_core::voxel::MeshBvh;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Surface};
use solidcraft_ui_kit::{
    Button, Segments, StatusTone, button, row, segmented, status_line,
};
use solidcraft_viewport::Camera;

/// Active interactive tool inside Measure Studio.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum MeasureToolMode {
    #[default]
    PointToPoint,
    EdgeToEdge,
    CircularAuto,
    Circular3Pt,
    WallThickness,
    FaceToFace,
    ThicknessHeatmap,
}

impl MeasureToolMode {
    pub(crate) const fn label(self) -> &'static str {
        match self {
            Self::PointToPoint => "Point to Point",
            Self::EdgeToEdge => "Edge to Edge",
            Self::CircularAuto => "Circular (Auto)",
            Self::Circular3Pt => "Circular (3-Pt)",
            Self::WallThickness => "Wall Thickness",
            Self::FaceToFace => "Face to Face",
            Self::ThicknessHeatmap => "Wall Heatmap",
        }
    }

    pub(crate) const fn short_hint(self, pending_count: usize) -> &'static str {
        match (self, pending_count) {
            (Self::PointToPoint, 0) => "Click 1st point (snaps to vertices, edges, centers).",
            (Self::PointToPoint, _) => "Click 2nd point to finish distance measurement.",
            (Self::EdgeToEdge, 0) => "Click 1st sharp feature edge.",
            (Self::EdgeToEdge, _) => "Click 2nd sharp feature edge to measure distance & angle.",
            (Self::CircularAuto, _) => "Click any sharp edge on a circular hole, boss, or arc.",
            (Self::Circular3Pt, 0) => "Click 1st point on the circle perimeter.",
            (Self::Circular3Pt, 1) => "Click 2nd point on the circle perimeter.",
            (Self::Circular3Pt, _) => "Click 3rd point to fit circle & diameter.",
            (Self::WallThickness, _) => "Click any surface point to probe thickness to opposite wall.",
            (Self::FaceToFace, 0) => "Click 1st planar face.",
            (Self::FaceToFace, _) => "Click 2nd planar face to measure distance & dihedral angle.",
            (Self::ThicknessHeatmap, _) => "Adjust SLS Min Wall and inspect thin regions (or click to probe).",
        }
    }
}

/// Interactive snap filter toggles.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct SnapSettings {
    pub(crate) vertex: bool,
    pub(crate) midpoint: bool,
    pub(crate) edge: bool,
    pub(crate) face_center: bool,
}

impl Default for SnapSettings {
    fn default() -> Self {
        Self {
            vertex: true,
            midpoint: true,
            edge: true,
            face_center: true,
        }
    }
}

/// An in-progress pick waiting for the remaining click(s) of a multi-step measurement.
#[derive(Debug, Clone)]
pub(crate) struct PendingPick {
    pub(crate) snap: SnapCandidate,
    pub(crate) edge_segment: Option<([f32; 3], [f32; 3])>,
    pub(crate) face_region: Option<(Vec<[[f32; 3]; 3]>, [f32; 3])>,
}

/// Payload for a completed measurement annotation.
#[derive(Debug, Clone)]
pub(crate) enum MeasurementData {
    PointToPoint(PointToPointMeasurement),
    EdgeToEdge(EdgeToEdgeMeasurement),
    Circular(CircularMeasurement),
    WallThickness(ThicknessProbeMeasurement),
    FaceToFace(FaceToFaceMeasurement),
}

impl MeasurementData {
    pub(crate) fn badge_anchor(&self) -> [f32; 3] {
        match self {
            Self::PointToPoint(m) => mid3(m.p0, m.p1),
            Self::EdgeToEdge(m) => mid3(m.closest_a, m.closest_b),
            Self::Circular(m) => m.center,
            Self::WallThickness(m) => mid3(m.entry_point, m.exit_point),
            Self::FaceToFace(m) => mid3(m.closest_a, m.closest_b),
        }
    }

    pub(crate) fn badge_label(&self) -> String {
        match self {
            Self::PointToPoint(m) => format!("{:.2} mm", m.distance_mm),
            Self::EdgeToEdge(m) => {
                if m.is_parallel {
                    format!("{:.2} mm ∥", m.distance_mm)
                } else {
                    format!("{:.2} mm  ∠{:.1}°", m.distance_mm, m.angle_deg)
                }
            }
            Self::Circular(m) => format!("Ø {:.2} mm (R {:.2})", m.diameter_mm, m.radius_mm),
            Self::WallThickness(m) => {
                if m.below_threshold {
                    format!("Wall {:.2} mm ⚠", m.thickness_mm)
                } else {
                    format!("Wall {:.2} mm", m.thickness_mm)
                }
            }
            Self::FaceToFace(m) => {
                if let Some(perp) = m.perpendicular_distance_mm {
                    format!("{perp:.2} mm ∥")
                } else {
                    format!("{:.2} mm  ∠{:.1}°", m.min_distance_mm, m.angle_deg)
                }
            }
        }
    }

    pub(crate) fn type_tag(&self) -> &'static str {
        match self {
            Self::PointToPoint(_) => "PT",
            Self::EdgeToEdge(_) => "EDGE",
            Self::Circular(c) => match c.method {
                CircularMethod::AutoEdge => "Ø AUTO",
                CircularMethod::ThreePoint => "Ø 3PT",
            },
            Self::WallThickness(_) => "WALL",
            Self::FaceToFace(_) => "FACE",
        }
    }

    pub(crate) fn accent_color(&self) -> egui::Color32 {
        match self {
            Self::PointToPoint(_) => egui::Color32::from_rgb(36, 184, 245),
            Self::EdgeToEdge(_) => egui::Color32::from_rgb(245, 176, 44),
            Self::Circular(_) => egui::Color32::from_rgb(52, 211, 153),
            Self::WallThickness(w) => {
                if w.below_threshold {
                    egui::Color32::from_rgb(239, 68, 68)
                } else {
                    egui::Color32::from_rgb(34, 197, 94)
                }
            }
            Self::FaceToFace(_) => egui::Color32::from_rgb(192, 132, 252),
        }
    }

    pub(crate) fn detail_line(&self) -> String {
        match self {
            Self::PointToPoint(m) => format!(
                "dX {:.2}  dY {:.2}  dZ {:.2}  XY {:.2} mm",
                m.delta[0].abs(),
                m.delta[1].abs(),
                m.delta[2].abs(),
                m.xy_distance_mm
            ),
            Self::EdgeToEdge(m) => format!(
                "Dist {:.2} mm  •  Angle {:.1}°{}",
                m.distance_mm,
                m.angle_deg,
                if m.is_parallel { " (parallel)" } else { "" }
            ),
            Self::Circular(m) => format!(
                "Center ({:.1}, {:.1}, {:.1})  •  Arc {:.0}°  RMS {:.3} mm",
                m.center[0], m.center[1], m.center[2], m.arc_deg, m.rms_error_mm
            ),
            Self::WallThickness(m) => format!(
                "Entry ({:.1}, {:.1}, {:.1}) → Exit ({:.1}, {:.1}, {:.1})",
                m.entry_point[0],
                m.entry_point[1],
                m.entry_point[2],
                m.exit_point[0],
                m.exit_point[1],
                m.exit_point[2],
            ),
            Self::FaceToFace(m) => {
                if let Some(perp) = m.perpendicular_distance_mm {
                    format!("Perpendicular {:.2} mm  •  Dihedral {:.1}°", perp, m.angle_deg)
                } else {
                    format!("Min dist {:.2} mm  •  Dihedral {:.1}°", m.min_distance_mm, m.angle_deg)
                }
            }
        }
    }
}

/// One saved measurement entry in Measure Studio.
#[derive(Debug, Clone)]
pub(crate) struct MeasurementEntry {
    pub(crate) id: u32,
    pub(crate) visible: bool,
    pub(crate) data: MeasurementData,
}

/// Full UI & cached geometry state for Measure Studio.
#[derive(Debug, Clone)]
pub(crate) struct MeasureUiState {
    pub(crate) open: bool,
    pub(crate) target_instance_ids: Vec<InstanceId>,
    pub(crate) prev_camera: Option<Camera>,
    pub(crate) hud_rect: Option<egui::Rect>,
    pub(crate) mode: MeasureToolMode,
    pub(crate) snaps: SnapSettings,
    pub(crate) crease_angle_deg: f32,
    pub(crate) show_sharp_edges: bool,
    pub(crate) xray_parts: bool,
    pub(crate) show_delta_legs: bool,
    pub(crate) min_wall_mm: f32,
    pub(crate) warn_multiplier: f32,
    pub(crate) heatmap_visible: bool,
    pub(crate) heatmap_report: Option<WallThicknessReport>,
    pub(crate) feature_index: Option<FeatureEdgeIndex>,
    pub(crate) bvh_cache: HashMap<PartId, MeshBvh>,
    pub(crate) pending_picks: Vec<PendingPick>,
    pub(crate) hovered_snap: Option<SnapCandidate>,
    pub(crate) measurements: Vec<MeasurementEntry>,
    pub(crate) selected_measurement: Option<u32>,
    pub(crate) next_measurement_id: u32,
}

impl Default for MeasureUiState {
    fn default() -> Self {
        Self {
            open: false,
            target_instance_ids: Vec::new(),
            prev_camera: None,
            hud_rect: None,
            mode: MeasureToolMode::PointToPoint,
            snaps: SnapSettings::default(),
            crease_angle_deg: 28.0,
            show_sharp_edges: true,
            xray_parts: false,
            show_delta_legs: true,
            min_wall_mm: 0.8,
            warn_multiplier: 1.5,
            heatmap_visible: false,
            heatmap_report: None,
            feature_index: None,
            bvh_cache: HashMap::new(),
            pending_picks: Vec::new(),
            hovered_snap: None,
            measurements: Vec::new(),
            selected_measurement: None,
            next_measurement_id: 1,
        }
    }
}

fn mid3(a: [f32; 3], b: [f32; 3]) -> [f32; 3] {
    [
        0.5 * (a[0] + b[0]),
        0.5 * (a[1] + b[1]),
        0.5 * (a[2] + b[2]),
    ]
}

impl NestCraftApp {
    /// Open Measure Studio isolating the currently selected part(s).
    pub(crate) fn open_measure_studio(&mut self, initial_mode: Option<MeasureToolMode>) {
        let mut targets: Vec<InstanceId> = self
            .job
            .instances
            .iter()
            .filter(|i| self.selected_set.contains(&i.id))
            .map(|i| i.id)
            .collect();
        if targets.is_empty()
            && let Some(sel) = self.selected
            && self.job.instances.iter().any(|i| i.id == sel)
        {
            targets.push(sel);
        }
        if targets.is_empty() {
            self.status = "Select one or more parts to open Measure Studio.".to_owned();
            return;
        }

        if self.error_inspect.is_some() {
            self.close_error_inspection();
        }
        if self.label_ui.open {
            self.close_labels_studio();
        }
        if self.sprue_ui.open {
            self.close_sprue_studio();
        }
        self.rotate_gizmo_open = false;
        self.drag_state = None;
        self.rotate_drag = None;
        self.clear_align_face_mode();
        self.zoom_rect_mode = false;
        self.zoom_rect = None;

        if !self.measure_ui.open {
            self.measure_ui.prev_camera = Some(self.camera);
        }

        self.measure_ui.target_instance_ids = targets;
        self.measure_ui.pending_picks.clear();
        self.measure_ui.hovered_snap = None;
        self.measure_ui.measurements.clear();
        self.measure_ui.selected_measurement = None;
        self.measure_ui.heatmap_report = None;
        self.measure_ui.heatmap_visible = false;

        if let Some(mode) = initial_mode {
            self.measure_ui.mode = mode;
        }

        self.rebuild_measure_caches();
        self.measure_ui.open = true;

        if self.measure_ui.mode == MeasureToolMode::ThicknessHeatmap {
            self.run_measure_thickness_heatmap();
        }

        self.frame_measure_studio();
        self.mark_dirty();
        let n = self.measure_ui.target_instance_ids.len();
        self.status = if n == 1 {
            "Measure Studio opened — pick on the part to measure (Esc to exit).".to_owned()
        } else {
            format!("Measure Studio opened with {n} selected parts (Esc to exit).")
        };
    }

    /// Exit Measure Studio and restore the build-chamber viewport and camera.
    pub(crate) fn close_measure_studio(&mut self) {
        if !self.measure_ui.open {
            return;
        }
        if let Some(prev_cam) = self.measure_ui.prev_camera.take() {
            self.camera = prev_cam;
        }
        self.measure_ui.open = false;
        self.measure_ui.hud_rect = None;
        self.measure_ui.pending_picks.clear();
        self.measure_ui.hovered_snap = None;
        self.measure_ui.feature_index = None;
        self.measure_ui.bvh_cache.clear();
        self.measure_ui.heatmap_report = None;
        self.measure_ui.heatmap_visible = false;
        self.mark_dirty();
        self.status = "Exited Measure Studio.".to_owned();
    }

    /// Rebuild sharp feature edge index and per-part BVH cache for the isolated target parts.
    pub(crate) fn rebuild_measure_caches(&mut self) {
        let idx = FeatureEdgeIndex::build(
            &self.job,
            &self.measure_ui.target_instance_ids,
            self.measure_ui.crease_angle_deg,
        );
        self.measure_ui.feature_index = Some(idx);

        self.measure_ui.bvh_cache.clear();
        for &iid in &self.measure_ui.target_instance_ids {
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == iid)
                && !self.measure_ui.bvh_cache.contains_key(&inst.part_id)
                && let Some(proto) = self.job.part(inst.part_id)
            {
                self.measure_ui
                    .bvh_cache
                    .insert(inst.part_id, MeshBvh::build(&proto.mesh));
            }
        }
    }

    /// Frame the camera cleanly onto the combined bounds of the isolated Measure Studio parts.
    pub(crate) fn frame_measure_studio(&mut self) {
        let mut lo = [f32::INFINITY; 3];
        let mut hi = [f32::NEG_INFINITY; 3];
        let mut any = false;
        for &iid in &self.measure_ui.target_instance_ids {
            if let Some(inst) = self.job.instances.iter().find(|i| i.id == iid)
                && let Some(proto) = self.job.part(inst.part_id)
            {
                let wb = inst.mesh_world_bounds(&proto.mesh);
                for k in 0..3 {
                    lo[k] = lo[k].min(wb[0][k]);
                    hi[k] = hi[k].max(wb[1][k]);
                }
                any = true;
            }
        }
        if any {
            viewport::frame_camera_on_bounds(&mut self.camera, [lo, hi], 1.45);
        }
    }

    /// Run full-part wall thickness heatmap on the isolated target parts.
    pub(crate) fn run_measure_thickness_heatmap(&mut self) {
        let cfg = WallThicknessConfig {
            min_wall_mm: self.measure_ui.min_wall_mm,
            warn_multiplier: self.measure_ui.warn_multiplier,
        };
        let rep = analyze_wall_thickness(
            &self.job,
            &self.measure_ui.target_instance_ids,
            cfg,
            &self.measure_ui.bvh_cache,
        );
        let summary = match rep.min_thickness_mm {
            Some(min_t) => format!(
                "Wall Thickness Heatmap: min {min_t:.2} mm, {:.1}% thin area (< {:.2} mm)",
                rep.thin_area_pct, rep.config.min_wall_mm
            ),
            None => format!(
                "Wall Thickness Heatmap: all walls ≥ {:.2} mm",
                rep.config.min_wall_mm * rep.config.warn_multiplier
            ),
        };
        self.measure_ui.heatmap_report = Some(rep);
        self.measure_ui.heatmap_visible = true;
        self.mark_dirty();
        self.status = summary;
    }

    /// Handle a primary click inside the Measure Studio viewport at resolved `snap`.
    pub(crate) fn on_measure_click(&mut self, snap: SnapCandidate) {
        match self.measure_ui.mode {
            MeasureToolMode::PointToPoint => {
                if let Some(first) = self.measure_ui.pending_picks.pop() {
                    let m = measure_point_to_point(first.snap.world_point, snap.world_point);
                    let id = self.push_measurement(MeasurementData::PointToPoint(m));
                    self.status = format!(
                        "Distance #{id}: {:.2} mm (dX {:.2}, dY {:.2}, dZ {:.2})",
                        m.distance_mm,
                        m.delta[0].abs(),
                        m.delta[1].abs(),
                        m.delta[2].abs()
                    );
                } else {
                    self.measure_ui.pending_picks.push(PendingPick {
                        snap,
                        edge_segment: None,
                        face_region: None,
                    });
                    self.status = format!(
                        "Point 1 ({}) at ({:.1}, {:.1}, {:.1}) — click 2nd point",
                        snap.kind.label(),
                        snap.world_point[0],
                        snap.world_point[1],
                        snap.world_point[2]
                    );
                }
                self.mark_dirty();
            }
            MeasureToolMode::EdgeToEdge => {
                let Some(ei) = snap.edge_index else {
                    self.status = "Hover a sharp feature edge to pick it.".to_owned();
                    return;
                };
                let Some(edge) = self
                    .measure_ui
                    .feature_index
                    .as_ref()
                    .and_then(|idx| idx.edges.get(ei))
                    .copied()
                else {
                    return;
                };
                if let Some(first) = self.measure_ui.pending_picks.pop()
                    && let Some(ea) = first.edge_segment
                {
                    let m = measure_edge_to_edge(ea, (edge.a, edge.b));
                    let id = self.push_measurement(MeasurementData::EdgeToEdge(m));
                    self.status = format!(
                        "Edge-to-Edge #{id}: {:.2} mm (angle {:.1}°)",
                        m.distance_mm, m.angle_deg
                    );
                } else {
                    self.measure_ui.pending_picks.push(PendingPick {
                        snap,
                        edge_segment: Some((edge.a, edge.b)),
                        face_region: None,
                    });
                    self.status = "Edge 1 picked — click 2nd sharp edge.".to_owned();
                }
                self.mark_dirty();
            }
            MeasureToolMode::CircularAuto => {
                let Some(ei) = snap.edge_index else {
                    self.status = "Click a sharp circular edge, or switch to Circular (3-Pt).".to_owned();
                    return;
                };
                let detected = self
                    .measure_ui
                    .feature_index
                    .as_ref()
                    .and_then(|idx| detect_circular_feature(idx, ei));
                if let Some(circ) = detected {
                    let id = self.push_measurement(MeasurementData::Circular(circ.clone()));
                    self.status = format!(
                        "Circle #{id}: Ø {:.2} mm (R {:.2} mm, arc {:.0}°)",
                        circ.diameter_mm, circ.radius_mm, circ.arc_deg
                    );
                    self.mark_dirty();
                } else {
                    self.status = "Edge is not part of a clean circular loop — try Circular (3-Pt) mode.".to_owned();
                }
            }
            MeasureToolMode::Circular3Pt => {
                self.measure_ui.pending_picks.push(PendingPick {
                    snap,
                    edge_segment: None,
                    face_region: None,
                });
                let count = self.measure_ui.pending_picks.len();
                if count >= 3 {
                    let p0 = self.measure_ui.pending_picks[0].snap.world_point;
                    let p1 = self.measure_ui.pending_picks[1].snap.world_point;
                    let p2 = self.measure_ui.pending_picks[2].snap.world_point;
                    self.measure_ui.pending_picks.clear();
                    if let Some(circ) = circle_from_three_points(p0, p1, p2) {
                        let id = self.push_measurement(MeasurementData::Circular(circ.clone()));
                        self.status = format!(
                            "3-Pt Circle #{id}: Ø {:.2} mm (R {:.2} mm)",
                            circ.diameter_mm, circ.radius_mm
                        );
                    } else {
                        self.status = "Points are collinear — pick 3 non-collinear points.".to_owned();
                    }
                } else {
                    self.status = format!("Circle point {count}/3 picked.");
                }
                self.mark_dirty();
            }
            MeasureToolMode::WallThickness | MeasureToolMode::ThicknessHeatmap => {
                let part_id = self
                    .job
                    .instances
                    .iter()
                    .find(|i| i.id == snap.instance_id)
                    .map(|i| i.part_id);
                let probe = part_id.and_then(|pid| {
                    let bvh = self.measure_ui.bvh_cache.get(&pid)?;
                    probe_wall_thickness(
                        &self.job,
                        bvh,
                        snap.instance_id,
                        snap.tri_index,
                        snap.world_point,
                        snap.world_normal,
                        self.measure_ui.min_wall_mm,
                    )
                });
                if let Some(m) = probe {
                    let id = self.push_measurement(MeasurementData::WallThickness(m));
                    let warn = if m.below_threshold {
                        format!(" (BELOW {:.2} mm SLS min!)", self.measure_ui.min_wall_mm)
                    } else {
                        String::new()
                    };
                    self.status = format!("Wall Thickness #{id}: {:.2} mm{warn}", m.thickness_mm);
                    self.mark_dirty();
                } else {
                    self.status = "No opposing wall hit along inward normal.".to_owned();
                }
            }
            MeasureToolMode::FaceToFace => {
                let Some((tris, normal)) =
                    collect_coplanar_face(&self.job, snap.instance_id, snap.tri_index)
                else {
                    return;
                };
                if let Some(first) = self.measure_ui.pending_picks.pop()
                    && let Some((ta, na)) = first.face_region
                {
                    if let Some(m) = measure_face_to_face(ta, na, tris, normal) {
                        let id = self.push_measurement(MeasurementData::FaceToFace(m.clone()));
                        self.status = if let Some(perp) = m.perpendicular_distance_mm {
                            format!(
                                "Face-to-Face #{id}: {perp:.2} mm perpendicular (dihedral {:.1}°)",
                                m.angle_deg
                            )
                        } else {
                            format!(
                                "Face-to-Face #{id}: {:.2} mm min dist, dihedral {:.1}°",
                                m.min_distance_mm, m.angle_deg
                            )
                        };
                    }
                } else {
                    self.measure_ui.pending_picks.push(PendingPick {
                        snap,
                        edge_segment: None,
                        face_region: Some((tris, normal)),
                    });
                    self.status = "Face 1 picked — click 2nd planar face.".to_owned();
                }
                self.mark_dirty();
            }
        }
    }

    fn push_measurement(&mut self, data: MeasurementData) -> u32 {
        let id = self.measure_ui.next_measurement_id;
        self.measure_ui.next_measurement_id = id.saturating_add(1);
        self.measure_ui.measurements.push(MeasurementEntry {
            id,
            visible: true,
            data,
        });
        self.measure_ui.selected_measurement = Some(id);
        id
    }

    /// Draw the floating Measure Studio tool & results panel.
    pub(crate) fn draw_measure_modal(&mut self, ctx: &egui::Context) {
        if !self.measure_ui.open {
            return;
        }
        // Validate that at least one target instance still exists.
        self.measure_ui
            .target_instance_ids
            .retain(|id| self.job.instances.iter().any(|i| i.id == *id));
        if self.measure_ui.target_instance_ids.is_empty() {
            self.close_measure_studio();
            return;
        }

        let mut open = self.measure_ui.open;
        let mut dirty = false;
        let mut rebuild_edges = false;
        let mut run_heatmap = false;
        let mut copy_summary = false;

        let win = Container::new(ctx, Surface::Window)
            .window("Measure Studio")
            .open(&mut open)
            .collapsible(false)
            .resizable(false)
            .movable(true)
            .default_width(340.0)
            .default_pos(egui::pos2(
                (ctx.content_rect().right() - 360.0).max(16.0),
                ctx.content_rect().top() + 86.0,
            ));

        win.show(ctx, |ui| {
            // --- 1. Measurement Tools ---
            ui.label(egui::RichText::new("Measurement Tool").strong());
            ui.add_space(3.0);

            let modes = [
                (MeasureToolMode::PointToPoint, "Point to Point", "Measure 3D distance & dX/dY/dZ between 2 points"),
                (MeasureToolMode::EdgeToEdge, "Edge to Edge", "Measure shortest distance & angle between 2 sharp edges"),
                (MeasureToolMode::CircularAuto, "Circular", "Detect circular holes/bosses on 1 click or 3-point fit"),
                (MeasureToolMode::WallThickness, "Wall Probe", "1-click inward raycast to opposite wall"),
                (MeasureToolMode::FaceToFace, "Face to Face", "Parallel distance & dihedral angle between 2 planar faces"),
                (MeasureToolMode::ThicknessHeatmap, "Wall Heatmap", "Color-code thin walls below SLS threshold across the part"),
            ];

            egui::Grid::new("measure_tool_grid")
                .num_columns(2)
                .spacing([6.0, 5.0])
                .show(ui, |ui| {
                    for (idx, (mode, lbl, tip)) in modes.iter().enumerate() {
                        let active = match mode {
                            MeasureToolMode::CircularAuto => matches!(
                                self.measure_ui.mode,
                                MeasureToolMode::CircularAuto | MeasureToolMode::Circular3Pt
                            ),
                            other => self.measure_ui.mode == *other,
                        };
                        let btn = egui::Button::new(*lbl)
                            .selected(active)
                            .min_size(egui::vec2(150.0, 26.0));
                        if ui.add(btn).backing_on_hover_text(*tip).clicked() {
                            if self.measure_ui.mode != *mode {
                                self.measure_ui.mode = *mode;
                                self.measure_ui.pending_picks.clear();
                                dirty = true;
                                if *mode == MeasureToolMode::ThicknessHeatmap
                                    && self.measure_ui.heatmap_report.is_none()
                                {
                                    run_heatmap = true;
                                }
                            }
                        }
                        if idx % 2 == 1 {
                            ui.end_row();
                        }
                    }
                });

            // Sub-mode toggle for Circular (Auto Edge Loop vs 3-Point Fit)
            if matches!(
                self.measure_ui.mode,
                MeasureToolMode::CircularAuto | MeasureToolMode::Circular3Pt
            ) {
                ui.add_space(4.0);
                let mut sub_idx = usize::from(self.measure_ui.mode == MeasureToolMode::Circular3Pt);
                let changed = segmented(
                    ui,
                    &mut sub_idx,
                    &["Auto Edge Loop", "3-Point Fit"],
                    Segments::default(),
                );
                if changed {
                    self.measure_ui.mode = if sub_idx == 1 {
                        MeasureToolMode::Circular3Pt
                    } else {
                        MeasureToolMode::CircularAuto
                    };
                    self.measure_ui.pending_picks.clear();
                    dirty = true;
                }
            }

            ui.add_space(4.0);
            status_line(
                ui,
                self.measure_ui
                    .mode
                    .short_hint(self.measure_ui.pending_picks.len()),
                StatusTone::Dim,
            );

            ui.separator();

            // --- 2. Snapping & Display Options ---
            ui.label(egui::RichText::new("Snapping & View").strong());
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut self.measure_ui.snaps.vertex, "Vertex");
                ui.checkbox(&mut self.measure_ui.snaps.midpoint, "Midpoint");
                ui.checkbox(&mut self.measure_ui.snaps.edge, "Edge");
                ui.checkbox(&mut self.measure_ui.snaps.face_center, "Face Ctr");
            });
            ui.horizontal_wrapped(|ui| {
                if ui.checkbox(&mut self.measure_ui.show_sharp_edges, "Sharp Edges").changed() {
                    dirty = true;
                }
                if ui.checkbox(&mut self.measure_ui.xray_parts, "X-Ray Part").changed() {
                    dirty = true;
                }
                if ui.checkbox(&mut self.measure_ui.show_delta_legs, "XYZ Legs").changed() {
                    dirty = true;
                }
            });
            row(ui, "Crease Angle", |ui| {
                let r = ui.add(
                    egui::DragValue::new(&mut self.measure_ui.crease_angle_deg)
                        .speed(0.5)
                        .range(5.0..=85.0)
                        .suffix("°"),
                );
                if r.changed() {
                    rebuild_edges = true;
                    dirty = true;
                }
            });

            ui.separator();

            // --- 3. SLS Wall Thickness & Heatmap ---
            ui.label(egui::RichText::new("SLS Wall Thickness").strong());
            row(ui, "Min Wall (SLS)", |ui| {
                ui.add(
                    egui::DragValue::new(&mut self.measure_ui.min_wall_mm)
                        .speed(0.05)
                        .range(0.1..=10.0)
                        .suffix(" mm"),
                );
            });
            ui.horizontal(|ui| {
                if button(ui, "Compute Heatmap", Button::Primary).clicked() {
                    run_heatmap = true;
                }
                if self.measure_ui.heatmap_report.is_some()
                    && ui
                        .checkbox(&mut self.measure_ui.heatmap_visible, "Show Heatmap")
                        .changed()
                {
                    dirty = true;
                }
            });

            if let Some(rep) = &self.measure_ui.heatmap_report {
                ui.add_space(3.0);
                let min_txt = rep
                    .min_thickness_mm
                    .map_or_else(|| "≥ safe".to_owned(), |v| format!("{v:.2} mm"));
                let tone = if rep.total_thin_tris > 0 {
                    StatusTone::Warning
                } else {
                    StatusTone::Dim
                };
                status_line(
                    ui,
                    &format!(
                        "Min: {min_txt}  •  Thin (< {:.2} mm): {:.1}% area ({} tris)",
                        rep.config.min_wall_mm, rep.thin_area_pct, rep.total_thin_tris
                    ),
                    tone,
                );
            }

            ui.separator();

            // --- 4. Measurements List ---
            ui.horizontal(|ui| {
                ui.label(
                    egui::RichText::new(format!(
                        "Measurements ({})",
                        self.measure_ui.measurements.len()
                    ))
                    .strong(),
                );
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    if !self.measure_ui.measurements.is_empty() {
                        if ui.small_button("Clear All").clicked() {
                            self.measure_ui.measurements.clear();
                            self.measure_ui.pending_picks.clear();
                            self.measure_ui.selected_measurement = None;
                            dirty = true;
                        }
                        if ui
                            .small_button("Copy")
                            .backing_on_hover_text("Copy all measurements to clipboard")
                            .clicked()
                        {
                            copy_summary = true;
                        }
                    }
                });
            });
            ui.add_space(3.0);

            if self.measure_ui.measurements.is_empty() {
                ui.label(
                    egui::RichText::new("No measurements yet. Click on the isolated part to begin.")
                        .small()
                        .weak(),
                );
            } else {
                let mut remove_id: Option<u32> = None;
                egui::ScrollArea::vertical()
                    .id_salt("measure_results_scroll")
                    .max_height(210.0)
                    .show(ui, |ui| {
                        for entry in &mut self.measure_ui.measurements {
                            let is_sel = self.measure_ui.selected_measurement == Some(entry.id);
                            let accent = entry.data.accent_color();
                            let frame = egui::Frame::new()
                                .fill(if is_sel {
                                    ui.visuals().selection.bg_fill.gamma_multiply(0.35)
                                } else {
                                    ui.visuals().faint_bg_color
                                })
                                .stroke(egui::Stroke::new(
                                    if is_sel { 1.25 } else { 0.75 },
                                    if is_sel { accent } else { ui.visuals().widgets.noninteractive.bg_stroke.color },
                                ))
                                .corner_radius(4.0)
                                .inner_margin(egui::Margin::symmetric(6, 4));
                            frame.show(ui, |ui| {
                                ui.horizontal(|ui| {
                                    if ui.checkbox(&mut entry.visible, "").changed() {
                                        dirty = true;
                                    }
                                    ui.label(
                                        egui::RichText::new(entry.data.type_tag())
                                            .small()
                                            .strong()
                                            .color(accent),
                                    );
                                    if ui
                                        .selectable_label(is_sel, entry.data.badge_label())
                                        .clicked()
                                    {
                                        self.measure_ui.selected_measurement = Some(entry.id);
                                        dirty = true;
                                    }
                                    ui.with_layout(
                                        egui::Layout::right_to_left(egui::Align::Center),
                                        |ui| {
                                            if ui.small_button("×").clicked() {
                                                remove_id = Some(entry.id);
                                            }
                                        },
                                    );
                                });
                                ui.label(
                                    egui::RichText::new(entry.data.detail_line())
                                        .small()
                                        .weak(),
                                );
                            });
                            ui.add_space(3.0);
                        }
                    });
                if let Some(rid) = remove_id {
                    self.measure_ui.measurements.retain(|e| e.id != rid);
                    if self.measure_ui.selected_measurement == Some(rid) {
                        self.measure_ui.selected_measurement = None;
                    }
                    dirty = true;
                }
            }
        });

        if rebuild_edges {
            self.rebuild_measure_caches();
        }
        if run_heatmap {
            self.run_measure_thickness_heatmap();
        }
        if copy_summary {
            let mut text = String::new();
            for entry in &self.measure_ui.measurements {
                text.push_str(&format!(
                    "#{} [{}] {} — {}\n",
                    entry.id,
                    entry.data.type_tag(),
                    entry.data.badge_label(),
                    entry.data.detail_line()
                ));
            }
            ctx.copy_text(text);
            self.status = format!(
                "Copied {} measurement(s) to clipboard.",
                self.measure_ui.measurements.len()
            );
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            if !self.measure_ui.pending_picks.is_empty() {
                self.measure_ui.pending_picks.clear();
                dirty = true;
                self.status = "Cancelled current measurement pick.".to_owned();
            } else {
                open = false;
            }
        }
        if dirty {
            self.mark_dirty();
        }
        if !open {
            self.close_measure_studio();
        }
    }
}
