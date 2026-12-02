//! 3D Nesting profiler visualization (phase stacked bar + timing bar chart) using `egui::Painter`.

use std::collections::HashMap;

use nestcraft_core::model::PartId;
use nestcraft_core::nest3d::Nest3dProfile;
use solidcraft_theme::Tokens;
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Edge, Surface};
use solidcraft_ui_kit::{Button, Segments, button, scope, segmented};

use crate::app::NestCraftApp;

/// Active metric view in the timing bar chart.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum ProfilerViewMode {
    #[default]
    Placement,
    Catalog,
}

/// Sorting / aggregation mode for the Placement timing chart.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub(crate) enum ProfilerSortMode {
    #[default]
    Top25Slowest,
    GroupedByPartId,
    AllNestingOrder,
}

/// Persistent UI state for the 3D Nesting profiler panel.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Nest3dProfilerUiState {
    pub(crate) view_mode: ProfilerViewMode,
    pub(crate) sort_mode: ProfilerSortMode,
}

struct BarItem {
    label: String,
    value_ms: f64,
    tooltip: String,
    is_overflow: bool,
}

fn resolve_part_name<'a>(part_names: &'a HashMap<PartId, String>, part_id: PartId) -> std::borrow::Cow<'a, str> {
    match part_names.get(&part_id) {
        Some(name) if !name.is_empty() => std::borrow::Cow::Borrowed(name.as_str()),
        _ => std::borrow::Cow::Owned(format!("Part #{}", part_id.0)),
    }
}

/// Draw the 3D nesting profiler (live line graph, phase stacked bar, interactive timing chart, and summary line).
pub(crate) fn draw_nest3d_profiler(
    ui: &mut egui::Ui,
    profile: &Nest3dProfile,
    part_names: &HashMap<PartId, String>,
    ui_state: &mut Nest3dProfilerUiState,
) {
    let t = Tokens::get();

    // 0. Live per-instance placement timing line graph (updates in real time as instances complete).
    draw_live_line_graph(ui, profile, part_names, &t);

    ui.add_space(6.0);

    // 1. Phase Stacked Bar (wall-clock proportions summing <= total_wall_ms).
    draw_phase_stacked_bar(ui, profile, &t);

    ui.add_space(6.0);

    // 2. View & sort controls.
    ui.horizontal(|ui| {
        let mut view_idx = match ui_state.view_mode {
            ProfilerViewMode::Placement => 0,
            ProfilerViewMode::Catalog => 1,
        };
        if ui
            .push_id("nest3d_prof_view_seg", |ui| {
                segmented(
                    ui,
                    &mut view_idx,
                    &["Placement", "Catalog"],
                    Segments {
                        dense: true,
                        ..Default::default()
                    },
                )
            })
            .inner
        {
            ui_state.view_mode = if view_idx == 1 {
                ProfilerViewMode::Catalog
            } else {
                ProfilerViewMode::Placement
            };
        }
    });

    if ui_state.view_mode == ProfilerViewMode::Placement {
        ui.add_space(2.0);
        ui.horizontal(|ui| {
            let mut sort_idx = match ui_state.sort_mode {
                ProfilerSortMode::Top25Slowest => 0,
                ProfilerSortMode::GroupedByPartId => 1,
                ProfilerSortMode::AllNestingOrder => 2,
            };
            if ui
                .push_id("nest3d_prof_sort_seg", |ui| {
                    segmented(
                        ui,
                        &mut sort_idx,
                        &["Top 25 Slowest", "By PartId", "All (Order)"],
                        Segments {
                            dense: true,
                            ..Default::default()
                        },
                    )
                })
                .inner
            {
                ui_state.sort_mode = match sort_idx {
                    1 => ProfilerSortMode::GroupedByPartId,
                    2 => ProfilerSortMode::AllNestingOrder,
                    _ => ProfilerSortMode::Top25Slowest,
                };
            }
        });
    }

    ui.add_space(4.0);

    // 3. Timing Bar Chart.
    draw_timing_bar_chart(ui, profile, part_names, ui_state, &t);

    ui.add_space(4.0);

    // 4. Summary line.
    draw_summary_line(ui, profile, part_names, &t);
}

fn draw_phase_stacked_bar(ui: &mut egui::Ui, profile: &Nest3dProfile, t: &Tokens) {
    let p = &profile.phases;
    let phase_sum = p.catalog_wall_ms + p.placement_wall_ms + p.compaction_wall_ms + p.exact_repair_wall_ms;
    let total = p.total_wall_ms.max(phase_sum);
    let other_ms = (total - phase_sum).max(0.0);

    let segments = [
        ("Catalog", p.catalog_wall_ms, t.accent),
        ("Placement", p.placement_wall_ms, t.surface_accent),
        ("Compaction", p.compaction_wall_ms, t.mesh_accent),
        ("Exact Repair", p.exact_repair_wall_ms, t.warning),
        ("Other", other_ms, t.text_dim),
    ];

    ui.label(
        egui::RichText::new(format!("Wall-Clock Phases ({total:.1} ms total)"))
            .small()
            .color(t.text_dim),
    );

    let bar_h = 16.0;
    let avail_w = ui.available_width().max(80.0);
    let (rect, response) = ui.allocate_exact_size(egui::vec2(avail_w, bar_h), egui::Sense::hover());
    let painter = ui.painter();

    painter.rect_filled(rect, 3.0, t.panel_header);
    painter.rect_stroke(
        rect,
        3.0,
        egui::Stroke::new(1.0, t.border),
        egui::StrokeKind::Inside,
    );

    let mut seg_rects: [(&str, f64, egui::Rect); 5] = [("", 0.0, egui::Rect::NOTHING); 5];
    if total > 1e-6 {
        let mut cursor_x = rect.left();
        for (i, &(name, ms, color)) in segments.iter().enumerate() {
            let frac = (ms / total).clamp(0.0, 1.0) as f32;
            let seg_w = if i == segments.len() - 1 {
                (rect.right() - cursor_x).max(0.0)
            } else {
                avail_w * frac
            };
            let seg_rect = egui::Rect::from_min_max(
                egui::pos2(cursor_x, rect.top()),
                egui::pos2((cursor_x + seg_w).min(rect.right()), rect.bottom()),
            );
            if seg_w > 0.5 {
                painter.rect_filled(seg_rect, 1.0, color);
            }
            seg_rects[i] = (name, ms, seg_rect);
            cursor_x = seg_rect.right();
        }
    }

    if let Some(pointer) = response.hover_pos() {
        let mut hovered_tip: Option<String> = None;
        for &(name, ms, srect) in &seg_rects {
            if srect.width() > 0.0 && srect.contains(pointer) {
                let pct = if total > 1e-6 { (ms / total) * 100.0 } else { 0.0 };
                hovered_tip = Some(format!("{name}: {ms:.2} ms ({pct:.1}%)"));
                break;
            }
        }
        if let Some(tip) = hovered_tip {
            response.on_hover_text(tip);
        }
    }

    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        for &(name, ms, color) in &segments {
            if ms <= 0.005 && name == "Other" {
                continue;
            }
            let pct = if total > 1e-6 { (ms / total) * 100.0 } else { 0.0 };
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 3.0;
                let (dot_rect, _) = ui.allocate_exact_size(egui::vec2(8.0, 8.0), egui::Sense::hover());
                ui.painter().rect_filled(dot_rect, 2.0, color);
                ui.label(
                    egui::RichText::new(format!("{name} {ms:.1}ms ({pct:.0}%)"))
                        .small()
                        .color(t.text_dim),
                );
            });
        }
    });
}

fn draw_timing_bar_chart(
    ui: &mut egui::Ui,
    profile: &Nest3dProfile,
    part_names: &HashMap<PartId, String>,
    ui_state: &Nest3dProfilerUiState,
    t: &Tokens,
) {
    let voxel_by_part: HashMap<PartId, usize> = profile
        .catalog_parts
        .iter()
        .map(|c| (c.part_id, c.voxel_count))
        .collect();

    let (bars, use_scroll, caption): (Vec<BarItem>, bool, String) = match ui_state.view_mode {
        ProfilerViewMode::Catalog => {
            let total_work: f64 = profile.catalog_parts.iter().map(|c| c.catalog_work_ms).sum();
            let mut sorted: Vec<_> = profile.catalog_parts.iter().collect();
            sorted.sort_by(|a, b| b.catalog_work_ms.total_cmp(&a.catalog_work_ms));
            let items: Vec<BarItem> = sorted
                .into_iter()
                .map(|c| {
                    let name = resolve_part_name(part_names, c.part_id);
                    let pct = if total_work > 1e-6 {
                        (c.catalog_work_ms / total_work) * 100.0
                    } else {
                        0.0
                    };
                    BarItem {
                        label: name.to_string(),
                        value_ms: c.catalog_work_ms,
                        tooltip: format!(
                            "{name} (Part #{})\nCatalog work: {:.2} ms ({pct:.1}% of work time)\nOrientations: {}\nBase voxels: {}",
                            c.part_id.0, c.catalog_work_ms, c.orientation_count, c.voxel_count
                        ),
                        is_overflow: false,
                    }
                })
                .collect();
            let scroll = items.len() > 25;
            (
                items,
                scroll,
                format!("Catalog CPU work: {total_work:.1} ms ({} unique parts)", profile.catalog_parts.len()),
            )
        }
        ProfilerViewMode::Placement => {
            let total_work: f64 = profile.instances.iter().map(|i| i.placement_ms).sum();
            match ui_state.sort_mode {
                ProfilerSortMode::Top25Slowest => {
                    let mut sorted: Vec<_> = profile.instances.iter().collect();
                    sorted.sort_by(|a, b| b.placement_ms.total_cmp(&a.placement_ms));
                    sorted.truncate(25);
                    let items: Vec<BarItem> = sorted
                        .into_iter()
                        .map(|inst| {
                            let name = resolve_part_name(part_names, inst.part_id);
                            let vox = voxel_by_part.get(&inst.part_id).copied().unwrap_or(0);
                            let pct = if total_work > 1e-6 {
                                (inst.placement_ms / total_work) * 100.0
                            } else {
                                0.0
                            };
                            let status = if inst.placed { "Placed" } else { "Overflow" };
                            BarItem {
                                label: format!("#{}", inst.instance_id.0),
                                value_ms: inst.placement_ms,
                                tooltip: format!(
                                    "{name} (Inst #{}, {status})\nPlacement work: {:.2} ms ({pct:.1}% of work time)\nOrientations: {} | Base voxels: {}\nCandidates tested: {} | Collision checks: {}",
                                    inst.instance_id.0,
                                    inst.placement_ms,
                                    inst.orientation_count,
                                    vox,
                                    inst.candidates_tested,
                                    inst.collision_checks
                                ),
                                is_overflow: !inst.placed,
                            }
                        })
                        .collect();
                    (
                        items,
                        false,
                        format!(
                            "Placement CPU work: {total_work:.1} ms (Top {} of {} instances)",
                            profile.instances.len().min(25),
                            profile.instances.len()
                        ),
                    )
                }
                ProfilerSortMode::GroupedByPartId => {
                    struct PartAgg {
                        part_id: PartId,
                        count: usize,
                        placed_count: usize,
                        orientation_count: usize,
                        total_ms: f64,
                        candidates_tested: u64,
                        collision_checks: u64,
                    }
                    let mut by_part: HashMap<PartId, PartAgg> = HashMap::new();
                    for inst in &profile.instances {
                        by_part
                            .entry(inst.part_id)
                            .and_modify(|a| {
                                a.count += 1;
                                a.placed_count += usize::from(inst.placed);
                                a.orientation_count = a.orientation_count.max(inst.orientation_count);
                                a.total_ms += inst.placement_ms;
                                a.candidates_tested += inst.candidates_tested;
                                a.collision_checks += inst.collision_checks;
                            })
                            .or_insert(PartAgg {
                                part_id: inst.part_id,
                                count: 1,
                                placed_count: usize::from(inst.placed),
                                orientation_count: inst.orientation_count,
                                total_ms: inst.placement_ms,
                                candidates_tested: inst.candidates_tested,
                                collision_checks: inst.collision_checks,
                            });
                    }
                    let mut groups: Vec<PartAgg> = by_part.into_values().collect();
                    groups.sort_by(|a, b| b.total_ms.total_cmp(&a.total_ms));
                    let items: Vec<BarItem> = groups
                        .into_iter()
                        .map(|g| {
                            let name = resolve_part_name(part_names, g.part_id);
                            let vox = voxel_by_part.get(&g.part_id).copied().unwrap_or(0);
                            let avg_ms = if g.count > 0 { g.total_ms / g.count as f64 } else { 0.0 };
                            let pct = if total_work > 1e-6 {
                                (g.total_ms / total_work) * 100.0
                            } else {
                                0.0
                            };
                            BarItem {
                                label: name.to_string(),
                                value_ms: g.total_ms,
                                tooltip: format!(
                                    "{name} ({} instances, {} placed)\nTotal work: {:.2} ms ({pct:.1}% of work time) | Avg: {avg_ms:.2} ms/inst\nOrientations: {} | Base voxels: {}\nCandidates tested: {} | Collision checks: {}",
                                    g.count,
                                    g.placed_count,
                                    g.total_ms,
                                    g.orientation_count,
                                    vox,
                                    g.candidates_tested,
                                    g.collision_checks
                                ),
                                is_overflow: g.placed_count < g.count,
                            }
                        })
                        .collect();
                    let scroll = items.len() > 25;
                    (
                        items,
                        scroll,
                        format!(
                            "Placement CPU work: {total_work:.1} ms (grouped into {} parts)",
                            profile.catalog_parts.len().max(1)
                        ),
                    )
                }
                ProfilerSortMode::AllNestingOrder => {
                    let items: Vec<BarItem> = profile
                        .instances
                        .iter()
                        .map(|inst| {
                            let name = resolve_part_name(part_names, inst.part_id);
                            let vox = voxel_by_part.get(&inst.part_id).copied().unwrap_or(0);
                            let pct = if total_work > 1e-6 {
                                (inst.placement_ms / total_work) * 100.0
                            } else {
                                0.0
                            };
                            let status = if inst.placed { "Placed" } else { "Overflow" };
                            BarItem {
                                label: format!("#{}", inst.instance_id.0),
                                value_ms: inst.placement_ms,
                                tooltip: format!(
                                    "{name} (Inst #{}, {status})\nPlacement work: {:.2} ms ({pct:.1}% of work time)\nOrientations: {} | Base voxels: {}\nCandidates tested: {} | Collision checks: {}",
                                    inst.instance_id.0,
                                    inst.placement_ms,
                                    inst.orientation_count,
                                    vox,
                                    inst.candidates_tested,
                                    inst.collision_checks
                                ),
                                is_overflow: !inst.placed,
                            }
                        })
                        .collect();
                    (
                        items,
                        true,
                        format!(
                            "Placement CPU work: {total_work:.1} ms (all {} instances in nesting order)",
                            profile.instances.len()
                        ),
                    )
                }
            }
        }
    };

    ui.label(egui::RichText::new(caption).small().color(t.text_dim));

    if bars.is_empty() {
        ui.label(
            egui::RichText::new("No profiling samples recorded yet.")
                .small()
                .color(t.text_dim),
        );
        return;
    }

    let max_val = bars
        .iter()
        .map(|b| b.value_ms)
        .fold(0.0_f64, f64::max)
        .max(1e-6);

    let chart_h = 110.0_f32;
    let bar_gap = 3.0_f32;
    let min_bar_w = 12.0_f32;
    let avail_w = ui.available_width().max(80.0);

    let paint_bars = |ui: &mut egui::Ui, canvas_w: f32, bar_w: f32| {
        let (rect, response) =
            ui.allocate_exact_size(egui::vec2(canvas_w, chart_h), egui::Sense::hover());
        let painter = ui.painter();

        painter.rect_filled(rect, 3.0, t.panel_header);
        painter.rect_stroke(
            rect,
            3.0,
            egui::Stroke::new(1.0, t.border),
            egui::StrokeKind::Inside,
        );

        let pad_x = 4.0_f32;
        let pad_top = 8.0_f32;
        let pad_bottom = 6.0_f32;
        let plot_h = (rect.height() - pad_top - pad_bottom).max(10.0);
        let baseline_y = rect.bottom() - pad_bottom;

        let hover_pos = response.hover_pos();
        let mut hovered_tip: Option<String> = None;

        for (idx, item) in bars.iter().enumerate() {
            let x0 = rect.left() + pad_x + (idx as f32) * (bar_w + bar_gap);
            let x1 = (x0 + bar_w).min(rect.right() - pad_x);
            if x1 <= x0 {
                continue;
            }
            let norm = (item.value_ms / max_val).clamp(0.0, 1.0) as f32;
            let h = (plot_h * norm).max(2.0);
            let bar_rect = egui::Rect::from_min_max(
                egui::pos2(x0, baseline_y - h),
                egui::pos2(x1, baseline_y),
            );
            let hit_rect = egui::Rect::from_min_max(
                egui::pos2(x0, rect.top()),
                egui::pos2(x1, rect.bottom()),
            );
            let is_hovered = hover_pos.is_some_and(|p| hit_rect.contains(p));
            let base_color = if item.is_overflow {
                t.error
            } else if ui_state.view_mode == ProfilerViewMode::Catalog {
                t.accent
            } else {
                t.surface_accent
            };
            let fill = if is_hovered { t.hover } else { base_color };
            painter.rect_filled(bar_rect, 2.0, fill);
            if is_hovered {
                hovered_tip = Some(item.tooltip.clone());
                let _ = &item.label;
            }
        }

        if let Some(tip) = hovered_tip {
            response.on_hover_text(tip);
        }
    };

    if use_scroll {
        let content_w = (8.0 + (bars.len() as f32) * (min_bar_w + bar_gap)).max(avail_w);
        egui::ScrollArea::horizontal()
            .id_salt("nest3d_prof_bar_scroll")
            .max_width(avail_w)
            .show(ui, |ui| {
                paint_bars(ui, content_w, min_bar_w);
            });
    } else {
        let count = bars.len().max(1) as f32;
        let inner_w = (avail_w - 8.0 - bar_gap * (count - 1.0).max(0.0)).max(4.0);
        let bar_w = (inner_w / count).clamp(4.0, 36.0);
        paint_bars(ui, avail_w, bar_w);
    }
}

fn draw_summary_line(
    ui: &mut egui::Ui,
    profile: &Nest3dProfile,
    part_names: &HashMap<PartId, String>,
    t: &Tokens,
) {
    let slowest_cat = profile
        .catalog_parts
        .iter()
        .max_by(|a, b| a.catalog_work_ms.total_cmp(&b.catalog_work_ms));
    let slowest_inst = profile
        .instances
        .iter()
        .max_by(|a, b| a.placement_ms.total_cmp(&b.placement_ms));
    let total_inst_ms: f64 = profile.instances.iter().map(|i| i.placement_ms).sum();
    let avg_ms = if profile.instances.is_empty() {
        0.0
    } else {
        total_inst_ms / profile.instances.len() as f64
    };
    let total_checks: u64 = profile.instances.iter().map(|i| i.collision_checks).sum();

    let cat_str = match slowest_cat {
        Some(c) => format!(
            "{} ({:.1} ms)",
            resolve_part_name(part_names, c.part_id),
            c.catalog_work_ms
        ),
        None => "—".to_owned(),
    };
    let inst_str = match slowest_inst {
        Some(i) => format!(
            "{} #{} ({:.1} ms)",
            resolve_part_name(part_names, i.part_id),
            i.instance_id.0,
            i.placement_ms
        ),
        None => "—".to_owned(),
    };

    ui.label(
        egui::RichText::new(format!(
            "Slowest catalog: {cat_str} | Slowest inst: {inst_str} | Avg: {avg_ms:.2} ms/inst | Checks: {total_checks}"
        ))
        .small()
        .color(t.text_dim),
    );
}

fn draw_live_line_graph(
    ui: &mut egui::Ui,
    profile: &Nest3dProfile,
    part_names: &HashMap<PartId, String>,
    t: &Tokens,
) {
    let instances = &profile.instances;
    let total_work: f64 = instances.iter().map(|i| i.placement_ms).sum();
    let avg_ms = if instances.is_empty() {
        0.0
    } else {
        total_work / instances.len() as f64
    };
    let max_ms = instances
        .iter()
        .map(|i| i.placement_ms)
        .fold(0.0_f64, f64::max)
        .max(0.1);

    ui.horizontal(|ui| {
        ui.label(
            egui::RichText::new(format!(
                "Live Placement ms/inst ({} samples)",
                instances.len()
            ))
            .small()
            .color(t.text_dim),
        );
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            ui.label(
                egui::RichText::new(format!("peak {max_ms:.1} ms | avg {avg_ms:.1} ms"))
                    .small()
                    .color(t.text_dim),
            );
        });
    });

    let avail_w = ui.available_width().max(120.0);
    let graph_h = 130.0_f32;
    let (rect, response) =
        ui.allocate_exact_size(egui::vec2(avail_w, graph_h), egui::Sense::hover());
    let painter = ui.painter();

    painter.rect_filled(rect, 3.0, t.panel_header);
    painter.rect_stroke(
        rect,
        3.0,
        egui::Stroke::new(1.0, t.border),
        egui::StrokeKind::Inside,
    );

    let pad_l = 6.0_f32;
    let pad_r = 6.0_f32;
    let pad_t = 8.0_f32;
    let pad_b = 8.0_f32;
    let plot_w = (rect.width() - pad_l - pad_r).max(10.0);
    let plot_h = (rect.height() - pad_t - pad_b).max(10.0);
    let left_x = rect.left() + pad_l;
    let bottom_y = rect.bottom() - pad_b;

    // Subtle horizontal guide lines (50% and avg).
    let mid_y = bottom_y - plot_h * 0.5;
    painter.line_segment(
        [egui::pos2(left_x, mid_y), egui::pos2(left_x + plot_w, mid_y)],
        egui::Stroke::new(1.0, t.border),
    );

    if instances.is_empty() {
        painter.text(
            rect.center(),
            egui::Align2::CENTER_CENTER,
            "Waiting for placement samples...",
            egui::FontId::proportional(t.font_small),
            t.text_dim,
        );
        return;
    }

    // Running average reference line.
    let avg_norm = (avg_ms / max_ms).clamp(0.0, 1.0) as f32;
    let avg_y = bottom_y - plot_h * avg_norm;
    painter.line_segment(
        [egui::pos2(left_x, avg_y), egui::pos2(left_x + plot_w, avg_y)],
        egui::Stroke::new(1.0, t.warning),
    );

    let n = instances.len();
    let x_for = |idx: usize| -> f32 {
        if n <= 1 {
            left_x + plot_w * 0.5
        } else {
            left_x + (idx as f32 / (n - 1) as f32) * plot_w
        }
    };
    let y_for = |ms: f64| -> f32 {
        let norm = (ms / max_ms).clamp(0.0, 1.0) as f32;
        bottom_y - plot_h * norm
    };

    let mut pts: Vec<egui::Pos2> = Vec::with_capacity(n);
    for (idx, inst) in instances.iter().enumerate() {
        pts.push(egui::pos2(x_for(idx), y_for(inst.placement_ms)));
    }

    // Draw polyline.
    if pts.len() >= 2 {
        painter.add(egui::Shape::line(
            pts.clone(),
            egui::Stroke::new(1.75, t.surface_accent),
        ));
    }

    // Draw points (smaller when dense, red for overflow).
    let dot_r = if n > 80 { 1.5 } else if n > 30 { 2.0 } else { 2.8 };
    for (pt, inst) in pts.iter().zip(instances.iter()) {
        let color = if inst.placed {
            t.surface_accent
        } else {
            t.error
        };
        painter.circle_filled(*pt, dot_r, color);
    }

    // Hover crosshair & tooltip for nearest sample by X.
    if let Some(pointer) = response.hover_pos() {
        let rel = ((pointer.x - left_x) / plot_w).clamp(0.0, 1.0);
        let nearest_idx = if n <= 1 {
            0
        } else {
            ((rel * (n - 1) as f32).round() as usize).min(n - 1)
        };
        let inst = &instances[nearest_idx];
        let pt = pts[nearest_idx];

        painter.line_segment(
            [egui::pos2(pt.x, rect.top() + 2.0), egui::pos2(pt.x, rect.bottom() - 2.0)],
            egui::Stroke::new(1.0, t.text_dim),
        );
        painter.circle_filled(pt, 4.0, t.hover);

        let voxel_count = profile
            .catalog_parts
            .iter()
            .find(|c| c.part_id == inst.part_id)
            .map_or(0, |c| c.voxel_count);
        let name = resolve_part_name(part_names, inst.part_id);
        let pct = if total_work > 1e-6 {
            (inst.placement_ms / total_work) * 100.0
        } else {
            0.0
        };
        let status = if inst.placed { "Placed" } else { "Overflow" };
        response.on_hover_text(format!(
            "#{}/{} — {name} (Inst #{}, {status})\nPlacement: {:.2} ms ({pct:.1}% of work time)\nOrientations: {} | Base voxels: {}\nCandidates: {} | Collision checks: {}",
            nearest_idx + 1,
            n,
            inst.instance_id.0,
            inst.placement_ms,
            inst.orientation_count,
            voxel_count,
            inst.candidates_tested,
            inst.collision_checks
        ));
    }
}

impl NestCraftApp {
    /// Live right-hand sidebar showing the real-time 3D nesting line graph and profiler.
    pub(crate) fn draw_nest3d_profiler_panel(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &egui::Context,
        t: &Tokens,
    ) {
        if !self.nest3d_profiler_open {
            return;
        }
        let Some(profile) = self.nest3d_profile.clone() else {
            return;
        };

        let is_running = self.is_nest3d_running();
        let side_c = Container::new(ctx, Surface::Panel);
        let panel = side_c
            .edge("sls_nest3d_profiler_panel", Edge::Right)
            .default_size(320.0)
            .min_size(240.0)
            .max_size(560.0)
            .resizable(true);
        let frame = side_c
            .edge_frame(t.panel)
            .inner_margin(egui::Margin::symmetric(t.space_10 as i8, t.space_10 as i8));

        let part_names: HashMap<PartId, String> = self
            .job
            .parts
            .iter()
            .map(|p| (p.id, p.name.clone()))
            .collect();

        let mut close_now = false;
        side_c.show_edge(ui, panel, frame, |ui| {
            scope(ui, |ui| {
                ui.spacing_mut().item_spacing = egui::vec2(t.space_6, t.space_6);

                ui.horizontal(|ui| {
                    let title = if is_running {
                        "3D Nest Profiler (Live)"
                    } else {
                        "3D Nest Profiler"
                    };
                    ui.label(
                        egui::RichText::new(title)
                            .strong()
                            .color(if is_running { t.accent } else { t.text }),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if button(ui, "×", Button::Small)
                            .backing_on_hover_text("Close 3D Nest Profiler sidebar")
                            .clicked()
                        {
                            close_now = true;
                        }
                    });
                });

                egui::ScrollArea::vertical()
                    .id_salt("nest3d_profiler_side_scroll")
                    .auto_shrink([false, false])
                    .show(ui, |ui| {
                        draw_nest3d_profiler(
                            ui,
                            &profile,
                            &part_names,
                            &mut self.nest3d_profiler_ui,
                        );
                    });
            });
        });

        if close_now {
            self.nest3d_profiler_open = false;
        }
    }
}
