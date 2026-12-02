//! Printable A4 HTML cleaning sheet generation for SLS post-processing.

use std::collections::{HashMap, HashSet};
use std::fmt::Write as _;

use crate::model::{BuildJob, GroupId, InstanceId, PartId, Transform3x4};
use crate::report::{is_bounds_inside_machine, material_by_id};

/// Which instances from the build job to include on the cleaning sheet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CleaningSheetScope {
    /// Only currently selected instances.
    #[default]
    Selected,
    /// All visible instances in the job.
    AllVisible,
    /// All visible instances lying inside the active machine's build envelope.
    InsideMachine,
}

/// Sort order for entries on the cleaning sheet.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CleaningSheetSort {
    /// Largest bounding volume / diagonal first (helps cleaners locate big parts first).
    #[default]
    SizeDesc,
    /// Alphabetical by part name.
    NameAsc,
    /// Highest quantity first.
    QtyDesc,
    /// Grouped by project group name, then part name.
    GroupThenName,
}

/// Default initial layout when opening the cleaning sheet in a browser.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CleaningSheetLayout {
    /// Structured table with repeating header and check-off column.
    #[default]
    Table,
    /// Visual 3-column card grid.
    Grid3,
}

/// A4 page orientation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CleaningSheetOrientation {
    /// A4 Portrait (`210 × 297 mm`).
    #[default]
    Portrait,
    /// A4 Landscape (`297 × 210 mm`).
    Landscape,
}

/// Camera angle mode for rendering part thumbnails.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CleaningSheetViewMode {
    /// Standard 3/4 isometric view in the part's printing orientation.
    #[default]
    Isometric,
    /// Front-isometric plus opposite-isometric side-by-side thumbnails.
    DualIsoAndOpposite,
    /// Match the active 3D viewport camera angle.
    CurrentCamera,
}

/// Configuration for building a printable A4 cleaning sheet.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CleaningSheetConfig {
    pub scope: CleaningSheetScope,
    pub group_identical: bool,
    pub sort: CleaningSheetSort,
    pub default_layout: CleaningSheetLayout,
    pub page_orientation: CleaningSheetOrientation,
    pub view_mode: CleaningSheetViewMode,
    pub keep_part_colors: bool,
    pub show_dimensions: bool,
    pub show_checkbox: bool,
    pub show_volume: bool,
}

impl Default for CleaningSheetConfig {
    fn default() -> Self {
        Self {
            scope: CleaningSheetScope::Selected,
            group_identical: true,
            sort: CleaningSheetSort::SizeDesc,
            default_layout: CleaningSheetLayout::Table,
            page_orientation: CleaningSheetOrientation::Portrait,
            view_mode: CleaningSheetViewMode::Isometric,
            keep_part_colors: false,
            show_dimensions: true,
            show_checkbox: true,
            show_volume: false,
        }
    }
}

/// One row or card on the cleaning sheet (either a grouped unique part or a single instance).
#[derive(Debug, Clone, PartialEq)]
pub struct CleaningSheetItem {
    pub part_id: PartId,
    pub instance_ids: Vec<InstanceId>,
    pub representative_transform: Transform3x4,
    pub name: String,
    pub group_name: Option<String>,
    pub color_rgb: Option<[u8; 3]>,
    pub qty: usize,
    pub size_mm: [f32; 3],
    pub volume_cm3: f64,
    /// Post-processing & threaded insert badges (e.g. `"AMT BLAST"`, `"Dye: Black"`, `"4x M3"`).
    pub finishing_badges: Vec<String>,
    /// Optional shop-floor instructions for cleaning/finishing operators.
    pub shop_notes: String,
    pub thumb_primary_png: Vec<u8>,
    pub thumb_secondary_png: Option<Vec<u8>>,
}

/// Complete cleaning sheet ready for thumbnail population and HTML rendering.
#[derive(Debug, Clone, PartialEq)]
pub struct CleaningSheet {
    pub job_title: String,
    pub machine_name: String,
    pub machine_size_mm: [f32; 3],
    pub material_name: String,
    pub scope_label: String,
    pub total_instances: usize,
    pub items: Vec<CleaningSheetItem>,
    pub config: CleaningSheetConfig,
}

type GroupKey = (PartId, Option<GroupId>, Option<[u8; 3]>);

impl CleaningSheet {
    /// Collect and sort matching parts from `job` according to `config`.
    pub fn collect(
        job: &BuildJob,
        selected: &HashSet<InstanceId>,
        job_title: String,
        config: CleaningSheetConfig,
    ) -> Self {
        let group_names: HashMap<GroupId, String> = job
            .groups
            .iter()
            .map(|g| (g.id, g.name.clone()))
            .collect();

        let mut items: Vec<CleaningSheetItem> = Vec::new();
        let mut grouped_index: HashMap<GroupKey, usize> = HashMap::new();
        let mut total_instances = 0usize;

        for inst in &job.instances {
            let include = match config.scope {
                CleaningSheetScope::Selected => selected.contains(&inst.id),
                CleaningSheetScope::AllVisible => job.is_instance_visible(inst),
                CleaningSheetScope::InsideMachine => {
                    if !job.is_instance_visible(inst) {
                        false
                    } else if let Some(proto) = job.part(inst.part_id) {
                        let wb = inst.mesh_world_bounds(&proto.mesh);
                        is_bounds_inside_machine(job, wb)
                    } else {
                        false
                    }
                }
            };
            if !include {
                continue;
            }
            let Some(proto) = job.part(inst.part_id) else {
                continue;
            };
            total_instances += 1;

            if config.group_identical {
                let key: GroupKey = (inst.part_id, inst.group_id, inst.color);
                if let Some(&idx) = grouped_index.get(&key) {
                    if let Some(existing) = items.get_mut(idx) {
                        existing.qty += 1;
                        existing.instance_ids.push(inst.id);
                    }
                    continue;
                }
                grouped_index.insert(key, items.len());
            }

            let wb = inst.mesh_world_bounds(&proto.mesh);
            let size_mm = [
                (wb[1][0] - wb[0][0]).max(0.0),
                (wb[1][1] - wb[0][1]).max(0.0),
                (wb[1][2] - wb[0][2]).max(0.0),
            ];
            let group_name = inst.group_id.and_then(|gid| group_names.get(&gid).cloned());
            items.push(CleaningSheetItem {
                part_id: inst.part_id,
                instance_ids: vec![inst.id],
                representative_transform: inst.transform,
                name: proto.name.clone(),
                group_name,
                color_rgb: inst.color,
                qty: 1,
                size_mm,
                volume_cm3: proto.mesh.volume_mm3 / 1_000.0,
                finishing_badges: proto.quoting.badges(),
                shop_notes: proto.quoting.shop_notes.trim().to_owned(),
                thumb_primary_png: Vec::new(),
                thumb_secondary_png: None,
            });
        }

        sort_items(&mut items, config.sort);

        let scope_label = match config.scope {
            CleaningSheetScope::Selected => "Selected Parts".to_owned(),
            CleaningSheetScope::AllVisible => "All Visible Parts".to_owned(),
            CleaningSheetScope::InsideMachine => "Inside Machine".to_owned(),
        };

        let material = material_by_id(&job.material_id);
        let clean_title = if job_title.trim().is_empty() {
            "Untitled Bed".to_owned()
        } else {
            job_title
        };

        Self {
            job_title: clean_title,
            machine_name: job.machine.name().to_owned(),
            machine_size_mm: job.machine.size_mm(),
            material_name: material.name.to_owned(),
            scope_label,
            total_instances,
            items,
            config,
        }
    }

    /// Render a self-contained, A4 print-optimized HTML cleaning sheet.
    pub fn to_html(&self) -> String {
        let initial_layout = match self.config.default_layout {
            CleaningSheetLayout::Table => "table",
            CleaningSheetLayout::Grid3 => "grid-3",
        };
        let initial_orient = match self.config.page_orientation {
            CleaningSheetOrientation::Portrait => "portrait",
            CleaningSheetOrientation::Landscape => "landscape",
        };
        let page_css = if initial_orient == "landscape" {
            "@page { size: A4 landscape; margin: 10mm; }"
        } else {
            "@page { size: A4 portrait; margin: 10mm; }"
        };

        let show_dims = self.config.show_dimensions;
        let show_check = self.config.show_checkbox;
        let show_vol = self.config.show_volume;
        let is_dual = self.config.view_mode == CleaningSheetViewMode::DualIsoAndOpposite;

        let mut table_rows = String::new();
        let mut grid_cards = String::new();

        for (idx, item) in self.items.iter().enumerate() {
            let num = idx + 1;
            let name_esc = escape_html(&item.name);
            let group_html = item
                .group_name
                .as_deref()
                .filter(|g| !g.trim().is_empty())
                .map(|g| format!("<span class=\"pill group-pill\">{}</span>", escape_html(g)))
                .unwrap_or_default();
            let finish_pills_html: String = item
                .finishing_badges
                .iter()
                .map(|b| format!("<span class=\"pill finish-pill\">{}</span>", escape_html(b)))
                .collect();
            let notes_html = if item.shop_notes.is_empty() {
                String::new()
            } else {
                format!("<div class=\"shop-note\">{}</div>", escape_html(&item.shop_notes))
            };
            let color_dot = item
                .color_rgb
                .map(|[r, g, b]| {
                    format!(
                        "<span class=\"swatch\" style=\"background:rgb({r},{g},{b});\" title=\"RGB({r},{g},{b})\"></span>"
                    )
                })
                .unwrap_or_default();
            let id_hint = if !self.config.group_identical {
                item.instance_ids
                    .first()
                    .map(|id| format!("<span class=\"inst-id\">#{}</span>", id.0))
                    .unwrap_or_default()
            } else {
                String::new()
            };

            let thumb_html = render_thumb_imgs_html(item, is_dual);
            let dims_text = format!(
                "{:.1} &times; {:.1} &times; {:.1}",
                item.size_mm[0], item.size_mm[1], item.size_mm[2]
            );
            let vol_html = if show_vol {
                format!("<div class=\"sub-meta\">{:.2} cm&sup3;</div>", item.volume_cm3)
            } else {
                String::new()
            };
            let dims_td = if show_dims {
                format!("<td class=\"dims-cell\">{dims_text}</td>")
            } else {
                String::new()
            };
            let check_td = if show_check {
                "<td class=\"check-cell\"><span class=\"check-box\" aria-label=\"Cleaned\"></span></td>"
            } else {
                ""
            };

            let _ = writeln!(
                table_rows,
                "<tr>\
                 <td class=\"num-cell\">{num}</td>\
                 <td class=\"thumb-cell{}\">{thumb_html}</td>\
                 <td class=\"name-cell\">\
                   <div class=\"part-title\">{color_dot}{name_esc} {id_hint}</div>\
                   <div class=\"meta-row\">{group_html}{finish_pills_html}{vol_html}</div>\
                   {notes_html}\
                 </td>\
                 {dims_td}\
                 <td class=\"qty-cell\"><span class=\"qty-badge\">&times;{}</span></td>\
                 {check_td}\
                 </tr>",
                if is_dual { " dual" } else { "" },
                item.qty,
            );

            let card_dims = if show_dims {
                format!("<div class=\"card-dims\">{dims_text} mm</div>")
            } else {
                String::new()
            };
            let card_vol = if show_vol {
                format!("<div class=\"card-vol\">{:.2} cm&sup3;</div>", item.volume_cm3)
            } else {
                String::new()
            };
            let card_check = if show_check {
                "<span class=\"check-box\" aria-label=\"Cleaned\"></span>"
            } else {
                ""
            };

            let _ = writeln!(
                grid_cards,
                "<article class=\"card\">\
                   <div class=\"card-top\">\
                     <span class=\"card-num\">#{num}</span>\
                     <span class=\"qty-badge\">&times;{}</span>\
                   </div>\
                   <div class=\"card-thumb{}\">{thumb_html}</div>\
                   <div class=\"card-body\">\
                     <div class=\"card-name\">{color_dot}{name_esc} {id_hint}</div>\
                     <div class=\"meta-row\">{group_html}{finish_pills_html}</div>\
                     {card_dims}\
                     {card_vol}\
                     {notes_html}\
                   </div>\
                   <div class=\"card-footer\">{card_check}</div>\
                 </article>",
                item.qty,
                if is_dual { " dual" } else { "" },
            );
        }

        let dims_th = if show_dims { "<th>Dimensions (mm)</th>" } else { "" };
        let check_th = if show_check { "<th class=\"check-col\">Done</th>" } else { "" };

        let count_summary = if self.config.group_identical {
            format!("{} parts ({} unique)", self.total_instances, self.items.len())
        } else {
            format!("{} parts", self.total_instances)
        };

        let empty_notice = if self.items.is_empty() {
            "<p class=\"empty-msg\">No parts matched the selected cleaning sheet scope.</p>"
        } else {
            ""
        };

        format!(
            "<!DOCTYPE html>\n\
<html lang=\"en\">\n\
<head>\n\
<meta charset=\"utf-8\">\n\
<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n\
<title>Cleaning Sheet &mdash; {title}</title>\n\
<style id=\"page-orient-style\">{page_css}</style>\n\
<style>\n\
  :root {{\n\
    --thumb-table: 36mm;\n\
    --thumb-table-dual: 28mm;\n\
    --thumb-card: 44mm;\n\
    --thumb-card-dual: 30mm;\n\
    --grid-cols: 3;\n\
  }}\n\
  * {{ box-sizing: border-box; }}\n\
  html, body {{\n\
    margin: 0;\n\
    padding: 0;\n\
    background: #ffffff;\n\
    color: #111827;\n\
    font-family: -apple-system, BlinkMacSystemFont, \"Segoe UI\", Roboto, Arial, sans-serif;\n\
    font-size: 10pt;\n\
    line-height: 1.35;\n\
    -webkit-print-color-adjust: exact;\n\
    print-color-adjust: exact;\n\
  }}\n\
  .toolbar {{\n\
    position: sticky;\n\
    top: 0;\n\
    z-index: 20;\n\
    display: flex;\n\
    flex-wrap: wrap;\n\
    align-items: center;\n\
    gap: 10px 14px;\n\
    padding: 10px 16px;\n\
    background: #f8fafc;\n\
    border-bottom: 1px solid #cbd5e1;\n\
    font-size: 13px;\n\
  }}\n\
  .toolbar-group {{\n\
    display: inline-flex;\n\
    align-items: center;\n\
    gap: 4px;\n\
  }}\n\
  .toolbar-label {{\n\
    color: #475569;\n\
    font-weight: 600;\n\
    margin-right: 4px;\n\
  }}\n\
  .tb-btn {{\n\
    appearance: none;\n\
    border: 1px solid #cbd5e1;\n\
    background: #ffffff;\n\
    color: #1e293b;\n\
    border-radius: 5px;\n\
    padding: 5px 10px;\n\
    font-size: 12.5px;\n\
    font-weight: 500;\n\
    cursor: pointer;\n\
  }}\n\
  .tb-btn:hover {{ background: #f1f5f9; }}\n\
  .tb-btn.active {{\n\
    background: #0f172a;\n\
    border-color: #0f172a;\n\
    color: #ffffff;\n\
  }}\n\
  .tb-print {{\n\
    margin-left: auto;\n\
    background: #2563eb;\n\
    border-color: #2563eb;\n\
    color: #ffffff;\n\
    font-weight: 600;\n\
    padding: 6px 14px;\n\
  }}\n\
  .tb-print:hover {{ background: #1d4ed8; }}\n\
  .sheet {{\n\
    max-width: 297mm;\n\
    margin: 0 auto;\n\
    padding: 10mm;\n\
    background: #ffffff;\n\
  }}\n\
  .sheet-header {{\n\
    display: flex;\n\
    justify-content: space-between;\n\
    align-items: flex-end;\n\
    gap: 16px;\n\
    padding-bottom: 6px;\n\
    margin-bottom: 8px;\n\
    border-bottom: 2px solid #111827;\n\
  }}\n\
  .sheet-title {{\n\
    margin: 0 0 3px 0;\n\
    font-size: 15pt;\n\
    font-weight: 700;\n\
    letter-spacing: -0.01em;\n\
  }}\n\
  .sheet-meta {{\n\
    font-size: 9pt;\n\
    color: #374151;\n\
  }}\n\
  .sheet-signoff {{\n\
    text-align: right;\n\
    font-size: 8.5pt;\n\
    color: #374151;\n\
    white-space: nowrap;\n\
  }}\n\
  .write-line {{\n\
    display: inline-block;\n\
    min-width: 34mm;\n\
    border-bottom: 1px solid #6b7280;\n\
    margin-left: 4px;\n\
  }}\n\
  table.parts-table {{\n\
    width: 100%;\n\
    border-collapse: collapse;\n\
    background: #ffffff;\n\
  }}\n\
  table.parts-table thead {{ display: table-header-group; }}\n\
  table.parts-table th {{\n\
    text-align: left;\n\
    font-size: 8.5pt;\n\
    font-weight: 700;\n\
    text-transform: uppercase;\n\
    letter-spacing: 0.03em;\n\
    color: #374151;\n\
    background: #f8fafc;\n\
    border-top: 1px solid #cbd5e1;\n\
    border-bottom: 1.5px solid #334155;\n\
    padding: 5px 8px;\n\
  }}\n\
  table.parts-table td {{\n\
    border-bottom: 1px solid #d1d5db;\n\
    padding: 5px 8px;\n\
    vertical-align: middle;\n\
    background: #ffffff;\n\
  }}\n\
  table.parts-table tr {{\n\
    break-inside: avoid;\n\
    page-break-inside: avoid;\n\
  }}\n\
  .num-cell {{ width: 9mm; color: #6b7280; font-weight: 600; font-variant-numeric: tabular-nums; }}\n\
  .thumb-cell {{ width: calc(var(--thumb-table) + 12px); text-align: center; }}\n\
  .thumb-cell.dual {{ width: calc(var(--thumb-table-dual) * 2 + 18px); }}\n\
  .thumb-wrap {{\n\
    display: inline-flex;\n\
    align-items: center;\n\
    justify-content: center;\n\
    gap: 4px;\n\
    background: #ffffff;\n\
  }}\n\
  .thumb-img {{\n\
    display: block;\n\
    width: var(--thumb-table);\n\
    height: var(--thumb-table);\n\
    object-fit: contain;\n\
    background: #ffffff;\n\
  }}\n\
  .dual .thumb-img {{\n\
    width: var(--thumb-table-dual);\n\
    height: var(--thumb-table-dual);\n\
  }}\n\
  .thumb-empty {{\n\
    display: inline-flex;\n\
    align-items: center;\n\
    justify-content: center;\n\
    width: var(--thumb-table);\n\
    height: var(--thumb-table);\n\
    border: 1px dashed #cbd5e1;\n\
    color: #94a3b8;\n\
    font-size: 8pt;\n\
  }}\n\
  .part-title {{ font-weight: 600; font-size: 10pt; word-break: break-word; }}\n\
  .inst-id {{ color: #6b7280; font-weight: 500; font-size: 8.5pt; margin-left: 4px; }}\n\
  .meta-row {{ margin-top: 2px; display: flex; flex-wrap: wrap; gap: 6px; align-items: center; }}\n\
  .sub-meta {{ font-size: 8.5pt; color: #4b5563; }}\n\
  .pill {{\n\
    display: inline-block;\n\
    padding: 1px 6px;\n\
    border-radius: 999px;\n\
    font-size: 8pt;\n\
    font-weight: 600;\n\
    border: 1px solid #cbd5e1;\n\
    background: #f8fafc;\n\
    color: #334155;\n\
  }}\n\
  .finish-pill {{\n\
    border-color: #111827;\n\
    background: #f1f5f9;\n\
    color: #0f172a;\n\
  }}\n\
  .shop-note {{\n\
    margin-top: 3px;\n\
    font-size: 8pt;\n\
    font-style: italic;\n\
    color: #374151;\n\
  }}\n\
  .swatch {{\n\
    display: inline-block;\n\
    width: 9px;\n\
    height: 9px;\n\
    border-radius: 50%;\n\
    border: 1px solid #64748b;\n\
    margin-right: 5px;\n\
    vertical-align: middle;\n\
  }}\n\
  .dims-cell {{ white-space: nowrap; font-variant-numeric: tabular-nums; font-size: 9pt; color: #1f2937; }}\n\
  .qty-cell {{ width: 18mm; text-align: center; }}\n\
  .qty-badge {{\n\
    display: inline-block;\n\
    padding: 2px 8px;\n\
    border-radius: 5px;\n\
    border: 1.5px solid #111827;\n\
    background: #ffffff;\n\
    color: #111827;\n\
    font-weight: 700;\n\
    font-size: 10pt;\n\
    font-variant-numeric: tabular-nums;\n\
  }}\n\
  .check-col, .check-cell {{ width: 14mm; text-align: center; }}\n\
  .check-box {{\n\
    display: inline-block;\n\
    width: 17px;\n\
    height: 17px;\n\
    border: 1.75px solid #111827;\n\
    border-radius: 2.5px;\n\
    background: #ffffff;\n\
    vertical-align: middle;\n\
  }}\n\
  .card-grid {{\n\
    display: grid;\n\
    grid-template-columns: repeat(var(--grid-cols), minmax(0, 1fr));\n\
    gap: 5mm;\n\
  }}\n\
  .card {{\n\
    border: 1px solid #cbd5e1;\n\
    border-radius: 6px;\n\
    padding: 3.5mm;\n\
    background: #ffffff;\n\
    display: flex;\n\
    flex-direction: column;\n\
    break-inside: avoid;\n\
    page-break-inside: avoid;\n\
  }}\n\
  .card-top {{\n\
    display: flex;\n\
    justify-content: space-between;\n\
    align-items: center;\n\
    margin-bottom: 2mm;\n\
  }}\n\
  .card-num {{ font-size: 8.5pt; font-weight: 600; color: #6b7280; }}\n\
  .card-thumb {{\n\
    display: flex;\n\
    align-items: center;\n\
    justify-content: center;\n\
    min-height: var(--thumb-card);\n\
    margin-bottom: 2.5mm;\n\
    background: #ffffff;\n\
  }}\n\
  .card-thumb .thumb-img {{\n\
    width: var(--thumb-card);\n\
    height: var(--thumb-card);\n\
  }}\n\
  .card-thumb.dual .thumb-img {{\n\
    width: var(--thumb-card-dual);\n\
    height: var(--thumb-card-dual);\n\
  }}\n\
  .card-body {{ flex: 1; }}\n\
  .card-name {{ font-weight: 600; font-size: 9.5pt; margin-bottom: 2px; word-break: break-word; }}\n\
  .card-dims, .card-vol {{ font-size: 8.5pt; color: #4b5563; font-variant-numeric: tabular-nums; margin-top: 2px; }}\n\
  .card-footer {{ margin-top: 3mm; display: flex; justify-content: flex-end; }}\n\
  body[data-layout=\"table\"] .card-grid {{ display: none; }}\n\
  body:not([data-layout=\"table\"]) .parts-table {{ display: none; }}\n\
  body[data-thumb-size=\"compact\"] {{\n\
    --thumb-table: 26mm; --thumb-table-dual: 21mm;\n\
    --thumb-card: 32mm; --thumb-card-dual: 23mm;\n\
  }}\n\
  body[data-thumb-size=\"large\"] {{\n\
    --thumb-table: 48mm; --thumb-table-dual: 36mm;\n\
    --thumb-card: 56mm; --thumb-card-dual: 38mm;\n\
  }}\n\
  .empty-msg {{ color: #6b7280; font-style: italic; padding: 16px 0; }}\n\
  @media print {{\n\
    .no-print {{ display: none !important; }}\n\
    .sheet {{ max-width: none; padding: 0; margin: 0; }}\n\
    body {{ background: #ffffff; }}\n\
  }}\n\
</style>\n\
</head>\n\
<body data-layout=\"{initial_layout}\" data-thumb-size=\"standard\">\n\
  <div class=\"toolbar no-print\">\n\
    <div class=\"toolbar-group\">\n\
      <span class=\"toolbar-label\">View:</span>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-layout=\"table\">Table</button>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-layout=\"grid-2\">Grid 2-col</button>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-layout=\"grid-3\">Grid 3-col</button>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-layout=\"grid-4\">Grid 4-col</button>\n\
    </div>\n\
    <div class=\"toolbar-group\">\n\
      <span class=\"toolbar-label\">Preview Size:</span>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-size=\"compact\">Compact</button>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-size=\"standard\">Standard</button>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-size=\"large\">Large</button>\n\
    </div>\n\
    <div class=\"toolbar-group\">\n\
      <span class=\"toolbar-label\">Page:</span>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-orient=\"portrait\">A4 Portrait</button>\n\
      <button type=\"button\" class=\"tb-btn\" data-set-orient=\"landscape\">A4 Landscape</button>\n\
    </div>\n\
    <button type=\"button\" class=\"tb-btn tb-print\" onclick=\"window.print()\">Print A4</button>\n\
  </div>\n\
  <main class=\"sheet\">\n\
    <header class=\"sheet-header\">\n\
      <div>\n\
        <h1 class=\"sheet-title\">Cleaning Sheet &mdash; {title}</h1>\n\
        <div class=\"sheet-meta\">\n\
          Machine: <strong>{machine}</strong> ({mx:.0}&times;{my:.0}&times;{mz:.0} mm) &nbsp;|&nbsp;\n\
          Material: <strong>{material}</strong> &nbsp;|&nbsp;\n\
          Scope: <strong>{scope}</strong> &nbsp;|&nbsp;\n\
          <strong>{count_summary}</strong>\n\
        </div>\n\
      </div>\n\
      <div class=\"sheet-signoff\">\n\
        <div>Operator: <span class=\"write-line\"></span></div>\n\
        <div style=\"margin-top:4px;\">Date / Batch: <span class=\"write-line\"></span></div>\n\
      </div>\n\
    </header>\n\
    {empty_notice}\n\
    <table class=\"parts-table\">\n\
      <thead>\n\
        <tr>\n\
          <th>#</th>\n\
          <th>Part Preview</th>\n\
          <th>Part Name</th>\n\
          {dims_th}\n\
          <th style=\"text-align:center;\">Qty</th>\n\
          {check_th}\n\
        </tr>\n\
      </thead>\n\
      <tbody>\n\
        {table_rows}\n\
      </tbody>\n\
    </table>\n\
    <section class=\"card-grid\">\n\
      {grid_cards}\n\
    </section>\n\
  </main>\n\
<script>\n\
(function() {{\n\
  var layout = {initial_layout_json};\n\
  var thumbSize = 'standard';\n\
  var orient = {initial_orient_json};\n\
  var pageStyle = document.getElementById('page-orient-style');\n\
  function sync() {{\n\
    document.body.setAttribute('data-layout', layout);\n\
    document.body.setAttribute('data-thumb-size', thumbSize);\n\
    if (layout.indexOf('grid-') === 0) {{\n\
      document.documentElement.style.setProperty('--grid-cols', layout.split('-')[1]);\n\
    }}\n\
    pageStyle.textContent = '@page {{ size: A4 ' + orient + '; margin: 10mm; }}';\n\
    document.querySelectorAll('[data-set-layout]').forEach(function(b) {{\n\
      b.classList.toggle('active', b.getAttribute('data-set-layout') === layout);\n\
    }});\n\
    document.querySelectorAll('[data-set-size]').forEach(function(b) {{\n\
      b.classList.toggle('active', b.getAttribute('data-set-size') === thumbSize);\n\
    }});\n\
    document.querySelectorAll('[data-set-orient]').forEach(function(b) {{\n\
      b.classList.toggle('active', b.getAttribute('data-set-orient') === orient);\n\
    }});\n\
  }}\n\
  document.querySelectorAll('[data-set-layout]').forEach(function(b) {{\n\
    b.addEventListener('click', function() {{ layout = b.getAttribute('data-set-layout'); sync(); }});\n\
  }});\n\
  document.querySelectorAll('[data-set-size]').forEach(function(b) {{\n\
    b.addEventListener('click', function() {{ thumbSize = b.getAttribute('data-set-size'); sync(); }});\n\
  }});\n\
  document.querySelectorAll('[data-set-orient]').forEach(function(b) {{\n\
    b.addEventListener('click', function() {{ orient = b.getAttribute('data-set-orient'); sync(); }});\n\
  }});\n\
  sync();\n\
}})();\n\
</script>\n\
</body>\n\
</html>\n",
            title = escape_html(&self.job_title),
            page_css = page_css,
            initial_layout = initial_layout,
            initial_layout_json = if initial_layout == "table" { "'table'" } else { "'grid-3'" },
            initial_orient_json = if initial_orient == "landscape" { "'landscape'" } else { "'portrait'" },
            machine = escape_html(&self.machine_name),
            mx = self.machine_size_mm[0],
            my = self.machine_size_mm[1],
            mz = self.machine_size_mm[2],
            material = escape_html(&self.material_name),
            scope = escape_html(&self.scope_label),
            count_summary = count_summary,
            empty_notice = empty_notice,
            dims_th = dims_th,
            check_th = check_th,
            table_rows = table_rows,
            grid_cards = grid_cards,
        )
    }
}

fn render_thumb_imgs_html(item: &CleaningSheetItem, is_dual: bool) -> String {
    let mut out = String::from("<div class=\"thumb-wrap\">");
    if item.thumb_primary_png.is_empty() {
        out.push_str("<span class=\"thumb-empty\">No preview</span>");
    } else {
        let b64 = encode_base64(&item.thumb_primary_png);
        let _ = write!(
            out,
            "<img class=\"thumb-img\" src=\"data:image/png;base64,{b64}\" alt=\"{}\">",
            escape_html(&item.name)
        );
    }
    if is_dual
        && let Some(sec) = &item.thumb_secondary_png
        && !sec.is_empty()
    {
        let b64 = encode_base64(sec);
        let _ = write!(
            out,
            "<img class=\"thumb-img\" src=\"data:image/png;base64,{b64}\" alt=\"{} (opposite)\">",
            escape_html(&item.name)
        );
    }
    out.push_str("</div>");
    out
}

fn sort_items(items: &mut [CleaningSheetItem], sort: CleaningSheetSort) {
    let bbox_vol = |s: [f32; 3]| f64::from(s[0]) * f64::from(s[1]) * f64::from(s[2]);
    let first_inst = |it: &CleaningSheetItem| it.instance_ids.first().map_or(0, |id| id.0);
    items.sort_by(|a, b| {
        let primary = match sort {
            CleaningSheetSort::SizeDesc => bbox_vol(b.size_mm)
                .total_cmp(&bbox_vol(a.size_mm))
                .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase())),
            CleaningSheetSort::NameAsc => a
                .name
                .to_ascii_lowercase()
                .cmp(&b.name.to_ascii_lowercase()),
            CleaningSheetSort::QtyDesc => b
                .qty
                .cmp(&a.qty)
                .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase())),
            CleaningSheetSort::GroupThenName => {
                let ga = a.group_name.as_deref().unwrap_or("~");
                let gb = b.group_name.as_deref().unwrap_or("~");
                ga.to_ascii_lowercase()
                    .cmp(&gb.to_ascii_lowercase())
                    .then_with(|| a.name.to_ascii_lowercase().cmp(&b.name.to_ascii_lowercase()))
            }
        };
        primary
            .then_with(|| a.part_id.0.cmp(&b.part_id.0))
            .then_with(|| first_inst(a).cmp(&first_inst(b)))
    });
}

fn escape_html(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&#39;")
}

/// Encode raw bytes as standard RFC 4648 base64 without external dependencies.
pub fn encode_base64(bytes: &[u8]) -> String {
    const TABLE: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(bytes.len().div_ceil(3) * 4);
    for chunk in bytes.chunks(3) {
        match *chunk {
            [b0, b1, b2] => {
                let n = (u32::from(b0) << 16) | (u32::from(b1) << 8) | u32::from(b2);
                out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
                out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
                out.push(TABLE[((n >> 6) & 0x3f) as usize] as char);
                out.push(TABLE[(n & 0x3f) as usize] as char);
            }
            [b0, b1] => {
                let n = (u32::from(b0) << 16) | (u32::from(b1) << 8);
                out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
                out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
                out.push(TABLE[((n >> 6) & 0x3f) as usize] as char);
                out.push('=');
            }
            [b0] => {
                let n = u32::from(b0) << 16;
                out.push(TABLE[((n >> 18) & 0x3f) as usize] as char);
                out.push(TABLE[((n >> 12) & 0x3f) as usize] as char);
                out.push('=');
                out.push('=');
            }
            _ => {}
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{
        MachineProfile, TriMesh, transform_from_translation_euler_deg,
    };
    use std::sync::Arc;

    fn box_mesh(dx: f32, dy: f32, dz: f32) -> Arc<TriMesh> {
        let positions = vec![
            [0.0, 0.0, 0.0],
            [dx, 0.0, 0.0],
            [dx, dy, 0.0],
            [0.0, dy, 0.0],
            [0.0, 0.0, dz],
            [dx, 0.0, dz],
            [dx, dy, dz],
            [0.0, dy, dz],
        ];
        let indices = vec![
            [0, 2, 1],
            [0, 3, 2],
            [4, 5, 6],
            [4, 6, 7],
            [0, 1, 5],
            [0, 5, 4],
            [1, 2, 6],
            [1, 6, 5],
            [2, 3, 7],
            [2, 7, 6],
            [3, 0, 4],
            [3, 4, 7],
        ];
        Arc::new(TriMesh::from_indexed(positions, indices).expect("box"))
    }

    #[test]
    fn base64_matches_rfc4648_vectors() {
        assert_eq!(encode_base64(b""), "");
        assert_eq!(encode_base64(b"f"), "Zg==");
        assert_eq!(encode_base64(b"fo"), "Zm8=");
        assert_eq!(encode_base64(b"foo"), "Zm9v");
        assert_eq!(encode_base64(b"foobar"), "Zm9vYmFy");
        assert_eq!(encode_base64(b"\x89PNG\r\n\x1a\n"), "iVBORw0KGgo=");
    }

    #[test]
    fn collect_groups_identical_parts_and_respects_scope() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let p_big = job.add_part("Housing", box_mesh(40.0, 30.0, 20.0));
        let p_small = job.add_part("Clip", box_mesh(10.0, 10.0, 5.0));

        let tr_in_1 = transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
        let tr_in_2 = transform_from_translation_euler_deg([60.0, 10.0, 0.0], [0.0, 0.0, 90.0]);
        let tr_in_3 = transform_from_translation_euler_deg([10.0, 60.0, 0.0], [0.0, 0.0, 0.0]);
        let tr_oob = transform_from_translation_euler_deg([400.0, 10.0, 0.0], [0.0, 0.0, 0.0]);

        let id1 = job.add_instance(p_small, tr_in_1).expect("id1");
        let id2 = job.add_instance(p_small, tr_in_2).expect("id2");
        let id3 = job.add_instance(p_big, tr_in_3).expect("id3");
        let _id4 = job.add_instance(p_small, tr_oob).expect("id4");
        job.set_instance_color(id2, Some([255, 0, 0]));

        // Selected scope: id1 + id3
        let mut selected = HashSet::new();
        selected.insert(id1);
        selected.insert(id3);
        let sheet_sel = CleaningSheet::collect(
            &job,
            &selected,
            "MyBed".to_owned(),
            CleaningSheetConfig::default(),
        );
        assert_eq!(sheet_sel.total_instances, 2);
        assert_eq!(sheet_sel.items.len(), 2);
        // Default SizeDesc puts Housing first
        assert_eq!(sheet_sel.items[0].name, "Housing");
        assert_eq!(sheet_sel.items[1].name, "Clip");

        // AllVisible + grouped: id1 & id4 share (part_id, group, color=None), id2 has red color
        let sheet_all = CleaningSheet::collect(
            &job,
            &selected,
            "".to_owned(),
            CleaningSheetConfig {
                scope: CleaningSheetScope::AllVisible,
                sort: CleaningSheetSort::QtyDesc,
                ..Default::default()
            },
        );
        assert_eq!(sheet_all.job_title, "Untitled Bed");
        assert_eq!(sheet_all.total_instances, 4);
        assert_eq!(sheet_all.items.len(), 3);
        assert_eq!(sheet_all.items[0].qty, 2);
        assert_eq!(sheet_all.items[0].name, "Clip");

        // InsideMachine excludes id4 (oob)
        let sheet_in = CleaningSheet::collect(
            &job,
            &selected,
            "Job".to_owned(),
            CleaningSheetConfig {
                scope: CleaningSheetScope::InsideMachine,
                group_identical: false,
                sort: CleaningSheetSort::NameAsc,
                ..Default::default()
            },
        );
        assert_eq!(sheet_in.total_instances, 3);
        assert_eq!(sheet_in.items.len(), 3);
        assert!(sheet_in.items.iter().all(|it| it.qty == 1));
    }

    #[test]
    fn to_html_contains_a4_css_escaped_fields_and_embedded_png() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Bracket <A&B>", box_mesh(20.0, 10.0, 15.0));
        let tr = transform_from_translation_euler_deg([10.0, 10.0, 0.0], [0.0, 0.0, 0.0]);
        let id1 = job.add_instance(pid, tr).expect("id1");
        let id2 = job.add_instance(pid, tr).expect("id2");
        let id3 = job.add_instance(pid, tr).expect("id3");

        let mut selected = HashSet::new();
        selected.insert(id1);
        selected.insert(id2);
        selected.insert(id3);

        let mut sheet = CleaningSheet::collect(
            &job,
            &selected,
            "Batch <42>".to_owned(),
            CleaningSheetConfig {
                page_orientation: CleaningSheetOrientation::Landscape,
                ..Default::default()
            },
        );
        sheet.items[0].thumb_primary_png = b"\x89PNG\r\n\x1a\n".to_vec();

        let html = sheet.to_html();
        assert!(html.contains("@page { size: A4 landscape; margin: 10mm; }"));
        assert!(html.contains("Batch &lt;42&gt;"));
        assert!(html.contains("Bracket &lt;A&amp;B&gt;"));
        assert!(html.contains("data:image/png;base64,iVBORw0KGgo="));
        assert!(html.contains("&times;3"));
        assert!(html.contains("card-grid"));
        assert!(html.contains("parts-table"));
    }
}
