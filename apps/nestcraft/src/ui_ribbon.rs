//! SolidCraft-style App Bar, Workspace Switcher, and Ribbon shell for NestCraft.

use crate::app::{NestCraftApp, NestCraftRibbonTab, nestcraft_data_dir, save_recent_jobs_to_dir};
use crate::machine_status::{PingState, tooltip_text as machine_status_tooltip};
use crate::ui_bars::show_edge_panel;

use nestcraft_core::model::InstanceId;
use nestcraft_core::studio::ProcessStudio;
use solidcraft_theme::{AccentRamp, TabAccent, Tokens};
use solidcraft_ui_kit::container::{BackingTooltipExt as _, Container, Edge, Surface};
use solidcraft_ui_kit::{Item, app_bar, icons, ribbon, window_chrome};

const APP_BAR_HEIGHT: f32 = 38.0;
const WORKSPACE_WIDTH: f32 = 88.0;

const RIBBON_HANDLES: ribbon::Handles<'static> = ribbon::Handles {
    button: &["nc:ribbon:btn:"],
    button_rect: "nc:ribbon:btn_rect:",
    split: "nc:ribbon:split:",
    cell: &["nc:ribbon:cell:"],
    collapsed: "nc:ribbon:collapsed:",
    section: "nc:ribbon:section:",
    section_target: "nc:ribbon:section_target:",
    group: "nc:ribbon:group:",
    running: "nc:ribbon:running:",
    reveal: "nc:ribbon:reveal",
    more: "nc:ribbon:more",
    more_row: "nc:ribbon:more_row:",
    collapsed_count: "nc:ribbon:collapsed_count",
    more_count: "nc:ribbon:more_count",
    trimmed_count: "nc:ribbon:trimmed_count",
    drag: "nc:ribbon:drag",
    drag_remove: "nc:ribbon:drag_remove",
};

const TAB_HANDLES: ribbon::TabHandles<'static> = ribbon::TabHandles {
    tab: "nc:tab:",
    tab_rect: "nc:tab_rect:",
    add: "nc:tab:add",
    action: "nc:tab:action:",
};

#[derive(Clone)]
struct RibbonCmd {
    id: &'static str,
    label: &'static str,
    icon: &'static str,
    tip: String,
    enabled: bool,
    pressed: bool,
    shortcut: &'static str,
    tab_label: &'static str,
    group_label: &'static str,
}

struct RibbonGroupSpec {
    key: &'static str,
    label: &'static str,
    icon: &'static str,
    tip: &'static str,
    commands: Vec<RibbonCmd>,
}

fn studio_accent(t: &Tokens, studio: ProcessStudio) -> TabAccent {
    match studio {
        ProcessStudio::Sls => TabAccent::for_ramp(t, AccentRamp::Main),
        ProcessStudio::Sla => TabAccent::for_ramp(t, AccentRamp::Sheet),
    }
}

fn ping_dot_color(t: &Tokens, state: &PingState) -> Option<egui::Color32> {
    match state {
        PingState::Online { .. } => Some(t.agent_ok),
        PingState::Offline => Some(t.error),
        PingState::Checking => Some(t.form_dim),
        PingState::Unconfigured => None,
    }
}

fn popup_frame() -> egui::Frame {
    Container::menu_frame()
}

fn popup_pos_below(anchor: egui::Rect, width: f32, screen: egui::Rect) -> egui::Pos2 {
    let x = anchor.left().min((screen.right() - width - 6.0).max(4.0)).max(4.0);
    let y = (anchor.bottom() + 2.0).max(4.0);
    egui::pos2(x, y)
}

fn popup_row(
    ui: &mut egui::Ui,
    t: &Tokens,
    icon: Option<&str>,
    label: &str,
    shortcut: &str,
    enabled: bool,
    active: bool,
    dot: Option<egui::Color32>,
) -> egui::Response {
    let h = (t.control_height + 2.0).max(24.0);
    let w = ui.available_width().max(120.0);
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, h), egui::Sense::click());
    if active {
        ui.painter().rect_filled(rect, t.radius_sm, t.accent_soft);
    } else if resp.hovered() && enabled {
        ui.painter().rect_filled(rect, t.radius_sm, t.hover);
    }
    let mut x = rect.left() + t.space_8;
    if let Some(color) = dot {
        ui.painter().circle_filled(egui::pos2(x + 3.5, rect.center().y), 3.5, color);
        x += 13.0;
    } else if let Some(icon_name) = icon {
        let icon_rect = egui::Rect::from_center_size(egui::pos2(x + 8.0, rect.center().y), egui::vec2(16.0, 16.0));
        let alpha = if enabled { 1.0 } else { 0.4 };
        icons::paint_icon(ui.painter(), icon_rect, icon_name, alpha);
        x += 22.0;
    }
    let ink = if !enabled {
        t.form_dim
    } else if active {
        t.selected_ink
    } else {
        t.form_ink
    };
    let galley = ui.painter().layout_no_wrap(label.to_owned(), egui::FontId::proportional(t.font_body), ink);
    ui.painter().galley(egui::pos2(x, rect.center().y - galley.size().y * 0.5), galley, ink);
    if !shortcut.is_empty() {
        let sg = ui.painter().layout_no_wrap(shortcut.to_owned(), egui::FontId::monospace(t.font_small), t.form_dim);
        ui.painter().galley(
            egui::pos2(rect.right() - t.space_8 - sg.size().x, rect.center().y - sg.size().y * 0.5),
            sg,
            t.form_dim,
        );
    }
    if enabled && resp.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    resp
}

struct AppBarPalette {
    bg: egui::Color32,
    ink: egui::Color32,
    dim: egui::Color32,
    disabled: egui::Color32,
    sep: egui::Color32,
    subtle: egui::Color32,
    hover: egui::Color32,
    active: egui::Color32,
    tab_fill: egui::Color32,
    tab_stroke: egui::Color32,
}

impl AppBarPalette {
    fn from_tokens(t: &Tokens, dark: bool) -> Self {
        if dark {
            Self {
                bg: t.app_bar,
                ink: t.app_bar_text,
                dim: t.app_bar_text.gamma_multiply(0.75),
                disabled: t.app_bar_text.gamma_multiply(0.4),
                sep: t.app_bar_separator,
                subtle: t.app_bar_hover_subtle,
                hover: t.app_bar_hover_button,
                active: t.app_bar_hover_strong,
                tab_fill: t.app_bar_tab_active,
                tab_stroke: egui::Color32::TRANSPARENT,
            }
        } else {
            Self {
                bg: t.dialog_footer,
                ink: t.text,
                dim: t.text_dim,
                disabled: t.text_dim.gamma_multiply(0.55),
                sep: t.border,
                subtle: t.control_fill,
                hover: t.hover,
                active: t.accent_soft,
                tab_fill: t.toolbar,
                tab_stroke: t.border,
            }
        }
    }
}

fn draw_themed_caption_buttons(
    ui: &mut egui::Ui,
    bar: egui::Rect,
    t: &Tokens,
    pal: &AppBarPalette,
) -> Option<window_chrome::WindowAction> {
    let max = window_chrome::maximized(ui.ctx());
    let mut clicked = None;
    for (i, c) in window_chrome::CAPTIONS.into_iter().enumerate() {
        let r = egui::Rect::from_min_size(
            egui::pos2(
                bar.right() - window_chrome::WIDTH + i as f32 * window_chrome::BUTTON_WIDTH,
                bar.top(),
            ),
            egui::vec2(window_chrome::BUTTON_WIDTH, bar.height()),
        );
        let resp = ui.interact(r, window_chrome::caption_id(c), egui::Sense::click());
        let hot = resp.hovered() || resp.has_focus();
        let down = resp.is_pointer_button_down_on();
        let is_close = c == window_chrome::Caption::Close;
        let (fill, ink) = if is_close && (down || hot) {
            (if down { t.error.gamma_multiply(0.85) } else { t.error }, t.on_accent)
        } else if down {
            (pal.active, pal.ink)
        } else if hot {
            (pal.hover, pal.ink)
        } else {
            (egui::Color32::TRANSPARENT, pal.ink)
        };
        ui.painter().rect_filled(r, 0.0, fill);
        icons::glyphs::paint_glyph(ui, c, max, r.center(), egui::Stroke::new(1.0, ink));
        let tip = match c {
            window_chrome::Caption::Minimize => "Minimize",
            window_chrome::Caption::Maximize if max => "Restore",
            window_chrome::Caption::Maximize => "Maximize",
            window_chrome::Caption::Close => "Close",
        };
        if resp.backing_on_hover_text(tip).clicked() {
            clicked = Some(match c {
                window_chrome::Caption::Minimize => window_chrome::WindowAction::Minimize,
                window_chrome::Caption::Maximize => window_chrome::WindowAction::Toggle,
                window_chrome::Caption::Close => window_chrome::WindowAction::Close,
            });
        }
    }
    clicked
}

fn app_bar_icon_button(
    ui: &mut egui::Ui,
    pal: &AppBarPalette,
    _id: &'static str,
    icon: &str,
    enabled: bool,
    active: bool,
    tip: &str,
) -> egui::Response {
    let side = app_bar::ITEM_HEIGHT;
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(side, side), egui::Sense::click());
    if active {
        ui.painter().rect_filled(rect, app_bar::ITEM_RADIUS, pal.active);
    } else if resp.hovered() && enabled {
        ui.painter().rect_filled(rect, app_bar::ITEM_RADIUS, pal.hover);
    }
    let ink = if enabled { pal.ink } else { pal.disabled };
    let glyph = egui::Rect::from_center_size(rect.center(), egui::vec2(16.0, 16.0));
    icons::paint_ink(ui.painter(), glyph, icon, ink);
    resp.backing_on_hover_text(tip)
}

fn app_bar_text_button(
    ui: &mut egui::Ui,
    t: &Tokens,
    pal: &AppBarPalette,
    _id: &'static str,
    label: &str,
    icon: Option<&str>,
    enabled: bool,
    active: bool,
    tip: &str,
) -> egui::Response {
    let font = egui::FontId::proportional(t.font_label);
    let galley = ui.painter().layout_no_wrap(label.to_owned(), font, pal.ink);
    let icon_w = if icon.is_some() { 18.0 } else { 0.0 };
    let w = (icon_w + galley.size().x + t.space_12 + t.space_4).ceil();
    let h = app_bar::ITEM_HEIGHT;
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(w, h), egui::Sense::click());
    if active {
        ui.painter().rect_filled(rect, app_bar::ITEM_RADIUS, pal.active);
    } else if resp.hovered() && enabled {
        ui.painter().rect_filled(rect, app_bar::ITEM_RADIUS, pal.hover);
    }
    let ink = if enabled { pal.ink } else { pal.disabled };
    let mut x = rect.left() + t.space_8;
    if let Some(icon_name) = icon {
        let glyph = egui::Rect::from_center_size(egui::pos2(x + 7.0, rect.center().y), egui::vec2(15.0, 15.0));
        if icon_name.starts_with("nc_") {
            icons::paint_icon(ui.painter(), glyph, icon_name, if enabled { 1.0 } else { 0.4 });
        } else {
            icons::paint_ink(ui.painter(), glyph, icon_name, ink);
        }
        x += 18.0;
    }
    ui.painter().galley(egui::pos2(x, rect.center().y - galley.size().y * 0.5), galley, ink);
    resp.backing_on_hover_text(tip)
}

fn app_bar_separator(ui: &mut egui::Ui, pal: &AppBarPalette) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(9.0, app_bar::ITEM_HEIGHT), egui::Sense::hover());
    let x = rect.center().x;
    ui.painter().line_segment(
        [egui::pos2(x, rect.top() + 5.0), egui::pos2(x, rect.bottom() - 5.0)],
        egui::Stroke::new(1.0, pal.sep),
    );
}

impl NestCraftApp {
    fn ensure_brand_texture(&mut self, ctx: &egui::Context) -> Option<egui::TextureId> {
        if let Some(tex) = &self.ribbon.brand_tex {
            return Some(tex.id());
        }
        let rgba = crate::app_icon::rgba(32).ok()?;
        let image = egui::ColorImage::from_rgba_unmultiplied([32, 32], &rgba);
        let tex = ctx.load_texture("nestcraft_app_bar_brand", image, egui::TextureOptions::LINEAR);
        let id = tex.id();
        self.ribbon.brand_tex = Some(tex);
        Some(id)
    }

    fn toggle_popup_flag(&mut self, ctx: &egui::Context, slot: &mut Option<egui::Rect>, rect: egui::Rect) {
        let was_open = slot.is_some();
        self.ribbon.close_all_popups();
        if !was_open {
            *slot = Some(rect);
            self.ribbon.popup_opened_pass = ctx.cumulative_pass_nr();
        }
    }

    fn active_bed_tab_label(&self) -> String {
        let base = self
            .current_bed_path
            .as_ref()
            .and_then(|p| p.file_stem())
            .and_then(|s| s.to_str())
            .filter(|s| !s.trim().is_empty())
            .map(ToOwned::to_owned)
            .unwrap_or_else(|| match self.active_studio {
                ProcessStudio::Sls => "Untitled SLS Bed".to_owned(),
                ProcessStudio::Sla => "Untitled SLA Bed".to_owned(),
            });
        if self.is_bed_dirty() {
            format!("{base} ●")
        } else {
            base
        }
    }

    fn build_tab_groups(&self, tab: NestCraftRibbonTab) -> Vec<RibbonGroupSpec> {
        let caps = self.caps();
        let running_3d = self.is_nest3d_running();
        let has_sel = !self.selected_set.is_empty();
        let has_any_sel = self.selected.is_some() || has_sel;
        let has_parts = !self.job.instances.is_empty();
        let idle = !running_3d && self.calc_task.is_none();
        let can_run = has_parts && idle;

        let cmd = |id, label, icon, tip: String, enabled, pressed, shortcut, tab_label, group_label| RibbonCmd {
            id,
            label,
            icon,
            tip,
            enabled,
            pressed,
            shortcut,
            tab_label,
            group_label,
        };

        match tab {
            NestCraftRibbonTab::Edit => {
                let mut modify = vec![
                    cmd(
                        "split_part",
                        "Cut / Split",
                        "nc_split_part",
                        "Split selected part(s) along World/Local X/Y/Z or a picked Part Plane with optional alignment pins".into(),
                        can_run,
                        self.split_ui.open,
                        "",
                        "Edit",
                        "Modify",
                    ),
                    cmd(
                        "boolean",
                        "Boolean",
                        "nc_boolean",
                        "Boolean Union, Subtract (A - B), or Intersect between parts on the build bed".into(),
                        self.job.instances.len() >= 2 && idle,
                        self.boolean_ui.open,
                        "",
                        "Edit",
                        "Modify",
                    ),
                    cmd(
                        "shell",
                        "Shell",
                        "nc_shell_lattice",
                        "Hollow the selected part to a uniform wall, or fill it with a gyroid / TPMS lattice".into(),
                        self.selected_set.len() == 1 && idle,
                        self.shell_ui.open,
                        "",
                        "Edit",
                        "Modify",
                    ),
                ];
                if caps.z_comp {
                    modify.push(cmd(
                        "z_comp",
                        "Z-Comp",
                        "nc_z_comp",
                        "Apply Z-Compensation to trim downward-facing over-cured surfaces upward (+Z)".into(),
                        can_run,
                        self.z_comp_ui.open,
                        "",
                        "Edit",
                        "Modify",
                    ));
                }
                modify.push(cmd(
                    "labels",
                    "Labels",
                    "nc_labels",
                    "Add extruded or subtracted 3D text labels & running serial numbers".into(),
                    has_sel && !running_3d,
                    self.label_ui.open,
                    "",
                    "Edit",
                    "Modify",
                ));
                modify.push(cmd(
                    "edit_mesh",
                    "Edit Mesh",
                    "nc_edit_mesh",
                    "Isolate part, select customer letters/marks, and delete + heal the face".into(),
                    can_run,
                    self.edit_mesh_ui.open,
                    "",
                    "Edit",
                    "Modify",
                ));
                modify.push(cmd(
                    "move_face",
                    "Move Face",
                    "nc_move_face",
                    "Isolate part and resize bores/bosses (insert presets) or offset planar faces".into(),
                    can_run,
                    self.move_face_ui.open,
                    "",
                    "Edit",
                    "Modify",
                ));
                if caps.firewall {
                    let is_farsoon = self.job.machine.is_farsoon();
                    modify.push(cmd(
                        "firewall",
                        "Firewall",
                        "nc_firewall",
                        if is_farsoon {
                            "Generate 1 mm thermal-protection firewall walls along Farsoon bed edges near parts".into()
                        } else {
                            "Firewall is only available for Farsoon build platforms".into()
                        },
                        is_farsoon && can_run,
                        self.firewall_ui.open,
                        "",
                        "Edit",
                        "Modify",
                    ));
                }

                vec![
                    RibbonGroupSpec {
                        key: "transform",
                        label: "Transform",
                        icon: "move",
                        tip: "Move, scale, duplicate, drop, align, or delete selected parts",
                        commands: vec![
                            cmd("move", "Move", "move", "Move selected part(s) by relative offset or absolute position (M)".into(), has_sel && !running_3d, self.move_dlg.open, "M", "Edit", "Transform"),
                            cmd("scale", "Scale", "nc_scale", "Scale selected part(s) uniformly or per-axis (Ctrl+S)".into(), has_sel && !running_3d, self.scale_dlg.open, "Ctrl+S", "Edit", "Transform"),
                            cmd("duplicate", "Duplicate", "nc_duplicate", "Duplicate selected part(s) in X/Y/Z grid (Ctrl+D)".into(), has_any_sel && !running_3d, self.dup.open, "Ctrl+D", "Edit", "Transform"),
                            cmd("drop_floor", "Drop Z=0", "nc_drop_floor", "Drop selected part to the build floor (Ctrl+Down)".into(), self.selected.is_some() && !running_3d, false, "Ctrl+Down", "Edit", "Transform"),
                            cmd("align_face", "Align", "nc_align_face", "Select a face on the part to snap its normal to -Z (build floor)".into(), self.selected.is_some() && !running_3d, self.align_face_target.is_some(), "", "Edit", "Transform"),
                            cmd("delete", "Delete", "delete", "Remove selected instance from build (Del)".into(), self.selected.is_some() && !running_3d, false, "Del", "Edit", "Transform"),
                        ],
                    },
                    RibbonGroupSpec {
                        key: "mesh",
                        label: "Mesh",
                        icon: "nc_repair_mesh",
                        tip: "Repair, split shells, merge, or reduce mesh geometry",
                        commands: vec![
                            cmd("repair_mesh", "Repair Mesh", "nc_repair_mesh", "Auto-fix non-manifold edges, holes, and inverted normals on selected part(s)".into(), has_sel && !running_3d, false, "", "Edit", "Mesh"),
                            cmd("shells_to_parts", "Shells to Parts", "nc_shells_to_parts", "Split disconnected STL shells in selected part(s) into separate parts".into(), has_sel && !running_3d, false, "", "Edit", "Mesh"),
                            cmd("merge_parts", "Merge Parts", "nc_merge_parts", "Combine selected parts into a single merged mesh part".into(), self.selected_set.len() >= 2 && !running_3d, false, "", "Edit", "Mesh"),
                            cmd("reduce_mesh", "Reduce", "nc_repair_mesh", "Reduce triangle count of closed mesh(es) using SolidCraft's QEM reducer".into(), can_run, self.reduce_mesh_ui.open, "", "Edit", "Mesh"),
                        ],
                    },
                    RibbonGroupSpec {
                        key: "modify",
                        label: "Modify",
                        icon: "nc_boolean",
                        tip: "Split, boolean, hollow/lattice, compensate, label, and edit meshes",
                        commands: modify,
                    },
                ]
            }
            NestCraftRibbonTab::Nest => {
                let mut auto_nest = Vec::new();
                if caps.nest_2d {
                    auto_nest.push(cmd(
                        "nest_2d",
                        "2D Nesting",
                        "nc_nest_2d",
                        "Configure and run 2D auto-nesting (To Platform or In Place outside platform)".into(),
                        can_run,
                        self.nest2d_dialog_open,
                        "",
                        "Nest",
                        "Auto-Nest",
                    ));
                }
                if caps.nest_3d {
                    auto_nest.push(cmd(
                        "nest_3d",
                        "3D Nesting",
                        "nc_nest_3d",
                        "3D EDT volumetric packing across the build chamber with interlocking protection".into(),
                        can_run,
                        self.nest3d_dialog_open || running_3d,
                        "",
                        "Nest",
                        "Auto-Nest",
                    ));
                }
                if caps.gravity_settle {
                    auto_nest.push(cmd(
                        "gravity_settle",
                        "Gravity Settle",
                        "nc_gravity_settle",
                        "Compact parts downward under physics gravity (V-HACD) preserving clearance and avoiding interlocking".into(),
                        can_run,
                        self.gravity_settle_dialog_open,
                        "",
                        "Nest",
                        "Auto-Nest",
                    ));
                }
                vec![
                    RibbonGroupSpec {
                        key: "auto_nest",
                        label: "Auto-Nest",
                        icon: "nc_nest_3d",
                        tip: "Automatic layout and compaction tools",
                        commands: auto_nest,
                    },
                    RibbonGroupSpec {
                        key: "placement",
                        label: "Placement",
                        icon: "nc_drop_floor",
                        tip: "Quick placement helpers",
                        commands: vec![
                            cmd("drop_floor", "Drop Z=0", "nc_drop_floor", "Drop selected part to the build floor (Ctrl+Down)".into(), self.selected.is_some() && !running_3d, false, "Ctrl+Down", "Nest", "Placement"),
                            cmd("align_face", "Align", "nc_align_face", "Select a face on the part to snap its normal to -Z (build floor)".into(), self.selected.is_some() && !running_3d, self.align_face_target.is_some(), "", "Nest", "Placement"),
                            cmd("duplicate", "Duplicate", "nc_duplicate", "Duplicate selected part(s) in X/Y/Z grid (Ctrl+D)".into(), has_any_sel && !running_3d, self.dup.open, "Ctrl+D", "Nest", "Placement"),
                        ],
                    },
                    RibbonGroupSpec {
                        key: "platform",
                        label: "Platform",
                        icon: "fit",
                        tip: "Configure build platform settings and camera framing",
                        commands: vec![
                            cmd("configure_machine", "Configure Machine", "nc_quoting_db", "Configure dimensions, wall distance, Min Z, and clearance for the active machine".into(), !running_3d, self.custom_machine.open, "", "Nest", "Platform"),
                            cmd("fit_view", "Fit View", "fit", "Reset camera to default isometric build view (F)".into(), true, false, "F", "Nest", "Platform"),
                        ],
                    },
                ]
            }
            NestCraftRibbonTab::Prepare => {
                let mut fixtures = Vec::new();
                if caps.sinterbox {
                    fixtures.push(cmd("sinterbox", "Sinterbox", "nc_sinterbox", "Wrap selected part(s) in a perforated Sinterbox cage with optional 3D label".into(), has_sel && !running_3d, self.sinterbox.open, "", "Prepare", "Fixtures"));
                }
                if caps.sprue_tree {
                    fixtures.push(cmd("sprue_tree", "Sprue Tree", "nc_sprue_tree", "Attach tapered breakaway branches and link parts into a radial Wheel or Tree sprue group".into(), has_sel && !running_3d, self.sprue_ui.open, "", "Prepare", "Fixtures"));
                }
                if caps.amt_hanger {
                    fixtures.push(cmd("amt_hanger", "AMT Hanger", "nc_amt_hanger", "Attach an AMT blast hanger eyelet/hook or multi-part rack bar above selected part(s)".into(), has_sel && !running_3d, self.hanger_ui.open, "", "Prepare", "Fixtures"));
                }
                let mut comp = Vec::new();
                if caps.z_comp {
                    comp.push(cmd("z_comp", "Z-Comp", "nc_z_comp", "Apply Z-Compensation to trim downward-facing over-cured surfaces upward (+Z)".into(), can_run, self.z_comp_ui.open, "", "Prepare", "Compensation"));
                }
                if caps.firewall {
                    let is_farsoon = self.job.machine.is_farsoon();
                    comp.push(cmd(
                        "firewall",
                        "Firewall",
                        "nc_firewall",
                        if is_farsoon {
                            "Generate 1 mm thermal-protection firewall walls along Farsoon bed edges near parts".into()
                        } else {
                            "Firewall is only available for Farsoon build platforms".into()
                        },
                        is_farsoon && can_run,
                        self.firewall_ui.open,
                        "",
                        "Prepare",
                        "Compensation",
                    ));
                }
                comp.push(cmd("labels", "Labels", "nc_labels", "Add extruded or subtracted 3D text labels & running serial numbers".into(), has_sel && !running_3d, self.label_ui.open, "", "Prepare", "Compensation"));
                vec![
                    RibbonGroupSpec {
                        key: "fixtures",
                        label: "Fixtures",
                        icon: "nc_sinterbox",
                        tip: "SLS cages, sprue trees, and finishing hangers",
                        commands: fixtures,
                    },
                    RibbonGroupSpec {
                        key: "compensation",
                        label: "Compensation",
                        icon: "nc_z_comp",
                        tip: "Z-Compensation, Farsoon thermal firewalls, and 3D labels",
                        commands: comp,
                    },
                ]
            }
            NestCraftRibbonTab::Analyze => {
                let mut printability = Vec::new();
                if caps.sla_cavities || caps.sla_overhangs || caps.sla_shadow_area {
                    printability.push(cmd("sla_analysis", "SLA Analysis", "nc_wall_thickness", "Toggle SLA printability panel: sealed cavities, external & inside overhangs (<=60°), and support shadow area".into(), true, self.sla_analysis.open, "", "Analyze", "Printability"));
                    printability.push(cmd("sla_cavities", "Cavities", "nc_shell_lattice", "Toggle 3D translucent highlight for sealed internal resin cavities".into(), true, self.sla_analysis.show_cavities, "", "Analyze", "Printability"));
                    printability.push(cmd("sla_overhangs", "Overhangs", "nc_stair_highlight", "Toggle 3D highlight for external (amber) and self-shadowed inside (crimson) overhangs".into(), true, self.sla_analysis.show_overhangs, "", "Analyze", "Printability"));
                    printability.push(cmd("sla_shadow", "Shadow Area", "nc_slice_dist", "Toggle projected build-plate support shadow footprint overlay".into(), true, self.sla_analysis.show_shadow, "", "Analyze", "Printability"));
                }
                if caps.thermal_map {
                    printability.push(cmd("thermal_map", "Thermal Map", "nc_thermal_map", "Toggle 3D sintered powder-bed thermal density map (20×20×20 mm local density)".into(), true, self.thermal_map_open, "", "Analyze", "Printability"));
                }
                if caps.interlock_check {
                    printability.push(cmd("interlock_check", "Interlock Check", "nc_interlock", "Detect topologically trapped or interlocking parts that cannot separate without colliding".into(), true, self.interlock_check_active, "", "Analyze", "Printability"));
                }
                if caps.z_risk_zone {
                    let z_warn_ok = self.active_machine_z_warning_threshold().is_some();
                    printability.push(cmd("z_risk_zone", "Z Risk Zone", "nc_z_risk_zone", "Toggle the red hatched Z-height risk zone shadow in the 3D viewport".into(), z_warn_ok, z_warn_ok && self.show_z_warning_zone, "", "Analyze", "Printability"));
                }

                let measure_active = self.measure_ui.open
                    && self.measure_ui.mode != crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap;
                let heatmap_active = self.measure_ui.open
                    && self.measure_ui.mode == crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap;

                vec![
                    RibbonGroupSpec {
                        key: "printability",
                        label: "Printability",
                        icon: if self.active_studio == ProcessStudio::Sla { "nc_wall_thickness" } else { "nc_thermal_map" },
                        tip: "Process-specific printability checks",
                        commands: printability,
                    },
                    RibbonGroupSpec {
                        key: "inspect",
                        label: "Inspect",
                        icon: "nc_measure",
                        tip: "Collision, thickness, stair-stepping, slice distribution, measure, and compare",
                        commands: vec![
                            cmd("collision_check", "Collision Check", "nc_collision", "Detect part-to-part collisions & clearance violations with 3D voxel highlight (Ctrl+K)".into(), true, self.collision_check_active, "Ctrl+K", "Analyze", "Inspect"),
                            cmd("wall_thickness", "Wall Thickness", "nc_wall_thickness", "Inspect thin walls below critical process threshold in Measure Studio".into(), has_sel || self.measure_ui.open, heatmap_active, "", "Analyze", "Inspect"),
                            cmd("stair_highlight", "Stair Highlight", "nc_stair_highlight", "Highlight shallow-angle faces prone to layer stair-stepping".into(), true, self.stair.open, "", "Analyze", "Inspect"),
                            cmd("slice_dist", "Slice Dist", "nc_slice_dist", "Toggle collapsible Slice Layer Distribution sidebar (XY area vs Z height)".into(), true, self.slice_dist.open, "", "Analyze", "Inspect"),
                            cmd("measure", "Measure", "nc_measure", "Open isolated Measure Studio for point, edge, circular, and face measurements".into(), has_sel || self.measure_ui.open, measure_active, "", "Analyze", "Inspect"),
                            cmd("compare", "Compare", "nc_compare", "Open isolated Compare Meshes Studio (origin-to-origin, face alignment, deviation heatmap)".into(), has_parts || self.compare_ui.open, self.compare_ui.open, "", "Analyze", "Inspect"),
                        ],
                    },
                ]
            }
            NestCraftRibbonTab::Shop => {
                let sheet_label = match self.active_studio {
                    ProcessStudio::Sls => "Cleaning Sheet",
                    ProcessStudio::Sla => "Wash Sheet",
                };
                let sheet_tip = match self.active_studio {
                    ProcessStudio::Sls => "Generate a printable A4 HTML cleaning sheet with crisp 3D part thumbnails",
                    ProcessStudio::Sla => "Generate a printable A4 HTML SLA wash & cleaning sheet with thumbnails & warning pills",
                };
                vec![
                    RibbonGroupSpec {
                        key: "files_export",
                        label: "Files & Export",
                        icon: "nc_export_stls",
                        tip: "Import parts and export 3MF / individual STL files",
                        commands: vec![
                            cmd("import", "Import", "nc_import_mesh", "Import STL, 3MF, STEP, or Parasolid XT files into the build chamber".into(), self.load_task.is_none() && !running_3d, false, "", "Shop & Export", "Files & Export"),
                            cmd("export_3mf", "Export 3MF", "nc_export_3mf", "Export build job to Production 3MF".into(), has_parts, false, "", "Shop & Export", "Files & Export"),
                            cmd("export_stls", "Export STLs", "nc_export_stls", "Export parts as individual STL files with configurable prefix/suffix".into(), has_parts, self.export_stl.open, "", "Shop & Export", "Files & Export"),
                        ],
                    },
                    RibbonGroupSpec {
                        key: "quoting",
                        label: "Quoting",
                        icon: "nc_report",
                        tip: "Generate build reports, manage quoting DB, search quotes, and log actual build time",
                        commands: vec![
                            cmd("report", "Generate Report", "nc_report", "Generate build report mockup for parts inside the selected machine & material".into(), true, self.report_dialog_open, "", "Shop & Export", "Quoting"),
                            cmd("quoting_db", "Quoting DB", "nc_quoting_db", "Configure persistent quoting rates, inserts, materials, machines, formulas & quantity decay".into(), true, self.quoting_db_dialog_open, "", "Shop & Export", "Quoting"),
                            cmd("find_quote", "Find Quote", "nc_find_quote", "Search configured directories for quote/order folders and open matching jobs".into(), true, self.quote_search.open, "", "Shop & Export", "Quoting"),
                            cmd("log_time", "Log Actual Time", "nc_slice_dist", "Log completed print duration to train the online RL build-time estimator".into(), true, self.log_time_dlg.open, "", "Shop & Export", "Quoting"),
                        ],
                    },
                    RibbonGroupSpec {
                        key: "shop_floor",
                        label: "Shop Floor",
                        icon: "nc_cleaning_sheet",
                        tip: "Cleaning / wash sheets, failed-print inspector, and parts library",
                        commands: vec![
                            cmd("cleaning_sheet", sheet_label, "nc_cleaning_sheet", sheet_tip.into(), has_parts && idle, self.cleaning_sheet_dialog_open, "", "Shop & Export", "Shop Floor"),
                            cmd("failed_print", "Failed Print?", "nc_failed_print", "Inspect a failed/aborted build by Z height to see completed vs reprint parts".into(), !running_3d, self.failed_print.open, "", "Shop & Export", "Shop Floor"),
                            cmd("library", "Library", "nc_library", "Open the Parts Library to build parametric shapes or insert saved STLs".into(), !running_3d, self.library.open, "", "Shop & Export", "Shop Floor"),
                        ],
                    },
                ]
            }
        }
    }

    #[cfg(test)]
    pub(crate) fn visible_ribbon_command_ids(&self) -> Vec<&'static str> {
        let mut ids = Vec::new();
        for &tab in NestCraftRibbonTab::visible_for(self.active_studio) {
            for group in self.build_tab_groups(tab) {
                for c in group.commands {
                    if !ids.contains(&c.id) {
                        ids.push(c.id);
                    }
                }
            }
        }
        ids
    }

    fn all_searchable_commands(&self) -> Vec<RibbonCmd> {
        let mut out = Vec::new();
        let mut seen = std::collections::HashSet::new();
        for &tab in NestCraftRibbonTab::visible_for(self.active_studio) {
            for group in self.build_tab_groups(tab) {
                for c in group.commands {
                    if seen.insert(c.id) {
                        out.push(c);
                    }
                }
            }
        }
        out
    }

    fn run_ribbon_command(&mut self, ctx: &egui::Context, id: &str) {
        match id {
            "open_bed" => {
                if let Some(path) = rfd::FileDialog::new()
                    .add_filter("NestCraft Bed", &["nestc"])
                    .pick_file()
                {
                    self.start_import_files(vec![path], ctx);
                }
            }
            "save_bed" => self.trigger_save_bed(ctx),
            "import" => {
                if let Some(paths) = rfd::FileDialog::new()
                    .add_filter(
                        "3D Part / Project",
                        &["stl", "STL", "3mf", "3MF", "step", "STEP", "stp", "STP", "x_t", "X_T", "p_t", "P_T", "nestc"],
                    )
                    .pick_files()
                {
                    self.start_import_files(paths, ctx);
                }
            }
            "export_3mf" => {
                if let Some(path) = rfd::FileDialog::new()
                    .add_filter("3MF", &["3mf"])
                    .set_file_name(self.default_save_filename("3mf"))
                    .save_file()
                {
                    self.export_threemf_file(&path);
                }
            }
            "export_stls" => {
                self.export_stl.selected_only = !self.selected_set.is_empty();
                self.export_stl.collision_error = None;
                self.export_stl.open = true;
            }
            "move" => self.open_move_dialog(),
            "scale" => self.open_scale_dialog(),
            "duplicate" => self.open_duplicate_dialog(),
            "drop_floor" => self.drop_selected_to_floor(),
            "align_face" => {
                if let Some(sel) = self.selected {
                    if self.align_face_target.is_some() {
                        self.clear_align_face_mode();
                    } else {
                        self.start_align_face_mode(sel);
                    }
                }
            }
            "delete" => self.delete_selected(),
            "repair_mesh" => self.repair_selected_parts(),
            "shells_to_parts" => {
                let ids: Vec<InstanceId> = self.selected_set.iter().copied().collect();
                self.request_shells_to_parts(ids);
            }
            "merge_parts" => self.request_merge_selected_parts(),
            "reduce_mesh" => {
                if self.reduce_mesh_ui.open {
                    self.reduce_mesh_ui.open = false;
                } else {
                    self.open_reduce_mesh_dialog();
                }
            }
            "split_part" => {
                if self.split_ui.open {
                    self.close_split_dialog();
                } else {
                    self.open_split_dialog();
                }
            }
            "boolean" => self.open_boolean_dialog(),
            "shell" => self.open_shell_dialog(),
            "z_comp" => {
                if self.z_comp_ui.open {
                    self.z_comp_ui.open = false;
                } else {
                    self.open_z_comp_dialog();
                }
            }
            "labels" => self.open_labels_dialog(),
            "edit_mesh" => {
                if self.edit_mesh_ui.open {
                    self.close_active_studio();
                } else {
                    self.open_edit_mesh_dialog();
                }
            }
            "move_face" => {
                if self.move_face_ui.open {
                    self.close_active_studio();
                } else {
                    self.open_move_face_dialog();
                }
            }
            "firewall" => {
                if self.firewall_ui.open {
                    self.close_firewall_dialog();
                } else {
                    self.open_firewall_dialog();
                }
            }
            "nest_2d" => self.open_nest2d_dialog(),
            "nest_3d" => self.open_nest3d_dialog(),
            "gravity_settle" => self.open_gravity_settle_dialog(),
            "configure_machine" => self.open_custom_platform_dialog(),
            "fit_view" => self.camera = self.default_camera_for_job(),
            "sinterbox" => self.open_sinterbox_dialog(),
            "sprue_tree" => self.open_sprue_studio(),
            "amt_hanger" => self.open_amt_hanger_dialog(),
            "sla_analysis" => {
                self.sla_analysis.open = !self.sla_analysis.open;
                if self.sla_analysis.open
                    && self.sla_analysis.report.is_none()
                    && !self.job.instances.is_empty()
                {
                    self.start_sla_analysis(false);
                }
            }
            "sla_cavities" => {
                self.sla_analysis.show_cavities = !self.sla_analysis.show_cavities;
                self.rebuild_analysis_overlay();
            }
            "sla_overhangs" => {
                self.sla_analysis.show_overhangs = !self.sla_analysis.show_overhangs;
                self.rebuild_analysis_overlay();
            }
            "sla_shadow" => {
                self.sla_analysis.show_shadow = !self.sla_analysis.show_shadow;
                self.rebuild_analysis_overlay();
            }
            "thermal_map" => self.toggle_thermal_map(),
            "interlock_check" => self.toggle_interlock_check(),
            "z_risk_zone" => self.toggle_z_warning_zone(),
            "collision_check" => self.toggle_collision_check(),
            "wall_thickness" => {
                let heatmap_active = self.measure_ui.open
                    && self.measure_ui.mode == crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap;
                if heatmap_active {
                    self.close_measure_studio();
                } else {
                    self.open_measure_studio(Some(
                        crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap,
                    ));
                }
            }
            "stair_highlight" => self.toggle_stair_highlight(),
            "slice_dist" => {
                self.slice_dist.open = !self.slice_dist.open;
                if self.slice_dist.open {
                    self.start_slice_distribution();
                }
            }
            "measure" => {
                let measure_active = self.measure_ui.open
                    && self.measure_ui.mode != crate::ui_modals::measure::MeasureToolMode::ThicknessHeatmap;
                if measure_active {
                    self.close_measure_studio();
                } else {
                    self.open_measure_studio(None);
                }
            }
            "compare" => {
                if self.compare_ui.open {
                    self.close_compare_studio();
                } else {
                    self.open_compare_studio();
                }
            }
            "report" => self.open_report_dialog(),
            "quoting_db" => self.open_quoting_db_dialog(),
            "find_quote" => self.open_quote_search_dialog(),
            "log_time" => self.open_log_time_dialog(),
            "cleaning_sheet" => self.open_cleaning_sheet_dialog(false),
            "failed_print" => self.open_failed_print_dialog(),
            "library" => self.open_library_dialog(),
            _ => {}
        }
    }

    pub(crate) fn draw_app_bar(&mut self, ui: &mut egui::Ui, ctx: &egui::Context, t: &Tokens) {
        let running_3d = self.is_nest3d_running();
        let brand_tex = self.ensure_brand_texture(ctx);
        let current_ver = crate::update::current_version();

        let dark = solidcraft_theme::is_dark();
        let pal = AppBarPalette::from_tokens(t, dark);

        show_edge_panel(
            ui,
            Surface::Chrome,
            "nc_app_bar",
            Edge::Top,
            pal.bg,
            |p, _f| {
                let frame = egui::Frame::NONE.fill(pal.bg);
                (p.exact_size(APP_BAR_HEIGHT).resizable(false), frame)
            },
            |ui| {
                let bar_rect = ui.max_rect();
                ui.painter().hline(
                    bar_rect.x_range(),
                    bar_rect.bottom() - 0.5,
                    egui::Stroke::new(1.0, pal.sep),
                );

                let fullscreen = ctx.input(|i| i.viewport().fullscreen.unwrap_or(false));
                let chrome = window_chrome::TitleBar {
                    traffic_lights: cfg!(target_os = "macos") && !fullscreen,
                    caption_buttons: !cfg!(target_os = "macos"),
                    hide_caption_buttons: false,
                };
                let layout = chrome.layout(bar_rect);
                if let Some(drag) = layout.drag {
                    window_chrome::drag_area(ui, drag);
                }
                let content = layout.content;
                let inner = egui::Rect::from_min_max(
                    egui::pos2(content.left() + t.space_6, content.top()),
                    egui::pos2((content.right() - t.space_6).max(content.left()), content.bottom()),
                );
                ui.scope_builder(egui::UiBuilder::new().max_rect(inner), |ui| {
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.spacing_mut().item_spacing.x = t.space_4;

                        // 1. Update pill (always pinned on the far right).
                        let has_offer = self.updater.offered().is_some();
                        let (update_label, update_tip) = if let Some(rel) = self.updater.offered() {
                            (
                                format!("Update to {}", rel.version),
                                format!(
                                    "NestCraft {} is available (installed: v{current_ver}) — click to view release notes and update",
                                    rel.version
                                ),
                            )
                        } else if matches!(self.updater.status, crate::update::Status::Checking) {
                            (
                                "Checking...".to_owned(),
                                format!("Checking for NestCraft updates (installed: v{current_ver})"),
                            )
                        } else {
                            (
                                "Check for Updates".to_owned(),
                                format!("Check for NestCraft updates and configure update settings (installed: v{current_ver})"),
                            )
                        };
                        let chip_w = app_bar::chip_width(ui.ctx(), Some(&update_label)).ceil();
                        let (chip_rect, chip_resp) = ui.allocate_exact_size(
                            egui::vec2(chip_w, app_bar::PILL_HEIGHT),
                            egui::Sense::click(),
                        );
                        let (update_fill, update_ink, lift) = if has_offer {
                            (t.accent, t.on_accent, if chip_resp.hovered() { 1.0 } else { 0.0 })
                        } else {
                            (
                                if chip_resp.hovered() { pal.hover } else { pal.subtle },
                                pal.ink,
                                0.0,
                            )
                        };
                        app_bar::paint_chip_with_ink(
                            ui,
                            chip_rect,
                            update_fill,
                            update_ink,
                            "update",
                            Some(&update_label),
                            lift,
                            0.0,
                        );
                        if chip_resp.backing_on_hover_text(update_tip).clicked() {
                            if has_offer
                                || matches!(self.updater.status, crate::update::Status::Checking)
                            {
                                self.updater.open = !self.updater.open;
                            } else {
                                self.updater.check_now(ctx);
                            }
                        }

                        // 2. Version label.
                        let ver_text = format!("v{current_ver}");
                        let ver_galley = ui.painter().layout_no_wrap(
                            ver_text.clone(),
                            egui::FontId::monospace(t.font_small),
                            pal.dim,
                        );
                        let (ver_rect, ver_resp) = ui.allocate_exact_size(
                            egui::vec2(ver_galley.size().x + 6.0, app_bar::ITEM_HEIGHT),
                            egui::Sense::hover(),
                        );
                        ui.painter().galley(
                            egui::pos2(ver_rect.center().x - ver_galley.size().x * 0.5, ver_rect.center().y - ver_galley.size().y * 0.5),
                            ver_galley,
                            pal.dim,
                        );
                        ver_resp.backing_on_hover_text(format!("Installed NestCraft version: {ver_text}"));

                        // 3. Help / Shortcuts button.
                        let help_open = self.ribbon.help_menu.is_some();
                        let help_resp = app_bar_icon_button(ui, &pal, "nc_help", "help", true, help_open, "Keyboard shortcuts & NestCraft info");
                        if help_resp.clicked() {
                            let mut slot = self.ribbon.help_menu;
                            self.toggle_popup_flag(ctx, &mut slot, help_resp.rect);
                            self.ribbon.help_menu = slot;
                        }

                        // 4. Light / Dark theme toggle (Light Mode is default).
                        if app_bar_icon_button(
                            ui,
                            &pal,
                            "nc_theme_toggle",
                            if dark { "render_sun" } else { "moon" },
                            true,
                            false,
                            if dark { "Switch to Light Mode" } else { "Switch to Dark Mode" },
                        )
                        .clicked()
                        {
                            solidcraft_theme::set_dark(!dark);
                            solidcraft_theme::apply(ctx);
                            self.mark_dirty();
                        }

                        app_bar_separator(ui, &pal);

                        // 5. Compact Machine Selector dropdown (replaces wide 7-slot horizontal button strip).
                        let active_idx = self.active_machine_slot.min(self.machine_presets.len().saturating_sub(1));
                        let custom_slot = self.custom_machine_slot();
                        let machine_label = self
                            .machine_presets
                            .get(active_idx)
                            .map(|p| p.short_label(active_idx == custom_slot))
                            .unwrap_or_else(|| self.job.machine.name().to_owned());
                        let machine_state = self.machine_ping.state(active_idx);
                        let dot = ping_dot_color(t, machine_state);
                        let m_font = egui::FontId::proportional(t.font_label);
                        let m_galley = ui.painter().layout_no_wrap(machine_label, m_font, pal.ink);
                        let dot_w = if dot.is_some() { 12.0 } else { 0.0 };
                        let m_w = (dot_w + m_galley.size().x + 26.0).ceil();
                        let (m_rect, m_resp) = ui.allocate_exact_size(
                            egui::vec2(m_w, app_bar::ITEM_HEIGHT),
                            egui::Sense::click(),
                        );
                        let m_open = self.ribbon.machine_menu.is_some();
                        if m_open {
                            ui.painter().rect_filled(m_rect, app_bar::ITEM_RADIUS, pal.active);
                        } else if m_resp.hovered() && !running_3d {
                            ui.painter().rect_filled(m_rect, app_bar::ITEM_RADIUS, pal.hover);
                        } else {
                            ui.painter().rect_filled(m_rect, app_bar::ITEM_RADIUS, pal.subtle);
                        }
                        let mut mx = m_rect.left() + t.space_8;
                        if let Some(c) = dot {
                            ui.painter().circle_filled(egui::pos2(mx + 3.5, m_rect.center().y), 3.5, c);
                            mx += 12.0;
                        }
                        ui.painter().galley(
                            egui::pos2(mx, m_rect.center().y - m_galley.size().y * 0.5),
                            m_galley,
                            pal.ink,
                        );
                        ribbon::dropdown_arrow(
                            ui.painter(),
                            egui::pos2(m_rect.right() - 10.0, m_rect.center().y + 0.5),
                            pal.dim,
                        );
                        let m_tip = self
                            .machine_presets
                            .get(active_idx)
                            .map(|p| machine_status_tooltip(&p.name, p.ip_address.as_deref(), machine_state))
                            .unwrap_or_else(|| "Select active build platform".to_owned());
                        let m_resp = m_resp.backing_on_hover_text(m_tip);
                        if m_resp.clicked() && !running_3d {
                            let mut slot = self.ribbon.machine_menu;
                            self.toggle_popup_flag(ctx, &mut slot, m_rect);
                            self.ribbon.machine_menu = slot;
                        }
                        if m_resp.secondary_clicked() {
                            self.machine_ping.force_refresh();
                        }

                        // Left side + reserved middle document-tab span.
                        let remaining_w = ui.available_width().max(0.0);
                        let remaining_rect = egui::Rect::from_min_size(
                            egui::pos2(inner.left(), inner.top()),
                            egui::vec2(remaining_w, inner.height()),
                        );
                        ui.scope_builder(egui::UiBuilder::new().max_rect(remaining_rect), |ui| {
                            ui.set_clip_rect(remaining_rect);
                            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| {
                                ui.spacing_mut().item_spacing.x = t.space_4;

                                // Brand mark + NestCraft name (theme-aware ink).
                                let brand_w = 104.0;
                                let (brand_rect, _) = ui.allocate_exact_size(
                                    egui::vec2(brand_w, app_bar::ITEM_HEIGHT),
                                    egui::Sense::hover(),
                                );
                                let mark_rect = egui::Rect::from_center_size(
                                    egui::pos2(brand_rect.left() + 14.0, brand_rect.center().y),
                                    egui::vec2(20.0, 20.0),
                                );
                                if let Some(tid) = brand_tex {
                                    ui.painter().image(
                                        tid,
                                        mark_rect,
                                        egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)),
                                        egui::Color32::WHITE,
                                    );
                                } else {
                                    icons::paint_icon(ui.painter(), mark_rect, "nc_nest_3d", 1.0);
                                }
                                ui.painter().text(
                                    egui::pos2(mark_rect.right() + t.space_8, brand_rect.center().y),
                                    egui::Align2::LEFT_CENTER,
                                    "NestCraft",
                                    solidcraft_ui_kit::type_face::semibold(t.font_heading),
                                    pal.ink,
                                );

                                app_bar_separator(ui, &pal);

                                // File menu button.
                                let file_open = self.ribbon.file_menu.is_some();
                                let file_resp = app_bar_text_button(
                                    ui,
                                    t,
                                    &pal,
                                    "nc_file",
                                    "File ▾",
                                    None,
                                    !running_3d,
                                    file_open,
                                    "Open, Recent, Import, Save, and Export commands",
                                );
                                if file_resp.clicked() && !running_3d {
                                    let mut slot = self.ribbon.file_menu;
                                    self.toggle_popup_flag(ctx, &mut slot, file_resp.rect);
                                    self.ribbon.file_menu = slot;
                                }

                                // Save / Undo / Redo quick-access icons.
                                let save_tip = "Save current bed, parts, and settings as .nestc (Ctrl+Shift+S)";
                                if app_bar_icon_button(ui, &pal, "nc_save", "save", self.save_task.is_none() && !running_3d, false, save_tip).clicked()
                                    && self.save_task.is_none()
                                    && !running_3d
                                {
                                    self.trigger_save_bed(ctx);
                                }
                                if app_bar_icon_button(ui, &pal, "nc_undo", "undo", !self.undo_stack.is_empty() && !running_3d, false, "Undo (Ctrl+Z)").clicked()
                                    && !self.undo_stack.is_empty()
                                    && !running_3d
                                {
                                    self.undo();
                                }
                                if app_bar_icon_button(ui, &pal, "nc_redo", "redo", !self.redo_stack.is_empty() && !running_3d, false, "Redo (Ctrl+Y)").clicked()
                                    && !self.redo_stack.is_empty()
                                    && !running_3d
                                {
                                    self.redo();
                                }

                                app_bar_separator(ui, &pal);

                                // 1-click Export STLs action (always visible in the App Bar).
                                let can_export = !self.job.instances.is_empty();
                                if app_bar_text_button(
                                    ui,
                                    t,
                                    &pal,
                                    "nc_export_stls_bar",
                                    "Export STLs",
                                    Some("nc_export_stls"),
                                    can_export,
                                    self.export_stl.open,
                                    "Export parts as individual STL files with configurable prefix/suffix",
                                )
                                .clicked()
                                    && can_export
                                {
                                    self.run_ribbon_command(ctx, "export_stls");
                                }

                                // Middle reserved document-tab span: single active bed chip + unsaved dot (●).
                                let tab_avail = ui.available_width();
                                if tab_avail >= 80.0 {
                                    ui.add_space(t.space_6);
                                    let tab_label = self.active_bed_tab_label();
                                    let font = egui::FontId::proportional(t.font_small);
                                    let tg = ui.painter().layout_no_wrap(tab_label, font, pal.ink);
                                    let tw = (tg.size().x + t.space_16 + 4.0).min((tab_avail - 8.0).max(60.0));
                                    let (tr, tresp) = ui.allocate_exact_size(
                                        egui::vec2(tw, (app_bar::ITEM_HEIGHT - 2.0).max(20.0)),
                                        egui::Sense::hover(),
                                    );
                                    ui.painter().rect(
                                        tr,
                                        app_bar::ITEM_RADIUS,
                                        pal.tab_fill,
                                        egui::Stroke::new(1.0, pal.tab_stroke),
                                        egui::StrokeKind::Inside,
                                    );
                                    let text_clip = tr.shrink2(egui::vec2(t.space_8, 0.0));
                                    let painter = ui.painter().with_clip_rect(text_clip);
                                    painter.galley(
                                        egui::pos2(text_clip.left(), tr.center().y - tg.size().y * 0.5),
                                        tg,
                                        pal.ink,
                                    );
                                    let tip = if self.is_bed_dirty() {
                                        "Active bed (unsaved changes) — reserved slot for future multi-bed file tabs"
                                    } else {
                                        "Active bed — reserved slot for future multi-bed file tabs"
                                    };
                                    tresp.backing_on_hover_text(tip);
                                }
                            });
                        });
                    });
                });

                let window_action = if chrome.shows_caption_buttons() {
                    draw_themed_caption_buttons(ui, bar_rect, t, &pal)
                } else {
                    None
                };
                if let Some(action) = window_action {
                    action.send(ctx);
                }
            },
        );
    }

    pub(crate) fn draw_workspace_and_ribbon(&mut self, ui: &mut egui::Ui, ctx: &egui::Context, t: &Tokens) {
        let studio = self.active_studio;
        let accent = studio_accent(t, studio);
        let folded = self.ribbon.folded;
        let ribbon_h = if folded {
            ribbon::TAB_ROW_HEIGHT
        } else {
            ribbon::TAB_ROW_HEIGHT + ribbon::GROUP_HEIGHT
        };

        // Clamp active tab if switching/restoring landed on an invisible tab.
        let visible_tabs = NestCraftRibbonTab::visible_for(studio);
        if !visible_tabs.contains(&self.ribbon.active_tab) {
            self.ribbon.active_tab = NestCraftRibbonTab::Edit;
        }

        let mut clicked_tab: Option<NestCraftRibbonTab> = None;
        let mut toggle_fold = false;
        let mut run_cmd: Option<String> = None;
        let mut open_group: Option<(&'static str, egui::Rect)> = None;
        let mut ws_click = None;
        let mut search_rect_out = None;

        show_edge_panel(
            ui,
            Surface::Chrome,
            "nc_workspace_ribbon",
            Edge::Top,
            t.toolbar,
            |p, _f| {
                let frame = egui::Frame::NONE.fill(t.toolbar);
                (p.exact_size(ribbon_h).resizable(false), frame)
            },
            |ui| {
                let full_rect = ui.max_rect();
                ui.painter().hline(
                    full_rect.x_range(),
                    full_rect.bottom() - 0.5,
                    t.secondary_border(t.border),
                );

                // Left workspace switcher card (88 px).
                let ws_rect = egui::Rect::from_min_size(
                    full_rect.left_top(),
                    egui::vec2(WORKSPACE_WIDTH.min(full_rect.width()), full_rect.height()),
                );
                let sw = app_bar::Switcher {
                    name: studio.label(),
                    caption: "Workspace",
                    icon: match studio {
                        ProcessStudio::Sls => "nc_nest_3d",
                        ProcessStudio::Sla => "nc_z_comp",
                    },
                    tip: "Switch workspace between SLS Studio and SLA Studio (keeps independent beds)",
                    open: self.ribbon.workspace_menu.is_some(),
                    floating: false,
                    labels: true,
                    folded,
                    stage: false,
                    accent: accent.color,
                    handle_rect: "nc:workspace:rect",
                    handle_target: "nc:workspace:target",
                };
                ws_click = Some((app_bar::switcher(ui, &sw, ws_rect), ws_rect));

                // Right column: Tab row + (when unfolded) Ribbon panel row.
                let body_left = ws_rect.right();
                let tab_rect = egui::Rect::from_min_max(
                    egui::pos2(body_left, full_rect.top()),
                    egui::pos2(full_rect.right(), full_rect.top() + ribbon::TAB_ROW_HEIGHT),
                );
                let tabs_vec: Vec<ribbon::Tab<'_>> = visible_tabs
                    .iter()
                    .map(|&tb| ribbon::Tab {
                        id: tb.id(),
                        label: tb.label(),
                        accent,
                        contextual: false,
                        aliases: &[],
                    })
                    .collect();
                let tabs_data = ribbon::Tabs {
                    tabs: tabs_vec,
                    active: self.ribbon.active_tab.id(),
                    add: None,
                    menu_open_from: &|_| false,
                    search_width: 190.0,
                    fold_search: true,
                    buttons: Vec::new(),
                    floating: false,
                    underline: None,
                    handles: TAB_HANDLES,
                };
                let tabs_out = ribbon::tabs(ui, &tabs_data, tab_rect);
                for action in tabs_out.actions {
                    if let ribbon::TabAction::Select { index, already } = action {
                        if already {
                            toggle_fold = true;
                        } else if let Some(&tb) = visible_tabs.get(index) {
                            clicked_tab = Some(tb);
                        }
                    }
                }

                // Command search field inside tabs_out.search.
                if tabs_out.search.width() >= 28.0 {
                    search_rect_out = Some(tabs_out.search);
                    ui.scope_builder(egui::UiBuilder::new().max_rect(tabs_out.search), |ui| {
                        let srect = tabs_out.search;
                        let is_compact = srect.width() < 70.0;
                        if is_compact {
                            let resp = ui.interact(srect, ui.make_persistent_id("nc_cmd_search_compact"), egui::Sense::click());
                            ui.painter().rect_filled(srect, t.control_radius, t.control_fill);
                            let icon_r = egui::Rect::from_center_size(srect.center(), egui::vec2(14.0, 14.0));
                            icons::paint_ink(ui.painter(), icon_r, "search", t.text_dim);
                            if resp.backing_on_hover_text("Search commands").clicked() {
                                self.ribbon.search_focused = true;
                            }
                        } else {
                            let edit = egui::TextEdit::singleline(&mut self.ribbon.search_query)
                                .hint_text("Search commands")
                                .font(egui::FontId::proportional(t.font_small))
                                .desired_width((srect.width() - 22.0).max(20.0))
                                .margin(egui::Margin::symmetric(6, 2));
                            let resp = ui.add_sized(srect.size(), edit);
                            t.input_bevel(ui, &resp);
                            if resp.gained_focus() {
                                self.ribbon.search_focused = true;
                            }
                            if resp.lost_focus() && self.ribbon.search_query.is_empty() {
                                self.ribbon.search_focused = false;
                            }
                            if self.ribbon.search_query.is_empty() {
                                let icon_r = egui::Rect::from_center_size(
                                    egui::pos2(srect.right() - 12.0, srect.center().y),
                                    egui::vec2(12.0, 12.0),
                                );
                                icons::paint_ink(ui.painter(), icon_r, "search", t.text_dim);
                            }
                        }
                    });
                }

                // Unfolded ribbon body row.
                if !folded {
                    let row_rect = egui::Rect::from_min_max(
                        egui::pos2(body_left, tab_rect.bottom()),
                        full_rect.right_bottom(),
                    );
                    let specs = self.build_tab_groups(self.ribbon.active_tab);
                    let groups: Vec<ribbon::Group<'_>> = specs
                        .iter()
                        .map(|g| {
                            let buttons: Vec<ribbon::Button<'_>> = g
                                .commands
                                .iter()
                                .map(|c| {
                                    let width = ribbon::button_width(ui.painter(), c.label);
                                    ribbon::Button {
                                        id: c.id,
                                        run: c.id,
                                        label: c.label,
                                        name: c.label,
                                        icon: c.icon,
                                        size: ribbon::ButtonSize {
                                            width,
                                            min_width: ribbon::BUTTON_MIN_WIDTH,
                                        },
                                        enabled: c.enabled,
                                        planned: false,
                                        pressed: c.pressed,
                                        exit: false,
                                        split: None,
                                        app_paints: false,
                                        covers: &[],
                                    }
                                })
                                .collect();
                            let more: Vec<Item> = g
                                .commands
                                .iter()
                                .map(|c| {
                                    let mut item = Item::action(c.id, c.label, c.icon).on(c.enabled);
                                    if !c.shortcut.is_empty() {
                                        item = item.key(c.shortcut);
                                    }
                                    if c.pressed {
                                        item = item.checked(true);
                                    }
                                    item
                                })
                                .collect();
                            let command_ids: Vec<&'static str> = g.commands.iter().map(|c| c.id).collect();
                            let is_open = self.ribbon.open_group.is_some_and(|(k, _)| k == g.key);
                            ribbon::Group {
                                key: g.key,
                                name: g.label,
                                label: g.label,
                                tip: g.tip,
                                buttons,
                                cells: Vec::new(),
                                commands: command_ids,
                                icon: Some(g.icon),
                                enabled: true,
                                open: is_open,
                                running: None,
                                more,
                            }
                        })
                        .collect();
                    let row = ribbon::Row {
                        groups,
                        labels: true,
                        small_icons: false,
                        accent,
                        exit: false,
                        reveal: None,
                        more_tip: "More command groups",
                        handles: RIBBON_HANDLES,
                    };
                    let out = ribbon::show(ui, &row, row_rect, &mut |_| None);
                    for btn in &out.buttons {
                        if let Some(cmd) = specs.get(btn.group).and_then(|g| g.commands.get(btn.index)) {
                            let tip = if cmd.shortcut.is_empty() {
                                cmd.tip.clone()
                            } else {
                                format!("{} ({})", cmd.tip, cmd.shortcut)
                            };
                            btn.response.clone().backing_on_hover_text(tip);
                        }
                    }
                    for action in out.actions {
                        match action {
                            ribbon::Action::Run { id, .. } => {
                                run_cmd = Some(id);
                            }
                            ribbon::Action::Section { group } | ribbon::Action::Open { group } => {
                                if let Some(spec) = specs.get(group)
                                    && let Some(gout) = out.groups.iter().find(|go| go.group == group)
                                {
                                    open_group = Some((spec.key, gout.label));
                                }
                            }
                            ribbon::Action::Menu { .. } | ribbon::Action::Drop { .. } => {}
                        }
                    }
                }
            },
        );

        self.ribbon.search_rect = search_rect_out;

        if let Some((click, ws_rect)) = ws_click
            && click.picked
        {
            let mut slot = self.ribbon.workspace_menu;
            self.toggle_popup_flag(ctx, &mut slot, ws_rect);
            self.ribbon.workspace_menu = slot;
        }
        if toggle_fold {
            self.ribbon.folded = !self.ribbon.folded;
            self.ribbon.open_group = None;
        } else if let Some(tb) = clicked_tab {
            self.ribbon.active_tab = tb;
            self.ribbon.folded = false;
            self.ribbon.open_group = None;
        }
        if let Some((key, rect)) = open_group {
            let was_same = self.ribbon.open_group.is_some_and(|(k, _)| k == key);
            self.ribbon.close_all_popups();
            if !was_same {
                self.ribbon.open_group = Some((key, rect));
                self.ribbon.popup_opened_pass = ctx.cumulative_pass_nr();
            }
        }
        if let Some(cmd_id) = run_cmd {
            self.ribbon.close_all_popups();
            self.run_ribbon_command(ctx, &cmd_id);
        }

        // Draw anchored popups after the bar panels so they float above the viewport.
        self.draw_ribbon_popups(ctx, t);
    }

    fn draw_ribbon_popups(&mut self, ctx: &egui::Context, t: &Tokens) {
        let can_dismiss = ctx.cumulative_pass_nr() != self.ribbon.popup_opened_pass;
        let screen = ctx.content_rect();
        let running_3d = self.is_nest3d_running();

        // 1. Workspace Switcher menu (SLS | SLA).
        if let Some(anchor) = self.ribbon.workspace_menu {
            let width = 230.0;
            let pos = popup_pos_below(anchor, width, screen);
            let busy = running_3d
                || self.load_task.is_some()
                || self.save_task.is_some()
                || self.calc_task.is_some();
            let mut pick_studio: Option<ProcessStudio> = None;
            let area = egui::Area::new(egui::Id::unique("nc_popup_workspace"))
                .order(egui::Order::Foreground)
                .fixed_pos(pos)
                .show(ctx, |ui| {
                    popup_frame().show(ui, |ui| {
                        ui.set_width(width - 14.0);
                        for st in ProcessStudio::ALL {
                            let active = self.active_studio == st;
                            let desc = match st {
                                ProcessStudio::Sls => "SLS Studio — Powder Bed",
                                ProcessStudio::Sla => "SLA Studio — Resin Vat / Plate",
                            };
                            let icon = match st {
                                ProcessStudio::Sls => "nc_nest_3d",
                                ProcessStudio::Sla => "nc_z_comp",
                            };
                            if popup_row(ui, t, Some(icon), desc, if active { "Active" } else { "" }, !busy, active, None)
                                .clicked()
                                && !busy
                            {
                                pick_studio = Some(st);
                            }
                        }
                    });
                });
            if let Some(st) = pick_studio {
                self.ribbon.close_all_popups();
                self.switch_studio(st);
            } else if can_dismiss && area.response.clicked_elsewhere() {
                self.ribbon.workspace_menu = None;
            }
        }

        // 2. File menu.
        if let Some(anchor) = self.ribbon.file_menu {
            let width = 250.0;
            let pos = popup_pos_below(anchor, width, screen);
            let mut action: Option<&'static str> = None;
            let mut open_recent: Option<std::path::PathBuf> = None;
            let mut clear_recent = false;
            let recent_copy = self.recent_jobs.clone();
            let area = egui::Area::new(egui::Id::unique("nc_popup_file"))
                .order(egui::Order::Foreground)
                .fixed_pos(pos)
                .show(ctx, |ui| {
                    popup_frame().show(ui, |ui| {
                        ui.set_width(width - 14.0);
                        if popup_row(ui, t, Some("nc_open_bed"), "Open Bed...", "", self.load_task.is_none() && !running_3d, false, None).clicked()
                            && self.load_task.is_none()
                            && !running_3d
                        {
                            action = Some("open_bed");
                        }
                        if popup_row(ui, t, Some("nc_import_mesh"), "Import Parts...", "", self.load_task.is_none() && !running_3d, false, None).clicked()
                            && self.load_task.is_none()
                            && !running_3d
                        {
                            action = Some("import");
                        }
                        if popup_row(ui, t, Some("nc_save_bed"), "Save Bed", "Ctrl+Shift+S", self.save_task.is_none() && !running_3d, false, None).clicked()
                            && self.save_task.is_none()
                            && !running_3d
                        {
                            action = Some("save_bed");
                        }
                        ui.separator();
                        let has_parts = !self.job.instances.is_empty();
                        if popup_row(ui, t, Some("nc_export_3mf"), "Export 3MF...", "", has_parts, false, None).clicked() && has_parts {
                            action = Some("export_3mf");
                        }
                        if popup_row(ui, t, Some("nc_export_stls"), "Export STLs...", "", has_parts, false, None).clicked() && has_parts {
                            action = Some("export_stls");
                        }
                        if !recent_copy.is_empty() {
                            ui.separator();
                            ui.label(egui::RichText::new("Recent Beds").size(t.font_small).color(t.form_dim));
                            for p in recent_copy.iter().take(6) {
                                let label = p.file_name().and_then(|s| s.to_str()).unwrap_or("bed.nestc");
                                if popup_row(ui, t, None, label, "", self.load_task.is_none() && !running_3d, false, None)
                                    .on_hover_text(p.display().to_string())
                                    .clicked()
                                    && self.load_task.is_none()
                                    && !running_3d
                                {
                                    open_recent = Some(p.clone());
                                }
                            }
                            if popup_row(ui, t, None, "Clear Recent", "", true, false, None).clicked() {
                                clear_recent = true;
                            }
                        }
                    });
                });
            if let Some(cmd) = action {
                self.ribbon.close_all_popups();
                self.run_ribbon_command(ctx, cmd);
            } else if let Some(path) = open_recent {
                self.ribbon.close_all_popups();
                self.start_import_files(vec![path], ctx);
            } else if clear_recent {
                self.ribbon.close_all_popups();
                self.recent_jobs.clear();
                if let Some(dir) = nestcraft_data_dir() {
                    let _ = save_recent_jobs_to_dir(&dir, &self.recent_jobs);
                }
            } else if can_dismiss && area.response.clicked_elsewhere() {
                self.ribbon.file_menu = None;
            }
        }

        // 3. Machine selector popup.
        if let Some(anchor) = self.ribbon.machine_menu {
            let width = 260.0;
            let pos = popup_pos_below(anchor, width, screen);
            let custom_slot = self.custom_machine_slot();
            let active = self.active_machine_slot.min(self.machine_presets.len().saturating_sub(1));
            let mut pick_slot: Option<usize> = None;
            let mut open_cfg = false;
            let mut refresh_ping = false;
            let area = egui::Area::new(egui::Id::unique("nc_popup_machine"))
                .order(egui::Order::Foreground)
                .fixed_pos(pos)
                .show(ctx, |ui| {
                    popup_frame().show(ui, |ui| {
                        ui.set_width(width - 14.0);
                        ui.label(
                            egui::RichText::new(format!("{} Machines", self.active_studio.label()))
                                .size(t.font_small)
                                .color(t.form_dim),
                        );
                        for (i, preset) in self.machine_presets.iter().enumerate() {
                            let state = self.machine_ping.state(i);
                            let dot = ping_dot_color(t, state);
                            let label = preset.short_label(i == custom_slot);
                            let dims = format!(
                                "{:.0}×{:.0}×{:.0}",
                                preset.size_mm[0], preset.size_mm[1], preset.size_mm[2]
                            );
                            let tip = machine_status_tooltip(&preset.name, preset.ip_address.as_deref(), state);
                            if popup_row(ui, t, None, &label, &dims, !running_3d, i == active, dot)
                                .on_hover_text(tip)
                                .clicked()
                                && !running_3d
                            {
                                pick_slot = Some(i);
                            }
                        }
                        ui.separator();
                        if popup_row(ui, t, Some("nc_quoting_db"), "Configure Machine...", "", !running_3d, false, None).clicked() && !running_3d {
                            open_cfg = true;
                        }
                        if popup_row(ui, t, None, "Refresh Ping Status", "", true, false, None).clicked() {
                            refresh_ping = true;
                        }
                    });
                });
            if let Some(slot) = pick_slot {
                self.ribbon.close_all_popups();
                self.apply_machine_slot(slot);
                if slot == custom_slot {
                    self.open_custom_platform_dialog();
                }
            } else if open_cfg {
                self.ribbon.close_all_popups();
                self.open_custom_platform_dialog();
            } else if refresh_ping {
                self.ribbon.close_all_popups();
                self.machine_ping.force_refresh();
            } else if can_dismiss && area.response.clicked_elsewhere() {
                self.ribbon.machine_menu = None;
            }
        }

        // 4. Help / Shortcuts popup.
        if let Some(anchor) = self.ribbon.help_menu {
            let width = 340.0;
            let pos = popup_pos_below(anchor, width, screen);
            let ver = crate::update::current_version();
            let area = egui::Area::new(egui::Id::unique("nc_popup_help"))
                .order(egui::Order::Foreground)
                .fixed_pos(pos)
                .show(ctx, |ui| {
                    popup_frame().show(ui, |ui| {
                        ui.set_width(width - 14.0);
                        ui.label(egui::RichText::new(format!("NestCraft v{ver}")).strong().color(t.form_ink));
                        ui.label(egui::RichText::new(format!("Active: {}", self.active_studio.full_name())).size(t.font_small).color(t.form_dim));
                        ui.separator();
                        for (k, d) in [
                            ("Ctrl+A / Ctrl+I", "Select All / Invert Selection"),
                            ("Ctrl+D / Del", "Duplicate / Delete"),
                            ("Ctrl+Z / Ctrl+Y", "Undo / Redo"),
                            ("Ctrl+Shift+S", "Save Bed (.nestc)"),
                            ("M / Ctrl+S", "Move / Scale"),
                            ("X / Y / Z (Shift)", "Rotate ±45° X / Y / Z"),
                            ("R / Ctrl+Down / C", "+90° Z / Drop Z=0 / Center XY"),
                            ("Arrows / PgUp/Dn", "Nudge 1 mm (Shift 10, Ctrl 0.1)"),
                            ("1 / 3 / 7 / 0 / F", "Front / Right / Top / Iso / Fit"),
                            ("Ctrl+K", "Toggle Collision Check"),
                        ] {
                            ui.horizontal(|ui| {
                                ui.label(egui::RichText::new(k).monospace().size(t.font_small).color(t.selected_ink));
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    ui.label(egui::RichText::new(d).size(t.font_small).color(t.form_ink));
                                });
                            });
                        }
                    });
                });
            if can_dismiss && area.response.clicked_elsewhere() {
                self.ribbon.help_menu = None;
            }
        }

        // 5. Ribbon Group dropdown popup (when clicking a group label or collapsed button).
        if let Some((group_key, anchor)) = self.ribbon.open_group {
            let specs = self.build_tab_groups(self.ribbon.active_tab);
            if let Some(spec) = specs.into_iter().find(|g| g.key == group_key) {
                let width = 230.0;
                let pos = popup_pos_below(anchor, width, screen);
                let mut picked: Option<&'static str> = None;
                let area = egui::Area::new(egui::Id::unique("nc_popup_group"))
                    .order(egui::Order::Foreground)
                    .fixed_pos(pos)
                    .show(ctx, |ui| {
                        popup_frame().show(ui, |ui| {
                            ui.set_width(width - 14.0);
                            for c in &spec.commands {
                                if popup_row(ui, t, Some(c.icon), c.label, c.shortcut, c.enabled, c.pressed, None)
                                    .on_hover_text(&c.tip)
                                    .clicked()
                                    && c.enabled
                                {
                                    picked = Some(c.id);
                                }
                            }
                        });
                    });
                if let Some(cmd_id) = picked {
                    self.ribbon.close_all_popups();
                    self.run_ribbon_command(ctx, cmd_id);
                } else if can_dismiss && area.response.clicked_elsewhere() {
                    self.ribbon.open_group = None;
                }
            } else {
                self.ribbon.open_group = None;
            }
        }

        // 6. Command search results dropdown.
        let query = self.ribbon.search_query.trim().to_ascii_lowercase();
        if !query.is_empty()
            && let Some(anchor) = self.ribbon.search_rect
        {
            let matches: Vec<RibbonCmd> = self
                .all_searchable_commands()
                .into_iter()
                .filter(|c| {
                    c.label.to_ascii_lowercase().contains(&query)
                        || c.group_label.to_ascii_lowercase().contains(&query)
                        || c.tab_label.to_ascii_lowercase().contains(&query)
                        || c.tip.to_ascii_lowercase().contains(&query)
                })
                .take(10)
                .collect();
            let width = 270.0;
            let pos = popup_pos_below(anchor, width, screen);
            let mut picked: Option<&'static str> = None;
            let area = egui::Area::new(egui::Id::unique("nc_popup_cmd_search"))
                .order(egui::Order::Foreground)
                .fixed_pos(pos)
                .show(ctx, |ui| {
                    popup_frame().show(ui, |ui| {
                        ui.set_width(width - 14.0);
                        if matches.is_empty() {
                            ui.label(egui::RichText::new("No matching commands").size(t.font_small).color(t.form_dim));
                        } else {
                            for c in &matches {
                                let where_str = format!("{} › {}", c.tab_label, c.group_label);
                                if popup_row(ui, t, Some(c.icon), c.label, &where_str, c.enabled, c.pressed, None)
                                    .on_hover_text(&c.tip)
                                    .clicked()
                                    && c.enabled
                                {
                                    picked = Some(c.id);
                                }
                            }
                        }
                    });
                });
            if let Some(cmd_id) = picked {
                self.ribbon.clear_search();
                self.run_ribbon_command(ctx, cmd_id);
            } else if can_dismiss && area.response.clicked_elsewhere() {
                self.ribbon.clear_search();
            }
        }
    }
}
