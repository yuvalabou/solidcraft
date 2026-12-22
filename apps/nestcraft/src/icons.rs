//! Zero-touch NestCraft icon extension over `solidcraft_look::icons::DATA`.
//!
//! Ships 46 bespoke NestCraft SVG masters (41 isometric `model` icons + 5 monochrome `flat`
//! viewport zoom icons) authored against `crates/color/inputs/palette.toml` without modifying
//! SolidCraft's reviewed icon catalog.

use solidcraft_ui_kit::icons::{self, IconExtension, IconSet};

/// Extended icon set registering NestCraft's bespoke SLS masters, semantic accents, and
/// legacy `sls_*` compatibility aliases.
pub static NESTCRAFT_ICONS: IconSet = IconSet::extended(
    solidcraft_look::icons::DATA,
    IconExtension {
        masters: &[
            // Top bar
            ("nc_open_bed", "model", include_str!("../assets/icons/model/nc_open_bed.svg")),
            ("nc_save_bed", "model", include_str!("../assets/icons/model/nc_save_bed.svg")),
            ("nc_report", "model", include_str!("../assets/icons/model/nc_report.svg")),
            ("nc_quoting_db", "model", include_str!("../assets/icons/model/nc_quoting_db.svg")),
            ("nc_find_quote", "model", include_str!("../assets/icons/model/nc_find_quote.svg")),
            ("nc_cleaning_sheet", "model", include_str!("../assets/icons/model/nc_cleaning_sheet.svg")),
            ("nc_import_mesh", "model", include_str!("../assets/icons/model/nc_import_mesh.svg")),
            ("nc_failed_print", "model", include_str!("../assets/icons/model/nc_failed_print.svg")),
            ("nc_library", "model", include_str!("../assets/icons/model/nc_library.svg")),
            ("nc_export_3mf", "model", include_str!("../assets/icons/model/nc_export_3mf.svg")),
            ("nc_export_stls", "model", include_str!("../assets/icons/model/nc_export_stls.svg")),
            // Edit bar
            ("nc_scale", "model", include_str!("../assets/icons/model/nc_scale.svg")),
            ("nc_duplicate", "model", include_str!("../assets/icons/model/nc_duplicate.svg")),
            ("nc_drop_floor", "model", include_str!("../assets/icons/model/nc_drop_floor.svg")),
            ("nc_align_face", "model", include_str!("../assets/icons/model/nc_align_face.svg")),
            ("nc_shells_to_parts", "model", include_str!("../assets/icons/model/nc_shells_to_parts.svg")),
            ("nc_merge_parts", "model", include_str!("../assets/icons/model/nc_merge_parts.svg")),
            ("nc_repair_mesh", "model", include_str!("../assets/icons/model/nc_repair_mesh.svg")),
            ("nc_labels", "model", include_str!("../assets/icons/model/nc_labels.svg")),
            ("nc_boolean", "model", include_str!("../assets/icons/model/nc_boolean.svg")),
            ("nc_shell_lattice", "model", include_str!("../assets/icons/model/nc_shell_lattice.svg")),
            ("nc_z_comp", "model", include_str!("../assets/icons/model/nc_z_comp.svg")),
            ("nc_edit_mesh", "model", include_str!("../assets/icons/model/nc_edit_mesh.svg")),
            ("nc_move_face", "model", include_str!("../assets/icons/model/nc_move_face.svg")),
            ("nc_split_part", "model", include_str!("../assets/icons/model/nc_split_part.svg")),
            ("nc_firewall", "model", include_str!("../assets/icons/model/nc_firewall.svg")),
            // Analyze bar
            ("nc_slice_dist", "model", include_str!("../assets/icons/model/nc_slice_dist.svg")),
            ("nc_thermal_map", "model", include_str!("../assets/icons/model/nc_thermal_map.svg")),
            ("nc_collision", "model", include_str!("../assets/icons/model/nc_collision.svg")),
            ("nc_interlock", "model", include_str!("../assets/icons/model/nc_interlock.svg")),
            ("nc_stair_highlight", "model", include_str!("../assets/icons/model/nc_stair_highlight.svg")),
            ("nc_z_risk_zone", "model", include_str!("../assets/icons/model/nc_z_risk_zone.svg")),
            ("nc_measure", "model", include_str!("../assets/icons/model/nc_measure.svg")),
            ("nc_wall_thickness", "model", include_str!("../assets/icons/model/nc_wall_thickness.svg")),
            ("nc_compare", "model", include_str!("../assets/icons/model/nc_compare.svg")),
            // Nest bar
            ("nc_nest_2d", "model", include_str!("../assets/icons/model/nc_nest_2d.svg")),
            ("nc_nest_3d", "model", include_str!("../assets/icons/model/nc_nest_3d.svg")),
            ("nc_gravity_settle", "model", include_str!("../assets/icons/model/nc_gravity_settle.svg")),
            ("nc_sinterbox", "model", include_str!("../assets/icons/model/nc_sinterbox.svg")),
            ("nc_sprue_tree", "model", include_str!("../assets/icons/model/nc_sprue_tree.svg")),
            ("nc_amt_hanger", "model", include_str!("../assets/icons/model/nc_amt_hanger.svg")),
            // Viewport stage bar (monochrome flat)
            ("nc_zoom_parts", "flat", include_str!("../assets/icons/flat/nc_zoom_parts.svg")),
            ("nc_zoom_selected", "flat", include_str!("../assets/icons/flat/nc_zoom_selected.svg")),
            ("nc_zoom_platform", "flat", include_str!("../assets/icons/flat/nc_zoom_platform.svg")),
            ("nc_zoom_all", "flat", include_str!("../assets/icons/flat/nc_zoom_all.svg")),
            ("nc_zoom_selection", "flat", include_str!("../assets/icons/flat/nc_zoom_selection.svg")),
        ],
        aliases: &[
            ("sls_import_mesh", "nc_import_mesh", "mesh"),
            ("sls_auto_nest", "nc_nest_3d", ""),
            ("sls_sinterbox", "nc_sinterbox", "mesh"),
            ("sls_orient_lock", "nc_align_face", ""),
            ("sls_duplicate", "nc_duplicate", "mesh"),
            ("sls_emboss_id", "nc_labels", ""),
            ("sls_hollow", "nc_shell_lattice", ""),
            ("sls_slice_z", "nc_slice_dist", ""),
            ("sls_collision", "nc_collision", "constraint"),
            ("sls_interlock", "nc_interlock", "constraint"),
            ("sls_stair_highlight", "nc_stair_highlight", "surface"),
            ("sls_thermal_map", "nc_thermal_map", ""),
            ("sls_zoom_parts", "nc_zoom_parts", ""),
            ("sls_zoom_selected", "nc_zoom_selected", ""),
            ("sls_zoom_platform", "nc_zoom_platform", ""),
            ("sls_zoom_all", "nc_zoom_all", ""),
            ("sls_zoom_selection", "nc_zoom_selection", ""),
            ("sls_view_ortho", "iso_analysis", ""),
            ("sls_cleaning_sheet", "nc_cleaning_sheet", ""),
        ],
        icon_accents: &[
            // Mesh operations (yellow ramp)
            ("nc_import_mesh", "mesh"),
            ("nc_export_stls", "mesh"),
            ("nc_duplicate", "mesh"),
            ("nc_shells_to_parts", "mesh"),
            ("nc_repair_mesh", "mesh"),
            ("nc_edit_mesh", "mesh"),
            ("nc_sinterbox", "mesh"),
            // Warnings / interference / risk (red constraint ramp)
            ("nc_failed_print", "constraint"),
            ("nc_collision", "constraint"),
            ("nc_interlock", "constraint"),
            ("nc_z_risk_zone", "constraint"),
            // Thermal / slope surface cues (orange surface ramp)
            ("nc_firewall", "surface"),
            ("nc_stair_highlight", "surface"),
        ],
    },
);

/// Install SolidCraft's glyphs, themes, `&NESTCRAFT_ICONS`, and IBM Plex fonts.
///
/// Calls the individual installers instead of `solidcraft_look::install(ctx)` so
/// `OnceLock` registers `&NESTCRAFT_ICONS` rather than locking in the base set.
pub fn install_look_and_icons(ctx: &egui::Context) {
    solidcraft_look::glyphs::install();
    solidcraft_look::themes::install();
    icons::install(&NESTCRAFT_ICONS);
    let mut fonts = solidcraft_look::fonts::definitions();
    install_hebrew_fallback(&mut fonts);
    solidcraft_look::fonts::apply(ctx, fonts);
}

fn install_hebrew_fallback(fonts: &mut egui::FontDefinitions) {
    let candidates = [
        r"C:\Windows\Fonts\arial.ttf",
        r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\tahoma.ttf",
        "/usr/share/fonts/truetype/noto/NotoSansHebrew-Regular.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/System/Library/Fonts/Supplemental/Arial.ttf",
    ];
    let Some(bytes) = candidates.iter().find_map(|p| std::fs::read(p).ok()) else {
        return;
    };
    let name = "hebrew-fallback".to_owned();
    fonts
        .font_data
        .insert(name.clone(), std::sync::Arc::new(egui::FontData::from_owned(bytes)));
    for family in solidcraft_ui_kit::type_face::sans_families() {
        let list = fonts.families.entry(family).or_default();
        if !list.contains(&name) {
            list.push(name.clone());
        }
    }
    let mono = fonts.families.entry(egui::FontFamily::Monospace).or_default();
    if !mono.contains(&name) {
        mono.push(name);
    }
}

#[cfg(test)]
#[path = "tests/icons.rs"]
mod tests;
