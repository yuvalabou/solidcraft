//! Zero-touch NestCraft icon extension over `solidcraft_look::icons::DATA`.

use solidcraft_ui_kit::icons::{self, IconExtension, IconSet};

/// Extended icon set aliasing SolidCraft's CAD/mesh masters to semantic NestCraft actions.
pub static NESTCRAFT_ICONS: IconSet = IconSet::extended(
    solidcraft_look::icons::DATA,
    IconExtension {
        masters: &[],
        aliases: &[
            ("sls_import_mesh", "mesh_body", "mesh"),
            ("sls_auto_nest", "bounding_solid", "mesh"),
            ("sls_sinterbox", "perforate", "mesh"),
            ("sls_orient_lock", "print_face", "mesh"),
            ("sls_duplicate", "pattern_rect", "mesh"),
            ("sls_emboss_id", "emboss", "mesh"),
            ("sls_hollow", "shell", "mesh"),
            ("sls_slice_z", "section", "mesh"),
            ("sls_collision", "interference", "constraint"),
            ("sls_interlock", "chain", "constraint"),
            ("sls_stair_highlight", "print_face", "mesh"),
            ("sls_thermal_map", "curvature_map", "surface"),
            ("sls_zoom_parts", "select_parts", ""),
            ("sls_zoom_selected", "select_bodies", ""),
            ("sls_zoom_platform", "box", ""),
            ("sls_zoom_all", "fit", ""),
            ("sls_zoom_selection", "zoom", ""),
            ("sls_view_ortho", "iso_analysis", ""),
            ("sls_cleaning_sheet", "print_face", "mesh"),
        ],
        icon_accents: &[],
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
