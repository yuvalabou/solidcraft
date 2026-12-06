use super::*;

#[test]
fn nestcraft_icon_aliases_resolve_in_extended_set() {
    for name in [
        "sls_import_mesh",
        "sls_auto_nest",
        "sls_sinterbox",
        "sls_orient_lock",
        "sls_duplicate",
        "sls_emboss_id",
        "sls_hollow",
        "sls_slice_z",
        "sls_collision",
        "sls_interlock",
        "sls_stair_highlight",
        "sls_thermal_map",
        "sls_zoom_parts",
        "sls_zoom_selected",
        "sls_zoom_platform",
        "sls_zoom_all",
        "sls_zoom_selection",
        "sls_view_ortho",
        "sls_cleaning_sheet",
    ] {
        let entry = NESTCRAFT_ICONS
            .extension()
            .aliases
            .iter()
            .find(|(alias, _, _)| *alias == name);
        assert!(entry.is_some(), "missing NestCraft icon alias '{name}'");
    }
}
