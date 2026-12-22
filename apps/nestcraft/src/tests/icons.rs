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
        let resolved = NESTCRAFT_ICONS.resolve(name);
        assert!(!resolved.placeholder, "alias '{name}' resolved to placeholder");
    }
}

#[test]
fn all_nestcraft_masters_parse_and_resolve() {
    let masters = NESTCRAFT_ICONS.extension().masters;
    assert_eq!(masters.len(), 46, "expected 46 bespoke NestCraft icon masters");
    for (id, fam, src) in masters {
        let parsed = NESTCRAFT_ICONS.parse(src);
        assert!(parsed.is_ok(), "icon {fam}/{id} failed SVG parse: {:?}", parsed.err());
        let resolved = NESTCRAFT_ICONS.resolve(id);
        assert!(!resolved.placeholder, "master '{id}' resolved to placeholder");
        assert_eq!(resolved.master, *id, "master '{id}' resolved to '{}'", resolved.master);
    }
}

#[test]
fn all_nestcraft_toolbar_icons_resolve_without_placeholders() {
    for id in [
        "nc_open_bed",
        "nc_save_bed",
        "nc_report",
        "nc_quoting_db",
        "nc_find_quote",
        "nc_cleaning_sheet",
        "nc_import_mesh",
        "nc_failed_print",
        "nc_library",
        "nc_export_3mf",
        "nc_export_stls",
        "fit",
        "render_sun",
        "moon",
        "move",
        "nc_scale",
        "nc_duplicate",
        "nc_drop_floor",
        "delete",
        "nc_align_face",
        "nc_shells_to_parts",
        "nc_merge_parts",
        "nc_repair_mesh",
        "nc_labels",
        "nc_boolean",
        "nc_shell_lattice",
        "nc_z_comp",
        "nc_edit_mesh",
        "nc_move_face",
        "nc_split_part",
        "nc_firewall",
        "nc_slice_dist",
        "nc_thermal_map",
        "nc_collision",
        "nc_interlock",
        "nc_stair_highlight",
        "nc_z_risk_zone",
        "nc_measure",
        "nc_wall_thickness",
        "nc_compare",
        "nc_nest_2d",
        "nc_nest_3d",
        "nc_gravity_settle",
        "nc_sinterbox",
        "nc_sprue_tree",
        "nc_amt_hanger",
        "nc_zoom_parts",
        "nc_zoom_selected",
        "nc_zoom_platform",
        "nc_zoom_all",
        "nc_zoom_selection",
    ] {
        let resolved = NESTCRAFT_ICONS.resolve(id);
        assert!(!resolved.placeholder, "toolbar icon '{id}' resolved to placeholder");
    }
}
