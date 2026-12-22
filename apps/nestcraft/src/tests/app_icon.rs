use super::*;

#[test]
fn nestcraft_app_icon_renders_valid_rgba() {
    assert!(rgba(0).is_err());
    assert!(rgba(2049).is_err());
    let pixels = rgba(32).expect("32px app icon should render");
    assert_eq!(pixels.len(), 32 * 32 * 4);
    let opaque = pixels.chunks_exact(4).filter(|p| p[3] > 200).count();
    let transparent = pixels.chunks_exact(4).filter(|p| p[3] == 0).count();
    assert!(opaque > 200, "expected substantial solid mark coverage, got {opaque}");
    assert!(transparent > 100, "expected transparent background margins, got {transparent}");
}

#[test]
fn nestcraft_window_icon_has_expected_dimensions() {
    let icon = window_icon().expect("window icon should be produced");
    assert_eq!(icon.width, 64);
    assert_eq!(icon.height, 64);
    assert_eq!(icon.rgba.len(), 64 * 64 * 4);
}
