use super::*;

#[test]
fn parses_ascii_stl_triangle() {
    let stl = b"solid tri\n\
        facet normal 0 0 1\n\
          outer loop\n\
            vertex 0 0 0\n\
            vertex 10 0 0\n\
            vertex 0 10 0\n\
          endloop\n\
        endfacet\n\
        endsolid tri\n";
    let mesh = parse_stl(stl).expect("valid ascii stl");
    assert_eq!(mesh.indices.len(), 1);
    assert_eq!(mesh.positions.len(), 3);
}

#[test]
fn parses_binary_stl_even_with_solid_header() {
    let mut buf = vec![0_u8; 84 + 50];
    buf[..6].copy_from_slice(b"solid ");
    buf[80..84].copy_from_slice(&1_u32.to_le_bytes());
    let p0 = [0.0_f32, 0.0, 0.0];
    let p1 = [5.0_f32, 0.0, 0.0];
    let p2 = [0.0_f32, 5.0, 0.0];
    for (i, p) in [p0, p1, p2].iter().enumerate() {
        let off = 84 + 12 + i * 12;
        buf[off..off + 4].copy_from_slice(&p[0].to_le_bytes());
        buf[off + 4..off + 8].copy_from_slice(&p[1].to_le_bytes());
        buf[off + 8..off + 12].copy_from_slice(&p[2].to_le_bytes());
    }
    let mesh = parse_stl(&buf).expect("binary stl parsed");
    assert_eq!(mesh.indices.len(), 1);
}

#[test]
fn rejects_corrupt_stl_without_panicking() {
    assert!(parse_stl(b"").is_err());
    assert!(parse_stl(&[0_u8; 84]).is_err());
}

#[test]
fn writes_and_roundtrips_transformed_binary_stl() {
    let mesh = TriMesh::from_indexed(
        vec![[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]],
        vec![[0, 1, 2]],
    )
    .expect("valid mesh");
    let tf = [
        [1.0, 0.0, 0.0, 25.0],
        [0.0, 1.0, 0.0, -10.0],
        [0.0, 0.0, 1.0, 5.0],
    ];
    let bytes = write_binary_stl(&mesh, Some(&tf)).expect("written");
    let parsed = parse_stl(&bytes).expect("re-parsed");
    assert_eq!(parsed.indices.len(), 1);
    assert!((parsed.bounds[0][0] - 25.0).abs() < 1e-4);
    assert!((parsed.bounds[0][1] - (-10.0)).abs() < 1e-4);
    assert!((parsed.bounds[0][2] - 5.0).abs() < 1e-4);
}
