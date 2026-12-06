//! Shared TrueType/OpenType glyph outline extraction, 2D ear-clip triangulation,
//! and watertight 3D text extrusion for NestCraft (sinterboxes & part labels).

use std::collections::HashMap;

use crate::model::{TriMesh, clamp_finite};
use crate::{NestCraftError, Result};

/// A 2D triangulated polygon (possibly with holes) whose vertices are stored in
/// loop order concatenated across `loops`.
#[derive(Debug, Clone)]
pub struct Poly2D {
    /// Boundary loops: outer loops are CCW, hole loops are CW.
    pub loops: Vec<Vec<[f32; 2]>>,
    /// Flattened vertex positions matching the concatenation of `loops`.
    pub verts: Vec<[f32; 2]>,
    /// Triangle index triples indexing into `verts`.
    pub tris: Vec<[u32; 3]>,
}

/// 2D laid-out text in normalized font units (1.0 ≈ 1 em).
#[derive(Debug, Clone)]
pub struct TextLayout2D {
    /// Triangulated 2D glyph polygons.
    pub polys: Vec<Poly2D>,
    /// Minimum `[x, y]` across all glyph vertices.
    pub min_xy: [f32; 2],
    /// Maximum `[x, y]` across all glyph vertices.
    pub max_xy: [f32; 2],
    /// Reference ascender height in font units.
    pub ascent_ref: f32,
}

impl TextLayout2D {
    /// Width of the laid-out text in font units.
    pub fn width(&self) -> f32 {
        (self.max_xy[0] - self.min_xy[0]).max(0.2)
    }

    /// Height of the laid-out text in font units.
    pub fn height(&self) -> f32 {
        (self.max_xy[1] - self.min_xy[1]).max(0.2 * self.ascent_ref)
    }

    /// Center `[x, y]` of the laid-out text in font units.
    pub fn center(&self) -> [f32; 2] {
        [
            0.5 * (self.min_xy[0] + self.max_xy[0]),
            0.5 * (self.min_xy[1] + self.max_xy[1]),
        ]
    }
}

/// Horizontal alignment for multiline text blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TextAlign {
    /// Align lines along their left edge.
    Left,
    /// Center each line horizontally around `x = 0`.
    #[default]
    Center,
    /// Align lines along their right edge.
    Right,
}

/// Parameters for generating a 3D extruded text [`TriMesh`] in local XY plane (`+Z` normal).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TextMeshOptions {
    /// Target physical text height per line in millimetres.
    pub height_mm: f32,
    /// Bottom Z coordinate of the extruded text in millimetres.
    pub z_min_mm: f32,
    /// Top Z coordinate of the extruded text in millimetres (must be `> z_min_mm`).
    pub z_max_mm: f32,
    /// Horizontal advance multiplier (`1.0` = normal spacing).
    pub letter_spacing: f32,
    /// Line-to-line vertical pitch multiplier (`1.25` = 125% of single-line height).
    pub line_spacing: f32,
    /// Horizontal alignment for multiline text.
    pub align: TextAlign,
    /// Variable-font weight (`400.0` = regular, `700.0` = bold).
    pub font_weight: f32,
    /// Face index inside a TrueType collection (`.ttc`).
    pub font_index: u32,
}

impl Default for TextMeshOptions {
    fn default() -> Self {
        Self {
            height_mm: 5.0,
            z_min_mm: -0.15,
            z_max_mm: 0.6,
            letter_spacing: 1.0,
            line_spacing: 1.25,
            align: TextAlign::Center,
            font_weight: 600.0,
            font_index: 0,
        }
    }
}

/// Lay out single-line or multiline `text` into 2D triangulated glyph polygons in normalized font units.
pub fn layout_text_2d(
    text: &str,
    font_bytes: Option<&[u8]>,
    font_index: u32,
    font_weight: f32,
    letter_spacing: f32,
) -> TextLayout2D {
    layout_text_2d_multiline(
        text,
        font_bytes,
        font_index,
        font_weight,
        letter_spacing,
        1.25,
        TextAlign::Center,
    )
}

/// Lay out single-line or multiline (`\n`-separated) `text` with configurable line spacing & alignment.
pub fn layout_text_2d_multiline(
    text: &str,
    font_bytes: Option<&[u8]>,
    font_index: u32,
    font_weight: f32,
    letter_spacing: f32,
    line_spacing: f32,
    align: TextAlign,
) -> TextLayout2D {
    let spacing = clamp_finite(letter_spacing, 1.0, 0.5, 3.0);
    let line_pitch_mul = clamp_finite(line_spacing, 1.25, 0.8, 3.0);
    let weight = clamp_finite(font_weight, 600.0, 100.0, 900.0);

    let normalized = text.replace("\r\n", "\n").replace('\r', "\n");
    let raw_lines: Vec<&str> = normalized.split('\n').collect();

    let mut face_opt = font_bytes.and_then(|bytes| {
        let mut face = ttf_parser::Face::parse(bytes, font_index).ok()?;
        face.set_variation(ttf_parser::Tag::from_bytes(b"wght"), weight);
        Some(face)
    });

    let ascent_ref = face_opt
        .as_ref()
        .map(|f| {
            let upm = f32::from(f.units_per_em().max(1));
            (f32::from(f.ascender()) / upm).clamp(0.5, 1.4)
        })
        .unwrap_or(0.75);

    struct LineBuf {
        polys: Vec<Poly2D>,
        min_x: f32,
        max_x: f32,
    }

    let mut line_bufs: Vec<LineBuf> = Vec::with_capacity(raw_lines.len());
    let mut single_line_h = 0.0_f32;

    for line in &raw_lines {
        let mut line_polys = Vec::new();
        let mut cursor_x = 0.0_f32;

        if let Some(ref mut face) = face_opt {
            let upm = f32::from(face.units_per_em().max(1));
            for ch in line.chars() {
                if ch.is_control() {
                    continue;
                }
                if ch == ' ' {
                    cursor_x += 0.35 * spacing;
                    continue;
                }
                if let Some(gid) = face.glyph_index(ch) {
                    let adv = face
                        .glyph_hor_advance(gid)
                        .map(|a| f32::from(a) / upm)
                        .unwrap_or(0.55);
                    if let Some(poly) = outline_glyph(face, gid, upm, cursor_x) {
                        line_polys.push(poly);
                    } else if !ch.is_whitespace() {
                        line_polys.extend(fallback_char_polys(ch, cursor_x));
                    }
                    cursor_x += adv.max(0.2) * spacing;
                } else {
                    line_polys.extend(fallback_char_polys(ch, cursor_x));
                    cursor_x += 0.68 * spacing;
                }
            }
        } else {
            for ch in line.chars() {
                if ch.is_control() {
                    continue;
                }
                if ch == ' ' {
                    cursor_x += 0.4 * spacing;
                } else {
                    line_polys.extend(fallback_char_polys(ch, cursor_x));
                    cursor_x += 0.68 * spacing;
                }
            }
        }

        let mut lmin_x = f32::INFINITY;
        let mut lmax_x = f32::NEG_INFINITY;
        let mut lmin_y = f32::INFINITY;
        let mut lmax_y = f32::NEG_INFINITY;
        for poly in &line_polys {
            for p in &poly.verts {
                lmin_x = lmin_x.min(p[0]);
                lmax_x = lmax_x.max(p[0]);
                lmin_y = lmin_y.min(p[1]);
                lmax_y = lmax_y.max(p[1]);
            }
        }
        if lmax_y > lmin_y {
            single_line_h = single_line_h.max(lmax_y - lmin_y);
        }
        line_bufs.push(LineBuf {
            polys: line_polys,
            min_x: if lmin_x.is_finite() { lmin_x } else { 0.0 },
            max_x: if lmax_x.is_finite() { lmax_x } else { 0.0 },
        });
    }

    let ref_line_h = if single_line_h > 0.05 {
        single_line_h
    } else {
        (0.72 * ascent_ref).max(0.2)
    };
    let line_step = ref_line_h * line_pitch_mul;
    let max_line_w = line_bufs
        .iter()
        .map(|lb| (lb.max_x - lb.min_x).max(0.0))
        .fold(0.0_f32, f32::max);

    let mut raw_polys = Vec::new();
    for (line_idx, mut lb) in line_bufs.into_iter().enumerate() {
        if lb.polys.is_empty() {
            continue;
        }
        let line_w = (lb.max_x - lb.min_x).max(0.0);
        let dx = match align {
            TextAlign::Left => -lb.min_x,
            TextAlign::Center => -lb.min_x + 0.5 * (max_line_w - line_w),
            TextAlign::Right => -lb.min_x + (max_line_w - line_w),
        };
        let dy = -(line_idx as f32) * line_step;
        for poly in &mut lb.polys {
            for p in &mut poly.verts {
                p[0] += dx;
                p[1] += dy;
            }
            for ring in &mut poly.loops {
                for p in ring.iter_mut() {
                    p[0] += dx;
                    p[1] += dy;
                }
            }
        }
        raw_polys.extend(lb.polys);
    }

    if raw_polys.is_empty() {
        raw_polys.extend(fallback_char_polys('?', 0.0));
    }

    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    let mut max_y = f32::NEG_INFINITY;
    for poly in &raw_polys {
        for p in &poly.verts {
            min_x = min_x.min(p[0]);
            max_x = max_x.max(p[0]);
            min_y = min_y.min(p[1]);
            max_y = max_y.max(p[1]);
        }
    }

    TextLayout2D {
        polys: raw_polys,
        min_xy: [min_x, min_y],
        max_xy: [max_x, max_y],
        ascent_ref: ref_line_h,
    }
}

/// Build a centered, watertight, outward-wound 3D [`TriMesh`] for `text` in local XY space
/// (centered at `X = 0, Y = 0`, extruded from `opts.z_min_mm` to `opts.z_max_mm`).
///
/// `opts.height_mm` controls the per-line character height so adding lines expands the block
/// vertically without shrinking the font size.
pub fn build_text_mesh(
    text: &str,
    font_bytes: Option<&[u8]>,
    opts: &TextMeshOptions,
) -> Result<TriMesh> {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return Err(NestCraftError::InvalidInput("label text is empty".to_owned()));
    }
    let height_mm = clamp_finite(opts.height_mm, 5.0, 0.5, 500.0);
    let z0 = clamp_finite(opts.z_min_mm, -0.15, -100.0, 100.0);
    let z1 = clamp_finite(opts.z_max_mm, 0.6, -100.0, 100.0);
    if z1 <= z0 + 1e-4 {
        return Err(NestCraftError::InvalidInput(
            "text extrusion z_max_mm must exceed z_min_mm".to_owned(),
        ));
    }

    let mut layout = layout_text_2d_multiline(
        trimmed,
        font_bytes,
        opts.font_index,
        opts.font_weight,
        opts.letter_spacing,
        opts.line_spacing,
        opts.align,
    );
    let scale = height_mm / layout.ascent_ref.max(0.2);
    let [cx, cy] = layout.center();

    for poly in &mut layout.polys {
        for p in &mut poly.verts {
            p[0] = (p[0] - cx) * scale;
            p[1] = (p[1] - cy) * scale;
        }
        for ring in &mut poly.loops {
            for p in ring.iter_mut() {
                p[0] = (p[0] - cx) * scale;
                p[1] = (p[1] - cy) * scale;
            }
        }
    }

    let mut positions = Vec::new();
    let mut indices = Vec::new();
    extrude_polys_into_frame(
        &layout.polys,
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        z0,
        z1,
        &mut positions,
        &mut indices,
    );
    TriMesh::from_indexed(positions, indices)
}

/// Measure the physical `[width_mm, total_height_mm]` of `text` (including multiple lines).
pub fn measure_text_mm(
    text: &str,
    font_bytes: Option<&[u8]>,
    opts: &TextMeshOptions,
) -> [f32; 2] {
    let trimmed = text.trim();
    if trimmed.is_empty() {
        return [0.0, 0.0];
    }
    let height_mm = clamp_finite(opts.height_mm, 5.0, 0.5, 500.0);
    let layout = layout_text_2d_multiline(
        trimmed,
        font_bytes,
        opts.font_index,
        opts.font_weight,
        opts.letter_spacing,
        opts.line_spacing,
        opts.align,
    );
    let scale = height_mm / layout.ascent_ref.max(0.2);
    [layout.width() * scale, layout.height() * scale]
}

/// Extrude 2D polygons into an arbitrary right-handed 3D frame `(origin, u_dir, v_dir, n_dir)`
/// from normal offset `z0` to `z1`, appending watertight triangles to `positions` and `indices`.
#[allow(clippy::too_many_arguments)]
pub fn extrude_polys_into_frame(
    polys: &[Poly2D],
    origin: [f32; 3],
    u_dir: [f32; 3],
    v_dir: [f32; 3],
    n_dir: [f32; 3],
    z0: f32,
    z1: f32,
    positions: &mut Vec<[f32; 3]>,
    indices: &mut Vec<[u32; 3]>,
) {
    let to_world = |uv: [f32; 2], n_off: f32| -> [f32; 3] {
        [
            origin[0] + u_dir[0] * uv[0] + v_dir[0] * uv[1] + n_dir[0] * n_off,
            origin[1] + u_dir[1] * uv[0] + v_dir[1] * uv[1] + n_dir[1] * n_off,
            origin[2] + u_dir[2] * uv[0] + v_dir[2] * uv[1] + n_dir[2] * n_off,
        ]
    };

    for poly in polys {
        if poly.tris.is_empty() {
            continue;
        }
        let n_v = poly.verts.len();
        let base_bot = positions.len() as u32;
        for &uv in &poly.verts {
            positions.push(to_world(uv, z0));
        }
        let base_top = positions.len() as u32;
        for &uv in &poly.verts {
            positions.push(to_world(uv, z1));
        }

        // Front (+n) and back (-n) caps
        for &[a, b, c] in &poly.tris {
            if a as usize >= n_v || b as usize >= n_v || c as usize >= n_v {
                continue;
            }
            indices.push([base_top + a, base_top + b, base_top + c]);
            indices.push([base_bot + a, base_bot + c, base_bot + b]);
        }

        // Side walls along each boundary ring (outer is CCW, holes are CW)
        let mut offset = 0u32;
        for ring in &poly.loops {
            let m = ring.len() as u32;
            if m < 3 {
                offset += m;
                continue;
            }
            for i in 0..m {
                let j = (i + 1) % m;
                let b0 = base_bot + offset + i;
                let b1 = base_bot + offset + j;
                let t0 = base_top + offset + i;
                let t1 = base_top + offset + j;
                indices.push([b0, b1, t1]);
                indices.push([b0, t1, t0]);
            }
            offset += m;
        }
    }
}

struct OutlineCollector {
    scale: f32,
    x_off: f32,
    loops: Vec<Vec<[f32; 2]>>,
    cur: Vec<[f32; 2]>,
    last: [f32; 2],
}

impl OutlineCollector {
    fn push_pt(&mut self, p: [f32; 2]) {
        if let Some(&prev) = self.cur.last() {
            let dx = p[0] - prev[0];
            let dy = p[1] - prev[1];
            if dx * dx + dy * dy < 1e-8 {
                return;
            }
        }
        self.cur.push(p);
        self.last = p;
    }

    fn finish_contour(&mut self) {
        if self.cur.len() >= 2 {
            let first = self.cur[0];
            if let Some(&last) = self.cur.last() {
                let dx = first[0] - last[0];
                let dy = first[1] - last[1];
                if dx * dx + dy * dy < 1e-8 {
                    self.cur.pop();
                }
            }
        }
        if self.cur.len() >= 3 {
            let clean = clean_ring(&self.cur);
            if clean.len() >= 3 && signed_area_2d(&clean).abs() > 1e-6 {
                self.loops.push(clean);
            }
        }
        self.cur.clear();
    }
}

impl ttf_parser::OutlineBuilder for OutlineCollector {
    fn move_to(&mut self, x: f32, y: f32) {
        self.finish_contour();
        let p = [self.x_off + x * self.scale, y * self.scale];
        self.cur.push(p);
        self.last = p;
    }

    fn line_to(&mut self, x: f32, y: f32) {
        self.push_pt([self.x_off + x * self.scale, y * self.scale]);
    }

    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        let p0 = self.last;
        let p1 = [self.x_off + x1 * self.scale, y1 * self.scale];
        let p2 = [self.x_off + x * self.scale, y * self.scale];
        const STEPS: usize = 5;
        for s in 1..=STEPS {
            let t = s as f32 / STEPS as f32;
            let u = 1.0 - t;
            self.push_pt([
                u * u * p0[0] + 2.0 * u * t * p1[0] + t * t * p2[0],
                u * u * p0[1] + 2.0 * u * t * p1[1] + t * t * p2[1],
            ]);
        }
    }

    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x: f32, y: f32) {
        let p0 = self.last;
        let p1 = [self.x_off + x1 * self.scale, y1 * self.scale];
        let p2 = [self.x_off + x2 * self.scale, y2 * self.scale];
        let p3 = [self.x_off + x * self.scale, y * self.scale];
        const STEPS: usize = 6;
        for s in 1..=STEPS {
            let t = s as f32 / STEPS as f32;
            let u = 1.0 - t;
            self.push_pt([
                u * u * u * p0[0]
                    + 3.0 * u * u * t * p1[0]
                    + 3.0 * u * t * t * p2[0]
                    + t * t * t * p3[0],
                u * u * u * p0[1]
                    + 3.0 * u * u * t * p1[1]
                    + 3.0 * u * t * t * p2[1]
                    + t * t * t * p3[1],
            ]);
        }
    }

    fn close(&mut self) {
        self.finish_contour();
    }
}

fn outline_glyph(
    face: &ttf_parser::Face<'_>,
    gid: ttf_parser::GlyphId,
    upm: f32,
    x_off: f32,
) -> Option<Poly2D> {
    let mut collector = OutlineCollector {
        scale: 1.0 / upm,
        x_off,
        loops: Vec::new(),
        cur: Vec::new(),
        last: [0.0, 0.0],
    };
    face.outline_glyph(gid, &mut collector)?;
    collector.finish_contour();
    if collector.loops.is_empty() {
        return None;
    }
    triangulate_loops(&collector.loops)
}

fn clean_ring(pts: &[[f32; 2]]) -> Vec<[f32; 2]> {
    let mut out = pts.to_vec();
    for _ in 0..4 {
        let n = out.len();
        if n < 3 {
            break;
        }
        let mut next = Vec::with_capacity(n);
        for i in 0..n {
            let a = out[(i + n - 1) % n];
            let b = out[i];
            let c = out[(i + 1) % n];
            let ab = [b[0] - a[0], b[1] - a[1]];
            let bc = [c[0] - b[0], c[1] - b[1]];
            let len_ab = (ab[0] * ab[0] + ab[1] * ab[1]).sqrt();
            let len_bc = (bc[0] * bc[0] + bc[1] * bc[1]).sqrt();
            if len_ab < 1e-5 || len_bc < 1e-5 {
                continue;
            }
            let cross = ab[0] * bc[1] - ab[1] * bc[0];
            if cross.abs() < 1e-6 * len_ab * len_bc {
                continue;
            }
            next.push(b);
        }
        if next.len() == out.len() {
            break;
        }
        out = next;
    }
    out
}

fn signed_area_2d(pts: &[[f32; 2]]) -> f32 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0_f32;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * sum
}

fn point_in_ring(p: [f32; 2], ring: &[[f32; 2]]) -> bool {
    let n = ring.len();
    let mut inside = false;
    let mut j = n.saturating_sub(1);
    for i in 0..n {
        let pi = ring[i];
        let pj = ring[j];
        let intersect = ((pi[1] > p[1]) != (pj[1] > p[1]))
            && (p[0] < (pj[0] - pi[0]) * (p[1] - pi[1]) / ((pj[1] - pi[1]) + 1e-18) + pi[0]);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Normalize arbitrary font loops (using nesting depth parity so TrueType & CFF both work),
/// bridge holes into outer loops, and ear-clip triangulate into a single [`Poly2D`].
pub(crate) fn triangulate_loops(raw_loops: &[Vec<[f32; 2]>]) -> Option<Poly2D> {
    let n = raw_loops.len();
    if n == 0 {
        return None;
    }
    let areas: Vec<f32> = raw_loops.iter().map(|l| signed_area_2d(l).abs()).collect();
    let mut depths = vec![0usize; n];
    let mut parent = vec![None::<usize>; n];

    for i in 0..n {
        let probe = raw_loops[i][0];
        let mut best_parent_area = f32::INFINITY;
        for j in 0..n {
            if i == j || areas[j] <= areas[i] {
                continue;
            }
            if point_in_ring(probe, &raw_loops[j]) {
                depths[i] += 1;
                if areas[j] < best_parent_area {
                    best_parent_area = areas[j];
                    parent[i] = Some(j);
                }
            }
        }
    }

    let mut ordered_loops: Vec<Vec<[f32; 2]>> = Vec::new();
    let mut all_verts: Vec<[f32; 2]> = Vec::new();
    let mut all_tris: Vec<[u32; 3]> = Vec::new();

    for i in 0..n {
        if !depths[i].is_multiple_of(2) {
            continue;
        }
        let mut outer = raw_loops[i].clone();
        if signed_area_2d(&outer) < 0.0 {
            outer.reverse();
        }

        let mut holes: Vec<Vec<[f32; 2]>> = Vec::new();
        for j in 0..n {
            if parent[j] == Some(i) && depths[j] % 2 == 1 {
                let mut hole = raw_loops[j].clone();
                if signed_area_2d(&hole) > 0.0 {
                    hole.reverse();
                }
                holes.push(hole);
            }
        }

        holes.sort_by(|a, b| {
            let ax = a.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
            let bx = b.iter().map(|p| p[0]).fold(f32::NEG_INFINITY, f32::max);
            bx.total_cmp(&ax)
        });

        let base_vert = all_verts.len() as u32;
        let outer_len = outer.len();
        all_verts.extend_from_slice(&outer);
        ordered_loops.push(outer.clone());

        let mut merged: Vec<u32> = (0..outer_len as u32).map(|k| base_vert + k).collect();

        for hole in holes {
            let hole_start = all_verts.len() as u32;
            let hole_len = hole.len();
            all_verts.extend_from_slice(&hole);
            ordered_loops.push(hole);

            let hole_indices: Vec<u32> = (0..hole_len as u32).map(|k| hole_start + k).collect();
            merged = bridge_hole_into_outer(&all_verts, &merged, &hole_indices)?;
        }

        let tris = ear_clip_indices(&all_verts, &merged)?;
        all_tris.extend(tris);
    }

    if all_tris.is_empty() {
        return None;
    }

    let poly = Poly2D {
        loops: ordered_loops,
        verts: all_verts,
        tris: all_tris,
    };
    if !verify_poly2d_manifold(&poly) {
        return None;
    }
    Some(poly)
}

fn verify_poly2d_manifold(poly: &Poly2D) -> bool {
    let mut boundary_edges: HashMap<(u32, u32), i32> = HashMap::new();
    let mut offset = 0u32;
    for ring in &poly.loops {
        let m = ring.len() as u32;
        if m < 3 {
            return false;
        }
        for i in 0..m {
            let u = offset + i;
            let v = offset + ((i + 1) % m);
            *boundary_edges.entry((u, v)).or_insert(0) += 1;
        }
        offset += m;
    }

    let mut tri_edges: HashMap<(u32, u32), i32> = HashMap::new();
    for &[a, b, c] in &poly.tris {
        if a == b || b == c || c == a {
            return false;
        }
        for (u, v) in [(a, b), (b, c), (c, a)] {
            *tri_edges.entry((u, v)).or_insert(0) += 1;
        }
    }

    for (&(u, v), &count) in &tri_edges {
        if count != 1 {
            return false;
        }
        let rev = tri_edges.get(&(v, u)).copied().unwrap_or(0);
        let bnd = boundary_edges.get(&(u, v)).copied().unwrap_or(0);
        if bnd == 1 {
            if rev != 0 {
                return false;
            }
        } else if rev != 1 {
            return false;
        }
    }

    for (&(u, v), &bnd) in &boundary_edges {
        if bnd != 1 || tri_edges.get(&(u, v)).copied().unwrap_or(0) != 1 {
            return false;
        }
    }
    true
}

fn bridge_hole_into_outer(
    verts: &[[f32; 2]],
    outer: &[u32],
    hole: &[u32],
) -> Option<Vec<u32>> {
    if outer.len() < 3 || hole.len() < 3 {
        return None;
    }
    let mut m_pos = 0usize;
    let mut max_x = f32::NEG_INFINITY;
    for (idx, &vi) in hole.iter().enumerate() {
        if verts[vi as usize][0] > max_x {
            max_x = verts[vi as usize][0];
            m_pos = idx;
        }
    }
    let m_idx = hole[m_pos];
    let m = verts[m_idx as usize];

    let n_out = outer.len();
    let mut best_t = f32::INFINITY;
    let mut best_edge = None;
    let mut best_ix = [0.0_f32; 2];

    for i in 0..n_out {
        let a = verts[outer[i] as usize];
        let b = verts[outer[(i + 1) % n_out] as usize];
        if (a[1] <= m[1] && b[1] > m[1]) || (b[1] <= m[1] && a[1] > m[1]) {
            let t_edge = (m[1] - a[1]) / (b[1] - a[1]);
            let x_int = a[0] + t_edge * (b[0] - a[0]);
            if x_int >= m[0] - 1e-6 && (x_int - m[0]) < best_t {
                best_t = x_int - m[0];
                best_edge = Some(i);
                best_ix = [x_int, m[1]];
            }
        }
    }

    let edge_i = best_edge?;
    let i0 = edge_i;
    let i1 = (edge_i + 1) % n_out;
    let p_pos = if verts[outer[i0] as usize][0] >= verts[outer[i1] as usize][0] {
        i0
    } else {
        i1
    };
    let p_pt = verts[outer[p_pos] as usize];

    let mut visible_pos = p_pos;
    let mut best_angle = f32::INFINITY;
    for (k, &vk) in outer.iter().enumerate() {
        if vk == outer[p_pos] {
            continue;
        }
        let q = verts[vk as usize];
        if q[0] <= m[0] {
            continue;
        }
        if point_in_tri_2d(q, m, best_ix, p_pt) {
            let dx = q[0] - m[0];
            let dy = (q[1] - m[1]).abs();
            let ang = dy.atan2(dx);
            if ang < best_angle {
                best_angle = ang;
                visible_pos = k;
            }
        }
    }

    let mut out = Vec::with_capacity(outer.len() + hole.len() + 2);
    for (k, &v) in outer.iter().enumerate() {
        out.push(v);
        if k == visible_pos {
            for step in 0..=hole.len() {
                out.push(hole[(m_pos + step) % hole.len()]);
            }
            out.push(v);
        }
    }
    Some(out)
}

fn ear_clip_indices(verts: &[[f32; 2]], ring: &[u32]) -> Option<Vec<[u32; 3]>> {
    if ring.len() < 3 {
        return None;
    }
    let mut rem = ring.to_vec();
    let mut tris = Vec::with_capacity(rem.len().saturating_sub(2));
    let mut guard = rem.len() * rem.len() + 16;

    while rem.len() > 3 {
        if guard == 0 {
            return None;
        }
        guard -= 1;

        let n = rem.len();
        let mut clipped = false;
        for i in 0..n {
            let prev = rem[(i + n - 1) % n];
            let curr = rem[i];
            let next = rem[(i + 1) % n];

            if prev == curr || curr == next || prev == next {
                rem.remove(i);
                clipped = true;
                break;
            }

            let a = verts[prev as usize];
            let b = verts[curr as usize];
            let c = verts[next as usize];
            let area2 = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if area2 <= 1e-12 {
                continue;
            }

            let mut contains = false;
            for (k, &vk) in rem.iter().enumerate() {
                if k == (i + n - 1) % n || k == i || k == (i + 1) % n {
                    continue;
                }
                if vk == prev || vk == curr || vk == next {
                    continue;
                }
                if point_in_tri_2d(verts[vk as usize], a, b, c) {
                    contains = true;
                    break;
                }
            }
            if !contains {
                tris.push([prev, curr, next]);
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            return None;
        }
    }

    if rem.len() == 3 {
        let (p, c, n) = (rem[0], rem[1], rem[2]);
        if p != c && c != n && p != n {
            let a = verts[p as usize];
            let b = verts[c as usize];
            let d = verts[n as usize];
            let area2 = (b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0]);
            if area2.abs() > 1e-10 {
                tris.push([p, c, n]);
            }
        }
    }
    Some(tris)
}

fn point_in_tri_2d(p: [f32; 2], a: [f32; 2], b: [f32; 2], c: [f32; 2]) -> bool {
    let cross = |u: [f32; 2], v: [f32; 2], w: [f32; 2]| {
        (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
    };
    let c1 = cross(a, b, p);
    let c2 = cross(b, c, p);
    let c3 = cross(c, a, p);
    let has_neg = c1 < -1e-7 || c2 < -1e-7 || c3 < -1e-7;
    let has_pos = c1 > 1e-7 || c2 > 1e-7 || c3 > 1e-7;
    !(has_neg && has_pos)
}

/// Simple stroke-block fallback glyph generator (each bar is a separate watertight rectangle)
/// used when no font bytes are provided or a glyph outline is unsupported.
pub(crate) fn fallback_char_polys(ch: char, x_off: f32) -> Vec<Poly2D> {
    let rects: &[[f32; 4]] = match ch.to_ascii_uppercase() {
        'A' => &[
            [0.0, 0.0, 0.14, 0.72],
            [0.42, 0.0, 0.56, 0.72],
            [0.0, 0.58, 0.56, 0.72],
            [0.0, 0.28, 0.56, 0.42],
        ],
        'B' | '8' => &[
            [0.0, 0.0, 0.14, 0.72],
            [0.42, 0.0, 0.56, 0.72],
            [0.0, 0.58, 0.56, 0.72],
            [0.0, 0.29, 0.56, 0.43],
            [0.0, 0.0, 0.56, 0.14],
        ],
        'C' => &[[0.0, 0.0, 0.14, 0.72], [0.0, 0.58, 0.56, 0.72], [0.0, 0.0, 0.56, 0.14]],
        'D' | '0' | 'O' => &[
            [0.0, 0.0, 0.14, 0.72],
            [0.42, 0.0, 0.56, 0.72],
            [0.0, 0.58, 0.56, 0.72],
            [0.0, 0.0, 0.56, 0.14],
        ],
        'E' => &[
            [0.0, 0.0, 0.14, 0.72],
            [0.0, 0.58, 0.56, 0.72],
            [0.0, 0.29, 0.46, 0.43],
            [0.0, 0.0, 0.56, 0.14],
        ],
        'F' => &[
            [0.0, 0.0, 0.14, 0.72],
            [0.0, 0.58, 0.56, 0.72],
            [0.0, 0.29, 0.46, 0.43],
        ],
        'H' => &[
            [0.0, 0.0, 0.14, 0.72],
            [0.42, 0.0, 0.56, 0.72],
            [0.0, 0.29, 0.56, 0.43],
        ],
        'I' | '1' => &[[0.21, 0.0, 0.35, 0.72]],
        'L' => &[[0.0, 0.0, 0.14, 0.72], [0.0, 0.0, 0.56, 0.14]],
        '-' | '_' => &[[0.06, 0.29, 0.50, 0.43]],
        '.' => &[[0.20, 0.0, 0.36, 0.16]],
        _ => &[
            [0.0, 0.0, 0.14, 0.72],
            [0.42, 0.0, 0.56, 0.72],
            [0.0, 0.58, 0.56, 0.72],
            [0.0, 0.0, 0.56, 0.14],
        ],
    };

    rects
        .iter()
        .map(|&[x0, y0, x1, y1]| {
            let verts = vec![
                [x_off + x0, y0],
                [x_off + x1, y0],
                [x_off + x1, y1],
                [x_off + x0, y1],
            ];
            Poly2D {
                loops: vec![verts.clone()],
                verts,
                tris: vec![[0, 1, 2], [0, 2, 3]],
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::manifold::analyze_mesh;

    #[test]
    fn build_text_mesh_watertight_with_holes() {
        let ttf = include_bytes!("../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
        let opts = TextMeshOptions {
            height_mm: 8.0,
            z_min_mm: -0.2,
            z_max_mm: 0.8,
            letter_spacing: 1.0,
            line_spacing: 1.25,
            align: TextAlign::Center,
            font_weight: 700.0,
            font_index: 0,
        };
        let mesh = build_text_mesh("AB08-O", Some(ttf), &opts).unwrap();
        let report = analyze_mesh(&mesh);
        assert!(
            report.is_watertight_manifold(),
            "text mesh must be watertight manifold: {report:?}"
        );
        let h = mesh.bounds[1][1] - mesh.bounds[0][1];
        let d = mesh.bounds[1][2] - mesh.bounds[0][2];
        assert!((h - 8.0).abs() < 0.05, "height {h} != 8.0");
        assert!((d - 1.0).abs() < 1e-4, "depth {d} != 1.0");
    }

    #[test]
    fn build_multiline_text_mesh_expands_height_and_is_watertight() {
        let ttf = include_bytes!("../../look/fonts/ibm-plex-sans/IBMPlexSans-Variable.ttf");
        let opts = TextMeshOptions {
            height_mm: 5.0,
            z_min_mm: -0.1,
            z_max_mm: 0.6,
            line_spacing: 1.3,
            align: TextAlign::Center,
            ..Default::default()
        };
        let single = build_text_mesh("PART-A", Some(ttf), &opts).unwrap();
        let multi = build_text_mesh("PART-A\nSN-001", Some(ttf), &opts).unwrap();
        assert!(analyze_mesh(&multi).is_watertight_manifold());
        let h1 = single.bounds[1][1] - single.bounds[0][1];
        let h2 = multi.bounds[1][1] - multi.bounds[0][1];
        assert!(h2 > h1 * 2.0, "2-line height {h2} should exceed 2x single line {h1}");
    }

    #[test]
    fn build_text_mesh_fallback_without_font() {
        let mesh = build_text_mesh("A-01", None, &TextMeshOptions::default()).unwrap();
        let report = analyze_mesh(&mesh);
        assert!(report.is_watertight_manifold());
    }
}
