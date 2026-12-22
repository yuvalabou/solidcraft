//! NestCraft application mark: isometric build plate cradling nested 3D SLS volumes.
//!
//! Pure analytic 30-degree isometric rasterizer with supersampled anti-aliasing and zero
//! external dependencies. Mirrors `solidcraft_viewport::app_icon`.

type P = (f32, f32);

struct Face {
    outline: &'static [P],
    from: (P, [u8; 3]),
    to: (P, [u8; 3]),
}

const FACES: [Face; 20] = [
    Face {
        outline: &[(73.1, 6.53e+02), (5.12e+02, 9.06e+02), (5.12e+02, 9.76e+02), (73.1, 7.23e+02)],
        from: ((73.1, 6.53e+02), [70, 91, 117]),
        to: ((5.12e+02, 9.76e+02), [45, 61, 82]),
    },
    Face {
        outline: &[(9.51e+02, 6.53e+02), (5.12e+02, 9.06e+02), (5.12e+02, 9.76e+02), (9.51e+02, 7.23e+02)],
        from: ((5.12e+02, 9.06e+02), [48, 64, 86]),
        to: ((9.51e+02, 7.23e+02), [28, 39, 55]),
    },
    Face {
        outline: &[(5.12e+02, 4e+02), (9.51e+02, 6.53e+02), (5.12e+02, 9.06e+02), (73.1, 6.53e+02)],
        from: ((5.12e+02, 4e+02), [116, 141, 170]),
        to: ((5.12e+02, 9.06e+02), [76, 98, 125]),
    },
    Face {
        outline: &[(3.28e+02, 1.54e+02), (5.12e+02, 2.6e+02), (5.12e+02, 6.24e+02), (3.28e+02, 5.18e+02)],
        from: ((3.28e+02, 1.54e+02), [48, 146, 246]),
        to: ((5.12e+02, 6.24e+02), [25, 102, 204]),
    },
    Face {
        outline: &[(6.96e+02, 1.54e+02), (5.12e+02, 2.6e+02), (5.12e+02, 6.24e+02), (6.96e+02, 5.18e+02)],
        from: ((5.12e+02, 2.6e+02), [28, 104, 208]),
        to: ((6.96e+02, 5.18e+02), [16, 68, 148]),
    },
    Face {
        outline: &[(5.12e+02, 48.0), (6.96e+02, 1.54e+02), (5.12e+02, 2.6e+02), (3.28e+02, 1.54e+02)],
        from: ((5.12e+02, 48.0), [116, 198, 255]),
        to: ((5.12e+02, 2.6e+02), [55, 149, 244]),
    },
    Face {
        outline: &[(3.56e+02, 5.56e+02), (5.2e+02, 6.51e+02), (5.2e+02, 8.45e+02), (3.56e+02, 7.5e+02)],
        from: ((3.56e+02, 5.56e+02), [38, 182, 196]),
        to: ((5.2e+02, 8.45e+02), [16, 134, 152]),
    },
    Face {
        outline: &[(8.91e+02, 4.38e+02), (5.2e+02, 6.51e+02), (5.2e+02, 8.45e+02), (8.91e+02, 6.31e+02)],
        from: ((5.2e+02, 6.51e+02), [18, 136, 154]),
        to: ((8.91e+02, 6.31e+02), [11, 90, 108]),
    },
    Face {
        outline: &[(7.26e+02, 3.43e+02), (8.91e+02, 4.38e+02), (5.2e+02, 6.51e+02), (3.56e+02, 5.56e+02)],
        from: ((7.26e+02, 3.43e+02), [124, 232, 236]),
        to: ((5.2e+02, 6.51e+02), [44, 186, 198]),
    },
    Face {
        outline: &[(1.42e+02, 4.8e+02), (3.25e+02, 5.86e+02), (3.25e+02, 7.32e+02), (1.42e+02, 6.26e+02)],
        from: ((1.42e+02, 4.8e+02), [242, 178, 32]),
        to: ((3.25e+02, 7.32e+02), [204, 132, 10]),
    },
    Face {
        outline: &[(4.82e+02, 4.96e+02), (3.25e+02, 5.86e+02), (3.25e+02, 7.32e+02), (4.82e+02, 6.42e+02)],
        from: ((3.25e+02, 5.86e+02), [204, 132, 10]),
        to: ((4.82e+02, 6.42e+02), [156, 92, 4]),
    },
    Face {
        outline: &[(2.98e+02, 3.9e+02), (4.82e+02, 4.96e+02), (3.25e+02, 5.86e+02), (1.42e+02, 4.8e+02)],
        from: ((2.98e+02, 3.9e+02), [255, 224, 116]),
        to: ((3.25e+02, 5.86e+02), [242, 184, 38]),
    },
    Face {
        outline: &[(7.23e+02, 3.69e+02), (8.44e+02, 4.39e+02), (7.23e+02, 5.09e+02), (6.03e+02, 4.39e+02)],
        from: ((7.23e+02, 3.69e+02), [12, 96, 110]),
        to: ((7.23e+02, 5.09e+02), [8, 72, 86]),
    },
    Face {
        outline: &[(2.98e+02, 4.15e+02), (4.38e+02, 4.96e+02), (3.25e+02, 5.61e+02), (1.86e+02, 4.8e+02)],
        from: ((2.98e+02, 4.15e+02), [168, 108, 8]),
        to: ((3.25e+02, 5.61e+02), [138, 84, 5]),
    },
    Face {
        outline: &[(6.03e+02, 2.81e+02), (7.23e+02, 3.5e+02), (7.23e+02, 4.77e+02), (6.03e+02, 4.07e+02)],
        from: ((6.03e+02, 2.81e+02), [242, 178, 32]),
        to: ((7.23e+02, 4.77e+02), [204, 132, 10]),
    },
    Face {
        outline: &[(8.44e+02, 2.81e+02), (7.23e+02, 3.5e+02), (7.23e+02, 4.77e+02), (8.44e+02, 4.07e+02)],
        from: ((7.23e+02, 3.5e+02), [204, 132, 10]),
        to: ((8.44e+02, 4.07e+02), [156, 92, 4]),
    },
    Face {
        outline: &[(7.23e+02, 2.11e+02), (8.44e+02, 2.81e+02), (7.23e+02, 3.5e+02), (6.03e+02, 2.81e+02)],
        from: ((7.23e+02, 2.11e+02), [255, 224, 116]),
        to: ((7.23e+02, 3.5e+02), [242, 184, 38]),
    },
    Face {
        outline: &[(1.86e+02, 3.38e+02), (3.25e+02, 4.19e+02), (3.25e+02, 5.29e+02), (1.86e+02, 4.49e+02)],
        from: ((1.86e+02, 3.38e+02), [60, 158, 244]),
        to: ((3.25e+02, 5.29e+02), [32, 114, 212]),
    },
    Face {
        outline: &[(4.38e+02, 3.54e+02), (3.25e+02, 4.19e+02), (3.25e+02, 5.29e+02), (4.38e+02, 4.64e+02)],
        from: ((3.25e+02, 4.19e+02), [34, 116, 214]),
        to: ((4.38e+02, 4.64e+02), [20, 78, 162]),
    },
    Face {
        outline: &[(2.98e+02, 2.73e+02), (4.38e+02, 3.54e+02), (3.25e+02, 4.19e+02), (1.86e+02, 3.38e+02)],
        from: ((2.98e+02, 2.73e+02), [138, 210, 255]),
        to: ((3.25e+02, 4.19e+02), [72, 166, 248]),
    },
];

const BOUNDS: (f32, f32, f32, f32) = (73.1, 48.0, 8.78e+02, 9.28e+02);

/// Render the NestCraft application mark as row-major, straight-alpha RGBA pixels.
///
/// Returns an error unless `size` is in `1..=2048`; the image is `size` pixels square.
pub fn rgba(size: usize) -> Result<Vec<u8>, String> {
    if !(1..=2048).contains(&size) {
        return Err("icon size must be 1..=2048".into());
    }
    let ss = if size > 512 { 2 } else { 4 };
    let n = size * ss;
    let mut buf = vec![[0u8; 4]; n * n];
    let (bx, by, bw, bh) = BOUNDS;
    let pad = 0.04_f32;
    let area = n as f32 * (1.0 - 2.0 * pad);
    let s = (area / bw).min(area / bh);
    let ox = (n as f32 - bw * s) * 0.5 - bx * s;
    let oy = (n as f32 - bh * s) * 0.5 - by * s;
    for face in &FACES {
        let v: Vec<P> = face.outline.iter().map(|p| (ox + p.0 * s, oy + p.1 * s)).collect();
        let (((fx, fy), c0), ((tx, ty), c1)) = (face.from, face.to);
        let (gx, gy) = (tx - fx, ty - fy);
        let g2 = (gx * gx + gy * gy).max(1e-6);
        let (top, bottom) = v.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.1), b.max(p.1)));
        let mut xs = Vec::with_capacity(v.len());
        for y in ((top - 0.5).ceil() as i32).max(0)..=((bottom - 0.5).floor() as i32).min(n as i32 - 1) {
            let cy = y as f32 + 0.5;
            xs.clear();
            for i in 0..v.len() {
                let (a, b) = (v[i], v[(i + 1) % v.len()]);
                if (a.1 <= cy) != (b.1 <= cy) {
                    xs.push(a.0 + (cy - a.1) / (b.1 - a.1) * (b.0 - a.0));
                }
            }
            xs.sort_by(f32::total_cmp);
            for &[from, to] in xs.as_chunks::<2>().0 {
                for x in ((from - 0.5).ceil() as i32).max(0)..=((to - 0.5).floor() as i32).min(n as i32 - 1) {
                    let (px, py) = ((x as f32 + 0.5 - ox) / s, (cy - oy) / s);
                    let t = (((px - fx) * gx + (py - fy) * gy) / g2).clamp(0.0, 1.0);
                    let mix = |k: usize| (f32::from(c0[k]) + (f32::from(c1[k]) - f32::from(c0[k])) * t).round() as u8;
                    buf[y as usize * n + x as usize] = [mix(0), mix(1), mix(2), 255];
                }
            }
        }
    }
    let mut rgba = Vec::with_capacity(size * size * 4);
    for y in 0..size {
        for x in 0..size {
            let (mut sum, mut cnt) = ([0u32; 3], 0u32);
            for j in 0..ss {
                for i in 0..ss {
                    let p = buf[(y * ss + j) * n + x * ss + i];
                    if p[3] != 0 {
                        sum[0] += u32::from(p[0]);
                        sum[1] += u32::from(p[1]);
                        sum[2] += u32::from(p[2]);
                        cnt += 1;
                    }
                }
            }
            if cnt == 0 {
                rgba.extend_from_slice(&[0, 0, 0, 0]);
            } else {
                let c = |k: usize| ((sum[k] + cnt / 2) / cnt) as u8;
                let a = ((cnt * 255 + (ss * ss) as u32 / 2) / (ss * ss) as u32) as u8;
                rgba.extend_from_slice(&[c(0), c(1), c(2), a]);
            }
        }
    }
    Ok(rgba)
}

/// Window icon payload for `egui::ViewportBuilder::with_icon`.
pub fn window_icon() -> Option<egui::IconData> {
    const SIZE: usize = 64;
    let pixels = rgba(SIZE).ok()?;
    Some(egui::IconData {
        rgba: pixels,
        width: SIZE as u32,
        height: SIZE as u32,
    })
}

#[cfg(test)]
#[path = "tests/app_icon.rs"]
mod tests;
