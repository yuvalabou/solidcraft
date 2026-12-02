//! Pure-Rust native A4 PDF exporter for [`BuildReport`].
//!
//! Renders a single-page A4 portrait quotation sheet matching the Pentaho layout
//! (`tools/quoting_editor/sample.pdf`): optional PNG logo or company header,
//! creation date, 2-column Build vs. Parts metadata & pricing table, and 4
//! embedded platform views (large Isometric + stacked Front / Top / Side).

use std::io::{Cursor, Write as _};

use flate2::Compression;
use flate2::write::ZlibEncoder;
use pdf_writer::{Content, Filter, Finish, Name, Pdf, Rect, Ref, TextStr};

use crate::report::{BuildReport, format_money_1dp};
use crate::{NestCraftError, Result};

const A4_W_PT: f32 = 595.28;
const A4_H_PT: f32 = 841.89;

/// Decoded opaque RGB image ready to be written as a PDF image XObject.
struct DecodedRgbImage {
    width: u32,
    height: u32,
    rgb_deflated: Vec<u8>,
}

struct PlacedImage {
    name: &'static str,
    image: DecodedRgbImage,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
}

impl BuildReport {
    /// Export this quote report as a native single-page A4 portrait PDF document.
    pub fn to_pdf(&self) -> Result<Vec<u8>> {
        let mut placed: Vec<PlacedImage> = Vec::new();

        // Optional header logo (top-left, max 170 x 48 pt).
        let has_logo = if let Some(logo_bytes) = &self.logo_png
            && !logo_bytes.is_empty()
            && let Some(img) = decode_png_to_opaque_rgb(logo_bytes)
        {
            let (x, y, w, h) = fit_box_left(img.width, img.height, 45.0, 756.0, 170.0, 48.0);
            placed.push(PlacedImage {
                name: "ImLogo",
                image: img,
                x,
                y,
                w,
                h,
            });
            true
        } else {
            false
        };

        // Bottom 4-view platform renders.
        if !self.views.iso_png.is_empty()
            && let Some(img) = decode_png_to_opaque_rgb(&self.views.iso_png)
        {
            let (x, y, w, h) = fit_box_centered(img.width, img.height, 45.0, 55.0, 340.0, 455.0);
            placed.push(PlacedImage {
                name: "ImIso",
                image: img,
                x,
                y,
                w,
                h,
            });
        }
        if !self.views.front_png.is_empty()
            && let Some(img) = decode_png_to_opaque_rgb(&self.views.front_png)
        {
            let (x, y, w, h) = fit_box_centered(img.width, img.height, 398.0, 370.0, 152.0, 135.0);
            placed.push(PlacedImage {
                name: "ImFront",
                image: img,
                x,
                y,
                w,
                h,
            });
        }
        if !self.views.top_png.is_empty()
            && let Some(img) = decode_png_to_opaque_rgb(&self.views.top_png)
        {
            let (x, y, w, h) = fit_box_centered(img.width, img.height, 398.0, 212.0, 152.0, 148.0);
            placed.push(PlacedImage {
                name: "ImTop",
                image: img,
                x,
                y,
                w,
                h,
            });
        }
        if !self.views.side_png.is_empty()
            && let Some(img) = decode_png_to_opaque_rgb(&self.views.side_png)
        {
            let (x, y, w, h) = fit_box_centered(img.width, img.height, 398.0, 55.0, 152.0, 145.0);
            placed.push(PlacedImage {
                name: "ImSide",
                image: img,
                x,
                y,
                w,
                h,
            });
        }

        let mut pdf = Pdf::new();
        let mut next_id = 1_i32;
        let mut alloc = || {
            let r = Ref::new(next_id);
            next_id += 1;
            r
        };

        let catalog_id = alloc();
        let pages_id = alloc();
        let page_id = alloc();
        let content_id = alloc();
        let font_regular_id = alloc();
        let font_bold_id = alloc();
        let info_id = alloc();

        let image_refs: Vec<Ref> = placed.iter().map(|_| alloc()).collect();

        pdf.catalog(catalog_id).pages(pages_id);
        pdf.pages(pages_id).kids([page_id]).count(1);

        {
            let mut info = pdf.document_info(info_id);
            info.producer(TextStr("NestCraft"));
            let title = format!("SLS Quote - {}", sanitize_pdf_ascii(&self.machine_name));
            info.title(TextStr(&title));
        }

        pdf.type1_font(font_regular_id).base_font(Name(b"Helvetica"));
        pdf.type1_font(font_bold_id)
            .base_font(Name(b"Helvetica-Bold"));

        for (item, &img_ref) in placed.iter().zip(&image_refs) {
            let mut xobj = pdf.image_xobject(img_ref, &item.image.rgb_deflated);
            xobj.filter(Filter::FlateDecode);
            xobj.width(item.image.width as i32);
            xobj.height(item.image.height as i32);
            xobj.color_space().device_rgb();
            xobj.bits_per_component(8);
            xobj.finish();
        }

        let content_bytes = build_page_content(self, has_logo, &placed);
        let compressed_content = deflate_bytes(&content_bytes)?;
        pdf.stream(content_id, &compressed_content)
            .filter(Filter::FlateDecode);

        {
            let mut page = pdf.page(page_id);
            page.parent(pages_id);
            page.media_box(Rect::new(0.0, 0.0, A4_W_PT, A4_H_PT));
            page.contents(content_id);
            let mut resources = page.resources();
            {
                let mut fonts = resources.fonts();
                fonts.pair(Name(b"F1"), font_regular_id);
                fonts.pair(Name(b"F2"), font_bold_id);
            }
            if !placed.is_empty() {
                let mut xobjs = resources.x_objects();
                for (item, &img_ref) in placed.iter().zip(&image_refs) {
                    xobjs.pair(Name(item.name.as_bytes()), img_ref);
                }
            }
            resources.finish();
        }

        Ok(pdf.finish())
    }
}

fn build_page_content(rep: &BuildReport, has_logo: bool, placed: &[PlacedImage]) -> Vec<u8> {
    let mut c = Content::new();

    // Draw embedded images first (logo + 4 platform views).
    for item in placed {
        c.save_state();
        c.transform([item.w, 0.0, 0.0, item.h, item.x, item.y]);
        c.x_object(Name(item.name.as_bytes()));
        c.restore_state();
    }

    // Text fallback header when no PNG logo is set.
    if !has_logo {
        c.set_fill_rgb(0.24, 0.26, 0.30);
        draw_text_left(&mut c, b"F2", 18.0, 45.0, 774.0, &rep.config.company_name);
    }

    // Standard black text & vector rules.
    c.set_fill_rgb(0.05, 0.05, 0.07);
    c.set_stroke_rgb(0.12, 0.12, 0.15);

    // Creation date row.
    draw_text_left(&mut c, b"F1", 9.0, 45.0, 735.0, "Report creation date:");
    draw_text_right(&mut c, b"F1", 9.0, 550.0, 735.0, &rep.created_at);

    // Structural rules matching sample.pdf.
    c.set_line_width(0.7);
    // Central vertical divider between metadata and pricing.
    draw_line(&mut c, 305.0, 532.0, 305.0, 720.0);
    // Main header underline across both columns.
    draw_line(&mut c, 45.0, 682.0, 550.0, 682.0);
    // Short vertical divider between Build and Parts header.
    draw_line(&mut c, 434.0, 684.0, 434.0, 700.0);
    // Vertical divider between Build and Parts numbers (Printing..Margin rows).
    draw_line(&mut c, 434.0, 558.0, 434.0, 654.0);

    // Left table horizontal row rules.
    c.set_line_width(0.55);
    for &rule_y in &[656.0_f32, 631.0, 606.0, 581.0, 556.0] {
        draw_line(&mut c, 45.0, rule_y, 305.0, rule_y);
    }

    // Left column headers (X, Y, Z).
    let fs = 10.5_f32;
    draw_text_right(&mut c, b"F1", fs, 185.0, 688.0, "X");
    draw_text_right(&mut c, b"F1", fs, 240.0, 688.0, "Y");
    draw_text_right(&mut c, b"F1", fs, 298.0, 688.0, "Z");

    // Left column rows.
    draw_text_left(&mut c, b"F1", fs, 45.0, 662.0, "Outbox Size:");
    draw_text_right(&mut c, b"F1", fs, 185.0, 662.0, &format!("{:.1}", rep.outbox_mm[0]));
    draw_text_right(&mut c, b"F1", fs, 240.0, 662.0, &format!("{:.1}", rep.outbox_mm[1]));
    draw_text_right(&mut c, b"F1", fs, 298.0, 662.0, &format!("{:.3}", rep.outbox_mm[2]));

    draw_text_left(&mut c, b"F1", fs, 45.0, 637.0, "Parts on Platform:");
    draw_text_right(&mut c, b"F1", fs, 298.0, 637.0, &format!("{}", rep.included_parts.len()));

    draw_text_left(&mut c, b"F1", fs, 45.0, 612.0, "Platform Density:");
    draw_text_right(&mut c, b"F1", fs, 268.0, 612.0, &format!("{:.2}", rep.platform_density_pct));

    draw_text_left(&mut c, b"F1", fs, 45.0, 587.0, "Machine:");
    draw_text_right(&mut c, b"F1", fs, 298.0, 587.0, &rep.machine_name);

    draw_text_left(&mut c, b"F1", fs, 45.0, 562.0, "Material:");
    draw_text_left(&mut c, b"F1", fs, 140.0, 562.0, rep.material.short_code);
    draw_text_right(&mut c, b"F1", fs, 264.0, 562.0, &format!("{:.2}", rep.platform_weight_kg));
    draw_text_right(&mut c, b"F1", fs, 298.0, 562.0, "Kg");

    // Right column headers (Build: | Parts:).
    draw_text_right(&mut c, b"F1", fs, 424.0, 688.0, "Build:");
    draw_text_right(&mut c, b"F1", fs, 496.0, 688.0, "Parts:");

    let cur = &rep.config.currency_code;

    // Handling row (centered across Build & Parts).
    draw_text_left(&mut c, b"F1", fs, 314.0, 662.0, "Handling:");
    draw_text_centered(&mut c, b"F1", fs, 434.0, 662.0, &format_money_1dp(rep.handling_cost));
    draw_text_right(&mut c, b"F1", fs, 550.0, 662.0, cur);

    // Printing row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 637.0, "Printing:");
    draw_text_right(&mut c, b"F1", fs, 426.0, 637.0, &format_money_1dp(rep.printing_build_cost));
    draw_text_right(&mut c, b"F1", fs, 498.0, 637.0, &format_money_1dp(rep.printing_parts_cost));
    draw_text_right(&mut c, b"F1", fs, 550.0, 637.0, cur);

    // Material row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 612.0, "Material:");
    draw_text_right(&mut c, b"F1", fs, 426.0, 612.0, &format_money_1dp(rep.material_build_cost));
    draw_text_right(&mut c, b"F1", fs, 498.0, 612.0, &format_money_1dp(rep.material_parts_cost));
    draw_text_right(&mut c, b"F1", fs, 550.0, 612.0, cur);

    // Optional Add-ons row (finishing + threaded inserts) shifts Total/Margin/Part down cleanly.
    let shift = if rep.addons_total_cost > 0.005 {
        draw_text_left(&mut c, b"F1", fs, 314.0, 587.0, "Add-ons:");
        draw_text_centered(&mut c, b"F1", fs, 434.0, 587.0, &format_money_1dp(rep.addons_total_cost));
        draw_text_right(&mut c, b"F1", fs, 550.0, 587.0, cur);
        22.0_f32
    } else {
        0.0_f32
    };

    // Total row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 587.0 - shift, "Total:");
    draw_text_right(&mut c, b"F1", fs, 426.0, 587.0 - shift, &format_money_1dp(rep.total_build_cost));
    draw_text_right(&mut c, b"F1", fs, 498.0, 587.0 - shift, &format_money_1dp(rep.total_parts_cost));
    draw_text_right(&mut c, b"F1", fs, 550.0, 587.0 - shift, cur);

    // Margin row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 562.0 - shift, "Margin:");
    draw_text_right(&mut c, b"F1", fs, 426.0, 562.0 - shift, &format_money_1dp(rep.margin_build_price));
    draw_text_right(&mut c, b"F1", fs, 498.0, 562.0 - shift, &format_money_1dp(rep.margin_parts_price));
    draw_text_right(&mut c, b"F1", fs, 550.0, 562.0 - shift, cur);

    // Per-part row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 537.0 - shift, "Part:");
    draw_text_right(&mut c, b"F1", fs, 498.0, 537.0 - shift, &format_money_1dp(rep.per_part_price));
    draw_text_right(&mut c, b"F1", fs, 550.0, 537.0 - shift, cur);

    c.finish().to_vec()
}

fn draw_line(c: &mut Content, x0: f32, y0: f32, x1: f32, y1: f32) {
    c.move_to(x0, y0);
    c.line_to(x1, y1);
    c.stroke();
}

fn draw_text_left(c: &mut Content, font: &[u8], size: f32, x: f32, y: f32, text: &str) {
    let clean = sanitize_pdf_ascii(text);
    c.begin_text();
    c.set_font(Name(font), size);
    c.next_line(x, y);
    c.show(pdf_writer::Str(clean.as_bytes()));
    c.end_text();
}

fn draw_text_right(c: &mut Content, font: &[u8], size: f32, right_x: f32, y: f32, text: &str) {
    let clean = sanitize_pdf_ascii(text);
    let w = approx_helvetica_width(&clean, size);
    draw_text_left(c, font, size, right_x - w, y, &clean);
}

fn draw_text_centered(c: &mut Content, font: &[u8], size: f32, center_x: f32, y: f32, text: &str) {
    let clean = sanitize_pdf_ascii(text);
    let w = approx_helvetica_width(&clean, size);
    draw_text_left(c, font, size, center_x - w * 0.5, y, &clean);
}

/// Standard Helvetica AFM glyph widths (1/1000 em) for clean right/center alignment.
fn approx_helvetica_width(s: &str, font_size: f32) -> f32 {
    let total_em: f32 = s
        .bytes()
        .map(|b| match b {
            b' ' | b'.' | b',' | b':' | b';' | b'!' | b'|' | b'i' | b'l' | b'I' => 278.0,
            b't' | b'f' | b'j' | b'r' | b'-' | b'/' | b'(' | b')' => 333.0,
            b'0'..=b'9' => 556.0,
            b'a'..=b'z' => match b {
                b'm' | b'w' => 833.0,
                b'k' | b'v' | b'x' | b'y' | b'z' => 500.0,
                _ => 556.0,
            },
            b'A'..=b'Z' => match b {
                b'M' => 833.0,
                b'W' => 944.0,
                b'J' => 500.0,
                b'L' | b'F' | b'T' => 611.0,
                b'G' | b'O' | b'Q' => 778.0,
                b'C' | b'D' | b'H' | b'N' | b'R' | b'U' => 722.0,
                _ => 667.0,
            },
            _ => 556.0,
        })
        .sum();
    (total_em / 1000.0) * font_size
}

fn sanitize_pdf_ascii(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            ' '..='~' => out.push(ch),
            '×' => out.push('x'),
            '—' | '–' => out.push('-'),
            '₪' => out.push_str("ILS"),
            _ => out.push('?'),
        }
    }
    out
}

fn fit_box_centered(
    img_w: u32,
    img_h: u32,
    box_x: f32,
    box_y: f32,
    box_w: f32,
    box_h: f32,
) -> (f32, f32, f32, f32) {
    let iw = (img_w.max(1)) as f32;
    let ih = (img_h.max(1)) as f32;
    let scale = (box_w / iw).min(box_h / ih);
    let w = iw * scale;
    let h = ih * scale;
    let x = box_x + (box_w - w) * 0.5;
    let y = box_y + (box_h - h) * 0.5;
    (x, y, w, h)
}

fn fit_box_left(
    img_w: u32,
    img_h: u32,
    box_x: f32,
    box_y: f32,
    box_w: f32,
    box_h: f32,
) -> (f32, f32, f32, f32) {
    let iw = (img_w.max(1)) as f32;
    let ih = (img_h.max(1)) as f32;
    let scale = (box_w / iw).min(box_h / ih);
    let w = iw * scale;
    let h = ih * scale;
    let y = box_y + (box_h - h) * 0.5;
    (box_x, y, w, h)
}

/// Decode a PNG byte slice into opaque RGB (composited over white) and Flate-compress it.
/// Returns `None` on malformed/corrupt PNGs instead of panicking.
fn decode_png_to_opaque_rgb(bytes: &[u8]) -> Option<DecodedRgbImage> {
    let mut decoder = png::Decoder::new(Cursor::new(bytes));
    decoder.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut reader = decoder.read_info().ok()?;
    let buf_size = reader.output_buffer_size()?;
    if buf_size > 64 * 1024 * 1024 {
        return None;
    }
    let mut raw = vec![0u8; buf_size];
    let info = reader.next_frame(&mut raw).ok()?;
    let samples = &raw[..info.buffer_size()];
    let pixel_count = (info.width as usize).checked_mul(info.height as usize)?;
    if pixel_count == 0 {
        return None;
    }
    let mut rgb = Vec::with_capacity(pixel_count.checked_mul(3)?);
    match info.color_type {
        png::ColorType::Rgb => {
            if samples.len() < pixel_count * 3 {
                return None;
            }
            rgb.extend_from_slice(&samples[..pixel_count * 3]);
        }
        png::ColorType::Rgba => {
            if samples.len() < pixel_count * 4 {
                return None;
            }
            for px in samples[..pixel_count * 4].as_chunks::<4>().0 {
                let a = u16::from(px[3]);
                let inv = 255 - a;
                rgb.push(((u16::from(px[0]) * a + 255 * inv + 127) / 255) as u8);
                rgb.push(((u16::from(px[1]) * a + 255 * inv + 127) / 255) as u8);
                rgb.push(((u16::from(px[2]) * a + 255 * inv + 127) / 255) as u8);
            }
        }
        png::ColorType::Grayscale => {
            if samples.len() < pixel_count {
                return None;
            }
            for &g in &samples[..pixel_count] {
                rgb.extend_from_slice(&[g, g, g]);
            }
        }
        png::ColorType::GrayscaleAlpha => {
            if samples.len() < pixel_count * 2 {
                return None;
            }
            for px in samples[..pixel_count * 2].as_chunks::<2>().0 {
                let a = u16::from(px[1]);
                let inv = 255 - a;
                let g = ((u16::from(px[0]) * a + 255 * inv + 127) / 255) as u8;
                rgb.extend_from_slice(&[g, g, g]);
            }
        }
        png::ColorType::Indexed => return None,
    }

    let rgb_deflated = deflate_bytes(&rgb).ok()?;
    Some(DecodedRgbImage {
        width: info.width,
        height: info.height,
        rgb_deflated,
    })
}

fn deflate_bytes(data: &[u8]) -> Result<Vec<u8>> {
    let mut enc = ZlibEncoder::new(Vec::new(), Compression::default());
    enc.write_all(data)
        .map_err(|e| NestCraftError::InvalidInput(format!("PDF deflate error: {e}")))?;
    enc.finish()
        .map_err(|e| NestCraftError::InvalidInput(format!("PDF deflate finish error: {e}")))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{BuildJob, MachineProfile, TriMesh};
    use std::sync::Arc;

    fn tiny_png(w: u32, h: u32) -> Vec<u8> {
        let mut out = Vec::new();
        {
            let mut enc = png::Encoder::new(&mut out, w, h);
            enc.set_color(png::ColorType::Rgba);
            enc.set_depth(png::BitDepth::Eight);
            let mut writer = enc.write_header().expect("header");
            let data = vec![200u8; (w * h * 4) as usize];
            writer.write_image_data(&data).expect("pixels");
        }
        out
    }

    fn unit_cube_mesh() -> Arc<TriMesh> {
        let positions = vec![
            [0.0, 0.0, 0.0],
            [20.0, 0.0, 0.0],
            [20.0, 20.0, 0.0],
            [0.0, 20.0, 0.0],
            [0.0, 0.0, 20.0],
            [20.0, 0.0, 20.0],
            [20.0, 20.0, 20.0],
            [0.0, 20.0, 20.0],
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
        Arc::new(TriMesh::from_indexed(positions, indices).expect("cube"))
    }

    #[test]
    fn pdf_export_produces_valid_pdf_with_views_and_logo() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let pid = job.add_part("Bracket", unit_cube_mesh());
        job.add_instance(
            pid,
            [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
        )
        .expect("place");

        let mut rep = BuildReport::generate(&job);
        rep.logo_png = Some(tiny_png(16, 8));
        rep.views.iso_png = tiny_png(32, 24);
        rep.views.front_png = tiny_png(24, 12);
        rep.views.top_png = tiny_png(24, 24);
        rep.views.side_png = tiny_png(24, 12);

        let pdf_bytes = rep.to_pdf().expect("pdf");
        assert!(pdf_bytes.starts_with(b"%PDF-"));
        assert!(pdf_bytes.windows(5).any(|w| w == b"%%EOF"));
        assert!(pdf_bytes.windows(6).any(|w| w == b"ImLogo"));
        assert!(pdf_bytes.windows(5).any(|w| w == b"ImIso"));
    }

    #[test]
    fn pdf_export_handles_corrupt_png_gracefully() {
        let job = BuildJob::new(MachineProfile::FormigaP110);
        let mut rep = BuildReport::generate(&job);
        rep.logo_png = Some(b"not a valid png".to_vec());
        rep.views.iso_png = b"corrupt".to_vec();

        let pdf_bytes = rep.to_pdf().expect("pdf must succeed despite corrupt images");
        assert!(pdf_bytes.starts_with(b"%PDF-"));
        assert!(pdf_bytes.windows(5).any(|w| w == b"%%EOF"));
    }
}
