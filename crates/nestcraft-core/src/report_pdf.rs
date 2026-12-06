//! Pure-Rust native A4 PDF exporter for [`BuildReport`].
//!
//! Renders an A4 portrait quotation sheet matching the Pentaho layout
//! (`tools/quoting_editor/sample.pdf`) on page 1 (optional PNG logo or company header,
//! creation date, 2-column Build vs. Parts metadata & pricing table, and 4 embedded
//! platform views), followed on page 2+ by the consolidated parts table and
//! post-processing price breakdown.

use std::io::{Cursor, Write as _};

use flate2::Compression;
use flate2::write::ZlibEncoder;
use pdf_writer::{Content, Filter, Finish, Name, Pdf, Rect, Ref, TextStr};

use crate::report::{BuildReport, QuoteLineKind, format_money_1dp};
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
    /// Export this quote report as a native A4 portrait PDF document (page 1 quote summary +
    /// 4 views; page 2+ parts table & post-processing breakdown when parts are present).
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
        let font_regular_id = alloc();
        let font_bold_id = alloc();
        let info_id = alloc();

        let image_refs: Vec<Ref> = placed.iter().map(|_| alloc()).collect();

        // Build page 2+ (Parts & Post-Processing Breakdown) when parts exist.
        let parts_pages = build_parts_pages(self);
        let total_pages = 1 + parts_pages.len();

        let page1_id = alloc();
        let page1_content_id = alloc();
        let mut all_page_ids = Vec::with_capacity(total_pages);
        all_page_ids.push(page1_id);

        let mut extra_page_pairs: Vec<(Ref, Ref, Vec<u8>)> = Vec::with_capacity(parts_pages.len());
        for content in parts_pages {
            let pid = alloc();
            let cid = alloc();
            all_page_ids.push(pid);
            extra_page_pairs.push((pid, cid, content));
        }

        pdf.catalog(catalog_id).pages(pages_id);
        pdf.pages(pages_id)
            .kids(all_page_ids.iter().copied())
            .count(all_page_ids.len() as i32);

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

        let content_bytes = build_page_content(self, has_logo, &placed, total_pages);
        let compressed_content = deflate_bytes(&content_bytes)?;
        pdf.stream(page1_content_id, &compressed_content)
            .filter(Filter::FlateDecode);

        {
            let mut page = pdf.page(page1_id);
            page.parent(pages_id);
            page.media_box(Rect::new(0.0, 0.0, A4_W_PT, A4_H_PT));
            page.contents(page1_content_id);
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

        for (pid, cid, raw_content) in extra_page_pairs {
            let compressed = deflate_bytes(&raw_content)?;
            pdf.stream(cid, &compressed).filter(Filter::FlateDecode);
            let mut page = pdf.page(pid);
            page.parent(pages_id);
            page.media_box(Rect::new(0.0, 0.0, A4_W_PT, A4_H_PT));
            page.contents(cid);
            let mut resources = page.resources();
            {
                let mut fonts = resources.fonts();
                fonts.pair(Name(b"F1"), font_regular_id);
                fonts.pair(Name(b"F2"), font_bold_id);
            }
            resources.finish();
        }

        Ok(pdf.finish())
    }
}

fn build_page_content(
    rep: &BuildReport,
    has_logo: bool,
    placed: &[PlacedImage],
    total_pages: usize,
) -> Vec<u8> {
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
    let divider_bottom_y = if rep.total_inserts > 0 { 531.0 } else { 532.0 };
    draw_line(&mut c, 305.0, divider_bottom_y, 305.0, 720.0);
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

    if rep.total_inserts > 0 {
        c.set_line_width(0.55);
        draw_line(&mut c, 45.0, 531.0, 305.0, 531.0);
        draw_text_left(&mut c, b"F1", fs, 45.0, 537.0, "Total Inserts:");
        draw_text_right(
            &mut c,
            b"F1",
            fs,
            298.0,
            537.0,
            &format!("{}", rep.total_inserts),
        );
    }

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

    if total_pages > 1 {
        c.set_fill_rgb(0.45, 0.47, 0.52);
        draw_text_right(&mut c, b"F1", 8.0, 550.0, 28.0, &format!("Page 1 / {total_pages}"));
    }

    c.finish().to_vec()
}

/// Build page 2+ PDF content streams containing the consolidated Parts table
/// (with itemized post-process / insert rows) and the aggregated Post-Processing
/// Price Breakdown table.
fn build_parts_pages(rep: &BuildReport) -> Vec<Vec<u8>> {
    if rep.quote_lines.is_empty() {
        return Vec::new();
    }

    const LEFT: f32 = 45.0;
    const RIGHT: f32 = 550.0;
    const TABLE_W: f32 = RIGHT - LEFT;
    const BOTTOM_Y: f32 = 54.0;
    const HEADER_H: f32 = 18.0;
    const ROW_H: f32 = 15.5;
    const FS: f32 = 8.0;

    // Column anchors across 45..550 pt.
    const COL_QTY_R: f32 = 68.0;
    const COL_PART_L: f32 = 74.0;
    const COL_PART_MAX_W: f32 = 122.0;
    const COL_SIZE_R: f32 = 276.0;
    const COL_VOL_R: f32 = 322.0;
    const COL_PROC_L: f32 = 330.0;
    const COL_PROC_MAX_W: f32 = 96.0;
    const COL_UNIT_R: f32 = 474.0;
    const COL_TOT_R: f32 = 524.0;
    const COL_MESH_R: f32 = 550.0;

    let cur = sanitize_pdf_ascii(&rep.config.currency_code);
    let meta_right = format!(
        "{}  |  {}  |  {}",
        rep.machine_name, rep.material.short_code, rep.created_at
    );

    let start_page = |is_continuation: bool| -> (Content, f32) {
        let mut c = Content::new();
        c.set_fill_rgb(0.08, 0.10, 0.14);
        let title = if is_continuation {
            "Parts & Post-Processing Breakdown (cont.)"
        } else {
            "Parts & Post-Processing Breakdown"
        };
        draw_text_left(&mut c, b"F2", 12.0, LEFT, 794.0, title);
        c.set_fill_rgb(0.38, 0.40, 0.46);
        draw_text_right(&mut c, b"F1", 8.0, RIGHT, 795.0, &meta_right);

        c.set_stroke_rgb(0.20, 0.22, 0.28);
        c.set_line_width(0.8);
        draw_line(&mut c, LEFT, 785.0, RIGHT, 785.0);

        let mut y = 772.0;
        if !is_continuation {
            c.set_fill_rgb(0.15, 0.17, 0.22);
            let count_line = if rep.excluded_oob_count > 0 {
                format!(
                    "Included Parts: {}  ({} excluded out-of-bounds)",
                    rep.included_parts.len(),
                    rep.excluded_oob_count
                )
            } else {
                format!("Included Parts: {}", rep.included_parts.len())
            };
            draw_text_left(&mut c, b"F1", 8.5, LEFT, y, &count_line);
            y -= 13.0;

            if !rep.insert_procurement.is_empty() {
                let items: Vec<String> = rep
                    .insert_procurement
                    .iter()
                    .map(|(thread, qty)| format!("{qty}x {thread}"))
                    .collect();
                let proc_text = format!(
                    "Hardware Procurement ({} total inserts): {}",
                    rep.total_inserts,
                    items.join("  |  ")
                );
                c.set_fill_rgb(0.25, 0.28, 0.34);
                draw_text_left(
                    &mut c,
                    b"F1",
                    8.5,
                    LEFT,
                    y,
                    &truncate_to_width(&proc_text, 8.5, TABLE_W),
                );
                y -= 13.0;
            }
            y -= 3.0;
        }
        (c, y)
    };

    let draw_parts_table_header = |c: &mut Content, top_y: f32| -> f32 {
        let bot_y = top_y - HEADER_H;
        draw_filled_rect(c, LEFT, bot_y, TABLE_W, HEADER_H, (0.94, 0.95, 0.97));
        c.set_stroke_rgb(0.55, 0.58, 0.64);
        c.set_line_width(0.6);
        draw_line(c, LEFT, top_y, RIGHT, top_y);
        draw_line(c, LEFT, bot_y, RIGHT, bot_y);

        let text_y = bot_y + 5.5;
        c.set_fill_rgb(0.10, 0.12, 0.16);
        draw_text_right(c, b"F2", FS, COL_QTY_R, text_y, "Qty");
        draw_text_left(c, b"F2", FS, COL_PART_L, text_y, "Part");
        draw_text_right(c, b"F2", FS, COL_SIZE_R, text_y, "Size (mm)");
        draw_text_right(c, b"F2", FS, COL_VOL_R, text_y, "Vol (cm3)");
        draw_text_left(c, b"F2", FS, COL_PROC_L, text_y, "Process / Finish");
        draw_text_right(c, b"F2", FS, COL_UNIT_R, text_y, &format!("Unit ({cur})"));
        draw_text_right(c, b"F2", FS, COL_TOT_R, text_y, &format!("Total ({cur})"));
        draw_text_right(c, b"F2", FS, COL_MESH_R, text_y, "Mesh");
        bot_y
    };

    let mut finished_pages: Vec<Content> = Vec::new();
    let (mut c, mut y) = start_page(false);
    y = draw_parts_table_header(&mut c, y);

    let mut is_first_row_on_page = true;
    for line in &rep.quote_lines {
        if y - ROW_H < BOTTOM_Y {
            finished_pages.push(c);
            let (new_c, new_y) = start_page(true);
            c = new_c;
            y = draw_parts_table_header(&mut c, new_y);
            is_first_row_on_page = true;
        }

        let bot_y = y - ROW_H;
        let text_y = bot_y + 4.5;

        match line.kind {
            QuoteLineKind::Part => {
                if !is_first_row_on_page {
                    c.set_stroke_rgb(0.82, 0.84, 0.88);
                    c.set_line_width(0.45);
                    draw_line(&mut c, LEFT, y, RIGHT, y);
                }
                c.set_fill_rgb(0.06, 0.07, 0.10);
                draw_text_right(&mut c, b"F1", FS, COL_QTY_R, text_y, &format!("{}", line.qty));
                draw_text_left(
                    &mut c,
                    b"F1",
                    FS,
                    COL_PART_L,
                    text_y,
                    &truncate_to_width(&line.name, FS, COL_PART_MAX_W),
                );
                draw_text_right(
                    &mut c,
                    b"F1",
                    FS,
                    COL_SIZE_R,
                    text_y,
                    &format!(
                        "{:.1}x{:.1}x{:.1}",
                        line.size_mm[0], line.size_mm[1], line.size_mm[2]
                    ),
                );
                draw_text_right(
                    &mut c,
                    b"F1",
                    FS,
                    COL_VOL_R,
                    text_y,
                    &format!("{:.2}", line.volume_cm3),
                );
                let proc_lbl = if line.finishing_label.is_empty() {
                    "-"
                } else {
                    line.finishing_label.as_str()
                };
                draw_text_left(
                    &mut c,
                    b"F1",
                    FS,
                    COL_PROC_L,
                    text_y,
                    &truncate_to_width(proc_lbl, FS, COL_PROC_MAX_W),
                );
                draw_text_right(
                    &mut c,
                    b"F1",
                    FS,
                    COL_UNIT_R,
                    text_y,
                    &format_money_1dp(line.unit_price),
                );
                draw_text_right(
                    &mut c,
                    b"F1",
                    FS,
                    COL_TOT_R,
                    text_y,
                    &format_money_1dp(line.line_total),
                );
                if line.is_manifold {
                    c.set_fill_rgb(0.10, 0.42, 0.22);
                    draw_text_right(&mut c, b"F1", FS, COL_MESH_R, text_y, "OK");
                } else {
                    c.set_fill_rgb(0.75, 0.12, 0.12);
                    draw_text_right(&mut c, b"F2", FS, COL_MESH_R, text_y, "Err");
                }
            }
            QuoteLineKind::Addon => {
                draw_filled_rect(&mut c, LEFT, bot_y, TABLE_W, ROW_H, (0.965, 0.97, 0.98));
                c.set_fill_rgb(0.38, 0.41, 0.47);
                draw_text_right(&mut c, b"F1", FS, COL_QTY_R, text_y, &format!("{}", line.qty));
                let indented = format!("  + {}", line.name);
                draw_text_left(
                    &mut c,
                    b"F1",
                    FS,
                    COL_PART_L,
                    text_y,
                    &truncate_to_width(&indented, FS, COL_PART_MAX_W),
                );
                c.set_fill_rgb(0.12, 0.15, 0.22);
                draw_text_left(
                    &mut c,
                    b"F1",
                    FS,
                    COL_PROC_L,
                    text_y,
                    &truncate_to_width(&line.finishing_label, FS, COL_PROC_MAX_W),
                );
                draw_text_right(
                    &mut c,
                    b"F1",
                    FS,
                    COL_UNIT_R,
                    text_y,
                    &format_money_1dp(line.unit_price),
                );
                draw_text_right(
                    &mut c,
                    b"F1",
                    FS,
                    COL_TOT_R,
                    text_y,
                    &format_money_1dp(line.line_total),
                );
            }
        }

        y = bot_y;
        is_first_row_on_page = false;
    }

    // Parts table total footer row.
    if y - HEADER_H < BOTTOM_Y {
        finished_pages.push(c);
        let (new_c, new_y) = start_page(true);
        c = new_c;
        y = draw_parts_table_header(&mut c, new_y);
    }
    let parts_total: f64 = rep.quote_lines.iter().map(|l| l.line_total).sum();
    let tot_bot = y - HEADER_H;
    draw_filled_rect(&mut c, LEFT, tot_bot, TABLE_W, HEADER_H, (0.92, 0.94, 0.96));
    c.set_stroke_rgb(0.45, 0.50, 0.58);
    c.set_line_width(0.8);
    draw_line(&mut c, LEFT, y, RIGHT, y);
    draw_line(&mut c, LEFT, tot_bot, RIGHT, tot_bot);
    let tot_text_y = tot_bot + 5.5;
    c.set_fill_rgb(0.06, 0.07, 0.10);
    draw_text_right(
        &mut c,
        b"F2",
        FS,
        COL_QTY_R,
        tot_text_y,
        &format!("{}", rep.included_parts.len()),
    );
    draw_text_left(&mut c, b"F2", FS, COL_PART_L, tot_text_y, "Parts & Post-Processing Total");
    draw_text_right(
        &mut c,
        b"F2",
        FS,
        COL_TOT_R,
        tot_text_y,
        &format_money_1dp(parts_total),
    );
    draw_text_right(&mut c, b"F2", FS, COL_MESH_R, tot_text_y, &cur);
    y = tot_bot;

    // Aggregated Post-Processing Price Breakdown sub-table.
    if !rep.post_process_breakdown.is_empty() {
        const PP_RIGHT: f32 = 430.0;
        const PP_W: f32 = PP_RIGHT - LEFT;
        const PP_PROC_L: f32 = LEFT + 4.0;
        const PP_PROC_MAX_W: f32 = 178.0;
        const PP_PARTS_R: f32 = 268.0;
        const PP_COST_R: f32 = 348.0;
        const PP_QUOTED_R: f32 = PP_RIGHT - 4.0;

        let draw_pp_header = |c: &mut Content, top_y: f32| -> f32 {
            let bot_y = top_y - HEADER_H;
            draw_filled_rect(c, LEFT, bot_y, PP_W, HEADER_H, (0.94, 0.95, 0.97));
            c.set_stroke_rgb(0.55, 0.58, 0.64);
            c.set_line_width(0.6);
            draw_line(c, LEFT, top_y, PP_RIGHT, top_y);
            draw_line(c, LEFT, bot_y, PP_RIGHT, bot_y);
            let ty = bot_y + 5.5;
            c.set_fill_rgb(0.10, 0.12, 0.16);
            draw_text_left(c, b"F2", FS, PP_PROC_L, ty, "Post-Process");
            draw_text_right(c, b"F2", FS, PP_PARTS_R, ty, "Parts");
            draw_text_right(c, b"F2", FS, PP_COST_R, ty, &format!("Base Cost ({cur})"));
            draw_text_right(c, b"F2", FS, PP_QUOTED_R, ty, &format!("Quoted ({cur})"));
            bot_y
        };

        let min_block_h = 22.0 + HEADER_H + ROW_H + HEADER_H;
        if y - min_block_h < BOTTOM_Y {
            finished_pages.push(c);
            let (new_c, new_y) = start_page(true);
            c = new_c;
            y = new_y;
        } else {
            y -= 20.0;
        }

        c.set_fill_rgb(0.08, 0.10, 0.14);
        draw_text_left(&mut c, b"F2", 10.0, LEFT, y, "Post-Processing Price Breakdown");
        y -= 8.0;
        y = draw_pp_header(&mut c, y);

        let mut pp_cost_sum = 0.0_f64;
        let mut pp_quoted_sum = 0.0_f64;
        for (idx, row) in rep.post_process_breakdown.iter().enumerate() {
            if y - ROW_H < BOTTOM_Y {
                finished_pages.push(c);
                let (new_c, new_y) = start_page(true);
                c = new_c;
                y = draw_pp_header(&mut c, new_y);
            }
            let bot_y = y - ROW_H;
            if idx % 2 == 1 {
                draw_filled_rect(&mut c, LEFT, bot_y, PP_W, ROW_H, (0.975, 0.98, 0.99));
            }
            let ty = bot_y + 4.5;
            c.set_fill_rgb(0.08, 0.10, 0.14);
            draw_text_left(
                &mut c,
                b"F1",
                FS,
                PP_PROC_L,
                ty,
                &truncate_to_width(&row.label, FS, PP_PROC_MAX_W),
            );
            draw_text_right(&mut c, b"F1", FS, PP_PARTS_R, ty, &format!("{}", row.part_qty));
            draw_text_right(&mut c, b"F1", FS, PP_COST_R, ty, &format_money_1dp(row.cost));
            draw_text_right(
                &mut c,
                b"F1",
                FS,
                PP_QUOTED_R,
                ty,
                &format_money_1dp(row.quoted_price),
            );
            pp_cost_sum += row.cost;
            pp_quoted_sum += row.quoted_price;
            y = bot_y;
        }

        if y - HEADER_H < BOTTOM_Y {
            finished_pages.push(c);
            let (new_c, new_y) = start_page(true);
            c = new_c;
            y = draw_pp_header(&mut c, new_y);
        }
        let pp_tot_bot = y - HEADER_H;
        draw_filled_rect(&mut c, LEFT, pp_tot_bot, PP_W, HEADER_H, (0.92, 0.94, 0.96));
        c.set_stroke_rgb(0.45, 0.50, 0.58);
        c.set_line_width(0.8);
        draw_line(&mut c, LEFT, y, PP_RIGHT, y);
        draw_line(&mut c, LEFT, pp_tot_bot, PP_RIGHT, pp_tot_bot);
        let ty = pp_tot_bot + 5.5;
        c.set_fill_rgb(0.06, 0.07, 0.10);
        draw_text_left(&mut c, b"F2", FS, PP_PROC_L, ty, "Total Post-Processing");
        draw_text_right(&mut c, b"F2", FS, PP_COST_R, ty, &format_money_1dp(pp_cost_sum));
        draw_text_right(
            &mut c,
            b"F2",
            FS,
            PP_QUOTED_R,
            ty,
            &format!("{} {cur}", format_money_1dp(pp_quoted_sum)),
        );
    }

    finished_pages.push(c);

    // Stamp page numbers ("Page 2 / N", ...) onto every generated parts page.
    let total_pages = 1 + finished_pages.len();
    finished_pages
        .into_iter()
        .enumerate()
        .map(|(idx, mut page_c)| {
            page_c.set_fill_rgb(0.45, 0.47, 0.52);
            draw_text_right(
                &mut page_c,
                b"F1",
                8.0,
                RIGHT,
                28.0,
                &format!("Page {} / {total_pages}", idx + 2),
            );
            page_c.finish().to_vec()
        })
        .collect()
}

fn draw_filled_rect(c: &mut Content, x: f32, y: f32, w: f32, h: f32, rgb: (f32, f32, f32)) {
    c.save_state();
    c.set_fill_rgb(rgb.0, rgb.1, rgb.2);
    c.rect(x, y, w, h);
    c.fill_nonzero();
    c.restore_state();
}

fn truncate_to_width(text: &str, font_size: f32, max_w: f32) -> String {
    let clean = sanitize_pdf_ascii(text);
    if approx_helvetica_width(&clean, font_size) <= max_w {
        return clean;
    }
    let ell_w = approx_helvetica_width("...", font_size);
    let budget = (max_w - ell_w).max(0.0);
    let mut out = String::new();
    for ch in clean.chars() {
        out.push(ch);
        if approx_helvetica_width(&out, font_size) > budget {
            out.pop();
            break;
        }
    }
    out.push_str("...");
    out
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
        assert!(pdf_bytes.windows(8).any(|w| w == b"/Count 1"));
    }

    #[test]
    fn pdf_export_includes_parts_table_and_post_process_breakdown_pages() {
        use crate::model::{PartQuotingParams, ThreadedInsertSpec};

        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        let p1 = job.add_part("Enclosure", unit_cube_mesh());
        if let Some(proto) = job.part_mut(p1) {
            proto.quoting = PartQuotingParams {
                amt_blast: true,
                dye_dipping: true,
                dye_color: "Black".to_owned(),
                paint_coating: false,
                paint_spec: String::new(),
                inserts: vec![
                    ThreadedInsertSpec::from_catalog("m3", 4),
                    ThreadedInsertSpec::from_catalog("m4", 2),
                ],
                shop_notes: String::new(),
            };
        }
        job.add_instance(
            p1,
            [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
        )
        .expect("place");

        let rep = BuildReport::generate(&job);
        assert_eq!(rep.total_inserts, 6);
        let page1_bytes = build_page_content(&rep, false, &[], 2);
        let page1_text = String::from_utf8_lossy(&page1_bytes);
        assert!(page1_text.contains("Total Inserts:"));

        let parts_pages = build_parts_pages(&rep);
        assert_eq!(parts_pages.len(), 1);
        let page2_text = String::from_utf8_lossy(&parts_pages[0]);
        assert!(page2_text.contains("Parts & Post-Processing Breakdown"));
        assert!(page2_text.contains("6 total inserts"));
        assert!(page2_text.contains("Enclosure"));
        assert!(page2_text.contains("Base Print"));
        assert!(page2_text.contains("AMT BLAST"));
        assert!(page2_text.contains("Dye: Black"));
        assert!(page2_text.contains("4x M3"));
        assert!(page2_text.contains("2x M4"));
        assert!(page2_text.contains("Post-Processing Price Breakdown"));
        assert!(page2_text.contains("Inserts: M3"));
        assert!(page2_text.contains("Inserts: M4"));
        assert!(page2_text.contains("Page 2 / 2"));

        let pdf_bytes = rep.to_pdf().expect("pdf");
        assert!(pdf_bytes.starts_with(b"%PDF-"));
        assert!(pdf_bytes.windows(8).any(|w| w == b"/Count 2"));
    }

    #[test]
    fn pdf_export_paginates_large_parts_tables() {
        let mut job = BuildJob::new(MachineProfile::FormigaP110);
        for i in 0..55 {
            let pid = job.add_part(&format!("Part_{i:02}"), unit_cube_mesh());
            if let Some(proto) = job.part_mut(pid) {
                proto.quoting.amt_blast = true;
            }
            job.add_instance(
                pid,
                [[1.0, 0.0, 0.0, 10.0], [0.0, 1.0, 0.0, 10.0], [0.0, 0.0, 1.0, 0.0]],
            )
            .expect("place");
        }

        let rep = BuildReport::generate(&job);
        let parts_pages = build_parts_pages(&rep);
        assert!(
            parts_pages.len() >= 3,
            "expected multi-page pagination for 110 quote lines, got {}",
            parts_pages.len()
        );
        let pdf_bytes = rep.to_pdf().expect("multi-page pdf");
        assert!(pdf_bytes.starts_with(b"%PDF-"));
        assert!(pdf_bytes.windows(5).any(|w| w == b"%%EOF"));
    }
}
