//! Pure-Rust native A4 PDF exporter for [`BuildReport`].
//!
//! Renders an A4 portrait quotation sheet matching the Pentaho layout
//! (`tools/quoting_editor/sample.pdf`) on page 1 (optional PNG logo or company header,
//! creation date, 2-column Build vs. Parts metadata & pricing table, and 4 embedded
//! platform views), followed on page 2+ by the consolidated parts table and
//! post-processing price breakdown.

use std::collections::HashMap;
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

struct PartThumbXObj {
    name: String,
    image: DecodedRgbImage,
    pdf_ref: Ref,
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
            let (x, y, w, h) = fit_box(img.width, img.height, 45.0, 756.0, 170.0, 48.0, false);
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
        for (name, png, x0, y0, mw, mh) in [
            ("ImIso", &self.views.iso_png, 45.0, 55.0, 340.0, 455.0),
            ("ImFront", &self.views.front_png, 398.0, 370.0, 152.0, 135.0),
            ("ImTop", &self.views.top_png, 398.0, 212.0, 152.0, 148.0),
            ("ImSide", &self.views.side_png, 398.0, 55.0, 152.0, 145.0),
        ] {
            if !png.is_empty()
                && let Some(img) = decode_png_to_opaque_rgb(png)
            {
                let (x, y, w, h) = fit_box(img.width, img.height, x0, y0, mw, mh, true);
                placed.push(PlacedImage { name, image: img, x, y, w, h });
            }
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

        // Decode unique per-part thumbnails for Page 2+ (gracefully skipping corrupt PNGs).
        let mut part_thumbs: HashMap<u32, PartThumbXObj> = HashMap::new();
        let mut thumb_order: Vec<u32> = Vec::new();
        if self.config.include_parts_table {
            for row in &self.part_rows {
                if part_thumbs.contains_key(&row.part_id) {
                    continue;
                }
                if let Some(png_bytes) = self.part_thumbnails.get(&row.part_id)
                    && !png_bytes.is_empty()
                    && let Some(img) = decode_png_to_opaque_rgb(png_bytes)
                {
                    let idx = thumb_order.len();
                    let pdf_ref = alloc();
                    thumb_order.push(row.part_id);
                    part_thumbs.insert(
                        row.part_id,
                        PartThumbXObj {
                            name: format!("ImPart{idx}"),
                            image: img,
                            pdf_ref,
                        },
                    );
                }
            }
        }

        // Build page 2+ (Parts & Post-Processing Breakdown) when parts exist.
        let parts_pages = build_parts_pages(self, &part_thumbs);
        let total_pages = 1 + parts_pages.len();

        let page1_id = alloc();
        let page1_content_id = alloc();
        let mut all_page_ids = Vec::with_capacity(total_pages);
        all_page_ids.push(page1_id);

        let mut extra_page_pairs: Vec<(Ref, Ref, Vec<u8>, Vec<(String, Ref)>)> =
            Vec::with_capacity(parts_pages.len());
        for (content, xobjs) in parts_pages {
            let pid = alloc();
            let cid = alloc();
            all_page_ids.push(pid);
            extra_page_pairs.push((pid, cid, content, xobjs));
        }

        pdf.catalog(catalog_id).pages(pages_id);
        pdf.pages(pages_id)
            .kids(all_page_ids.iter().copied())
            .count(all_page_ids.len() as i32);

        {
            let mut info = pdf.document_info(info_id);
            info.producer(TextStr("NestCraft"));
            let stem = self.default_export_stem();
            let title = if stem == "sls_quote" {
                format!("SLS Quote - {}", sanitize_pdf_ascii(&self.machine_name))
            } else {
                format!(
                    "SLS Quote - {} ({})",
                    sanitize_pdf_ascii(&stem),
                    sanitize_pdf_ascii(&self.machine_name)
                )
            };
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
        for &part_id in &thumb_order {
            if let Some(thumb) = part_thumbs.get(&part_id) {
                let mut xobj = pdf.image_xobject(thumb.pdf_ref, &thumb.image.rgb_deflated);
                xobj.filter(Filter::FlateDecode);
                xobj.width(thumb.image.width as i32);
                xobj.height(thumb.image.height as i32);
                xobj.color_space().device_rgb();
                xobj.bits_per_component(8);
                xobj.finish();
            }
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

        for (pid, cid, raw_content, page_xobjs) in extra_page_pairs {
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
            if !page_xobjs.is_empty() {
                let mut xobjs = resources.x_objects();
                for (name, img_ref) in &page_xobjs {
                    xobjs.pair(Name(name.as_bytes()), *img_ref);
                }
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

    // Optional per-bed / per-quote metadata in the top-right header.
    let mut header_meta_lines: Vec<String> = Vec::new();
    if !rep.metadata.quote_number.trim().is_empty() {
        header_meta_lines.push(format!("Quote #: {}", rep.metadata.quote_number.trim()));
    }
    if !rep.metadata.bed_name.trim().is_empty() {
        header_meta_lines.push(format!("Bed: {}", rep.metadata.bed_name.trim()));
    }
    if !rep.metadata.customer.trim().is_empty() {
        header_meta_lines.push(format!("Customer: {}", rep.metadata.customer.trim()));
    }
    if !rep.metadata.prepared_by.trim().is_empty() {
        header_meta_lines.push(format!("Prepared By: {}", rep.metadata.prepared_by.trim()));
    }
    let mut meta_y = 788.0_f32;
    for line in header_meta_lines {
        c.set_fill_rgb(0.18, 0.20, 0.25);
        draw_text_right(
            &mut c,
            b"F1",
            9.0,
            550.0,
            meta_y,
            &truncate_to_width(&line, 9.0, 310.0),
        );
        meta_y -= 12.0;
    }
    c.set_fill_rgb(0.05, 0.05, 0.07);
    if !rep.metadata.notes.trim().is_empty() {
        let note_line = format!("Notes: {}", rep.metadata.notes.trim());
        draw_text_left(
            &mut c,
            b"F1",
            8.5,
            45.0,
            723.0,
            &truncate_to_width(&note_line, 8.5, 505.0),
        );
    }

    // Structural rules matching sample.pdf.
    c.set_line_width(0.7);
    // Central vertical divider between metadata and pricing.
    draw_line(&mut c, 305.0, 532.0, 305.0, 720.0);
    // Main header underline across both columns.
    draw_line(&mut c, 45.0, 682.0, 550.0, 682.0);
    // Short vertical divider between Build and Parts header.
    draw_line(&mut c, 434.0, 684.0, 434.0, 700.0);
    // Vertical divider between Build and Parts numbers (Printing..Part rows).
    draw_line(&mut c, 434.0, 533.0, 434.0, 654.0);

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
    draw_text_left(&mut c, b"F1", fs, 140.0, 562.0, &rep.material.short_code);
    draw_text_right(&mut c, b"F1", fs, 264.0, 562.0, &format!("{:.2}", rep.platform_weight_kg));
    draw_text_right(&mut c, b"F1", fs, 298.0, 562.0, "Kg");

    if rep.is_multi_bed_order() {
        draw_text_left(&mut c, b"F2", fs, 45.0, 537.0, "Order Scope:");
        draw_text_right(&mut c, b"F2", fs, 298.0, 537.0, &rep.order_scope_compact_pdf());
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

    // Total row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 587.0, "Total:");
    draw_text_right(&mut c, b"F1", fs, 426.0, 587.0, &format_money_1dp(rep.total_build_cost));
    draw_text_right(&mut c, b"F1", fs, 498.0, 587.0, &format_money_1dp(rep.total_parts_cost));
    draw_text_right(&mut c, b"F1", fs, 550.0, 587.0, cur);

    // Margin row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 562.0, "Margin:");
    draw_text_right(&mut c, b"F1", fs, 426.0, 562.0, &format_money_1dp(rep.margin_build_price));
    draw_text_right(&mut c, b"F1", fs, 498.0, 562.0, &format_money_1dp(rep.margin_parts_price));
    draw_text_right(&mut c, b"F1", fs, 550.0, 562.0, cur);

    // Per-part row.
    draw_text_left(&mut c, b"F1", fs, 314.0, 537.0, "Part:");
    draw_text_right(&mut c, b"F1", fs, 426.0, 537.0, &format_money_1dp(rep.per_part_build_price()));
    draw_text_right(&mut c, b"F1", fs, 498.0, 537.0, &format_money_1dp(rep.per_part_price));
    draw_text_right(&mut c, b"F1", fs, 550.0, 537.0, cur);

    if total_pages > 1 {
        c.set_fill_rgb(0.45, 0.47, 0.52);
        draw_text_right(&mut c, b"F1", 8.0, 550.0, 28.0, &format!("Page 1 / {total_pages}"));
    }

    c.finish().to_vec()
}

/// Build page 2+ PDF content streams containing the consolidated one-row-per-part table
/// (with thumbnails, finish summary, qty, pricing, and per-part notes box) and the
/// aggregated Post-Processing Price Breakdown table.
fn build_parts_pages(
    rep: &BuildReport,
    part_thumbs: &HashMap<u32, PartThumbXObj>,
) -> Vec<(Vec<u8>, Vec<(String, Ref)>)> {
    if !rep.config.include_parts_table || rep.part_rows.is_empty() {
        return Vec::new();
    }

    const LEFT: f32 = 45.0;
    const RIGHT: f32 = 550.0;
    const TABLE_W: f32 = RIGHT - LEFT;
    const BOTTOM_Y: f32 = 54.0;
    const HEADER_H: f32 = 18.0;
    const MIN_PART_ROW_H: f32 = 34.0;
    const PP_ROW_H: f32 = 15.5;
    const FS: f32 = 8.0;
    const FS_FINISH: f32 = 7.5;
    const FS_NOTE: f32 = 7.2;
    const FS_SUB: f32 = 6.8;

    // Column anchors across 45..550 pt (505 pt usable width).
    const COL_QTY_R: f32 = 64.0;
    const THUMB_X: f32 = 70.0;
    const THUMB_SIZE: f32 = 28.0;
    const COL_PART_L: f32 = 102.0;
    const COL_PART_MAX_W: f32 = 112.0;
    const COL_FINISH_L: f32 = 218.0;
    const COL_FINISH_MAX_W: f32 = 112.0;
    const COL_UNIT_R: f32 = 378.0;
    const COL_TOT_R: f32 = 430.0;
    const COL_NOTES_L: f32 = 438.0;
    const COL_NOTES_W: f32 = RIGHT - COL_NOTES_L;

    let cur = sanitize_pdf_ascii(&rep.config.currency_code);
    let meta_right = format!(
        "{}  |  {}  |  {}",
        rep.machine_name, rep.material.short_code, rep.created_at
    );

    let start_page = |is_continuation: bool| -> (Content, Vec<(String, Ref)>, f32) {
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
            let count_line = if rep.is_multi_bed_order() {
                format!(
                    "Order Parts: {}",
                    rep.order_scope_summary().replace('·', "|")
                )
            } else if rep.excluded_oob_count > 0 {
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
        (c, Vec::new(), y)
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
        draw_text_left(c, b"F2", FS, THUMB_X, text_y, "Part");
        draw_text_left(c, b"F2", FS, COL_FINISH_L, text_y, "Finish Summary");
        draw_text_right(c, b"F2", FS, COL_UNIT_R, text_y, &format!("Unit ({cur})"));
        draw_text_right(c, b"F2", FS, COL_TOT_R, text_y, &format!("Total ({cur})"));
        draw_text_left(c, b"F2", FS, COL_NOTES_L, text_y, "Notes");
        bot_y
    };

    let mut finished_pages: Vec<(Content, Vec<(String, Ref)>)> = Vec::new();
    let (mut c, mut page_xobjs, mut y) = start_page(false);
    y = draw_parts_table_header(&mut c, y);

    let mut is_first_row_on_page = true;
    for row in &rep.part_rows {
        let name_lines = wrap_text_to_width(&row.name, FS, COL_PART_MAX_W, 2);
        let sub_text = if row.is_manifold {
            format!(
                "{:.1}x{:.1}x{:.1}mm | {:.1}cm3",
                row.size_mm[0], row.size_mm[1], row.size_mm[2], row.volume_cm3
            )
        } else {
            format!(
                "{:.1}x{:.1}x{:.1}mm [Mesh Err]",
                row.size_mm[0], row.size_mm[1], row.size_mm[2]
            )
        };
        let finish_lines = if row.finish_summary.trim().is_empty() {
            vec!["-".to_owned()]
        } else {
            wrap_text_to_width(&row.finish_summary, FS_FINISH, COL_FINISH_MAX_W, 4)
        };
        let note_lines = if row.notes.trim().is_empty() {
            Vec::new()
        } else {
            wrap_text_to_width(row.notes.trim(), FS_NOTE, COL_NOTES_W - 6.0, 4)
        };

        let name_h = (name_lines.len() as f32) * 9.5 + 9.0 + 6.0;
        let finish_h = (finish_lines.len() as f32) * 9.0 + 8.0;
        let notes_h = (note_lines.len().max(1) as f32) * 8.8 + 10.0;
        let row_h = MIN_PART_ROW_H.max(name_h).max(finish_h).max(notes_h);

        if y - row_h < BOTTOM_Y {
            finished_pages.push((c, page_xobjs));
            let (new_c, new_xobjs, new_y) = start_page(true);
            c = new_c;
            page_xobjs = new_xobjs;
            y = draw_parts_table_header(&mut c, new_y);
            is_first_row_on_page = true;
        }

        let bot_y = y - row_h;
        let mid_text_y = bot_y + row_h * 0.5 - 3.0;

        if !is_first_row_on_page {
            c.set_stroke_rgb(0.84, 0.86, 0.90);
            c.set_line_width(0.45);
            draw_line(&mut c, LEFT, y, RIGHT, y);
        }

        // Qty
        c.set_fill_rgb(0.06, 0.07, 0.10);
        draw_text_right(&mut c, b"F2", FS, COL_QTY_R, mid_text_y, &format!("{}", row.qty));

        // Part thumbnail box (28x28 pt centered vertically)
        let thumb_y = bot_y + (row_h - THUMB_SIZE) * 0.5;
        draw_filled_rect(&mut c, THUMB_X, thumb_y, THUMB_SIZE, THUMB_SIZE, (1.0, 1.0, 1.0));
        if let Some(thumb) = part_thumbs.get(&row.part_id) {
            let (ix, iy, iw, ih) = fit_box(
                thumb.image.width,
                thumb.image.height,
                THUMB_X + 1.0,
                thumb_y + 1.0,
                THUMB_SIZE - 2.0,
                THUMB_SIZE - 2.0,
                true,
            );
            c.save_state();
            c.transform([iw, 0.0, 0.0, ih, ix, iy]);
            c.x_object(Name(thumb.name.as_bytes()));
            c.restore_state();
            if !page_xobjs.iter().any(|(n, _)| n == &thumb.name) {
                page_xobjs.push((thumb.name.clone(), thumb.pdf_ref));
            }
        }
        draw_stroked_rect(
            &mut c,
            THUMB_X,
            thumb_y,
            THUMB_SIZE,
            THUMB_SIZE,
            (0.82, 0.85, 0.89),
            0.45,
        );

        // Part name + compact dimensions/volume subtitle
        let name_block_h = (name_lines.len() as f32) * 9.5 + 8.5;
        let mut ny = bot_y + (row_h + name_block_h) * 0.5 - 8.0;
        c.set_fill_rgb(0.06, 0.07, 0.10);
        for line in &name_lines {
            draw_text_left(&mut c, b"F2", FS, COL_PART_L, ny, line);
            ny -= 9.5;
        }
        if row.is_manifold {
            c.set_fill_rgb(0.42, 0.45, 0.52);
        } else {
            c.set_fill_rgb(0.75, 0.12, 0.12);
        }
        draw_text_left(
            &mut c,
            b"F1",
            FS_SUB,
            COL_PART_L,
            ny + 0.5,
            &truncate_to_width(&sub_text, FS_SUB, COL_PART_MAX_W),
        );

        // Finish Summary (wrapped)
        let fin_block_h = (finish_lines.len() as f32) * 9.0;
        let mut fy = bot_y + (row_h + fin_block_h) * 0.5 - 7.5;
        if row.finish_summary.trim().is_empty() {
            c.set_fill_rgb(0.55, 0.58, 0.64);
        } else {
            c.set_fill_rgb(0.12, 0.15, 0.22);
        }
        for line in &finish_lines {
            draw_text_left(&mut c, b"F1", FS_FINISH, COL_FINISH_L, fy, line);
            fy -= 9.0;
        }

        // Unit & Total prices
        c.set_fill_rgb(0.06, 0.07, 0.10);
        draw_text_right(
            &mut c,
            b"F1",
            FS,
            COL_UNIT_R,
            mid_text_y,
            &format_money_1dp(row.unit_price),
        );
        draw_text_right(
            &mut c,
            b"F2",
            FS,
            COL_TOT_R,
            mid_text_y,
            &format_money_1dp(row.line_total),
        );

        // Notes box (always bordered so empty cells provide a clean writing space)
        let note_box_y = bot_y + 3.0;
        let note_box_h = (row_h - 6.0).max(20.0);
        draw_filled_rect(
            &mut c,
            COL_NOTES_L,
            note_box_y,
            COL_NOTES_W,
            note_box_h,
            (1.0, 1.0, 1.0),
        );
        draw_stroked_rect(
            &mut c,
            COL_NOTES_L,
            note_box_y,
            COL_NOTES_W,
            note_box_h,
            (0.76, 0.79, 0.84),
            0.5,
        );
        if !note_lines.is_empty() {
            c.set_fill_rgb(0.15, 0.18, 0.24);
            let mut nty = note_box_y + note_box_h - 9.5;
            for line in &note_lines {
                draw_text_left(&mut c, b"F1", FS_NOTE, COL_NOTES_L + 3.0, nty, line);
                nty -= 8.8;
            }
        }

        y = bot_y;
        is_first_row_on_page = false;
    }

    // Parts table total footer row.
    if y - HEADER_H < BOTTOM_Y {
        finished_pages.push((c, page_xobjs));
        let (new_c, new_xobjs, new_y) = start_page(true);
        c = new_c;
        page_xobjs = new_xobjs;
        y = draw_parts_table_header(&mut c, new_y);
    }
    let parts_total = rep.parts_table_total();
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
        &format!("{}", rep.order_part_count),
    );
    draw_text_left(&mut c, b"F2", FS, THUMB_X, tot_text_y, "Parts & Post-Processing Total");
    if rep.total_inserts > 0 {
        draw_text_left(
            &mut c,
            b"F2",
            FS,
            COL_FINISH_L,
            tot_text_y,
            &truncate_to_width(
                &format!("{} total inserts", rep.total_inserts),
                FS,
                COL_FINISH_MAX_W,
            ),
        );
    }
    draw_text_right(
        &mut c,
        b"F2",
        FS,
        COL_TOT_R,
        tot_text_y,
        &format_money_1dp(parts_total),
    );
    draw_text_left(&mut c, b"F2", FS, COL_NOTES_L, tot_text_y, &cur);
    y = tot_bot;

    // Aggregated Post-Processing Price Breakdown sub-table.
    if !rep.post_process_breakdown.is_empty() {
        const PP_RIGHT: f32 = 480.0;
        const PP_W: f32 = PP_RIGHT - LEFT;
        const PP_PROC_L: f32 = LEFT + 4.0;
        const PP_PROC_MAX_W: f32 = 165.0;
        const PP_PARTS_R: f32 = 250.0;
        const PP_INSERTS_R: f32 = 308.0;
        const PP_COST_R: f32 = 392.0;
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
            draw_text_right(c, b"F2", FS, PP_INSERTS_R, ty, "Inserts");
            draw_text_right(c, b"F2", FS, PP_COST_R, ty, &format!("Base Cost ({cur})"));
            draw_text_right(c, b"F2", FS, PP_QUOTED_R, ty, &format!("Quoted ({cur})"));
            bot_y
        };

        let min_block_h = 22.0 + HEADER_H + PP_ROW_H + HEADER_H;
        if y - min_block_h < BOTTOM_Y {
            finished_pages.push((c, page_xobjs));
            let (new_c, new_xobjs, new_y) = start_page(true);
            c = new_c;
            page_xobjs = new_xobjs;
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
        let mut pp_inserts_sum = 0u32;
        for (idx, row) in rep.post_process_breakdown.iter().enumerate() {
            if y - PP_ROW_H < BOTTOM_Y {
                finished_pages.push((c, page_xobjs));
                let (new_c, new_xobjs, new_y) = start_page(true);
                c = new_c;
                page_xobjs = new_xobjs;
                y = draw_pp_header(&mut c, new_y);
            }
            let bot_y = y - PP_ROW_H;
            if idx % 2 == 1 {
                draw_filled_rect(&mut c, LEFT, bot_y, PP_W, PP_ROW_H, (0.975, 0.98, 0.99));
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
            let ins_str = row
                .insert_qty
                .map(|q| q.to_string())
                .unwrap_or_else(|| "-".to_owned());
            draw_text_right(&mut c, b"F1", FS, PP_INSERTS_R, ty, &ins_str);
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
            if let Some(ins_qty) = row.insert_qty {
                pp_inserts_sum = pp_inserts_sum.saturating_add(ins_qty);
            }
            y = bot_y;
        }

        if y - HEADER_H < BOTTOM_Y {
            finished_pages.push((c, page_xobjs));
            let (new_c, new_xobjs, new_y) = start_page(true);
            c = new_c;
            page_xobjs = new_xobjs;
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
        if pp_inserts_sum > 0 {
            draw_text_right(&mut c, b"F2", FS, PP_INSERTS_R, ty, &format!("{pp_inserts_sum}"));
        }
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

    finished_pages.push((c, page_xobjs));

    // Stamp page numbers ("Page 2 / N", ...) onto every generated parts page.
    let total_pages = 1 + finished_pages.len();
    finished_pages
        .into_iter()
        .enumerate()
        .map(|(idx, (mut page_c, xobjs))| {
            page_c.set_fill_rgb(0.45, 0.47, 0.52);
            draw_text_right(
                &mut page_c,
                b"F1",
                8.0,
                RIGHT,
                28.0,
                &format!("Page {} / {total_pages}", idx + 2),
            );
            (page_c.finish().to_vec(), xobjs)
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

fn draw_stroked_rect(
    c: &mut Content,
    x: f32,
    y: f32,
    w: f32,
    h: f32,
    rgb: (f32, f32, f32),
    line_width: f32,
) {
    c.save_state();
    c.set_stroke_rgb(rgb.0, rgb.1, rgb.2);
    c.set_line_width(line_width);
    c.rect(x, y, w, h);
    c.stroke();
    c.restore_state();
}

fn wrap_text_to_width(text: &str, font_size: f32, max_w: f32, max_lines: usize) -> Vec<String> {
    let clean = sanitize_pdf_ascii(text);
    let max_lines = max_lines.max(1);
    let mut lines: Vec<String> = Vec::new();

    for raw_para in clean.split('\n') {
        let mut current = String::new();
        for word in raw_para.split_whitespace() {
            let candidate = if current.is_empty() {
                word.to_owned()
            } else {
                format!("{current} {word}")
            };
            if approx_helvetica_width(&candidate, font_size) <= max_w {
                current = candidate;
            } else if current.is_empty() {
                // Single word wider than max_w: truncate to fit this line.
                lines.push(truncate_to_width(word, font_size, max_w));
                if lines.len() >= max_lines {
                    return lines;
                }
            } else {
                lines.push(current);
                if lines.len() >= max_lines {
                    if let Some(last) = lines.last_mut() {
                        *last = truncate_to_width(&format!("{last}..."), font_size, max_w);
                    }
                    return lines;
                }
                if approx_helvetica_width(word, font_size) <= max_w {
                    current = word.to_owned();
                } else {
                    current = truncate_to_width(word, font_size, max_w);
                }
            }
        }
        if !current.is_empty() {
            lines.push(current);
            if lines.len() >= max_lines {
                return lines;
            }
        }
    }

    if lines.is_empty() {
        lines.push(String::new());
    }
    lines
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
            '€' => out.push_str("EUR"),
            '£' => out.push_str("GBP"),
            '°' => out.push_str(" deg"),
            'µ' | 'μ' => out.push('u'),
            '±' => out.push_str("+/-"),
            '‘' | '’' => out.push('\''),
            '“' | '”' => out.push('"'),
            '…' => out.push_str("..."),
            _ => out.push('?'),
        }
    }
    out
}

impl BuildReport {
    /// Returns `true` if any text rendered into the PDF contains characters that cannot be
    /// represented in Type1 Helvetica and will fall back to `'?'`.
    pub fn has_non_ascii_pdf_text(&self) -> bool {
        let loses_chars = |s: &str| sanitize_pdf_ascii(s).contains('?') && !s.contains('?');
        if loses_chars(&self.machine_name)
            || loses_chars(&self.config.company_name)
            || loses_chars(&self.metadata.quote_number)
            || loses_chars(&self.metadata.bed_name)
            || loses_chars(&self.metadata.customer)
            || loses_chars(&self.metadata.prepared_by)
            || loses_chars(&self.metadata.notes)
        {
            return true;
        }
        self.part_rows.iter().any(|r| {
            loses_chars(&r.name) || loses_chars(&r.finish_summary) || loses_chars(&r.notes)
        }) || self
            .post_process_breakdown
            .iter()
            .any(|p| loses_chars(&p.label))
    }
}

fn fit_box(
    img_w: u32,
    img_h: u32,
    box_x: f32,
    box_y: f32,
    box_w: f32,
    box_h: f32,
    centered: bool,
) -> (f32, f32, f32, f32) {
    let iw = (img_w.max(1)) as f32;
    let ih = (img_h.max(1)) as f32;
    let scale = (box_w / iw).min(box_h / ih);
    let w = iw * scale;
    let h = ih * scale;
    let x = if centered { box_x + (box_w - w) * 0.5 } else { box_x };
    let y = box_y + (box_h - h) * 0.5;
    (x, y, w, h)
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
#[path = "tests/report_pdf.rs"]
mod tests;
