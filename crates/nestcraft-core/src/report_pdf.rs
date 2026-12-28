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

struct DetailImageCardXObj {
    part_name: String,
    detail_id: u32,
    note: String,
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
            let (x, y, w, h) = fit_box(img.width, img.height, 36.0, 772.0, 170.0, 34.0, false);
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

        // Bottom 4-view platform renders (fitted inside framed caption boxes on Page 1).
        for (name, png, x0, y0, mw, mh) in [
            ("ImIso", &self.views.iso_png, 40.0, 61.0, 342.0, 431.0),
            ("ImFront", &self.views.front_png, 400.0, 365.0, 155.0, 127.0),
            ("ImTop", &self.views.top_png, 400.0, 211.0, 155.0, 127.0),
            ("ImSide", &self.views.side_png, 400.0, 61.0, 155.0, 123.0),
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

        // Decode unique detail images for dedicated Page 3+ (gracefully skipping corrupt PNGs).
        let mut detail_cards: Vec<DetailImageCardXObj> = Vec::new();
        if self.config.include_parts_table {
            let mut seen_parts = std::collections::HashSet::new();
            for row in &self.part_rows {
                if !seen_parts.insert(row.part_id) {
                    continue;
                }
                if let Some(images) = self.part_detail_images.get(&row.part_id) {
                    for d in images {
                        if !d.png_bytes.is_empty()
                            && let Some(img) = decode_png_to_opaque_rgb(&d.png_bytes)
                        {
                            let idx = detail_cards.len();
                            let pdf_ref = alloc();
                            detail_cards.push(DetailImageCardXObj {
                                part_name: row.name.clone(),
                                detail_id: d.id,
                                note: d.note.clone(),
                                name: format!("ImDetail{idx}"),
                                image: img,
                                pdf_ref,
                            });
                        }
                    }
                }
            }
        }

        // Build page 2+ (Parts & Post-Processing Breakdown) and dedicated page 3+ (Detail Images).
        let parts_pages_raw = build_parts_pages(self, &part_thumbs);
        let detail_pages_raw = build_detail_images_pages(self, &detail_cards);
        let total_pages = 1 + parts_pages_raw.len() + detail_pages_raw.len();

        let stamp_page_number = |page_num: usize, (mut c, xobjs): (Content, Vec<(String, Ref)>)| {
            c.set_fill_rgb(0.45, 0.47, 0.52);
            draw_text_right(
                &mut c,
                b"F1",
                8.0,
                559.0,
                28.0,
                &format!("Page {page_num} / {total_pages}"),
            );
            (c.finish().to_vec(), xobjs)
        };

        let mut all_extra_pages: Vec<(Vec<u8>, Vec<(String, Ref)>)> =
            Vec::with_capacity(parts_pages_raw.len() + detail_pages_raw.len());
        let mut next_page_num = 2usize;
        for raw in parts_pages_raw {
            all_extra_pages.push(stamp_page_number(next_page_num, raw));
            next_page_num += 1;
        }
        for raw in detail_pages_raw {
            all_extra_pages.push(stamp_page_number(next_page_num, raw));
            next_page_num += 1;
        }

        let page1_id = alloc();
        let page1_content_id = alloc();
        let mut all_page_ids = Vec::with_capacity(total_pages);
        all_page_ids.push(page1_id);

        let mut extra_page_pairs: Vec<(Ref, Ref, Vec<u8>, Vec<(String, Ref)>)> =
            Vec::with_capacity(all_extra_pages.len());
        for (content, xobjs) in all_extra_pages {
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
        for card in &detail_cards {
            let mut xobj = pdf.image_xobject(card.pdf_ref, &card.image.rgb_deflated);
            xobj.filter(Filter::FlateDecode);
            xobj.width(card.image.width as i32);
            xobj.height(card.image.height as i32);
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
    const LEFT: f32 = 36.0;
    const RIGHT: f32 = 559.0;
    const W: f32 = RIGHT - LEFT;

    let mut c = Content::new();
    let cur = sanitize_pdf_ascii(&rep.config.currency_code);
    let recon = rep.reconciliation();
    let show_internal = rep.config.include_calculation_sheet;

    // Header band.
    if !has_logo {
        c.set_fill_rgb(0.06, 0.09, 0.16);
        draw_text_left(&mut c, b"F2", 16.0, LEFT, 788.0, &rep.config.company_name);
        c.set_fill_rgb(0.39, 0.45, 0.55);
        draw_text_left(&mut c, b"F1", 7.5, LEFT, 775.0, "Additive Manufacturing Quotation");
    }

    let mut head_right = if !rep.metadata.quote_number.trim().is_empty() {
        format!("{}  |  ", rep.metadata.quote_number.trim())
    } else {
        String::new()
    };
    head_right.push_str(&match rep.quote_scope {
        crate::report::QuoteScope::OnBedOnly => "On Build Plate (1 bed)".to_owned(),
        crate::report::QuoteScope::FullOrderShared => {
            format!("Full Order Shared ({:.1} beds)", rep.estimated_beds)
        }
        crate::report::QuoteScope::FullOrderDedicated => {
            format!("Full Order Dedicated ({} builds)", rep.total_builds)
        }
    });
    if show_internal {
        head_right.push_str("  [2022 Baseline]");
    }
    c.set_fill_rgb(0.06, 0.09, 0.16);
    draw_text_right(
        &mut c,
        b"F2",
        8.5,
        RIGHT,
        792.0,
        &truncate_to_width(&head_right, 8.5, 320.0),
    );
    c.set_fill_rgb(0.39, 0.45, 0.55);
    draw_text_right(&mut c, b"F1", 7.5, RIGHT, 779.0, &format!("Created: {}", rep.created_at));

    c.set_stroke_rgb(0.06, 0.09, 0.16);
    c.set_line_width(1.4);
    draw_line(&mut c, LEFT, 768.0, RIGHT, 768.0);

    // Optional metadata bar (no Currency/VAT clutter).
    let mut meta_parts = Vec::new();
    if !rep.metadata.customer.trim().is_empty() {
        meta_parts.push(format!("Customer: {}", rep.metadata.customer.trim()));
    }
    if !rep.metadata.bed_name.trim().is_empty() {
        meta_parts.push(format!("Bed: {}", rep.metadata.bed_name.trim()));
    }
    if !rep.metadata.prepared_by.trim().is_empty() {
        meta_parts.push(format!("Prepared by: {}", rep.metadata.prepared_by.trim()));
    }
    let has_notes = !rep.metadata.notes.trim().is_empty();
    let kpi_top = if !meta_parts.is_empty() || has_notes {
        let bar_h = if !meta_parts.is_empty() && has_notes { 27.0 } else { 16.0 };
        let bar_bot = 762.0 - bar_h;
        draw_filled_rect(&mut c, LEFT, bar_bot, W, bar_h, (0.973, 0.980, 0.988));
        draw_stroked_rect(&mut c, LEFT, bar_bot, W, bar_h, (0.886, 0.910, 0.941), 0.5);
        c.set_fill_rgb(0.20, 0.25, 0.33);
        if !meta_parts.is_empty() {
            draw_text_left(
                &mut c,
                b"F1",
                7.6,
                LEFT + 6.0,
                762.0 - 11.0,
                &truncate_to_width(&meta_parts.join("   |   "), 7.6, W - 12.0),
            );
        }
        if has_notes {
            let ny = if meta_parts.is_empty() { bar_bot + 5.0 } else { bar_bot + 4.5 };
            draw_text_left(
                &mut c,
                b"F1",
                7.2,
                LEFT + 6.0,
                ny,
                &truncate_to_width(&format!("Notes: {}", rep.metadata.notes.trim()), 7.2, W - 12.0),
            );
        }
        bar_bot - 6.0
    } else {
        760.0
    };

    // 4-KPI Hero Strip.
    let kpi_h = 38.0;
    let kpi_bot = kpi_top - kpi_h;
    let gap = 6.0;
    let kw = [148.0_f32, 132.0, 110.0, W - 148.0 - 132.0 - 110.0 - gap * 3.0];
    let display_hours = if rep.is_multi_bed_order() {
        rep.order_est_build_hours
    } else {
        rep.est_build_hours
    };
    let time_sub = if rep.is_multi_bed_order() {
        format!("{:.1} h/bed | {} builds", rep.est_build_hours, rep.total_builds)
    } else {
        format!(
            "{:.1} mm @ {:.0}/h + {:.1} h setup",
            rep.outbox_mm[2], rep.config.build_rate_mm_per_hr, rep.config.setup_hrs
        )
    };
    let kpis = [
        (
            "QUOTED PARTS TOTAL",
            format!("{} {cur}", format_money_1dp(recon.page2_grand_total)),
            format!(
                "Print {} + Add-ons {}",
                format_money_1dp(recon.base_print_total),
                format_money_1dp(recon.addons_quoted_total)
            ),
            true,
        ),
        (
            "FULL BUILD QUOTE (SOLO)",
            format!("{} {cur}", format_money_1dp(rep.margin_build_price)),
            format!("Full cake | print only (x{:.2})", rep.config.build_margin),
            false,
        ),
        ("EST. BUILD TIME", format!("{display_hours:.1} h"), time_sub, false),
        (
            "PARTS & DENSITY",
            format!("{} parts", rep.order_part_count),
            format!(
                "{} unique | {:.2}% | {:.1}% XY",
                rep.part_rows.len(),
                rep.platform_density_pct,
                rep.footprint_ratio * 100.0
            ),
            false,
        ),
    ];
    let mut kx = LEFT;
    for (idx, (lbl, val, sub, is_primary)) in kpis.iter().enumerate() {
        let w = kw[idx];
        if *is_primary {
            draw_filled_rect(&mut c, kx, kpi_bot, w, kpi_h, (0.937, 0.965, 1.0));
            draw_stroked_rect(&mut c, kx, kpi_bot, w, kpi_h, (0.749, 0.859, 0.996), 0.7);
            draw_filled_rect(&mut c, kx, kpi_bot, 2.5, kpi_h, (0.114, 0.306, 0.847));
            c.set_fill_rgb(0.114, 0.306, 0.847);
        } else {
            draw_filled_rect(&mut c, kx, kpi_bot, w, kpi_h, (1.0, 1.0, 1.0));
            draw_stroked_rect(&mut c, kx, kpi_bot, w, kpi_h, (0.796, 0.835, 0.882), 0.6);
            c.set_fill_rgb(0.39, 0.45, 0.55);
        }
        draw_text_left(&mut c, b"F2", 6.2, kx + 7.0, kpi_bot + kpi_h - 10.0, lbl);
        c.set_fill_rgb(0.06, 0.09, 0.16);
        draw_text_left(&mut c, b"F2", 11.5, kx + 7.0, kpi_bot + 14.5, val);
        c.set_fill_rgb(0.39, 0.45, 0.55);
        draw_text_left(
            &mut c,
            b"F1",
            6.2,
            kx + 7.0,
            kpi_bot + 5.0,
            &truncate_to_width(sub, 6.2, w - 12.0),
        );
        kx += w + gap;
    }

    // Two-column Summary Cards: Build Specifications | Cost Comparison.
    let cards_top = kpi_bot - 8.0;
    let cards_bot = 524.0;
    let cards_h = cards_top - cards_bot;
    let left_card_w = 238.0;
    let right_card_x = LEFT + left_card_w + 8.0;
    let right_card_w = RIGHT - right_card_x;

    // Left Card: Build Specifications (enlarged stacked Machine & Material rows; no Sintered Volume).
    draw_filled_rect(&mut c, LEFT, cards_bot, left_card_w, cards_h, (1.0, 1.0, 1.0));
    draw_stroked_rect(&mut c, LEFT, cards_bot, left_card_w, cards_h, (0.796, 0.835, 0.882), 0.6);
    draw_filled_rect(&mut c, LEFT, cards_top - 15.0, left_card_w, 15.0, (0.973, 0.980, 0.988));
    c.set_stroke_rgb(0.796, 0.835, 0.882);
    c.set_line_width(0.5);
    draw_line(&mut c, LEFT, cards_top - 15.0, LEFT + left_card_w, cards_top - 15.0);
    c.set_fill_rgb(0.20, 0.25, 0.33);
    draw_text_left(&mut c, b"F2", 7.0, LEFT + 6.0, cards_top - 10.5, "BUILD SPECIFICATIONS");

    let mut sy = cards_top - 15.0;
    let lx_l = LEFT + 6.0;
    let lx_r = LEFT + left_card_w - 6.0;
    let draw_key_spec = |c: &mut Content, top_y: f32, lbl: &str, big_val: &str, sub: &str| -> f32 {
        let h = 25.0;
        draw_filled_rect(c, LEFT + 0.5, top_y - h, left_card_w - 1.0, h, (0.973, 0.980, 0.988));
        c.set_stroke_rgb(0.886, 0.910, 0.941);
        c.set_line_width(0.45);
        draw_line(c, LEFT, top_y - h, LEFT + left_card_w, top_y - h);
        c.set_fill_rgb(0.06, 0.09, 0.16);
        draw_text_left(c, b"F2", 8.0, lx_l, top_y - 14.5, lbl);
        draw_text_right(c, b"F2", 10.0, lx_r, top_y - 11.5, &truncate_to_width(big_val, 10.0, 155.0));
        c.set_fill_rgb(0.39, 0.45, 0.55);
        draw_text_right(c, b"F1", 6.8, lx_r, top_y - 21.0, &truncate_to_width(sub, 6.8, 155.0));
        top_y - h
    };
    sy = draw_key_spec(
        &mut c,
        sy,
        "Machine",
        &rep.machine_name,
        &format!(
            "{:.0} x {:.0} x {:.0} mm",
            rep.machine_size_mm[0], rep.machine_size_mm[1], rep.machine_size_mm[2]
        ),
    );
    sy = draw_key_spec(&mut c, sy, "Material", &rep.material.short_code, &rep.material.name);

    let spec_rows: Vec<(&str, String)> = {
        let mut r = vec![
            (
                "Outbox (X x Y x Z)",
                format!("{:.1} x {:.1} x {:.1} mm", rep.outbox_mm[0], rep.outbox_mm[1], rep.outbox_mm[2]),
            ),
            ("Platform Density", format!("{:.2}%", rep.platform_density_pct)),
            (
                "Platform Cake Weight",
                format!("{:.2} kg (pillow {:.1} mm)", rep.platform_weight_kg, rep.config.pillow_z_mm),
            ),
            ("Footprint Ratio", format!("{:.1}% of bed XY", rep.footprint_ratio * 100.0)),
        ];
        if rep.is_multi_bed_order() {
            r.push(("Order Scope", rep.order_scope_compact_pdf()));
        }
        r
    };
    let rem_spec_h = (sy - cards_bot).max(60.0);
    let srow_h = rem_spec_h / (spec_rows.len().max(1) as f32);
    for (idx, (lbl, val)) in spec_rows.iter().enumerate() {
        let bot = sy - srow_h;
        if idx + 1 < spec_rows.len() {
            c.set_stroke_rgb(0.886, 0.910, 0.941);
            c.set_line_width(0.4);
            draw_line(&mut c, LEFT, bot, LEFT + left_card_w, bot);
        }
        let ty = bot + srow_h * 0.5 - 2.6;
        c.set_fill_rgb(0.20, 0.25, 0.33);
        draw_text_left(&mut c, b"F1", 7.4, lx_l, ty, lbl);
        c.set_fill_rgb(0.06, 0.09, 0.16);
        draw_text_right(
            &mut c,
            b"F2",
            7.6,
            lx_r,
            ty,
            &truncate_to_width(val, 7.6, 130.0),
        );
        sy = bot;
    }

    // Right Card: Cost Comparison (Build vs. Parts).
    draw_filled_rect(&mut c, right_card_x, cards_bot, right_card_w, cards_h, (1.0, 1.0, 1.0));
    draw_stroked_rect(&mut c, right_card_x, cards_bot, right_card_w, cards_h, (0.796, 0.835, 0.882), 0.6);
    draw_filled_rect(&mut c, right_card_x, cards_top - 15.0, right_card_w, 15.0, (0.973, 0.980, 0.988));
    c.set_stroke_rgb(0.796, 0.835, 0.882);
    c.set_line_width(0.5);
    draw_line(&mut c, right_card_x, cards_top - 15.0, RIGHT, cards_top - 15.0);
    c.set_fill_rgb(0.20, 0.25, 0.33);
    draw_text_left(&mut c, b"F2", 7.0, right_card_x + 6.0, cards_top - 10.5, &format!("COST COMPARISON ({cur})"));
    c.set_fill_rgb(0.39, 0.45, 0.55);
    draw_text_right(&mut c, b"F1", 6.2, RIGHT - 6.0, cards_top - 10.2, "Build = solo | Parts = shared");

    let rx_lbl = right_card_x + 6.0;
    let rx_build = RIGHT - 68.0;
    let rx_parts = RIGHT - 6.0;
    let mut cy = cards_top - 15.0;
    draw_filled_rect(&mut c, right_card_x + 0.5, cy - 13.0, right_card_w - 1.0, 13.0, (0.988, 0.992, 1.0));
    c.set_fill_rgb(0.39, 0.45, 0.55);
    draw_text_left(&mut c, b"F2", 6.4, rx_lbl, cy - 9.0, "COMPONENT");
    draw_text_right(&mut c, b"F2", 6.4, rx_build, cy - 9.0, "BUILD");
    draw_text_right(&mut c, b"F2", 6.4, rx_parts, cy - 9.0, "PARTS");
    c.set_stroke_rgb(0.796, 0.835, 0.882);
    draw_line(&mut c, right_card_x, cy - 13.0, RIGHT, cy - 13.0);
    cy -= 13.0;

    let footer_h = 13.0;
    let cost_body_h = (cy - (cards_bot + footer_h)).max(60.0);
    let cost_row_count = if show_internal { 7.0_f32 } else { 5.0_f32 };
    let crow_h = cost_body_h / cost_row_count;
    let mid_col_x = rx_build + 6.0;

    let draw_cost_row = |c: &mut Content,
                         top_y: f32,
                         lbl: &str,
                         sub: Option<&str>,
                         b_val: &str,
                         p_val: &str,
                         shared: bool,
                         bg: Option<(f32, f32, f32)>,
                         bold: bool,
                         accent: bool|
     -> f32 {
        let bot = top_y - crow_h;
        if let Some(rgb) = bg {
            draw_filled_rect(c, right_card_x + 0.5, bot, right_card_w - 1.0, crow_h, rgb);
        }
        c.set_stroke_rgb(0.886, 0.910, 0.941);
        c.set_line_width(0.4);
        draw_line(c, right_card_x, bot, RIGHT, bot);
        if !shared {
            draw_line(c, mid_col_x, bot, mid_col_x, top_y);
        }
        let font = if bold { b"F2" } else { b"F1" };
        if accent {
            c.set_fill_rgb(0.06, 0.09, 0.16);
        } else {
            c.set_fill_rgb(0.20, 0.25, 0.33);
        }
        if let Some(s) = sub {
            draw_text_left(c, font, 7.3, rx_lbl, bot + crow_h * 0.5 + 0.5, lbl);
            c.set_fill_rgb(0.39, 0.45, 0.55);
            draw_text_left(c, b"F1", 5.8, rx_lbl, bot + 2.5, &truncate_to_width(s, 5.8, 128.0));
        } else {
            draw_text_left(c, font, 7.3, rx_lbl, bot + crow_h * 0.5 - 2.5, lbl);
        }
        if accent {
            c.set_fill_rgb(0.114, 0.306, 0.847);
        } else {
            c.set_fill_rgb(0.06, 0.09, 0.16);
        }
        let vy = bot + crow_h * 0.5 - 2.5;
        if shared {
            draw_text_centered(c, b"F2", 7.6, (rx_build + rx_parts) * 0.5 - 12.0, vy, b_val);
        } else {
            draw_text_right(c, font, 7.6, rx_build, vy, b_val);
            draw_text_right(c, font, 7.6, rx_parts, vy, p_val);
        }
        bot
    };

    cy = draw_cost_row(
        &mut c,
        cy,
        "Handling",
        Some(&format!("Shared curve across {} parts", rep.order_part_count)),
        &format_money_1dp(rep.handling_cost),
        "",
        true,
        None,
        false,
        false,
    );
    cy = draw_cost_row(
        &mut c,
        cy,
        "Printing",
        Some(&format!(
            "{:.1} h x {:.0}/h (Parts: x{:.1}% XY)",
            rep.est_build_hours,
            rep.config.machine_cost_per_hr,
            rep.footprint_ratio * 100.0
        )),
        &format_money_1dp(rep.printing_build_cost),
        &format_money_1dp(rep.printing_parts_cost),
        false,
        None,
        false,
        false,
    );
    cy = draw_cost_row(
        &mut c,
        cy,
        "Material",
        Some(&format!(
            "Cake {:.2} kg | Parts {:.2} kg",
            rep.platform_weight_kg, rep.parts_bbox_weight_kg
        )),
        &format_money_1dp(rep.material_build_cost),
        &format_money_1dp(rep.material_parts_cost),
        false,
        None,
        false,
        false,
    );
    if show_internal {
        cy = draw_cost_row(
            &mut c,
            cy,
            "Direct Cost (pre-margin)",
            None,
            &format_money_1dp(rep.total_build_cost),
            &format_money_1dp(rep.total_parts_cost),
            false,
            Some((0.973, 0.980, 0.988)),
            true,
            false,
        );
        cy = draw_cost_row(
            &mut c,
            cy,
            "Markup Multiplier",
            None,
            &format!("x{:.2}", rep.config.build_margin),
            &format!("x{:.2}", rep.config.part_margin),
            false,
            None,
            false,
            false,
        );
    }
    cy = draw_cost_row(
        &mut c,
        cy,
        "Quoted Print Price",
        None,
        &format_money_1dp(rep.margin_build_price),
        &format_money_1dp(rep.margin_parts_price),
        false,
        Some((0.937, 0.965, 1.0)),
        true,
        true,
    );
    let _ = draw_cost_row(
        &mut c,
        cy,
        "Avg. / Part (print only)",
        None,
        &format_money_1dp(rep.per_part_build_price()),
        &format_money_1dp(rep.per_part_price),
        false,
        None,
        false,
        false,
    );

    draw_filled_rect(&mut c, right_card_x + 0.5, cards_bot + 0.5, right_card_w - 1.0, footer_h, (0.973, 0.980, 0.988));
    c.set_fill_rgb(0.39, 0.45, 0.55);
    let p1_foot_note = if show_internal {
        format!(
            "Print-only summary. Parts, add-ons (+{} {cur}) & formula review on Page 2.",
            format_money_1dp(recon.addons_quoted_total)
        )
    } else {
        format!(
            "Print-only summary. Itemized parts & add-ons (+{} {cur}) on Page 2.",
            format_money_1dp(recon.addons_quoted_total)
        )
    };
    draw_text_left(
        &mut c,
        b"F1",
        6.0,
        rx_lbl,
        cards_bot + 4.2,
        &truncate_to_width(&p1_foot_note, 6.0, right_card_w - 12.0),
    );

    // Platform Layout Views header + 4 framed view boxes with captions.
    c.set_fill_rgb(0.20, 0.25, 0.33);
    draw_text_left(&mut c, b"F2", 7.2, LEFT, 502.0, "PLATFORM LAYOUT VIEWS");
    c.set_fill_rgb(0.39, 0.45, 0.55);
    draw_text_right(
        &mut c,
        b"F1",
        6.5,
        RIGHT,
        502.0,
        &format!("Visible parts inside {} (grid: 20 mm)", rep.machine_name),
    );

    let frames = [
        (LEFT, 44.0_f32, 350.0_f32, 452.0_f32, "Isometric View", format!("Z height {:.1} mm", rep.outbox_mm[2])),
        (
            396.0,
            348.0,
            163.0,
            148.0,
            "Front (XZ)",
            format!("{:.1} x {:.1} mm", rep.outbox_mm[0], rep.outbox_mm[2]),
        ),
        (
            396.0,
            194.0,
            163.0,
            148.0,
            "Top (XY)",
            format!("Outbox {:.1}%", rep.footprint_ratio * 100.0),
        ),
        (
            396.0,
            44.0,
            163.0,
            144.0,
            "Side (YZ)",
            format!("{:.1} x {:.1} mm", rep.outbox_mm[1], rep.outbox_mm[2]),
        ),
    ];
    for (fx, fy, fw, fh, _, _) in &frames {
        draw_filled_rect(&mut c, *fx, *fy, *fw, *fh, (1.0, 1.0, 1.0));
        draw_stroked_rect(&mut c, *fx, *fy, *fw, *fh, (0.796, 0.835, 0.882), 0.6);
    }

    // Draw embedded images (logo + 4 platform views) inside their frames.
    for item in placed {
        c.save_state();
        c.transform([item.w, 0.0, 0.0, item.h, item.x, item.y]);
        c.x_object(Name(item.name.as_bytes()));
        c.restore_state();
    }

    // Draw crisp caption strip at the bottom of each view box.
    for (fx, fy, fw, _, cap, dim) in &frames {
        let cap_h = 13.0;
        draw_filled_rect(&mut c, *fx + 0.5, *fy + 0.5, *fw - 1.0, cap_h, (0.973, 0.980, 0.988));
        c.set_stroke_rgb(0.886, 0.910, 0.941);
        c.set_line_width(0.45);
        draw_line(&mut c, *fx, *fy + cap_h + 0.5, *fx + *fw, *fy + cap_h + 0.5);
        c.set_fill_rgb(0.20, 0.25, 0.33);
        draw_text_left(&mut c, b"F2", 6.4, *fx + 5.0, *fy + 4.3, cap);
        c.set_fill_rgb(0.39, 0.45, 0.55);
        draw_text_right(&mut c, b"F1", 6.1, *fx + *fw - 5.0, *fy + 4.3, dim);
    }

    // Page 1 footer.
    c.set_stroke_rgb(0.886, 0.910, 0.941);
    c.set_line_width(0.45);
    draw_line(&mut c, LEFT, 34.0, RIGHT, 34.0);
    c.set_fill_rgb(0.45, 0.47, 0.52);
    draw_text_left(
        &mut c,
        b"F1",
        6.8,
        LEFT,
        24.0,
        &format!(
            "{} | {} / {}",
            rep.config.company_name, rep.machine_name, rep.material.short_code
        ),
    );
    draw_text_right(&mut c, b"F1", 6.8, RIGHT, 24.0, &format!("Page 1 / {total_pages}"));

    c.finish().to_vec()
}

/// Build page 2+ PDF content streams containing the consolidated one-row-per-part table
/// (with thumbnails, finish summary, qty, pricing, and per-part notes box) and the
/// aggregated Post-Processing Price Breakdown table.
fn build_parts_pages(
    rep: &BuildReport,
    part_thumbs: &HashMap<u32, PartThumbXObj>,
) -> Vec<(Content, Vec<(String, Ref)>)> {
    if !rep.config.include_parts_table || rep.part_rows.is_empty() {
        return Vec::new();
    }

    const LEFT: f32 = 36.0;
    const RIGHT: f32 = 559.0;
    const TABLE_W: f32 = RIGHT - LEFT;
    const BOTTOM_Y: f32 = 46.0;
    const HEADER_H: f32 = 17.0;
    const MIN_PART_ROW_H: f32 = 36.0;
    const PP_ROW_H: f32 = 14.5;
    const FS: f32 = 7.6;
    const FS_FINISH: f32 = 7.0;
    const FS_NOTE: f32 = 6.9;
    const FS_SUB: f32 = 6.2;

    // Column anchors across 36..559 pt (523 pt usable width).
    const COL_QTY_R: f32 = 58.0;
    const THUMB_X: f32 = 63.0;
    const THUMB_SIZE: f32 = 26.0;
    const COL_PART_L: f32 = 93.0;
    const COL_PART_MAX_W: f32 = 104.0;
    const COL_FINISH_L: f32 = 201.0;
    const COL_FINISH_MAX_W: f32 = 104.0;
    const COL_UNIT_R: f32 = 408.0;
    const COL_TOT_R: f32 = 456.0;
    const COL_NOTES_L: f32 = 463.0;
    const COL_NOTES_W: f32 = RIGHT - COL_NOTES_L;

    let cur = sanitize_pdf_ascii(&rep.config.currency_code);
    let show_internal = rep.config.include_calculation_sheet;
    let pp_margin = rep.config.effective_post_process_margin();
    let recon = rep.reconciliation();
    let meta_right = format!(
        "{}  |  {}  |  {}",
        rep.machine_name, rep.material.short_code, rep.created_at
    );

    let start_page = |is_continuation: bool| -> (Content, Vec<(String, Ref)>, f32) {
        let mut c = Content::new();
        c.set_fill_rgb(0.06, 0.09, 0.16);
        let title = match (show_internal, is_continuation) {
            (true, true) => "Parts Breakdown & Calculation Basis (cont.)",
            (true, false) => "Parts Breakdown & Calculation Basis",
            (false, true) => "Parts & Post-Processing Breakdown (cont.)",
            (false, false) => "Parts & Post-Processing Breakdown",
        };
        draw_text_left(&mut c, b"F2", 11.5, LEFT, 796.0, title);
        c.set_fill_rgb(0.39, 0.45, 0.55);
        draw_text_right(&mut c, b"F1", 7.5, RIGHT, 797.0, &meta_right);

        c.set_stroke_rgb(0.06, 0.09, 0.16);
        c.set_line_width(1.2);
        draw_line(&mut c, LEFT, 787.0, RIGHT, 787.0);

        let mut y = 775.0;
        if !is_continuation {
            c.set_fill_rgb(0.20, 0.25, 0.33);
            let count_line = if rep.is_multi_bed_order() {
                format!(
                    "Included Parts - {}",
                    rep.order_scope_summary().replace('·', "|")
                )
            } else if rep.excluded_oob_count > 0 {
                format!(
                    "Included Parts - {} parts ({} unique, {} excluded OOB)",
                    rep.order_part_count,
                    rep.part_rows.len(),
                    rep.excluded_oob_count
                )
            } else {
                format!(
                    "Included Parts - {} parts ({} unique)",
                    rep.order_part_count,
                    rep.part_rows.len()
                )
            };
            draw_text_left(&mut c, b"F2", 7.6, LEFT, y, &count_line);
            y -= 8.0;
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

        // Unit (stacked: total / Print + Add-on / Handl Mat Print when internal) & Total prices.
        c.set_fill_rgb(0.06, 0.09, 0.16);
        let unit_top_y = if show_internal {
            mid_text_y + 7.5
        } else if row.addons_unit_price > 1e-6 {
            mid_text_y + 3.5
        } else {
            mid_text_y
        };
        draw_text_right(
            &mut c,
            b"F2",
            FS,
            COL_UNIT_R,
            unit_top_y,
            &format_money_1dp(row.unit_price),
        );
        let mut sub_y = unit_top_y - 8.0;
        if row.addons_unit_price > 1e-6 {
            c.set_fill_rgb(0.39, 0.45, 0.55);
            draw_text_right(
                &mut c,
                b"F1",
                6.0,
                COL_UNIT_R,
                sub_y,
                &format!(
                    "{} + {}",
                    format_money_1dp(row.base_unit_price),
                    format_money_1dp(row.addons_unit_price)
                ),
            );
            sub_y -= 7.2;
        }
        if show_internal {
            c.set_fill_rgb(0.55, 0.60, 0.68);
            let floor_tag = if row.allocation.min_floor_applied { " min" } else { "" };
            draw_text_right(
                &mut c,
                b"F1",
                5.4,
                COL_UNIT_R,
                sub_y,
                &format!(
                    "Handl {} | Mat {} | Print {}{floor_tag}",
                    format_money_1dp(row.allocation.handling_per_part),
                    format_money_1dp(row.allocation.material_per_part),
                    format_money_1dp(row.allocation.printing_per_part),
                ),
            );
        }
        c.set_fill_rgb(0.06, 0.09, 0.16);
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
    draw_text_left(
        &mut c,
        b"F2",
        FS,
        THUMB_X,
        tot_text_y,
        &format!(
            "Parts & Post-Processing Total (Print {} + Add-ons {})",
            format_money_1dp(recon.base_print_total),
            format_money_1dp(recon.addons_quoted_total),
        ),
    );
    draw_text_right(
        &mut c,
        b"F2",
        FS,
        COL_TOT_R,
        tot_text_y,
        &format!("{} {cur}", format_money_1dp(parts_total)),
    );
    c.set_fill_rgb(0.39, 0.45, 0.55);
    draw_text_left(&mut c, b"F1", 5.8, COL_NOTES_L, tot_text_y + 0.5, "Subline: Print + Add-on");
    y = tot_bot;

    // Aggregated Post-Processing & Hardware Summary (single home for totals & active rules).
    if !rep.post_process_breakdown.is_empty() {
        const PP_RIGHT: f32 = RIGHT;
        const PP_W: f32 = PP_RIGHT - LEFT;
        const PP_PROC_L: f32 = LEFT + 4.0;
        const PP_PROC_MAX_W: f32 = 108.0;
        const PP_PARTS_R: f32 = 178.0;
        const PP_INSERTS_R: f32 = 224.0;
        const PP_RULE_L: f32 = 232.0;
        const PP_RULE_MAX_W: f32 = 188.0;
        const PP_COST_R: f32 = 486.0;
        const PP_QUOTED_R: f32 = PP_RIGHT - 4.0;

        let draw_pp_header = |c: &mut Content, top_y: f32| -> f32 {
            let bot_y = top_y - HEADER_H;
            draw_filled_rect(c, LEFT, bot_y, PP_W, HEADER_H, (0.973, 0.980, 0.988));
            c.set_stroke_rgb(0.796, 0.835, 0.882);
            c.set_line_width(0.6);
            draw_line(c, LEFT, top_y, PP_RIGHT, top_y);
            draw_line(c, LEFT, bot_y, PP_RIGHT, bot_y);
            let ty = bot_y + 5.2;
            c.set_fill_rgb(0.20, 0.25, 0.33);
            draw_text_left(c, b"F2", 6.8, PP_PROC_L, ty, "Process / Hardware");
            draw_text_right(c, b"F2", 6.8, PP_PARTS_R, ty, "Parts");
            draw_text_right(c, b"F2", 6.8, PP_INSERTS_R, ty, "Total Qty");
            draw_text_left(c, b"F2", 6.8, PP_RULE_L, ty, "Active Rule (pre-markup)");
            if show_internal {
                draw_text_right(c, b"F2", 6.8, PP_COST_R, ty, "Cost (pre-markup)");
                draw_text_right(c, b"F2", 6.8, PP_QUOTED_R, ty, &format!("Price (x{pp_margin:.2})"));
            } else {
                draw_text_right(c, b"F2", 6.8, PP_QUOTED_R, ty, &format!("Price ({cur})"));
            }
            bot_y
        };

        let min_block_h = 24.0 + HEADER_H + PP_ROW_H + HEADER_H;
        if y - min_block_h < BOTTOM_Y {
            finished_pages.push((c, page_xobjs));
            let (new_c, new_xobjs, new_y) = start_page(true);
            c = new_c;
            page_xobjs = new_xobjs;
            y = new_y;
        } else {
            y -= 16.0;
        }

        c.set_fill_rgb(0.20, 0.25, 0.33);
        draw_text_left(
            &mut c,
            b"F2",
            7.4,
            LEFT,
            y,
            &format!(
                "POST-PROCESSING & HARDWARE SUMMARY ({cur} - already included above, breakdown only, not added)"
            ),
        );
        y -= 6.0;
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
                draw_filled_rect(&mut c, LEFT, bot_y, PP_W, PP_ROW_H, (0.98, 0.985, 0.992));
            }
            c.set_stroke_rgb(0.886, 0.910, 0.941);
            c.set_line_width(0.35);
            draw_line(&mut c, LEFT, bot_y, PP_RIGHT, bot_y);
            let ty = bot_y + 4.3;
            c.set_fill_rgb(0.06, 0.09, 0.16);
            draw_text_left(
                &mut c,
                b"F1",
                6.9,
                PP_PROC_L,
                ty,
                &truncate_to_width(&row.label, 6.9, PP_PROC_MAX_W),
            );
            draw_text_right(&mut c, b"F1", 6.9, PP_PARTS_R, ty, &format!("{}", row.part_qty));
            let ins_str = row.insert_qty.map(|q| q.to_string()).unwrap_or_else(|| "-".to_owned());
            draw_text_right(&mut c, b"F1", 6.9, PP_INSERTS_R, ty, &ins_str);
            if row.shortfall_pre_markup > 1e-6 {
                c.set_fill_rgb(0.573, 0.251, 0.055);
            } else {
                c.set_fill_rgb(0.20, 0.25, 0.33);
            }
            draw_text_left(
                &mut c,
                b"F1",
                6.3,
                PP_RULE_L,
                ty,
                &truncate_to_width(
                    &row.rule_summary,
                    6.3,
                    if show_internal { PP_RULE_MAX_W } else { 250.0 },
                ),
            );
            c.set_fill_rgb(0.06, 0.09, 0.16);
            if show_internal {
                draw_text_right(&mut c, b"F1", 6.9, PP_COST_R, ty, &format_money_1dp(row.cost));
            }
            draw_text_right(&mut c, b"F1", 6.9, PP_QUOTED_R, ty, &format_money_1dp(row.quoted_price));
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
        draw_filled_rect(&mut c, LEFT, pp_tot_bot, PP_W, HEADER_H, (0.945, 0.961, 0.976));
        c.set_stroke_rgb(0.55, 0.58, 0.64);
        c.set_line_width(0.7);
        draw_line(&mut c, LEFT, y, PP_RIGHT, y);
        draw_line(&mut c, LEFT, pp_tot_bot, PP_RIGHT, pp_tot_bot);
        let ty = pp_tot_bot + 5.2;
        c.set_fill_rgb(0.06, 0.09, 0.16);
        draw_text_left(&mut c, b"F2", 6.9, PP_PROC_L, ty, "Total Post-Processing & Hardware");
        if pp_inserts_sum > 0 {
            draw_text_right(&mut c, b"F2", 6.9, PP_INSERTS_R, ty, &format!("{pp_inserts_sum} ins"));
        }
        c.set_fill_rgb(0.39, 0.45, 0.55);
        let foot_note = if show_internal {
            format!("Price = Cost x {pp_margin:.2} (DB setting; applies to min order & inserts)")
        } else {
            "Final price (included in totals above)".to_owned()
        };
        draw_text_left(&mut c, b"F1", 5.8, PP_RULE_L, ty + 0.5, &truncate_to_width(&foot_note, 5.8, 195.0));
        c.set_fill_rgb(0.06, 0.09, 0.16);
        if show_internal {
            draw_text_right(&mut c, b"F2", 6.9, PP_COST_R, ty, &format_money_1dp(pp_cost_sum));
        }
        draw_text_right(
            &mut c,
            b"F2",
            6.9,
            PP_QUOTED_R,
            ty,
            &format!("{} {cur}", format_money_1dp(pp_quoted_sum)),
        );
        y = pp_tot_bot;
    }

    // Compact 2x2 Calculation Basis & Reconciliation Card (stays on Page 2 when space permits).
    if show_internal {
        const CALC_H: f32 = 148.0;
        if y - (CALC_H + 14.0) < BOTTOM_Y {
            finished_pages.push((c, page_xobjs));
            let (new_c, new_xobjs, new_y) = start_page(true);
            c = new_c;
            page_xobjs = new_xobjs;
            y = new_y;
        } else {
            y -= 14.0;
        }

        let card_top = y;
        let card_bot = y - CALC_H;
        let half_w = TABLE_W * 0.5;
        let head_h = 16.0;
        let cell_h = 46.0;
        let bridge_h = 19.0;
        let foot_h = CALC_H - head_h - cell_h * 2.0 - bridge_h;

        draw_filled_rect(&mut c, LEFT, card_bot, TABLE_W, CALC_H, (1.0, 1.0, 1.0));
        draw_stroked_rect(&mut c, LEFT, card_bot, TABLE_W, CALC_H, (0.796, 0.835, 0.882), 0.6);
        draw_filled_rect(&mut c, LEFT + 0.5, card_top - head_h, TABLE_W - 1.0, head_h, (0.996, 0.988, 0.910));
        c.set_stroke_rgb(0.988, 0.827, 0.302);
        c.set_line_width(0.6);
        draw_line(&mut c, LEFT, card_top - head_h, RIGHT, card_top - head_h);
        c.set_fill_rgb(0.573, 0.251, 0.055);
        draw_text_left(
            &mut c,
            b"F2",
            7.0,
            LEFT + 6.0,
            card_top - 10.8,
            "CALCULATION BASIS - LEGACY 2022 PENTAHO MODEL (SUPERVISOR REVIEW)",
        );
        c.set_fill_rgb(0.631, 0.384, 0.027);
        draw_text_right(
            &mut c,
            b"F1",
            6.1,
            RIGHT - 6.0,
            card_top - 10.5,
            "Editable in Quoting Database",
        );

        let r1_top = card_top - head_h;
        let r2_top = r1_top - cell_h;
        let br_top = r2_top - cell_h;
        c.set_stroke_rgb(0.886, 0.910, 0.941);
        c.set_line_width(0.45);
        draw_line(&mut c, LEFT, r2_top, RIGHT, r2_top);
        draw_line(&mut c, LEFT, br_top, RIGHT, br_top);
        draw_line(&mut c, LEFT + half_w, br_top, LEFT + half_w, r1_top);

        let draw_calc_cell = |c: &mut Content,
                              cx: f32,
                              ctop: f32,
                              title: &str,
                              badge: &str,
                              eq: &str,
                              eval: &str,
                              note: &str| {
            let cw = half_w;
            c.set_fill_rgb(0.06, 0.09, 0.16);
            draw_text_left(c, b"F2", 6.8, cx + 6.0, ctop - 10.5, title);
            c.set_fill_rgb(0.39, 0.45, 0.55);
            draw_text_right(c, b"F2", 5.8, cx + cw - 6.0, ctop - 10.2, badge);
            draw_filled_rect(c, cx + 6.0, ctop - 23.0, cw - 12.0, 10.0, (0.973, 0.980, 0.988));
            c.set_fill_rgb(0.20, 0.25, 0.33);
            draw_text_left(c, b"F1", 5.6, cx + 8.5, ctop - 19.8, &truncate_to_width(eq, 5.6, cw - 17.0));
            c.set_fill_rgb(0.06, 0.09, 0.16);
            draw_text_left(c, b"F2", 6.1, cx + 6.0, ctop - 31.8, &truncate_to_width(eval, 6.1, cw - 12.0));
            c.set_fill_rgb(0.39, 0.45, 0.55);
            draw_text_left(c, b"F1", 5.5, cx + 6.0, ctop - 40.5, &truncate_to_width(note, 5.5, cw - 12.0));
        };

        let n_ord = rep.order_part_count;
        draw_calc_cell(
            &mut c,
            LEFT,
            r1_top,
            "1. Handling Power-Law Curve",
            &format!("{:.1}% of Parts", rep.handling_share_of_parts_pct()),
            "MAX(min, ROUND(coeff * MIN(cap, N)^exp, 1)) * N",
            &format!(
                "MAX({:.1}, ROUND({:.1} * {}^{:.3}, 1)) * {n_ord} = {} {cur}",
                rep.config.handling_min_per_part,
                rep.config.handling_coeff,
                n_ord.min(rep.config.handling_cap_qty.max(1)),
                rep.config.handling_exp,
                format_money_1dp(rep.handling_cost)
            ),
            &format!(
                "Cap: {} | Min: {:.1}/part ({}) | Shared in Build & Parts",
                rep.config.handling_cap_qty,
                rep.config.handling_min_per_part,
                if rep.handling_floor_hit { "active" } else { "not hit" }
            ),
        );
        draw_calc_cell(
            &mut c,
            LEFT + half_w,
            r1_top,
            "2. Build Time & Machine Printing",
            &format!("{:.1}% XY", rep.footprint_ratio * 100.0),
            "T = ROUND(Z / speed, 1) + setup | Print = T * rate",
            &format!(
                "ROUND({:.1}/{:.1},1)+{:.1} = {:.1}h x {:.0} = {} (Parts {})",
                rep.outbox_mm[2],
                rep.config.build_rate_mm_per_hr,
                rep.config.setup_hrs,
                rep.est_build_hours,
                rep.config.machine_cost_per_hr,
                format_money_1dp(rep.printing_build_cost),
                format_money_1dp(rep.printing_parts_cost)
            ),
            &format!(
                "Raw print: {:.2}h | Bed {:.0} cm2 | Outbox {:.0} cm2",
                rep.t_build_raw_hrs,
                (f64::from(rep.machine_size_mm[0]) * f64::from(rep.machine_size_mm[1])) / 100.0,
                (rep.outbox_mm[0] * rep.outbox_mm[1]) / 100.0
            ),
        );
        draw_calc_cell(
            &mut c,
            LEFT,
            r2_top,
            "3. Material & Powder Cake",
            &format!("{:.0}% virgin", rep.material.recovery_rate * 100.0),
            "((pillow + unsint)*bulk + V_s*sint) * virgin * price",
            &format!(
                "Build {:.3} kg -> {} | Parts {:.3} kg -> {} {cur}",
                rep.platform_weight_kg,
                format_money_1dp(rep.material_build_cost),
                rep.parts_bbox_weight_kg,
                format_money_1dp(rep.material_parts_cost)
            ),
            &format!(
                "M_BB {:.2}L | P_BB {:.2}L | Pillow {:.1}mm | rho {:.2}/{:.2} | {:.1}/kg",
                rep.cake_volume_cm3 / 1000.0,
                rep.parts_bbox_volume_cm3 / 1000.0,
                rep.config.pillow_z_mm,
                rep.material.bulk_density_g_cm3,
                rep.material.sintered_density_g_cm3,
                rep.material.powder_price_per_kg
            ),
        );
        let min_hit_any = rep.part_rows.iter().any(|r| r.allocation.min_floor_applied);
        draw_calc_cell(
            &mut c,
            LEFT + half_w,
            r2_top,
            "4. Margins, Floors & Allocation",
            rep.config.part_qty_decay.mode.label(),
            "Unit = MAX(min_pc, (H+M+P) * margin * decay) + add-ons",
            &format!(
                "Build x{:.2} | Parts x{:.2} | PP x{pp_margin:.2} | Min {:.1} ({})",
                rep.config.build_margin,
                rep.config.part_margin,
                rep.config.part_min_price,
                if min_hit_any { "active" } else { "not hit" }
            ),
            "Alloc: H = 1/N equal | M = eff. powder wt | P = bbox vol",
        );

        // Reconciliation strip.
        let br_bot = br_top - bridge_h;
        draw_filled_rect(&mut c, LEFT + 0.5, br_bot, TABLE_W - 1.0, bridge_h, (0.973, 0.980, 0.988));
        c.set_stroke_rgb(0.886, 0.910, 0.941);
        draw_line(&mut c, LEFT, br_bot, RIGHT, br_bot);
        let addon_note = if recon.min_order_shortfall_quoted > 1e-6 {
            format!(" (incl. +{} min order)", format_money_1dp(recon.min_order_shortfall_quoted))
        } else {
            String::new()
        };
        let bridge_text = format!(
            "P.1 -> P.2 RECONCILIATION:  P.1 Print {}  +  Decay {}  +  Min Floor {}  +  Add-ons {}{addon_note}  =  P.2 Total {} {cur}",
            format_money_1dp(recon.page1_print_parts),
            format_money_1dp(recon.qty_decay_delta),
            format_money_1dp(recon.min_floor_delta),
            format_money_1dp(recon.addons_quoted_total),
            format_money_1dp(recon.page2_grand_total),
        );
        c.set_fill_rgb(0.06, 0.09, 0.16);
        draw_text_left(
            &mut c,
            b"F2",
            6.1,
            LEFT + 6.0,
            br_bot + 6.5,
            &truncate_to_width(&bridge_text, 6.1, TABLE_W - 12.0),
        );

        // Supervisor Review Levers footnote.
        c.set_fill_rgb(0.20, 0.25, 0.33);
        let rev_line = "Supervisor Review Levers (unchanged since 2022): Hourly machine rate | Build speed | Setup time | Powder pillow | Virgin refresh | Powder price | Handling curve | Print & PP markups | Min order floors.";
        draw_text_left(
            &mut c,
            b"F1",
            5.6,
            LEFT + 6.0,
            card_bot + foot_h * 0.5 - 2.0,
            &truncate_to_width(rev_line, 5.6, TABLE_W - 12.0),
        );
    }

    finished_pages.push((c, page_xobjs));
    finished_pages
}

/// Build dedicated Page 3+ PDF content streams rendering a 2-column grid of captured
/// part detail images and notes.
fn build_detail_images_pages(
    rep: &BuildReport,
    cards: &[DetailImageCardXObj],
) -> Vec<(Content, Vec<(String, Ref)>)> {
    if cards.is_empty() {
        return Vec::new();
    }

    const LEFT: f32 = 36.0;
    const RIGHT: f32 = 559.0;
    const TABLE_W: f32 = RIGHT - LEFT;
    const GAP_X: f32 = 11.0;
    const GAP_Y: f32 = 12.0;
    const CARD_W: f32 = (TABLE_W - GAP_X) * 0.5;
    const HEAD_H: f32 = 18.0;
    const IMG_BOX_H: f32 = 152.0;
    const BOTTOM_Y: f32 = 46.0;
    const FS_HEAD: f32 = 7.6;
    const FS_NOTE: f32 = 7.0;
    const LINE_H: f32 = 9.5;

    let meta_right = format!(
        "{}  |  {}  |  {}",
        rep.machine_name, rep.material.short_code, rep.created_at
    );

    let start_page = |is_continuation: bool| -> (Content, Vec<(String, Ref)>, f32) {
        let mut c = Content::new();
        c.set_fill_rgb(0.06, 0.09, 0.16);
        let title = if is_continuation {
            "Part Detail Images (cont.)"
        } else {
            "Part Detail Images"
        };
        draw_text_left(&mut c, b"F2", 11.5, LEFT, 796.0, title);
        c.set_fill_rgb(0.39, 0.45, 0.55);
        draw_text_right(&mut c, b"F1", 7.5, RIGHT, 797.0, &meta_right);
        c.set_stroke_rgb(0.06, 0.09, 0.16);
        c.set_line_width(1.2);
        draw_line(&mut c, LEFT, 787.0, RIGHT, 787.0);
        c.set_fill_rgb(0.39, 0.45, 0.55);
        draw_text_left(
            &mut c,
            b"F1",
            7.4,
            LEFT,
            775.0,
            "Captured callouts and notes attached to quoted parts",
        );
        (c, Vec::new(), 760.0)
    };

    let mut finished_pages: Vec<(Content, Vec<(String, Ref)>)> = Vec::new();
    let (mut c, mut page_xobjs, mut y) = start_page(false);

    for pair in cards.chunks(2) {
        let pair_notes: Vec<Vec<String>> = pair
            .iter()
            .map(|card| {
                let trimmed = card.note.trim();
                if trimmed.is_empty() {
                    Vec::new()
                } else {
                    wrap_text_to_width(trimmed, FS_NOTE, CARD_W - 14.0, 5)
                }
            })
            .collect();
        let max_note_lines = pair_notes.iter().map(Vec::len).max().unwrap_or(0);
        let note_h = if max_note_lines == 0 {
            0.0
        } else {
            (max_note_lines as f32) * LINE_H + 10.0
        };
        let row_h = HEAD_H + IMG_BOX_H + note_h;

        if y - row_h < BOTTOM_Y {
            finished_pages.push((c, page_xobjs));
            let (new_c, new_xobjs, new_y) = start_page(true);
            c = new_c;
            page_xobjs = new_xobjs;
            y = new_y;
        }

        let card_bot = y - row_h;
        for (col, (card, note_lines)) in pair.iter().zip(&pair_notes).enumerate() {
            let cx = LEFT + (col as f32) * (CARD_W + GAP_X);
            draw_filled_rect(&mut c, cx, card_bot, CARD_W, row_h, (1.0, 1.0, 1.0));
            draw_filled_rect(
                &mut c,
                cx,
                y - HEAD_H,
                CARD_W,
                HEAD_H,
                (0.96, 0.97, 0.985),
            );
            c.set_stroke_rgb(0.82, 0.85, 0.89);
            c.set_line_width(0.5);
            draw_line(&mut c, cx, y - HEAD_H, cx + CARD_W, y - HEAD_H);

            c.set_fill_rgb(0.06, 0.09, 0.16);
            draw_text_left(
                &mut c,
                b"F2",
                FS_HEAD,
                cx + 6.0,
                y - 11.8,
                &truncate_to_width(&card.part_name, FS_HEAD, CARD_W - 38.0),
            );
            c.set_fill_rgb(0.39, 0.45, 0.55);
            draw_text_right(
                &mut c,
                b"F1",
                6.5,
                cx + CARD_W - 6.0,
                y - 11.5,
                &format!("#{}", card.detail_id),
            );

            let img_box_y = card_bot + note_h;
            let (ix, iy, iw, ih) = fit_box(
                card.image.width,
                card.image.height,
                cx + 6.0,
                img_box_y + 6.0,
                CARD_W - 12.0,
                IMG_BOX_H - 12.0,
                true,
            );
            c.save_state();
            c.transform([iw, 0.0, 0.0, ih, ix, iy]);
            c.x_object(Name(card.name.as_bytes()));
            c.restore_state();
            if !page_xobjs.iter().any(|(n, _)| n == &card.name) {
                page_xobjs.push((card.name.clone(), card.pdf_ref));
            }

            if !note_lines.is_empty() {
                c.set_stroke_rgb(0.88, 0.90, 0.93);
                c.set_line_width(0.45);
                draw_line(&mut c, cx, img_box_y, cx + CARD_W, img_box_y);
                c.set_fill_rgb(0.18, 0.22, 0.30);
                let mut ny = img_box_y - 11.0;
                for line in note_lines {
                    draw_text_left(&mut c, b"F1", FS_NOTE, cx + 7.0, ny, line);
                    ny -= LINE_H;
                }
            }

            draw_stroked_rect(
                &mut c,
                cx,
                card_bot,
                CARD_W,
                row_h,
                (0.76, 0.79, 0.84),
                0.55,
            );
        }

        y = card_bot - GAP_Y;
    }

    finished_pages.push((c, page_xobjs));
    finished_pages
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
            || self
                .part_detail_images
                .values()
                .flatten()
                .any(|d| loses_chars(&d.note))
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

/// Decode a PNG byte slice into straight RGBA8 pixel bytes (`(width, height, rgba)`).
/// Returns `None` on malformed/corrupt PNGs or images exceeding safety limits.
pub fn decode_png_rgba(bytes: &[u8]) -> Option<(u32, u32, Vec<u8>)> {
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
    let mut rgba = Vec::with_capacity(pixel_count.checked_mul(4)?);
    match info.color_type {
        png::ColorType::Rgba => {
            if samples.len() < pixel_count * 4 {
                return None;
            }
            rgba.extend_from_slice(&samples[..pixel_count * 4]);
        }
        png::ColorType::Rgb => {
            if samples.len() < pixel_count * 3 {
                return None;
            }
            for px in samples[..pixel_count * 3].as_chunks::<3>().0 {
                rgba.extend_from_slice(&[px[0], px[1], px[2], 255]);
            }
        }
        png::ColorType::Grayscale => {
            if samples.len() < pixel_count {
                return None;
            }
            for &g in &samples[..pixel_count] {
                rgba.extend_from_slice(&[g, g, g, 255]);
            }
        }
        png::ColorType::GrayscaleAlpha => {
            if samples.len() < pixel_count * 2 {
                return None;
            }
            for px in samples[..pixel_count * 2].as_chunks::<2>().0 {
                rgba.extend_from_slice(&[px[0], px[0], px[0], px[1]]);
            }
        }
        png::ColorType::Indexed => return None,
    }
    Some((info.width, info.height, rgba))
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
