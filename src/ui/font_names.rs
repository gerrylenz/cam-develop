//! The names in the list of fonts, each written in its own font.

use crate::app::fonts::{self, Family};
use crate::cam::lettering::{self, Lettering};
use eframe::egui;
use resvg::tiny_skia;
use std::collections::HashMap;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

/// Height of a row [points].
pub const ROW: f32 = 28.0;
/// Height of the capital letters in it [points].
const CAPITALS: f32 = 12.0;
/// Time a frame spends on names not drawn yet; the others follow in the next.
const PER_FRAME: Duration = Duration::from_millis(8);

/// The pictures made; None: to be written in the window's own font.
type Made = Arc<Mutex<HashMap<(String, u32), Option<egui::TextureHandle>>>>;

/// `name` in the font, white on clear and at most `width` × `height` pixels,
/// its capitals `capitals` high. None where the font lacks a letter of it.
pub(crate) fn picture(f: &Family, capitals: f32, width: f32, height: f32) -> Option<egui::ColorImage> {
    let style = f.writing(&f.name).next()?;
    let font = fonts::load(&f.name, style).ok()?;
    let l = Lettering { text: f.name.clone(), height: capitals as f64, ..Default::default() };
    let t = lettering::outlines(&l, &font.data, style.index).ok()?;
    let (lo, hi) = t.extent()?;
    let size = hi - lo;
    // Tall swashes and long names: smaller, so that all of it is seen.
    let s = ((height as f64 - 2.0) / size.y).min((width as f64 - 2.0) / size.x).min(1.0);
    let mut path = tiny_skia::PathBuilder::new();
    for r in &t.rings {
        for (i, p) in r.iter().enumerate() {
            let (x, y) = ((1.0 + (p.x - lo.x) * s) as f32, (1.0 + (hi.y - p.y) * s) as f32);
            if i == 0 { path.move_to(x, y) } else { path.line_to(x, y) }
        }
        path.close();
    }
    let mut pm = tiny_skia::Pixmap::new((size.x * s).ceil() as u32 + 2, (size.y * s).ceil() as u32 + 2)?;
    let mut paint = tiny_skia::Paint::default();
    paint.set_color(tiny_skia::Color::WHITE);
    paint.anti_alias = true;
    let path = path.finish()?;
    if t.strokes {
        let stroke = tiny_skia::Stroke { width: 0.09 * capitals, line_cap: tiny_skia::LineCap::Round, ..Default::default() };
        pm.stroke_path(&path, &paint, &stroke, tiny_skia::Transform::identity(), None);
    } else {
        pm.fill_path(&path, &paint, tiny_skia::FillRule::EvenOdd, tiny_skia::Transform::identity(), None);
    }
    Some(egui::ColorImage::from_rgba_premultiplied([pm.width() as usize, pm.height() as usize], pm.data()))
}

/// The rows of `found`, those in sight. Returns the one clicked.
pub fn list<'a>(ui: &mut egui::Ui, found: &[&'a Family], chosen: &str) -> Option<&'a Family> {
    let made = ui.data_mut(|m| m.get_temp_mut_or_default::<Made>(egui::Id::new("font_names")).clone());
    let mut made = made.lock().unwrap_or_else(|e| e.into_inner());
    let start = Instant::now();
    let ppp = ui.ctx().pixels_per_point();
    let mut clicked = None;
    ui.spacing_mut().item_spacing.y = 0.0;
    egui::ScrollArea::vertical().max_height(10.0 * ROW).auto_shrink([false, true]).show_rows(ui, ROW, found.len(), |ui, rows| {
        for f in &found[rows] {
            let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width(), ROW), egui::Sense::click());
            resp.widget_info(|| egui::WidgetInfo::selected(egui::WidgetType::SelectableLabel, true, f.name == chosen, &f.name));
            let look = ui.style().interact_selectable(&resp, f.name == chosen);
            if f.name == chosen || resp.hovered() {
                ui.painter().rect_filled(rect, look.corner_radius, look.weak_bg_fill);
            }
            let mut inner = rect.shrink2(egui::vec2(6.0, 1.0));
            // What is special about it, at the right.
            let tag = if f.lines { t!("lettering.tag_lines") } else if f.only_digits() { t!("lettering.tag_digits") } else { "" };
            if !tag.is_empty() {
                let r = ui.painter().text(inner.right_center(), egui::Align2::RIGHT_CENTER, tag, egui::TextStyle::Small.resolve(ui.style()), ui.visuals().weak_text_color());
                inner.max.x = r.left() - 6.0;
            }
            let key = (f.name.clone(), (ppp * 100.0) as u32);
            if !made.contains_key(&key) {
                if start.elapsed() > PER_FRAME {
                    ui.ctx().request_repaint();
                } else {
                    let image = picture(f, CAPITALS * ppp, inner.width() * ppp, inner.height() * ppp);
                    let texture = image.map(|i| ui.ctx().load_texture(format!("font {}", f.name), i, egui::TextureOptions::LINEAR));
                    made.insert(key.clone(), texture);
                }
            }
            match made.get(&key).and_then(Option::as_ref) {
                Some(t) => {
                    let size = t.size_vec2() / ppp;
                    let at = egui::pos2(inner.left(), inner.center().y - 0.5 * size.y);
                    let uv = egui::Rect::from_min_max(egui::Pos2::ZERO, egui::pos2(1.0, 1.0));
                    ui.painter().image(t.id(), egui::Rect::from_min_size(at, size), uv, look.text_color());
                }
                None => {
                    ui.painter().text(inner.left_center(), egui::Align2::LEFT_CENTER, &f.name, egui::TextStyle::Button.resolve(ui.style()), look.text_color());
                }
            }
            // Some fonts are hard to read.
            if resp.on_hover_text(&f.name).clicked() {
                clicked = Some(*f);
            }
        }
    });
    clicked
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_name_is_drawn_in_its_font() {
        let every = fonts::find(&[]);
        let line = every.iter().find(|f| f.name == "Relief SingleLine").unwrap();
        assert!(picture(line, 24.0, 400.0, 52.0).unwrap().size[0] > 100);
        let all: Vec<Family> = every.into_iter().filter(|f| !f.lines).collect();
        let ink = |i: &egui::ColorImage| i.pixels.iter().filter(|p| p.a() > 128).count() as f64 / i.pixels.len() as f64;
        let i = picture(&all[0], 24.0, 400.0, 52.0).unwrap();
        assert!(i.size[0] > 60 && (24..40).contains(&i.size[1]), "{:?}", i.size);
        assert!((0.05..0.5).contains(&ink(&i)), "{}", ink(&i));
        let i = picture(&all[0], 24.0, 40.0, 52.0).unwrap();
        assert!(i.size[0] <= 41, "{:?}", i.size);
        // A name the font cannot write stays in the window's.
        let odd = Family { name: "\u{4e2d}".into(), ..all[0].clone() };
        assert!(picture(&odd, 24.0, 400.0, 52.0).is_none());
    }

    #[test]
    fn the_list_shows_and_chooses() {
        use egui::{Event, PointerButton, Pos2};
        let all: Vec<Family> = fonts::find(&[]).into_iter().filter(|f| !f.lines).collect();
        let odd = Family { name: "\u{4e2d}x".into(), ..all[0].clone() };
        let ctx = egui::Context::default();
        let mut images = 0;
        let mut frame = |events: Vec<Event>| {
            let mut got = None;
            let out = ctx.run(egui::RawInput { events, ..Default::default() }, |ctx| {
                egui::CentralPanel::default().show(ctx, |ui| got = list(ui, &[&all[0], &odd], "Ubuntu").map(|f| f.name.clone()));
            });
            images += out.textures_delta.set.len();
            got
        };
        frame(vec![]);
        frame(vec![]);
        let at = Pos2::new(40.0, 8.0 + 1.5 * ROW);
        let button = |pressed| Event::PointerButton { pos: at, button: PointerButton::Primary, pressed, modifiers: Default::default() };
        frame(vec![Event::PointerMoved(at)]);
        frame(vec![button(true)]);
        assert_eq!(frame(vec![button(false)]).as_deref(), Some("\u{4e2d}x"));
        // The window's own glyphs, and the one name drawn.
        assert!(images >= 2, "{images}");
    }

    /// A picture of the names on this computer, to look at.
    #[test]
    #[ignore = "looks at the fonts installed"]
    fn names_here() {
        let all = loop {
            if let Some(a) = fonts::all() {
                break a;
            }
            std::thread::sleep(Duration::from_millis(5));
        };
        let start = Instant::now();
        let found: Vec<_> = all.iter().filter(|f| f.writing("Text").next().is_some()).collect();
        let made: Vec<_> = found.iter().map(|f| { let s = Instant::now(); (picture(f, 24.0, 500.0, 52.0), s.elapsed(), &f.name) }).collect();
        let slow = made.iter().max_by_key(|m| m.1).unwrap();
        println!("{} names, {} in their own font, {:?}, slowest {} {:?}", made.len(), made.iter().filter(|m| m.0.is_some()).count(), start.elapsed(), slow.2, slow.1);
        let step = made.len().div_ceil(60).max(1);
        let mut pm = tiny_skia::Pixmap::new(1560, 20 * 56).unwrap();
        for (k, i) in made.iter().step_by(step).filter_map(|m| m.0.as_ref()).enumerate().take(60) {
            for (n, p) in i.pixels.iter().enumerate() {
                let (x, y) = (k / 20 * 520 + 10 + n % i.size[0], k % 20 * 56 + (56 - i.size[1].min(56)) / 2 + n / i.size[0]);
                if x < 1560 && y < 20 * 56 {
                    let c = tiny_skia::PremultipliedColorU8::from_rgba(p.a(), p.a(), p.a(), 255).unwrap();
                    pm.pixels_mut()[y * 1560 + x] = c;
                }
            }
        }
        pm.save_png(std::env::temp_dir().join("cam_font_names.png")).unwrap();
    }
}
