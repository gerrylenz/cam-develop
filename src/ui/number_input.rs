//! Comma or point as the decimal separator in every number field.
//!
//! egui reads numbers with a point only. While a number field is edited,
//! what is typed or pasted gets the point; text fields keep their comma.

use std::borrow::Cow;

/// Sets it up for all number fields (drag values, sliders) of `ctx`.
pub fn install(ctx: &egui::Context) {
    ctx.on_begin_pass("number_input", std::sync::Arc::new(point_for_comma));
}

fn point_for_comma(ctx: &egui::Context) {
    let Some(id) = ctx.memory(|m| m.focused()) else { return };
    // A drag value keeps the text being typed under its id, a text field does not.
    if ctx.data(|d| d.get_temp::<String>(id)).is_none() {
        return;
    }
    ctx.input_mut(|i| {
        for e in &mut i.events {
            if let egui::Event::Text(s) | egui::Event::Paste(s) | egui::Event::Ime(egui::ImeEvent::Commit(s)) = e {
                if let Cow::Owned(o) = with_point(s) {
                    *s = o;
                }
            }
        }
    });
}

/// `s` with a point as the decimal separator. With several separators
/// (`1.234,5`, `1,234.5`) the last one is the decimal one if it is of
/// another kind; the others only group the digits.
fn with_point(s: &str) -> Cow<'_, str> {
    let seps: Vec<(usize, char)> = s.char_indices().filter(|(_, c)| matches!(c, ',' | '.')).collect();
    let Some(&(last, kind)) = seps.last() else { return Cow::Borrowed(s) };
    let decimal = seps.iter().filter(|(_, c)| *c == kind).count() == 1;
    if decimal && seps.len() == 1 && kind == '.' {
        return Cow::Borrowed(s);
    }
    Cow::Owned(
        s.char_indices()
            .filter_map(|(k, c)| match c {
                ',' | '.' => (decimal && k == last).then_some('.'),
                _ => Some(c),
            })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::{Event, Key, Modifiers};

    #[test]
    fn the_decimal_separator_becomes_a_point() {
        for (typed, read) in [
            (",", "."),
            (".", "."),
            ("12,5", "12.5"),
            ("12.5", "12.5"),
            ("-0,25", "-0.25"),
            ("1.234,5", "1234.5"),
            ("1,234.5", "1234.5"),
            ("1.234.567", "1234567"),
            ("1.234.567,8", "1234567.8"),
            ("42", "42"),
        ] {
            assert_eq!(with_point(typed), read, "{typed}");
        }
    }

    fn frame(ctx: &egui::Context, events: Vec<Event>, mut ui: impl FnMut(&mut egui::Ui)) {
        let _ = ctx.run(egui::RawInput { events, ..Default::default() }, |ctx| {
            egui::CentralPanel::default().show(ctx, |u| ui(u));
        });
    }

    fn key(key: Key, modifiers: Modifiers) -> Event {
        Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers }
    }

    /// Typed key by key into a number field, comma and point give the same.
    #[test]
    fn a_number_field_takes_comma_and_point() {
        for sep in [",", "."] {
            for slider in [false, true] {
                let ctx = egui::Context::default();
                install(&ctx);
                let mut v = 3.0_f64;
                let mut show = |events| {
                    frame(&ctx, events, |ui| {
                        if slider {
                            ui.add(egui::Slider::new(&mut v, 0.0..=100.0));
                        } else {
                            ui.add(egui::DragValue::new(&mut v));
                        }
                    })
                };
                show(vec![]);
                // Tab goes to the field (a slider's bar comes first).
                for _ in 0..if slider { 2 } else { 1 } {
                    show(vec![key(Key::Tab, Modifiers::NONE)]);
                }
                show(vec![]);
                show(vec![key(Key::A, Modifiers::COMMAND)]);
                for t in ["1", "2", sep, "7", "5"] {
                    show(vec![Event::Text(t.into())]);
                }
                show(vec![key(Key::Enter, Modifiers::NONE)]);
                show(vec![]);
                assert!((v - 12.75).abs() < 1e-9, "{sep} slider {slider}: {v}");
            }
        }
    }

    #[test]
    fn a_text_field_keeps_its_comma() {
        let ctx = egui::Context::default();
        install(&ctx);
        let mut s = String::new();
        let mut show = |events| {
            frame(&ctx, events, |ui| {
                ui.text_edit_singleline(&mut s).request_focus();
            })
        };
        show(vec![]);
        show(vec![]);
        show(vec![Event::Text("a,b.c".into())]);
        show(vec![Event::Paste("1,5".into())]);
        assert_eq!(s, "a,b.c1,5");
    }
}
