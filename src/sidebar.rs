//! La barra laterale (`components/Sidebar.tsx`): operazioni con l'avanzamento, utensili, riassunto del file.

use egui::{Align2, Rect, Stroke, Ui, pos2, vec2};
use tm_nc::gcode::operation_at;
use tm_nc::i18n::tr;
use tm_nc::tools::{holder_by_id, tool_name, type_label};
use tm_nc::trf;

use crate::format::{f1, fmt_time};
use crate::inspector::{chip, lower};
use crate::theme::{Pal, tool_color};
use crate::ui::{font, text_clip};
use crate::App;

impl App {
    pub fn sidebar_panel(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) {
        let p = ui.painter().clone();
        p.rect_filled(rect, 0.0, pal.bg_side);
        p.vline(rect.right() - 0.5, rect.y_range(), Stroke::new(1.0, pal.sep));
        let foot_h = 10.0 + 14.0 + 2.0 + 14.0 + 10.0;
        let foot = Rect::from_min_max(pos2(rect.left(), rect.bottom() - foot_h), pos2(rect.right() - 1.0, rect.bottom()));
        let body = Rect::from_min_max(rect.min, pos2(rect.right() - 1.0, foot.top()));
        let op_index = self.s.pose().map(|pose| operation_at(&self.s.program, pose.index));
        let mut goto = None;
        let mut open_tools = None;
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(body));
        if self.s.blank() {
            child.painter().text(body.center(), Align2::CENTER_CENTER, tr("Nessun programma aperto"), font(13.0, 400), pal.text3);
            return;
        }
        egui::ScrollArea::vertical().id_salt("sidebar").auto_shrink([false, false]).show(&mut child, |ui| {
            let top = ui.cursor().top();
            let (left, right) = (body.left() + 8.0, body.right() - 8.0);
            let p = ui.painter().clone();
            let program = &self.s.program;
            let head = |y: f32, title: &str, count: usize| {
                let r = p.text(pos2(left + 10.0, y + 4.0 + 7.0), Align2::LEFT_CENTER, title, font(11.0, 600), pal.text3);
                p.text(pos2(r.right() + 6.0, y + 4.0 + 7.0), Align2::LEFT_CENTER, count.to_string(), font(11.0, 500), pal.text3);
                y + 4.0 + 14.0 + 6.0
            };
            let mut y = head(top + 10.0, tr("Operazioni"), program.operations.len());
            for (k, o) in program.operations.iter().enumerate() {
                let t = &program.tools[o.tool];
                let d = &self.s.defs[o.tool];
                let color = tool_color(o.tool);
                let row = Rect::from_min_size(pos2(left, y), vec2(right - left, 7.0 + 16.0 + 14.0 + 8.0));
                let r = ui.interact(row, ui.scope_id().with(("op", k)), egui::Sense::click());
                let active = Some(k) == op_index;
                let done = op_index.is_some_and(|i| k < i);
                if active {
                    p.rect_filled(row, 8.0, pal.accent_soft);
                } else if r.hovered() {
                    p.rect_filled(row, 8.0, pal.fill2);
                }
                let c = chip(&p, pos2(row.left() + 10.0, row.center().y), &format!("T{}", tm_nc::js::fmt(t.hint.num)), color);
                let tx = c.right() + 10.0;
                let tw = row.right() - 10.0 - tx;
                text_clip(&p, pos2(tx, row.top() + 7.0 + 8.0), Align2::LEFT_CENTER, tr(&o.name), font(13.0, 500), pal.text, tw);
                let size = d.insert.as_ref().map_or_else(|| format!("Ø{}", f1(t.hint.dia)), |i| format!("r{}", crate::format::n(i.nose_radius, 2)));
                let meta = format!("{size} {} · {}", lower(tr(type_label(&d.kind))), fmt_time(o.t1 - o.t0));
                text_clip(&p, pos2(tx, row.top() + 7.0 + 16.0 + 7.0), Align2::LEFT_CENTER, &meta, font(11.0, 400), pal.text2, tw);
                if active || done {
                    let bar = Rect::from_min_max(pos2(row.left() + 46.0, row.bottom() - 5.0), pos2(row.right() - 10.0, row.bottom() - 3.0));
                    p.rect_filled(bar, 2.0, pal.fill);
                    let k = if done { 1.0 } else { ((self.s.time - o.t0) / (o.t1 - o.t0).max(1e-9)).clamp(0.0, 1.0) as f32 };
                    if k > 0.0 {
                        p.rect_filled(Rect::from_min_size(bar.min, vec2(bar.width() * k, 2.0)), 2.0, if done { color.gamma_multiply(0.5) } else { color });
                    }
                }
                if r.clicked() {
                    goto = Some(k);
                }
                y = row.bottom();
            }
            y = head(y + 14.0, tr("Utensili"), program.tools.len());
            for (k, t) in program.tools.iter().enumerate() {
                let Some(d) = self.s.defs.get(k) else { continue };
                let row = Rect::from_min_size(pos2(left, y), vec2(right - left, 6.0 + 16.0 + 14.0 + 6.0));
                let r = ui.interact(row, ui.scope_id().with(("tool", k)), egui::Sense::click());
                if r.hovered() {
                    p.rect_filled(row, 8.0, pal.fill2);
                }
                let c = chip(&p, pos2(row.left() + 10.0, row.center().y), &format!("T{}", tm_nc::js::fmt(t.hint.num)), tool_color(k));
                let dia = p.text(pos2(row.right() - 10.0, row.center().y), Align2::RIGHT_CENTER, d.insert.as_ref().map_or_else(|| format!("Ø{}", f1(d.diameter)), |i| format!("r{}", crate::format::n(i.nose_radius, 2))), font(11.5, 400), pal.text2);
                let mut text_right = dia.left() - 10.0;
                if t.source.as_deref() != Some("library") {
                    p.circle_filled(pos2(dia.left() - 4.0 - 3.0, row.center().y), 3.0, pal.orange);
                    text_right -= 9.0;
                }
                let tx = c.right() + 10.0;
                text_clip(&p, pos2(tx, row.top() + 6.0 + 8.0), Align2::LEFT_CENTER, &tool_name(&d.name), font(13.0, 400), pal.text, text_right - tx);
                let small = d.insert.as_ref().map_or_else(|| trf!("sporgenza {} · {}", f1(d.stickout), tr(&holder_by_id(Some(&d.holder_id)).name)),
                    |i| format!("{} · {}", tr(type_label(&d.kind)), tm_nc::lathe_tools::insert_caption(&d.kind, i)));
                text_clip(&p, pos2(tx, row.top() + 6.0 + 16.0 + 7.0), Align2::LEFT_CENTER, &small, font(11.0, 400), pal.text2, text_right - tx);
                if r.clicked() { open_tools = Some(k); }
                y = row.bottom();
            }
            ui.allocate_space(vec2(body.width() - 12.0, y - top + 16.0));
        });
        if let Some(k) = goto {
            self.s.goto_operation(k);
        }
        if let Some(k) = open_tools {
            self.open_tools(Some(k));
        }
        p.hline(foot.x_range(), foot.top() + 0.5, Stroke::new(1.0, pal.sep));
        let w = foot.width() - 28.0;
        text_clip(&p, pos2(foot.left() + 14.0, foot.top() + 10.0 + 7.0), Align2::LEFT_CENTER, &self.s.program.name, font(11.0, 500), pal.text, w);
        let stats = trf!("{} righe · {} movimenti", f1(self.s.program.lines.len() as f64), f1(self.s.program.moves.len() as f64));
        text_clip(&p, pos2(foot.left() + 14.0, foot.top() + 10.0 + 16.0 + 7.0), Align2::LEFT_CENTER, &stats, font(11.0, 400), pal.text2, w);
    }
}
