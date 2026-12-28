//! Il confronto fra due versioni del programma (il diff editor di Monaco, in sola lettura):
//! differenze per righe, affiancate o in linea, con le righe invariate nascoste a richiesta.

use std::collections::HashMap;

use egui::{Align2, Color32, Painter, Rect, Stroke, Ui, pos2, vec2};
use tm_nc::i18n::tr;
use tm_nc::nc::dialect::Language;
use tm_nc::nc_commands::{Context, pieces, references, remove_numbers, remove_spaces};
use tm_nc::trf;

use crate::editor::highlight;
use crate::theme::Pal;
use crate::ui::mono;

const LINE_H: f32 = 20.0;
const FONT: f32 = 12.5;
const PAD_TOP: f32 = 6.0;
/// Oltre questo numero di modifiche il diff costerebbe troppa memoria: il centro diventa un'unica differenza.
const MAX_EDITS: usize = 2000;

/// Le righe dei due testi da confrontare senza badare a numeri N e spazi, e se i numeri N ne sono fuori. Un blocco N
/// richiamato (GOTO, P e Q di un profilo…) resta riconoscibile, con il posto del richiamo fra gli altri al posto del numero:
/// se si sposta, la differenza si vede. Se in uno dei due testi i richiami non si possono seguire, i numeri N contano.
/// shortcut: un richiamo in più a metà programma cambia posto a tutti quelli dopo, che si vedono diversi.
fn loose_keys(a: &[String], b: &[String], c: &Context) -> ([Vec<String>; 2], bool) {
    let klartext = c.language == Language::Heidenhain;
    let refs = if klartext { None } else { references(a, c).ok().zip(references(b, c).ok()).map(|(x, y)| [x, y]) };
    let keys = [0, 1].map(|k| {
        let mut l = [a, b][k].to_vec();
        if klartext {
            for s in &mut l { *s = s.trim_start().trim_start_matches(|c: char| c.is_ascii_digit()).to_owned(); }
        } else if let Some(refs) = &refs {
            let mut places: HashMap<usize, usize> = HashMap::new();
            for r in &refs[k] { let n = places.len(); places.entry(r.target).or_insert(n); }
            for r in refs[k].iter().rev() { l[r.line].replace_range(r.span.clone(), &format!("@{} ", places[&r.target])); }
            l = remove_numbers(&l);
            for (t, n) in places { l[t].insert_str(0, &format!("@{n} ")); }
        }
        // Gli spazi dentro le virgolette sono di un nome.
        let packed = remove_spaces(&l);
        l.into_iter().zip(packed).map(|(l, p)| if pieces(&l).iter().any(|(code, t)| *code && t.contains(['"', '\''])) { l } else { p }).collect()
    });
    (keys, klartext || refs.is_some())
}

/// Righe `a..a + a_len` dell'originale diventate `b..b + b_len` nel modificato.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hunk {
    pub a: usize,
    pub a_len: usize,
    pub b: usize,
    pub b_len: usize,
}

/// Differenze per righe (Myers), dopo aver tolto inizio e fine in comune.
pub fn diff_lines(a: &[String], b: &[String]) -> Vec<Hunk> {
    let pre = a.iter().zip(b).take_while(|(x, y)| x == y).count();
    let suf = a[pre..].iter().rev().zip(b[pre..].iter().rev()).take_while(|(x, y)| x == y).count();
    let (a2, b2) = (&a[pre..a.len() - suf], &b[pre..b.len() - suf]);
    // Righe come numeri: il confronto nel ciclo costa poco.
    let mut ids: HashMap<&str, u32> = HashMap::new();
    let (mut x, mut y) = (Vec::with_capacity(a2.len()), Vec::with_capacity(b2.len()));
    for (lines, out) in [(a2, &mut x), (b2, &mut y)] {
        for l in lines {
            let n = ids.len() as u32;
            out.push(*ids.entry(l.as_str()).or_insert(n));
        }
    }
    let matched = myers(&x, &y).unwrap_or_default();
    let mut hunks = vec![];
    let (mut i, mut j) = (0, 0);
    for (mi, mj) in matched.into_iter().chain([(x.len(), y.len())]) {
        if mi > i || mj > j {
            hunks.push(Hunk { a: pre + i, a_len: mi - i, b: pre + j, b_len: mj - j });
        }
        (i, j) = (mi + 1, mj + 1);
    }
    hunks
}

/// Coppie di righe uguali del cammino più corto (in ordine); `None` se servono troppe modifiche.
fn myers(a: &[u32], b: &[u32]) -> Option<Vec<(usize, usize)>> {
    let (n, m) = (a.len() as isize, b.len() as isize);
    let max = (n + m) as usize;
    let off = max as isize + 1;
    let mut v = vec![0isize; 2 * max + 3];
    // Per ogni passo d, i valori di v per k in -(d+1)..=d+1 com'erano all'inizio del passo.
    let mut trace: Vec<Vec<isize>> = vec![];
    for d in 0..=max as isize {
        if d as usize > MAX_EDITS {
            return None;
        }
        trace.push(v[(off - d - 1) as usize..=(off + d + 1) as usize].to_vec());
        for k in (-d..=d).step_by(2) {
            let mut x = if k == -d || (k != d && v[(off + k - 1) as usize] < v[(off + k + 1) as usize]) { v[(off + k + 1) as usize] } else { v[(off + k - 1) as usize] + 1 };
            let mut y = x - k;
            while x < n && y < m && a[x as usize] == b[y as usize] {
                x += 1;
                y += 1;
            }
            v[(off + k) as usize] = x;
            if x >= n && y >= m {
                return Some(backtrack(&trace, n, m));
            }
        }
    }
    Some(vec![])
}

fn backtrack(trace: &[Vec<isize>], n: isize, m: isize) -> Vec<(usize, usize)> {
    let (mut x, mut y) = (n, m);
    let mut out = vec![];
    for (d, v) in trace.iter().enumerate().rev() {
        let d = d as isize;
        let at = |k: isize| v[(k + d + 1) as usize];
        let k = x - y;
        let prev_k = if k == -d || (k != d && at(k - 1) < at(k + 1)) { k + 1 } else { k - 1 };
        let prev_x = if d == 0 { 0 } else { at(prev_k) };
        let prev_y = prev_x - prev_k;
        while x > prev_x.max(0) && y > prev_y.max(0) {
            out.push(((x - 1) as usize, (y - 1) as usize));
            x -= 1;
            y -= 1;
        }
        if d > 0 {
            (x, y) = (prev_x, prev_y);
        }
    }
    out.reverse();
    out
}

enum Row {
    Same(usize, usize),
    /// Affiancato: riga tolta a sinistra, aggiunta a destra (o nessuna).
    Pair(Option<usize>, Option<usize>),
    Del(usize),
    Ins(usize),
    Fold(usize),
}

pub struct DiffView {
    /// «programma ↔ altro».
    /// Con che cosa si confronta: un file, o un testo da tradurre quando si mostra.
    pub title: String,
    original: Vec<String>,
    modified: Vec<String>,
    hunks: Vec<Hunk>,
    pub inline: bool,
    pub fold: bool,
    /// Numeri N e spazi non contano: le righe si confrontano su `keys`.
    pub loose: bool,
    /// Le chiavi e se i numeri N ne sono fuori; si calcolano quando servono.
    keys: Option<([Vec<String>; 2], bool)>,
    context: Context,
    rows: Vec<Row>,
    /// Prima riga visibile di ogni differenza.
    hunk_rows: Vec<usize>,
    index: Option<usize>,
    scroll_to: Option<usize>,
}

impl DiffView {
    pub fn new(title: String, original: &str, modified: &str, inline: bool, loose: bool, c: &Context) -> DiffView {
        let split = |t: &str| t.split('\n').map(|l| l.strip_suffix('\r').unwrap_or(l).to_owned()).collect::<Vec<_>>();
        let (original, modified) = (split(original), split(modified));
        let mut d = DiffView { title, original, modified, hunks: vec![], inline, fold: false, loose, keys: None, context: *c, rows: vec![], hunk_rows: vec![], index: None, scroll_to: Some(0) };
        d.set_loose(loose);
        d
    }

    pub fn set_loose(&mut self, loose: bool) {
        self.loose = loose;
        self.hunks = if loose {
            let ([a, b], _) = self.keys.get_or_insert_with(|| loose_keys(&self.original, &self.modified, &self.context));
            diff_lines(a, b)
        } else {
            diff_lines(&self.original, &self.modified)
        };
        (self.index, self.scroll_to) = (None, Some(0));
        self.rebuild();
    }

    /// «N differenze · +A −D righe», «File identici» o, se le differenze sono solo fra quelle ignorate, lo dice.
    pub fn count(&self) -> String {
        let n = self.hunks.len();
        if n == 0 {
            let same = self.original == self.modified;
            return if same { tr("File identici") } else { tr("Cambiano solo numeri N o spazi") }.into();
        }
        let add: usize = self.hunks.iter().map(|h| h.b_len).sum();
        let del: usize = self.hunks.iter().map(|h| h.a_len).sum();
        let out = match &self.keys { Some((_, true)) if self.loose => tr(" · esclusi N e spazi"), Some(_) if self.loose => tr(" · esclusi solo gli spazi"), _ => "" };
        let (add, del) = (crate::format::f1(add as f64), crate::format::f1(del as f64));
        (if n == 1 { trf!("1 differenza · +{} −{} righe", add, del) } else { trf!("{} differenze · +{} −{} righe", n, add, del) }) + out
    }

    pub fn set_inline(&mut self, inline: bool) {
        self.inline = inline;
        self.rebuild();
    }
    pub fn set_fold(&mut self, fold: bool) {
        self.fold = fold;
        self.rebuild();
    }

    /// Differenza precedente o successiva (`gotoDiff`), ricominciando dall'altro capo.
    pub fn step(&mut self, dir: isize) {
        let n = self.hunks.len() as isize;
        if n == 0 {
            return;
        }
        let k = (self.index.map_or(-1, |i| i as isize) + dir).rem_euclid(n) as usize;
        self.index = Some(k);
        self.scroll_to = Some(self.hunk_rows[k]);
    }

    fn rebuild(&mut self) {
        self.rows.clear();
        self.hunk_rows.clear();
        let (mut i, mut j) = (0, 0);
        let ends = self.hunks.iter().copied().map(Some).chain([None]);
        for h in ends {
            let a = h.map_or(self.original.len(), |h| h.a);
            // Righe invariate fino alla differenza: con «nascondi» restano 3 righe di contesto (`hideUnchangedRegions`).
            let len = a - i;
            let top = if i == 0 { 0 } else { 3 };
            let bottom = if h.is_none() { 0 } else { 3 };
            if self.fold && len >= top + bottom + 4 {
                self.rows.extend((0..top).map(|k| Row::Same(i + k, j + k)));
                self.rows.push(Row::Fold(len - top - bottom));
                self.rows.extend((len - bottom..len).map(|k| Row::Same(i + k, j + k)));
            } else {
                self.rows.extend((0..len).map(|k| Row::Same(i + k, j + k)));
            }
            let Some(h) = h else { break };
            self.hunk_rows.push(self.rows.len());
            if self.inline {
                self.rows.extend((h.a..h.a + h.a_len).map(Row::Del));
                self.rows.extend((h.b..h.b + h.b_len).map(Row::Ins));
            } else {
                self.rows.extend((0..h.a_len.max(h.b_len)).map(|k| Row::Pair((k < h.a_len).then_some(h.a + k), (k < h.b_len).then_some(h.b + k))));
            }
            (i, j) = (h.a + h.a_len, h.b + h.b_len);
        }
    }

    pub fn show(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) {
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect));
        let mut area = egui::ScrollArea::vertical().id_salt("diff").auto_shrink([false, false]);
        if let Some(row) = self.scroll_to.take() {
            area = area.vertical_scroll_offset((PAD_TOP + row as f32 * LINE_H - rect.height() / 3.0).max(0.0));
        }
        let cw = ui.fonts_mut(|f| f.glyph_width(&mono(FONT, 400), 'M'));
        area.show_viewport(&mut child, |ui, view| {
            let total = PAD_TOP + self.rows.len() as f32 * LINE_H + 12.0;
            let (full, _) = ui.allocate_exact_size(vec2(rect.width(), total), egui::Sense::hover());
            let first = ((view.top() - PAD_TOP) / LINE_H).floor().max(0.0) as usize;
            let last = (((view.bottom() - PAD_TOP) / LINE_H).ceil() as usize + 1).min(self.rows.len());
            let p = ui.painter().clone();
            let mid = (rect.left() + rect.width() / 2.0).round();
            for k in first..last {
                let top = full.top() + PAD_TOP + k as f32 * LINE_H;
                let r = Rect::from_min_size(pos2(rect.left(), top), vec2(rect.width(), LINE_H));
                let (o, m) = (&self.original, &self.modified);
                let side = |x0: f32, x1: f32| Rect::from_x_y_ranges(x0..=x1, r.y_range());
                let c = Cell { p: &p, pal, cw };
                match self.rows[k] {
                    Row::Fold(n) => {
                        p.rect_filled(r, 0.0, pal.fill);
                        let x = if self.inline { r.left() + 108.0 } else { r.left() + 64.0 };
                        p.text(pos2(x, r.center().y), Align2::LEFT_CENTER, trf!("{} righe invariate nascoste", n), crate::ui::font(11.5, 400), pal.text2);
                    }
                    Row::Same(i, j) if self.inline => c.line(side(r.left(), r.right()), &[(40.0, Some(i)), (84.0, Some(j))], 108.0, Some(&m[j]), None, Mark::Same),
                    Row::Same(i, j) => {
                        c.line(side(r.left(), mid), &[(40.0, Some(i))], 64.0, Some(&o[i]), None, Mark::Same);
                        c.line(side(mid, r.right()), &[(40.0, Some(j))], 64.0, Some(&m[j]), None, Mark::Same);
                    }
                    Row::Del(i) => c.line(side(r.left(), r.right()), &[(40.0, Some(i)), (84.0, None)], 108.0, Some(&o[i]), None, Mark::Del),
                    Row::Ins(j) => c.line(side(r.left(), r.right()), &[(40.0, None), (84.0, Some(j))], 108.0, Some(&m[j]), None, Mark::Ins),
                    Row::Pair(i, j) => {
                        let (a, b) = (i.map(|i| o[i].as_str()), j.map(|j| m[j].as_str()));
                        c.line(side(r.left(), mid), &[(40.0, i)], 64.0, a, b, Mark::Del);
                        c.line(side(mid, r.right()), &[(40.0, j)], 64.0, b, a, Mark::Ins);
                    }
                }
            }
            if !self.inline {
                p.vline(mid - 0.5, full.y_range(), Stroke::new(1.0, pal.sep));
            }
        });
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Mark {
    Same,
    Del,
    Ins,
}

struct Cell<'a> {
    p: &'a Painter,
    pal: &'a Pal,
    cw: f32,
}

fn rgba(rgb: u32, a: u8) -> Color32 { Color32::from_rgba_unmultiplied((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8, a) }

impl Cell<'_> {
    /// Una riga di un lato: numeri, indicatore +/−, sfondo della riga e dei caratteri cambiati, codice colorato.
    /// Senza testo il lato non ha la riga: tratteggio come `diagonal-fill`.
    fn line(&self, r: Rect, nums: &[(f32, Option<usize>)], code: f32, text: Option<&str>, other: Option<&str>, mark: Mark) {
        let (p, pal) = (self.p, self.pal);
        let clip = p.with_clip_rect(r.intersect(p.clip_rect()));
        let Some(text) = text else {
            let color = if pal.dark { rgba(0xcccccc, 0x33) } else { rgba(0x222222, 0x33) };
            let mut x = r.left() - LINE_H;
            while x < r.right() {
                clip.line_segment([pos2(x, r.bottom()), pos2(x + LINE_H, r.top())], Stroke::new(1.0, color));
                x += 8.0;
            }
            return;
        };
        let (line_bg, text_bg, sign, sign_color) = match (mark, pal.dark) {
            (Mark::Same, _) => (Color32::TRANSPARENT, Color32::TRANSPARENT, "", pal.text),
            (Mark::Del, false) => (rgba(0xff3b30, 0x12), rgba(0xff3b30, 0x22), "−", pal.red),
            (Mark::Del, true) => (rgba(0xff453a, 0x12), rgba(0xff453a, 0x2a), "−", pal.red),
            (Mark::Ins, false) => (rgba(0x34c759, 0x14), rgba(0x34c759, 0x26), "+", pal.green),
            (Mark::Ins, true) => (rgba(0x30d158, 0x14), rgba(0x30d158, 0x2e), "+", pal.green),
        };
        clip.rect_filled(r, 0.0, line_bg);
        for &(x, n) in nums {
            if let Some(n) = n {
                clip.text(pos2(r.left() + x, r.center().y), Align2::RIGHT_CENTER, (n + 1).to_string(), mono(FONT, 400), pal.line_num);
            }
        }
        clip.text(pos2(r.left() + code - 14.0, r.center().y), Align2::LEFT_CENTER, sign, mono(FONT, 400), sign_color);
        let x0 = r.left() + code;
        if mark != Mark::Same {
            let spans = other.map_or_else(|| vec![(0, text.chars().count())], |o| changed_chars(text, o));
            for (s, e) in spans.into_iter().filter(|(s, e)| e > s) {
                clip.rect_filled(Rect::from_x_y_ranges(x0 + s as f32 * self.cw..=x0 + e as f32 * self.cw, r.y_range()), 2.0, text_bg);
            }
        }
        let galley = p.ctx().fonts_mut(|f| f.layout_job(highlight(text, pal)));
        p.with_clip_rect(Rect::from_x_y_ranges(x0 - 2.0..=r.right(), r.y_range()).intersect(p.clip_rect()))
            .galley(pos2(x0, r.center().y - galley.size().y / 2.0), galley, pal.text);
    }
}

/// Tratto (in caratteri) di `text` che cambia rispetto a `other`.
/// Tratti cambiati di `text` rispetto alla riga accanto, come `refineDiff` di Monaco in breve: caratteri fuori dalla
/// sottosequenza comune più lunga, estesi alla parola intera ([A-Za-z0-9]) se ne resta uguale meno di 2/3, uniti se
/// separati da al più 2 caratteri uguali.
/// shortcut: le parole si giudicano su un lato solo (Monaco somma i due) e senza `optimizeSequenceDiffs`; oltre 400
/// caratteri per riga resta il tratto fra prefisso e suffisso comuni.
fn changed_chars(text: &str, other: &str) -> Vec<(usize, usize)> {
    let (t, o): (Vec<char>, Vec<char>) = (text.chars().collect(), other.chars().collect());
    let pre = t.iter().zip(&o).take_while(|(a, b)| a == b).count();
    let suf = t[pre..].iter().rev().zip(o[pre..].iter().rev()).take_while(|(a, b)| a == b).count();
    let (a, b) = (&t[pre..t.len() - suf], &o[pre..o.len() - suf]);
    if a.len() > 400 || b.len() > 400 { return vec![(pre, t.len() - suf)]; }
    // Sottosequenza comune più lunga fra i tratti di mezzo (programmazione dinamica dalla fine).
    let w = b.len() + 1;
    let mut lcs = vec![0u16; (a.len() + 1) * w];
    for i in (0..a.len()).rev() {
        for j in (0..b.len()).rev() {
            lcs[i * w + j] = if a[i] == b[j] { lcs[(i + 1) * w + j + 1] + 1 } else { lcs[(i + 1) * w + j].max(lcs[i * w + j + 1]) };
        }
    }
    let mut changed = vec![false; t.len()];
    let (mut i, mut j) = (0, 0);
    while i < a.len() {
        if j < b.len() && a[i] == b[j] { i += 1; j += 1; }
        else if j < b.len() && lcs[i * w + j + 1] >= lcs[(i + 1) * w + j] { j += 1; }
        else { changed[pre + i] = true; i += 1; }
    }
    let word = |c: char| c.is_ascii_alphanumeric();
    let mut k = 0;
    while k < t.len() {
        if !word(t[k]) { k += 1; continue; }
        let end = (k..t.len()).find(|&x| !word(t[x])).unwrap_or(t.len());
        let same = changed[k..end].iter().filter(|c| !**c).count();
        if same < end - k && 3 * same < 2 * (end - k) { changed[k..end].fill(true); }
        k = end;
    }
    let mut out: Vec<(usize, usize)> = vec![];
    for (x, _) in changed.iter().enumerate().filter(|(_, c)| **c) {
        match out.last_mut() {
            Some(last) if x - last.1 <= 2 => last.1 = x + 1,
            _ => out.push((x, x + 1)),
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lines(s: &str) -> Vec<String> { s.split(' ').map(String::from).collect() }

    #[test]
    fn numbers_and_spaces_can_be_ignored() {
        use tm_nc::nc::dialect::IsoFlavor;
        let c = Context { language: Language::Iso, flavor: IsoFlavor::Fanuc, lathe: true };
        let count = |a: &str, b: &str, c: &Context| { let mut d = DiffView::new(String::new(), a, b, false, true, c); let n = d.hunks.len(); d.set_loose(false); (n, d.hunks.len()) };
        assert_eq!(count("N10 G0 X10.", "N5 G0X10.", &c), (0, 1));
        assert_eq!(DiffView::new(String::new(), "N10 G0", "N5 G0", false, true, &c).count(), "Cambiano solo numeri N o spazi");
        assert_eq!(DiffView::new(String::new(), "G0", "G0", false, true, &c).count(), "File identici");
        // Quote diverse su certi controlli, commenti e nomi fra virgolette restano differenze.
        for (a, b) in [("X10", "X10."), ("(A B)", "(AB)"), ("T=\"FRESA 10\"", "T=\"FRESA10\"")] { assert_eq!(count(a, b, &c).0, 1, "{a}"); }
        // Rinumerato con i richiami: niente. Il blocco richiamato su un'altra riga: si vede.
        let l: Vec<String> = "G71 P100 Q200 U0.4\nN100 G0 X20.\nG1 Z-9.\nN200 X50.\nG70 P100 Q200".lines().map(String::from).collect();
        let text = l.join("\n");
        let renumbered = tm_nc::nc_commands::renumber_program(&l, Default::default(), &c).unwrap().join("\n");
        assert_eq!(count(&text, &renumbered, &c), (0, 1));
        assert!(count(&text, &text.replace("N100 G0", "G0").replace("G1 Z", "N100 G1 Z"), &c).0 > 0);
        // Richiamo che non si segue: i numeri contano.
        assert_eq!(count("N1 X1\nGOTO#1", "N2 X1\nGOTO#1", &c).0, 1);
        let one_side = DiffView::new(String::new(), "N1 X1\nN2 X2", "N1 X1\nN2 X2\nGOTO#1", false, true, &c);
        assert_eq!(one_side.count(), "1 differenza · +1 −0 righe · esclusi solo gli spazi");
        assert_eq!(count("N1 X1 (PUNTA 1/2\")", "N2 X 1 (PUNTA 1/2\")", &c).0, 0);
        assert_eq!(count("G71 Q1200 P1100U0.4\nN1100 X2\nN1200 X5", "G71 Q1200 P1100W0.4\nN1100 X2\nN1200 X5", &c).0, 1);
        let klartext = Context { language: Language::Heidenhain, ..c };
        assert_eq!(count("5 L X+10 F100", "7 L  X+10 F100", &klartext).0, 0);
    }

    #[test]
    fn hunks_cover_changes_inserts_and_deletes() {
        let h = |a, a_len, b, b_len| Hunk { a, a_len, b, b_len };
        assert_eq!(diff_lines(&lines("a b c d"), &lines("a x c d e")), vec![h(1, 1, 1, 1), h(4, 0, 4, 1)]);
        assert_eq!(diff_lines(&lines("a b c"), &lines("a c")), vec![h(1, 1, 1, 0)]);
        assert_eq!(diff_lines(&lines("a b"), &lines("a b")), vec![]);
        assert_eq!(diff_lines(&lines("x a y b z"), &lines("a q b")), vec![h(0, 1, 0, 0), h(2, 1, 1, 1), h(4, 1, 3, 0)]);
        assert_eq!(changed_chars("G1 X10 Y5", "G1 X12 Y5"), vec![(5, 6)]);
        // Due tratti lontani restano due; una parola cambiata quasi tutta si evidenzia intera.
        assert_eq!(changed_chars("G1 X10 Y5 F1500", "G1 X12 Y5 F1200"), vec![(5, 6), (12, 13)]);
        assert_eq!(changed_chars("G1 X76 Y30 F1500", "G1 X-76 Y30 F1500"), vec![]);
        assert_eq!(changed_chars("(PROFILO)", "(SPIANATURA)"), vec![(1, 8)]);
    }
}
