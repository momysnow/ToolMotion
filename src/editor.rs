//! L'editor del programma come lo mostra Monaco nella prima versione: margine con i marcatori,
//! numeri di riga, codice colorato con le regole di `registerGcode` (editor/monaco.ts) e, sopra
//! ogni cambio utensile, il suggerimento in linea con il nome dell'utensile. Si modifica come
//! Monaco: selezione, annulla/ripeti, appunti, cerca e sostituisci, vai alla riga.

use std::collections::HashMap;

use egui::text::{LayoutJob, TextFormat};
use egui::{Align2, Color32, Event, Id, Key, Modifiers, Rect, Stroke, Ui, pos2, vec2};
use tm_nc::i18n::tr;
use tm_nc::{tk, trf};

use crate::forms::{self, Btn};
use crate::theme::Pal;
use crate::ui::{Cx, font, mono};

const LINE_H: f32 = 20.0;
const FONT: f32 = 12.5;
/// Margine dei marcatori, fine dei numeri di riga, inizio del codice (misurati su Monaco con
/// glyphMargin, lineNumbersMinChars 4 e lineDecorationsWidth 6).
const GLYPH_W: f32 = 20.0;
const NUM_RIGHT: f32 = 48.0;
const CODE_X: f32 = 56.0;
const PAD_TOP: f32 = 6.0;
/// `onChange` dopo 450 ms di pausa, `onCursorLine` dopo 140 (CodeEditor.ts).
const CHANGE_DELAY: f64 = 0.45;
const CURSOR_DELAY: f64 = 0.14;
const MAX_MATCHES: usize = 20_000;

pub fn editor_id() -> Id { Id::unique("tm-code-editor") }
fn find_id() -> Id { Id::unique("tm-code-find") }
fn replace_id() -> Id { Id::unique("tm-code-replace") }
fn goto_id() -> Id { Id::unique("tm-code-goto") }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Plain,
    Comment,
    N,
    O,
    G,
    M,
    T,
    F,
    Axis,
    Num,
    Arc,
    ArcNum,
    P,
    Macro,
}

/// Una riga visibile: una riga del programma o il suggerimento (indice in `lenses`) sopra di essa.
enum Row {
    Line(usize),
    Lens(usize),
}

/// Segno nel margine (`tm-glyph`): cambio utensile nel colore dell'utensile, fuori corsa, collisione.
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Marker {
    Tool(usize),
    Travel,
    Collision,
}

/// Quello che l'editor chiede all'app (gli `EditorHandlers` della prima versione).
pub enum EditorEvent {
    /// Clic sul margine o sul numero di riga (`onLineClick`).
    Seek(usize),
    /// Cursore fermo su una riga (`onCursorLine`).
    Cursor(usize),
    /// Utensile del programma (indice) dal suggerimento o dal segno nel margine.
    Tool(usize),
    /// ⌘ clic su `T<n>` nel codice.
    ToolNum(f64),
    /// Testo cambiato (`onChange`).
    Text(String),
}

/// Posizione nel testo: riga e byte nella riga (sempre su un confine di carattere).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub struct Pos {
    pub line: usize,
    pub col: usize,
}
fn pos(line: usize, col: usize) -> Pos { Pos { line, col } }

/// Una modifica: le righe `start..start + old.len()` diventano `new`; annullarla rimette `old`.
#[derive(Debug)]
struct Edit {
    start: usize,
    old: Vec<String>,
    new: Vec<String>,
    before: (Pos, Pos),
    after: (Pos, Pos),
    typing: bool,
}

/// Il testo per righe con cursore, selezione e annulla/ripeti (solo le righe toccate, non copie del file).
#[derive(Default)]
pub struct Buffer {
    pub lines: Vec<String>,
    pub anchor: Pos,
    pub caret: Pos,
    undo: Vec<Edit>,
    redo: Vec<Edit>,
    /// La prossima digitazione sulla stessa riga si unisce all'ultima modifica (un solo ⌘Z, come Monaco).
    merge: bool,
    /// Righe cambiate da applicare a suggerimenti e segni: (inizio, righe vecchie, righe nuove).
    changes: Vec<(usize, usize, usize)>,
}

fn is_word(c: char) -> bool { c.is_alphanumeric() || c == '_' || c == '.' }

impl Buffer {
    pub fn new(lines: Vec<String>) -> Buffer {
        Buffer { lines: if lines.is_empty() { vec![String::new()] } else { lines }, ..Default::default() }
    }
    pub fn sel(&self) -> (Pos, Pos) { (self.anchor.min(self.caret), self.anchor.max(self.caret)) }
    pub fn text(&self, eol: &str) -> String { self.lines.join(eol) }

    pub fn selected(&self) -> String {
        let (a, b) = self.sel();
        if a.line == b.line {
            return self.lines[a.line][a.col..b.col].to_owned();
        }
        let mut out = self.lines[a.line][a.col..].to_owned();
        for l in &self.lines[a.line + 1..b.line] {
            out.push('\n');
            out.push_str(l);
        }
        out.push('\n');
        out.push_str(&self.lines[b.line][..b.col]);
        out
    }

    /// Sostituisce il testo fra `a` e `b` (a ≤ b); il cursore va alla fine del testo inserito.
    pub fn replace(&mut self, a: Pos, b: Pos, text: &str, typing: bool) {
        let text = text.replace("\r\n", "\n").replace('\r', "\n");
        let mut new: Vec<String> = text.split('\n').map(str::to_owned).collect();
        let last = new.len() - 1;
        let col = new[last].len() + if last == 0 { a.col } else { 0 };
        new[0].insert_str(0, &self.lines[a.line][..a.col]);
        new[last].push_str(&self.lines[b.line][b.col..]);
        let old = self.lines[a.line..=b.line].to_vec();
        let end = pos(a.line + last, col);
        self.apply(Edit { start: a.line, old, new, before: (self.anchor, self.caret), after: (end, end), typing });
    }

    /// Sostituisce le righe `start..end` (comandi NC, sostituisci tutto): una sola modifica da annullare.
    pub fn replace_lines(&mut self, start: usize, end: usize, new: Vec<String>) {
        let old = self.lines[start..end].to_vec();
        let before = (self.anchor, self.caret);
        self.apply(Edit { start, old, new, before, after: before, typing: false });
        // Il cursore resta dov'era, riportato dentro il testo nuovo.
        let clamp = |b: &Buffer, p: Pos| {
            let line = p.line.min(b.lines.len() - 1);
            let l = &b.lines[line];
            let mut col = p.col.min(l.len());
            while !l.is_char_boundary(col) {
                col -= 1;
            }
            pos(line, col)
        };
        (self.anchor, self.caret) = (clamp(self, self.anchor), clamp(self, self.caret));
        self.undo.last_mut().unwrap().after = (self.anchor, self.caret);
    }

    fn apply(&mut self, e: Edit) {
        let merge = self.merge && e.typing && e.old.len() == 1 && e.new.len() == 1
            && self.undo.last().is_some_and(|l| l.typing && l.start == e.start && l.new.len() == 1);
        self.lines.splice(e.start..e.start + e.old.len(), e.new.iter().cloned());
        self.changes.push((e.start, e.old.len(), e.new.len()));
        (self.anchor, self.caret) = e.after;
        self.redo.clear();
        self.merge = e.typing;
        if merge {
            let l = self.undo.last_mut().unwrap();
            l.new = e.new;
            l.after = e.after;
        } else {
            self.undo.push(e);
        }
    }

    pub fn undo(&mut self) -> bool {
        let Some(e) = self.undo.pop() else { return false };
        self.lines.splice(e.start..e.start + e.new.len(), e.old.iter().cloned());
        self.changes.push((e.start, e.new.len(), e.old.len()));
        (self.anchor, self.caret) = e.before;
        self.merge = false;
        self.redo.push(e);
        true
    }
    pub fn redo(&mut self) -> bool {
        let Some(e) = self.redo.pop() else { return false };
        self.lines.splice(e.start..e.start + e.old.len(), e.new.iter().cloned());
        self.changes.push((e.start, e.old.len(), e.new.len()));
        (self.anchor, self.caret) = e.after;
        self.merge = false;
        self.undo.push(e);
        true
    }

    pub fn move_to(&mut self, p: Pos, extend: bool) {
        self.caret = p;
        if !extend {
            self.anchor = p;
        }
        self.merge = false;
    }
    fn end(&self, line: usize) -> Pos { pos(line, self.lines[line].len()) }
    fn prev(&self, p: Pos) -> Pos {
        if p.col > 0 {
            let l = &self.lines[p.line];
            pos(p.line, l[..p.col].char_indices().next_back().map_or(0, |(i, _)| i))
        } else if p.line > 0 {
            self.end(p.line - 1)
        } else {
            p
        }
    }
    fn next(&self, p: Pos) -> Pos {
        let l = &self.lines[p.line];
        if p.col < l.len() {
            pos(p.line, p.col + l[p.col..].chars().next().map_or(1, char::len_utf8))
        } else if p.line + 1 < self.lines.len() {
            pos(p.line + 1, 0)
        } else {
            p
        }
    }
    /// ⌥← / ⌥→: salta gli spazi, poi la parola.
    fn word_left(&self, p: Pos) -> Pos {
        if p.col == 0 {
            return self.prev(p);
        }
        let l = &self.lines[p.line][..p.col];
        let mut it = l.char_indices().rev().skip_while(|(_, c)| !is_word(*c)).peekable();
        let mut col = it.peek().map_or(0, |(i, _)| *i);
        for (i, c) in it {
            if !is_word(c) {
                break;
            }
            col = i;
        }
        pos(p.line, col)
    }
    fn word_right(&self, p: Pos) -> Pos {
        let l = &self.lines[p.line];
        if p.col >= l.len() {
            return self.next(p);
        }
        let rest = &l[p.col..];
        let skip = rest.char_indices().find(|(_, c)| is_word(*c)).map_or(rest.len(), |(i, _)| i);
        let word = rest[skip..].char_indices().find(|(_, c)| !is_word(*c)).map_or(rest.len() - skip, |(i, _)| i);
        pos(p.line, p.col + skip + word)
    }
    /// La parola sotto `p` (doppio clic).
    fn word_at(&self, p: Pos) -> (Pos, Pos) {
        let l = &self.lines[p.line];
        let a = l[..p.col].char_indices().rev().take_while(|(_, c)| is_word(*c)).last().map_or(p.col, |(i, _)| i);
        let b = p.col + l[p.col..].char_indices().find(|(_, c)| !is_word(*c)).map_or(l.len() - p.col, |(i, _)| i);
        (pos(p.line, a), pos(p.line, b))
    }
    /// Colonna in caratteri (il font è a spaziatura fissa).
    fn chars(&self, p: Pos) -> usize { self.lines[p.line][..p.col].chars().count() }
    fn at_chars(&self, line: usize, n: usize) -> Pos {
        let l = &self.lines[line];
        pos(line, l.char_indices().nth(n).map_or(l.len(), |(i, _)| i))
    }
}

/// La barra «Trova» di Monaco (in alto a destra), con la riga «Sostituisci».
pub struct Find {
    query: String,
    replace: String,
    show_replace: bool,
    matches: Vec<(Pos, Pos)>,
    key: (String, u64),
    focus: bool,
}

pub struct Editor {
    pub buf: Buffer,
    eol: &'static str,
    lenses: Vec<(usize, String, usize)>,
    rows: Vec<Row>,
    /// Riga visibile di ogni riga del programma: per il clic e lo scorrimento.
    row_of_line: Vec<usize>,
    markers: HashMap<usize, Marker>,
    /// La riga più lunga (in byte: basta per la larghezza dello scorrimento orizzontale).
    max_len: usize,
    /// Riga in simulazione (indice da 0).
    pub sim: Option<usize>,
    /// Scorre fino a questa riga al prossimo disegno (centrandola se è fuori vista).
    reveal: Option<usize>,
    scroll_top: bool,
    scroll_caret: bool,
    /// Ultima modifica non ancora passata all'app, e ultimo spostamento del cursore da comunicare.
    pending: Option<f64>,
    moved: Option<f64>,
    /// Colonna (in caratteri) tenuta salendo e scendendo.
    goal: Option<usize>,
    rev: u64,
    find: Option<Find>,
    goto: Option<String>,
    /// Utensili del programma per il suggerimento su `T<n>`: numero, nome, dettaglio.
    tools: Vec<(f64, String, String)>,
}

/// Significato dei codici G/M al passaggio del mouse (`G_HELP` di editor/monaco.ts, senza le forme con lo zero davanti:
/// la chiave si cerca già senza).
const G_HELP: &[(&str, &str)] = &[
    ("G0", tk!("Rapido")), ("G1", tk!("Interpolazione lineare")), ("G2", tk!("Arco orario")), ("G3", tk!("Arco antiorario")), ("G4", tk!("Sosta")),
    ("G17", tk!("Piano XY")), ("G18", tk!("Piano ZX")), ("G19", tk!("Piano YZ")), ("G20", tk!("Pollici")), ("G21", tk!("Millimetri")),
    ("G28", tk!("Ritorno al punto di riferimento")), ("G40", tk!("Compensazione raggio disattiva")), ("G41", tk!("Compensazione raggio a sinistra")),
    ("G42", tk!("Compensazione raggio a destra")), ("G43", tk!("Compensazione lunghezza utensile")), ("G49", tk!("Annulla compensazione lunghezza")),
    ("G53", tk!("Coordinate macchina")), ("G54", tk!("Origine pezzo 1")), ("G55", tk!("Origine pezzo 2")), ("G56", tk!("Origine pezzo 3")),
    ("G57", tk!("Origine pezzo 4")), ("G58", tk!("Origine pezzo 5")), ("G59", tk!("Origine pezzo 6")), ("G54.1", tk!("Origine pezzo aggiuntiva (P1…P48)")),
    ("G68", tk!("Rotazione coordinate")), ("G69", tk!("Annulla rotazione")), ("G73", tk!("Foratura rompitruciolo")), ("G80", tk!("Annulla ciclo fisso")),
    ("G81", tk!("Foratura")), ("G82", tk!("Foratura con sosta")), ("G83", tk!("Foratura a tratti")), ("G84", tk!("Maschiatura")), ("G85", tk!("Alesatura")),
    ("G86", tk!("Alesatura con arresto mandrino")), ("G89", tk!("Alesatura con sosta")), ("G90", tk!("Quote assolute")), ("G91", tk!("Quote incrementali")),
    ("G94", tk!("Avanzamento al minuto")), ("G95", tk!("Avanzamento al giro")), ("G98", tk!("Ritorno al piano iniziale")), ("G99", tk!("Ritorno al piano R")),
    ("M0", tk!("Arresto programmato")), ("M1", tk!("Arresto opzionale")), ("M3", tk!("Mandrino orario")), ("M4", tk!("Mandrino antiorario")),
    ("M5", tk!("Arresto mandrino")), ("M6", tk!("Cambio utensile")), ("M7", tk!("Refrigerante nebulizzato")), ("M8", tk!("Refrigerante")),
    ("M9", tk!("Refrigerante spento")), ("M30", tk!("Fine programma e riavvolgimento")), ("M2", tk!("Fine programma")), ("M98", tk!("Chiamata sottoprogramma")),
    ("M99", tk!("Fine sottoprogramma")),
];

/// Il suggerimento sulla parola alla colonna `col` (in byte) di `line`, come `provideHover` di CodeEditor.ts: titolo in
/// grassetto, il resto della prima riga, le righe sotto e la nota in corsivo.
pub struct Hover { pub bold: String, pub tail: String, pub lines: Vec<String>, pub note: Option<String> }

pub fn hover_help(line: &str, col: usize, tools: &[(f64, String, String)]) -> Option<Hover> {
    // Le parole del linguaggio gcode di Monaco: `[A-Za-z]+[+-]?\d*\.?\d*|#\d+`.
    let b = line.as_bytes();
    let mut i = 0;
    let word = loop {
        if i >= b.len() { return None; }
        let start = i;
        if b[i].is_ascii_alphabetic() {
            while i < b.len() && b[i].is_ascii_alphabetic() { i += 1; }
            if i < b.len() && (b[i] == b'+' || b[i] == b'-') { i += 1; }
            while i < b.len() && b[i].is_ascii_digit() { i += 1; }
            if i < b.len() && b[i] == b'.' { i += 1; }
            while i < b.len() && b[i].is_ascii_digit() { i += 1; }
        } else if b[i] == b'#' && b.get(i + 1).is_some_and(u8::is_ascii_digit) {
            i += 1;
            while i < b.len() && b[i].is_ascii_digit() { i += 1; }
        } else {
            i += 1;
            continue;
        }
        if (start..i).contains(&col) { break line[start..i].to_ascii_uppercase(); }
    };
    if let Some(digits) = word.strip_prefix('T').filter(|d| !d.is_empty() && d.bytes().all(|c| c.is_ascii_digit())) {
        let n: f64 = digits.parse().ok()?;
        let (_, name, detail) = tools.iter().find(|t| t.0 == n)?;
        return Some(Hover { bold: format!("T{digits} · {}", tr(name)), tail: String::new(), lines: vec![detail.clone()], note: Some(tr("⌘ clic per aprire nella libreria utensili").replace('⌘', if crate::ui::mac_style() { "⌘" } else { "Ctrl" })) });
    }
    // `^([GM])0*(\d+(?:\.\d+)?)$`: la chiave senza gli zeri davanti.
    let (letter, num) = word.split_at(1);
    if letter != "G" && letter != "M" { return None; }
    let (int, frac) = num.split_once('.').map_or((num, None), |(a, b)| (a, Some(b)));
    let digits = |s: &str| !s.is_empty() && s.bytes().all(|c| c.is_ascii_digit());
    if !digits(int) || frac.is_some_and(|f| !digits(f)) { return None; }
    let int = &int[int.len() - int.trim_start_matches('0').len().max(1)..];
    let key = format!("{letter}{int}{}", frac.map_or(String::new(), |f| format!(".{f}")));
    let help = G_HELP.iter().find(|(k, _)| *k == key || *k == word)?.1;
    Some(Hover { bold: key, tail: format!(" · {}", tr(help)), lines: vec![], note: None })
}

impl Editor {
    pub fn new() -> Editor {
        Editor {
            buf: Buffer::new(vec![]), eol: "\n", lenses: vec![], rows: vec![], row_of_line: vec![], markers: HashMap::new(), max_len: 0, sim: None,
            reveal: None, scroll_top: false, scroll_caret: false, pending: None, moved: None, goal: None, rev: 0, find: None, goto: None,
            tools: vec![],
        }
    }

    /// Utensili del programma per i suggerimenti su `T<n>` (`toolInfo`).
    pub fn set_tools(&mut self, tools: Vec<(f64, String, String)>) { self.tools = tools; }

    /// Suggerimento sulla parola sotto il mouse fermo.
    fn hover(&self, response: &egui::Response, full: Rect, code_x: f32, cw: f32) {
        let Some(at) = response.hover_pos().filter(|at| at.x >= code_x) else { return };
        let k = ((at.y - full.top() - PAD_TOP) / LINE_H).floor().max(0.0) as usize;
        let Some(Row::Line(line)) = self.rows.get(k) else { return };
        let col = self.buf.at_chars(*line, ((at.x - code_x) / cw).floor() as usize).col;
        let Some(h) = hover_help(&self.buf.lines[*line], col, &self.tools) else { return };
        // Il riquadro di Monaco: testo di sistema a 13 px, titolo in grassetto, al più 500 px.
        response.clone().on_hover_ui_at_pointer(|ui| {
            ui.set_max_width(500.0);
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.label(egui::RichText::new(&h.bold).font(font(13.0, 600)));
                if !h.tail.is_empty() { ui.label(egui::RichText::new(&h.tail).font(font(13.0, 400))); }
            });
            for l in &h.lines { ui.label(egui::RichText::new(l).font(font(13.0, 400))); }
            if let Some(n) = &h.note { ui.label(egui::RichText::new(n).font(font(13.0, 400)).italics()); }
        });
    }

    /// Nuovo testo (`setText`): annulla vuoto, cursore e scorrimento all'inizio.
    pub fn load(&mut self, text: &str) {
        self.eol = if text.contains("\r\n") { "\r\n" } else { "\n" };
        // Righe divise come il lettore del programma (`\r?\n`) anche con fine riga misti: `eol` serve solo a riscrivere.
        self.buf = Buffer::new(text.replace("\r\n", "\n").split('\n').map(str::to_owned).collect());
        self.pending = None;
        self.moved = None;
        self.scroll_top = true;
        self.rev += 1;
        self.rebuild();
    }

    /// Suggerimenti sopra i cambi utensile (`setLenses`: riga, testo, utensile) e segni nel margine (`setMarkers`).
    pub fn set_decor(&mut self, lenses: Vec<(usize, String, usize)>, markers: HashMap<usize, Marker>) {
        self.lenses = lenses;
        self.markers = markers;
        self.rebuild();
    }

    fn rebuild(&mut self) {
        let n = self.buf.lines.len();
        self.rows.clear();
        self.row_of_line = vec![0; n];
        let mut k = 0;
        for i in 0..n {
            while k < self.lenses.len() && self.lenses[k].0 <= i {
                self.rows.push(Row::Lens(k));
                k += 1;
            }
            self.row_of_line[i] = self.rows.len();
            self.rows.push(Row::Line(i));
        }
        self.max_len = self.buf.lines.iter().map(String::len).max().unwrap_or(0);
    }

    /// Dopo una modifica: suggerimenti e segni seguono le righe spostate finché il programma non viene riletto.
    fn changed(&mut self, now: f64) {
        let changes = std::mem::take(&mut self.buf.changes);
        if changes.is_empty() {
            return;
        }
        let mut lines_moved = false;
        for (start, old, new) in changes {
            if old == new {
                let l = &self.buf.lines[start..start + new];
                self.max_len = self.max_len.max(l.iter().map(String::len).max().unwrap_or(0));
                continue;
            }
            lines_moved = true;
            let shift = |l: usize| if l >= start + old { l + new - old } else { l.min(start + new.max(1) - 1) };
            for lens in &mut self.lenses {
                lens.0 = shift(lens.0);
            }
            self.markers = std::mem::take(&mut self.markers).into_iter().map(|(l, m)| (shift(l), m)).collect();
        }
        if lines_moved {
            self.rebuild();
        }
        self.rev += 1;
        self.pending = Some(now);
        self.scroll_caret = true;
    }

    pub fn pending(&self) -> bool { self.pending.is_some() }
    /// Il testo modificato non ancora passato all'app (prima di salvare, confrontare, aprire).
    pub fn take_text(&mut self) -> Option<String> { self.pending.take().map(|_| self.buf.text(self.eol)) }
    /// Porta la riga in vista (`reveal`).
    pub fn reveal(&mut self, line: usize) { self.reveal = Some(line); }

    pub fn undo(&mut self, now: f64) {
        self.buf.undo();
        self.changed(now);
    }
    pub fn redo(&mut self, now: f64) {
        self.buf.redo();
        self.changed(now);
    }

    pub fn has_selection(&self) -> bool { let (a, b) = self.buf.sel(); a != b }
    pub fn lines(&self) -> &[String] { &self.buf.lines }
    /// La prima e l'ultima riga su cui vale un comando NC (vedi `transform`).
    pub fn rows(&self, at_cursor: bool) -> (usize, usize) {
        let (a, b) = self.buf.sel();
        if a != b { (a.line, if b.col == 0 && b.line > a.line { b.line - 1 } else { b.line }) } else if at_cursor { (a.line, a.line) } else { (0, self.buf.lines.len() - 1) }
    }

    /// Un comando NC sulle righe selezionate o sull'intero file (`transform`); restituisce le righe
    /// cambiate e se valeva per la selezione. Il testo va subito all'app. Con `at_cursor`, senza selezione vale la riga del
    /// cursore.
    pub fn transform(&mut self, at_cursor: bool, f: impl FnOnce(&[String]) -> Vec<String>) -> (usize, bool) {
        let selection = self.has_selection();
        let (start, end) = self.rows(at_cursor);
        let before = &self.buf.lines[start..=end];
        let after = f(before);
        let changed = before.iter().zip(&after).filter(|(x, y)| x != y).count() + before.len().abs_diff(after.len());
        if changed > 0 {
            self.buf.replace_lines(start, end + 1, after);
            self.changed(0.0);
        }
        (changed, selection)
    }

    /// ⌘F: la barra di ricerca, con la selezione (su una riga) come testo da cercare.
    pub fn open_find(&mut self) {
        let (a, b) = self.buf.sel();
        let seed = (a != b && a.line == b.line).then(|| self.buf.selected());
        let f = self.find.get_or_insert_with(|| Find { query: String::new(), replace: String::new(), show_replace: false, matches: vec![], key: (String::new(), u64::MAX), focus: true });
        if let Some(s) = seed {
            f.query = s;
        }
        f.focus = true;
        self.goto = None;
    }
    pub fn set_query(&mut self, q: &str) {
        if let Some(f) = &mut self.find {
            f.query = q.into();
            f.show_replace = true;
        }
    }
    /// ⌃G: vai alla riga.
    pub fn open_goto(&mut self) {
        self.goto = Some(String::new());
        self.find = None;
    }

    /// Disegna l'editor e gestisce mouse e tastiera (`active`: nessuna finestra sopra).
    pub fn show(&mut self, ui: &mut Ui, cx: &Cx, rect: Rect, active: bool) -> Vec<EditorEvent> {
        let pal = cx.pal;
        let now = ui.input(|i| i.time);
        let mut events = vec![];
        let id = editor_id();
        let focused = active && ui.memory(|m| m.has_focus(id));
        let cw = ui.fonts_mut(|f| f.glyph_width(&mono(FONT, 400), 'M'));
        let page = ((rect.height() / LINE_H) as usize).saturating_sub(1).max(1);
        if focused {
            ui.memory_mut(|m| m.set_focus_lock_filter(id, egui::EventFilter { tab: true, horizontal_arrows: true, vertical_arrows: true, escape: true }));
            self.keyboard(ui, page, now);
        }
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect));
        let mut area = egui::ScrollArea::both().id_salt("code").auto_shrink([false, false]);
        if std::mem::take(&mut self.scroll_top) {
            area = area.scroll_offset(vec2(0.0, 0.0));
        }
        if let Some(line) = self.reveal.take() {
            let row = self.row_of_line.get(line).copied().unwrap_or(0) as f32;
            let top = PAD_TOP + row * LINE_H;
            let offset = child.ctx().data(|d| d.get_temp::<f32>(child.scope_id().with("code-offset"))).unwrap_or(0.0);
            // Come `revealLineInCenterIfOutsideViewport` di Monaco.
            if top < offset || top + LINE_H > offset + rect.height() {
                area = area.vertical_scroll_offset((top - rect.height() / 2.0 + LINE_H / 2.0).max(0.0));
            }
        }
        let [r, g, b, _] = pal.accent.to_array();
        let sel_color = Color32::from_rgba_unmultiplied(r, g, b, match (pal.dark, focused) { (false, true) => 0x36, (true, true) => 0x3a, (false, false) => 0x20, (true, false) => 0x22 });
        self.update_matches();
        let out = area.show_viewport(&mut child, |ui, view| {
            let total = PAD_TOP + self.rows.len() as f32 * LINE_H + 12.0;
            let width = rect.width().max(CODE_X + self.max_len as f32 * cw + 40.0);
            let (full, _) = ui.allocate_exact_size(vec2(width, total), egui::Sense::hover());
            let response = ui.interact(full, id, egui::Sense::click_and_drag());
            let code_x = full.left() + CODE_X;
            let first = ((view.top() - PAD_TOP) / LINE_H).floor().max(0.0) as usize;
            let last = (((view.bottom() - PAD_TOP) / LINE_H).ceil() as usize + 1).min(self.rows.len());
            self.mouse(ui, &response, full, rect, code_x, cw, now, &mut events);
            if !ui.input(|i| i.pointer.any_down()) { self.hover(&response, full, code_x, cw); }
            if std::mem::take(&mut self.scroll_caret) {
                let c = self.buf.caret;
                let row = self.row_of_line.get(c.line).copied().unwrap_or(0) as f32;
                let x = code_x + self.buf.chars(c) as f32 * cw;
                let y = full.top() + PAD_TOP + row * LINE_H;
                ui.scroll_to_rect(Rect::from_min_max(pos2(x - CODE_X - 2.0 * cw, y), pos2(x + 2.0 * cw, y + LINE_H)), None);
            }
            let p = ui.painter().clone();
            // Il codice scorre in orizzontale sotto il margine, che resta fermo.
            let code = p.with_clip_rect(Rect::from_x_y_ranges(rect.left() + CODE_X - 4.0..=rect.right(), p.clip_rect().y_range()));
            let (sa, sb) = self.buf.sel();
            let matches = self.find.as_ref().map_or(&[][..], |f| &f.matches[..]);
            for (k, row) in self.rows.iter().enumerate().take(last).skip(first) {
                let top = full.top() + PAD_TOP + k as f32 * LINE_H;
                let r = Rect::from_min_size(pos2(rect.left(), top), vec2(rect.width(), LINE_H));
                let y = r.center().y;
                match row {
                    Row::Lens(j) => {
                        let text = &self.lenses[*j].1;
                        let tr = Rect::from_min_size(pos2(code_x, top), vec2(crate::ui::text_width(&p, text, font(11.25, 400)), LINE_H));
                        let hot = active && ui.rect_contains_pointer(tr) && tr.left() >= rect.left() + CODE_X - 4.0;
                        if hot {
                            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
                        }
                        code.text(pos2(code_x, y + 1.0), Align2::LEFT_CENTER, text, font(11.25, 400), if hot { pal.accent } else { pal.lens });
                    }
                    Row::Line(i) => {
                        let i = *i;
                        let caret_line = i == self.buf.caret.line;
                        let band = Rect::from_x_y_ranges(r.left() + CODE_X - 4.0..=r.right(), r.y_range());
                        let sim = self.sim == Some(i);
                        if sim {
                            p.rect_filled(band, 0.0, pal.accent_soft);
                            p.rect_filled(Rect::from_x_y_ranges(r.left() + CODE_X - 4.0..=r.left() + CODE_X - 1.0, r.y_range()), 2.0, pal.accent);
                        } else if caret_line {
                            p.rect_filled(band, 0.0, pal.line_highlight);
                        }
                        let (num_color, num_font) = if sim {
                            (pal.accent_strong, mono(FONT, 600))
                        } else if caret_line {
                            (pal.line_num_active, mono(FONT, 400))
                        } else {
                            (pal.line_num, mono(FONT, 400))
                        };
                        p.text(pos2(r.left() + NUM_RIGHT, y), Align2::RIGHT_CENTER, (i + 1).to_string(), num_font, num_color);
                        let c = pos2(r.left() + GLYPH_W / 2.0, y);
                        match self.markers.get(&i) {
                            Some(Marker::Tool(t)) => {
                                p.rect_filled(Rect::from_center_size(c, vec2(8.0, 8.0)), 3.0, crate::theme::tool_color(*t));
                            }
                            Some(Marker::Travel) => {
                                let d = 4.0 * std::f32::consts::SQRT_2;
                                let pts = vec![pos2(c.x, c.y - d), pos2(c.x + d, c.y), pos2(c.x, c.y + d), pos2(c.x - d, c.y)];
                                p.add(egui::Shape::convex_polygon(pts, pal.orange, Stroke::NONE));
                            }
                            Some(Marker::Collision) => {
                                p.circle_filled(c, 6.0, pal.red.gamma_multiply(0.25));
                                p.circle_filled(c, 4.0, pal.red);
                            }
                            None => {}
                        }
                        let x_of = |col: usize| code_x + self.buf.lines[i][..col].chars().count() as f32 * cw;
                        // Risultati della ricerca (`findMatchHighlight`), quello selezionato più marcato.
                        let from = matches.partition_point(|m| m.0.line < i);
                        for m in matches[from..].iter().take_while(|m| m.0.line == i) {
                            let current = (m.0, m.1) == (sa, sb);
                            let color = if current { if pal.dark { hex_a(0x515c6a, 0xff) } else { hex_a(0xa8ac94, 0xff) } } else { hex_a(0xea5c00, 0x55) };
                            code.rect_filled(Rect::from_x_y_ranges(x_of(m.0.col)..=x_of(m.1.col), r.y_range()), 2.0, color);
                        }
                        if sa != sb && i >= sa.line && i <= sb.line {
                            let x0 = if i == sa.line { x_of(sa.col) } else { code_x };
                            let x1 = if i == sb.line { x_of(sb.col) } else { x_of(self.buf.lines[i].len()) + cw * 0.5 };
                            code.rect_filled(Rect::from_x_y_ranges(x0..=x1, r.y_range()), 0.0, sel_color);
                        }
                        let galley = p.ctx().fonts_mut(|f| f.layout_job(highlight(&self.buf.lines[i], pal)));
                        code.galley(pos2(code_x, y - galley.size().y / 2.0), galley, pal.text);
                        if focused && caret_line {
                            let x = x_of(self.buf.caret.col);
                            code.rect_filled(Rect::from_x_y_ranges(x..=x + 2.0, r.y_range()), 0.0, pal.accent);
                            ui.ctx().output_mut(|o| {
                                o.ime = Some(egui::output::IMEOutput { purpose: Default::default(), should_interrupt_composition: false, rect, cursor_rect: Rect::from_x_y_ranges(x..=x + 2.0, r.y_range()) });
                            });
                        }
                    }
                }
            }
        });
        child.ctx().data_mut(|d| d.insert_temp(child.scope_id().with("code-offset"), out.state.clamped_offset().y));
        if active {
            self.find_bar(ui, cx, rect, now);
            self.goto_bar(ui, cx, rect);
        }
        // `onChange` e `onCursorLine` dopo la pausa.
        if let Some(t) = self.pending {
            if now - t >= CHANGE_DELAY {
                events.extend(self.take_text().map(EditorEvent::Text));
            } else {
                ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(CHANGE_DELAY - (now - t)));
            }
        }
        if let Some(t) = self.moved {
            if now - t >= CURSOR_DELAY {
                self.moved = None;
                events.push(EditorEvent::Cursor(self.buf.caret.line));
            } else {
                ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(CURSOR_DELAY - (now - t)));
            }
        }
        events
    }

    /// Mouse sul codice: clic e trascinamento selezionano, doppio clic la parola, il margine porta la simulazione alla riga.
    #[allow(clippy::too_many_arguments)]
    fn mouse(&mut self, ui: &Ui, response: &egui::Response, full: Rect, rect: Rect, code_x: f32, cw: f32, now: f64, events: &mut Vec<EditorEvent>) {
        let Some(at) = response.interact_pointer_pos() else { return };
        let k = ((at.y - full.top() - PAD_TOP) / LINE_H).floor().max(0.0) as usize;
        let line_below = |k: usize| self.rows.iter().skip(k).find_map(|r| if let Row::Line(i) = r { Some(*i) } else { None });
        let (pressed, mods) = ui.input(|i| (i.pointer.primary_pressed(), i.modifiers));
        let gutter = at.x < rect.left() + CODE_X - 4.0;
        if pressed {
            response.request_focus();
            if let Some(Row::Lens(j)) = self.rows.get(k) {
                if !gutter && at.x <= code_x + crate::ui::text_width(ui.painter(), &self.lenses[*j].1, font(11.25, 400)) {
                    events.push(EditorEvent::Tool(self.lenses[*j].2));
                    return;
                }
            }
            let Some(line) = line_below(k) else { return };
            if gutter {
                if at.x < rect.left() + GLYPH_W && let Some(Marker::Tool(t)) = self.markers.get(&line) {
                    events.push(EditorEvent::Tool(*t));
                } else {
                    self.buf.move_to(pos(line, 0), false);
                    events.push(EditorEvent::Seek(line));
                }
                return;
            }
            let p = self.buf.at_chars(line, ((at.x - code_x) / cw).round().max(0.0) as usize);
            if mods.command {
                // ⌘ clic su `T<n>`: l'utensile nella libreria.
                let l = &self.buf.lines[line];
                if let Some((r, _)) = tokens(l).into_iter().find(|(r, k)| *k == Kind::T && r.start <= p.col && p.col <= r.end) {
                    let num = l[r].trim_start_matches(['T', 't']).trim().parse::<f64>().ok();
                    if let Some(n) = num {
                        events.push(EditorEvent::ToolNum(n));
                        return;
                    }
                }
            }
            self.buf.move_to(p, mods.shift);
            self.goal = None;
            self.moved = Some(now);
        } else if response.dragged() && !gutter {
            if let Some(line) = line_below(k).or(Some(self.buf.lines.len() - 1)) {
                let line = if at.y < full.top() + PAD_TOP { 0 } else { line };
                let p = self.buf.at_chars(line, ((at.x - code_x) / cw).round().max(0.0) as usize);
                self.buf.move_to(p, true);
                self.moved = Some(now);
                self.scroll_caret = true;
            }
        }
        if response.double_clicked() && !gutter {
            let (a, b) = self.buf.word_at(self.buf.caret);
            self.buf.move_to(a, false);
            self.buf.move_to(b, true);
        }
    }

    /// Tastiera con l'editor attivo (le scorciatoie di Monaco su macOS).
    fn keyboard(&mut self, ui: &Ui, page: usize, now: f64) {
        let events = ui.input(|i| i.events.clone());
        let before = (self.buf.anchor, self.buf.caret);
        for e in events {
            match e {
                Event::Text(t) | Event::Ime(egui::ImeEvent::Commit(t)) if !t.is_empty() => self.insert(&t, true),
                Event::Paste(t) => self.insert(&t, false),
                Event::Copy | Event::Cut => {
                    let (a, b) = self.buf.sel();
                    // Senza selezione copia la riga intera (`emptySelectionClipboard`).
                    let (a, b, text) = if a == b {
                        let l = a.line;
                        let b = if l + 1 < self.buf.lines.len() { pos(l + 1, 0) } else { self.buf.end(l) };
                        (pos(l, 0), b, format!("{}\n", self.buf.lines[l]))
                    } else {
                        (a, b, self.buf.selected())
                    };
                    ui.ctx().copy_text(text);
                    if matches!(e, Event::Cut) {
                        self.buf.replace(a, b, "", false);
                    }
                }
                Event::Key { key, pressed: true, modifiers: m, .. } => self.key(key, m, page),
                _ => {}
            }
        }
        if (self.buf.anchor, self.buf.caret) != before {
            self.moved = Some(now);
            self.scroll_caret = true;
        }
        self.changed(now);
    }

    fn insert(&mut self, text: &str, typing: bool) {
        let (a, b) = self.buf.sel();
        self.buf.replace(a, b, text, typing);
        self.goal = None;
    }

    fn key(&mut self, key: Key, m: Modifiers, page: usize) {
        let b = &mut self.buf;
        let (sa, sb) = b.sel();
        let collapsed = sa == sb;
        let c = b.caret;
        let vertical = |b: &Buffer, goal: &mut Option<usize>, line: usize| {
            let g = *goal.get_or_insert_with(|| b.chars(b.caret));
            b.at_chars(line, g)
        };
        let target = match key {
            Key::ArrowLeft if m.command => Some(pos(c.line, 0)),
            Key::ArrowRight if m.command => Some(b.end(c.line)),
            Key::ArrowUp if m.command => Some(pos(0, 0)),
            Key::ArrowDown if m.command => Some(b.end(b.lines.len() - 1)),
            Key::ArrowLeft if m.alt => Some(b.word_left(c)),
            Key::ArrowRight if m.alt => Some(b.word_right(c)),
            Key::ArrowLeft => Some(if collapsed || m.shift { b.prev(c) } else { sa }),
            Key::ArrowRight => Some(if collapsed || m.shift { b.next(c) } else { sb }),
            Key::ArrowUp => Some(if c.line == 0 { pos(0, 0) } else { vertical(b, &mut self.goal, c.line - 1) }),
            Key::ArrowDown => Some(if c.line + 1 == b.lines.len() { b.end(c.line) } else { vertical(b, &mut self.goal, c.line + 1) }),
            Key::PageUp => Some(vertical(b, &mut self.goal, c.line.saturating_sub(page))),
            Key::PageDown => Some(vertical(b, &mut self.goal, (c.line + page).min(b.lines.len() - 1))),
            Key::Home => Some(pos(c.line, 0)),
            Key::End => Some(b.end(c.line)),
            _ => None,
        };
        if let Some(t) = target {
            if !matches!(key, Key::ArrowUp | Key::ArrowDown | Key::PageUp | Key::PageDown) || m.command {
                self.goal = None;
            }
            b.move_to(t, m.shift);
            return;
        }
        match key {
            Key::A if m.command => {
                b.anchor = pos(0, 0);
                b.caret = b.end(b.lines.len() - 1);
            }
            Key::Z if m.command && m.shift => { b.redo(); }
            Key::Z if m.command => { b.undo(); }
            Key::Backspace | Key::Delete if !collapsed => b.replace(sa, sb, "", true),
            Key::Backspace => {
                let from = if m.command { pos(c.line, 0) } else if m.alt { b.word_left(c) } else { b.prev(c) };
                if from != c {
                    b.replace(from, c, "", true);
                }
            }
            Key::Delete => {
                let to = if m.alt { b.word_right(c) } else { b.next(c) };
                if to != c {
                    b.replace(c, to, "", true);
                }
            }
            Key::Enter if !m.command => {
                // Il nuovo blocco tiene il rientro della riga (autoIndent).
                let indent: String = b.lines[c.line].chars().take_while(|ch| *ch == ' ' || *ch == '\t').collect();
                b.replace(sa, sb, &format!("\n{indent}"), false);
            }
            Key::Tab if !m.command && !m.shift => {
                let n = 4 - b.chars(sa) % 4;
                b.replace(sa, sb, &" ".repeat(n), true);
            }
            Key::Escape => {
                if self.find.take().is_none() {
                    b.anchor = b.caret;
                }
            }
            _ => return,
        }
        self.goal = None;
    }

    /// Risultati della ricerca (senza distinguere maiuscole, come Monaco), ricalcolati quando cambiano testo o ricerca.
    fn update_matches(&mut self) {
        let Some(f) = &mut self.find else { return };
        if f.key.0 == f.query && f.key.1 == self.rev {
            return;
        }
        f.key = (f.query.clone(), self.rev);
        f.matches.clear();
        // shortcut: solo le maiuscole ASCII si confondono (gli offset restano gli stessi); per accenti e simili serve il case folding Unicode.
        let q = f.query.to_ascii_lowercase();
        if q.is_empty() {
            return;
        }
        'lines: for (i, line) in self.buf.lines.iter().enumerate() {
            let l = line.to_ascii_lowercase();
            let mut from = 0;
            while let Some(k) = l[from..].find(&q) {
                f.matches.push((pos(i, from + k), pos(i, from + k + q.len())));
                if f.matches.len() >= MAX_MATCHES {
                    break 'lines;
                }
                from += k + q.len().max(1);
            }
        }
    }

    /// Seleziona il risultato dopo (o prima) del cursore, ricominciando dall'altro capo.
    fn find_step(&mut self, forward: bool) {
        let Some(f) = &self.find else { return };
        let (a, b) = self.buf.sel();
        let m = if forward {
            f.matches.iter().find(|m| m.0 >= b && (m.0, m.1) != (a, b)).or(f.matches.first())
        } else {
            f.matches.iter().rev().find(|m| m.1 <= a && (m.0, m.1) != (a, b)).or(f.matches.last())
        };
        if let Some(&(s, e)) = m {
            self.buf.move_to(s, false);
            self.buf.move_to(e, true);
            self.reveal = Some(s.line);
            self.scroll_caret = true;
        }
    }

    fn find_bar(&mut self, ui: &mut Ui, cx: &Cx, rect: Rect, now: f64) {
        let Some(f) = &mut self.find else { return };
        let pal = cx.pal;
        let w = (rect.width() - 28.0).min(460.0);
        let h = if f.show_replace { 62.0 } else { 34.0 };
        let bar = Rect::from_min_size(pos2(rect.right() - 14.0 - w, rect.top()), vec2(w, h));
        let p = ui.painter().clone();
        let widget_bg = if pal.dark { hex_a(0x2c2c2f, 0xff) } else { hex_a(0xf5f5f7, 0xff) };
        p.add(egui::epaint::Shadow { offset: [0, 2], blur: 8, spread: 0, color: pal.shadow }.as_shape(bar, 4.0));
        p.rect_filled(bar, egui::CornerRadius { nw: 0, ne: 0, sw: 4, se: 4 }, widget_bg);
        p.rect_stroke(bar, egui::CornerRadius { nw: 0, ne: 0, sw: 4, se: 4 }, Stroke::new(1.0, pal.sep_strong), egui::StrokeKind::Inside);
        // Blocca i clic sotto la barra.
        ui.interact(bar, Id::unique("tm-code-find-bar"), egui::Sense::click());
        // ▸ / ▾ sostituisci
        let t = Rect::from_min_size(pos2(bar.left() + 3.0, bar.top() + 5.0), vec2(16.0, h - 10.0));
        let toggle = ui.interact(t, Id::unique("tm-code-find-toggle"), egui::Sense::click());
        if toggle.hovered() {
            p.rect_filled(t, 3.0, pal.fill);
        }
        let c = t.center();
        let pts = if f.show_replace { vec![pos2(c.x - 4.0, c.y - 2.0), pos2(c.x + 4.0, c.y - 2.0), pos2(c.x, c.y + 3.0)] } else { vec![pos2(c.x - 2.0, c.y - 4.0), pos2(c.x + 3.0, c.y), pos2(c.x - 2.0, c.y + 4.0)] };
        p.add(egui::Shape::convex_polygon(pts, pal.text2, Stroke::NONE));
        if toggle.clicked() {
            f.show_replace = !f.show_replace;
        }
        let left = bar.left() + 24.0;
        let count_w = (crate::ui::text_width(&p, tr("Nessun risultato"), font(12.0, 400)) + 10.0).max(78.0);
        let input_w = bar.right() - 6.0 - 3.0 * 26.0 - count_w - left;
        let fr = Rect::from_min_size(pos2(left, bar.top() + 5.0), vec2(input_w, 24.0));
        let resp = forms::text_input(ui, cx, fr, find_id(), &mut f.query, tr("Cerca"), true);
        if std::mem::take(&mut f.focus) {
            resp.request_focus();
        }
        let n = f.matches.len();
        let (a, b) = self.buf.sel();
        let current = f.matches.iter().position(|m| (m.0, m.1) == (a, b));
        let more = if n >= MAX_MATCHES { "+" } else { "" };
        let count = match (n, current) {
            (0, _) if !f.query.is_empty() => tr("Nessun risultato").to_owned(),
            (0, _) => String::new(),
            (_, Some(k)) => trf!("{} di {}", k + 1, format!("{n}{more}")),
            (_, None) => trf!("{} di {}", "?", format!("{n}{more}")),
        };
        p.text(pos2(fr.right() + 6.0, fr.center().y), Align2::LEFT_CENTER, count, font(12.0, 400), if n == 0 && !f.query.is_empty() { pal.red } else { pal.text2 });
        let mut x = bar.right() - 6.0 - 3.0 * 26.0;
        let mut step = None;
        for (k, icon) in ["chevron-up", "chevron-down", "x"].into_iter().enumerate() {
            let r = crate::ui::icon_btn(ui, cx, Rect::from_min_size(pos2(x, fr.top()), vec2(24.0, 24.0)), &format!("find-{k}"), icon, false, k == 2 || n > 0);
            if r.clicked() {
                match k {
                    0 => step = Some(false),
                    1 => step = Some(true),
                    _ => {
                        self.find = None;
                        ui.memory_mut(|m| m.request_focus(editor_id()));
                        return;
                    }
                }
            }
            x += 26.0;
        }
        let (enter, shift, esc) = ui.input(|i| (i.key_pressed(Key::Enter), i.modifiers.shift, i.key_pressed(Key::Escape)));
        if resp.lost_focus() && enter {
            step = Some(!shift);
            resp.request_focus();
        }
        let mut replace = None;
        let mut replace_focus = false;
        if f.show_replace {
            let (one, all) = (tr("Sostituisci"), tr("Tutto##sostituisci"));
            let (w1, w2) = (forms::button_width(ui, one, false).max(72.0), forms::button_width(ui, all, false).max(72.0));
            let rr = Rect::from_min_size(pos2(left, fr.bottom() + 4.0), vec2((bar.right() - 6.0 - 12.0 - w1 - w2 - left).clamp(20.0, input_w.max(20.0)), 24.0));
            let r2 = forms::text_input(ui, cx, rr, replace_id(), &mut f.replace, one, true);
            replace_focus = r2.has_focus() || r2.lost_focus();
            if forms::button(ui, cx, Rect::from_min_size(pos2(rr.right() + 6.0, rr.top()), vec2(w1, 24.0)), Id::unique("find-rep1"), None, one, Btn::Plain, n > 0).clicked()
                || (r2.lost_focus() && enter)
            {
                replace = Some(false);
            }
            if forms::button(ui, cx, Rect::from_min_size(pos2(rr.right() + 12.0 + w1, rr.top()), vec2(w2, 24.0)), Id::unique("find-repall"), None, all, Btn::Plain, n > 0).clicked() {
                replace = Some(true);
            }
            if r2.lost_focus() && enter {
                r2.request_focus();
            }
        }
        if esc && (resp.lost_focus() || replace_focus) {
            self.find = None;
            ui.memory_mut(|m| m.request_focus(editor_id()));
            return;
        }
        match replace {
            Some(false) => {
                let f = self.find.as_ref().unwrap();
                let (a, b) = self.buf.sel();
                if f.matches.iter().any(|m| (m.0, m.1) == (a, b)) {
                    let with = f.replace.clone();
                    self.buf.replace(a, b, &with, false);
                    self.changed(now);
                    self.update_matches();
                }
                step = Some(true);
            }
            Some(true) => self.replace_all(now),
            None => {}
        }
        if let Some(forward) = step {
            self.find_step(forward);
        }
    }

    /// Sostituisci tutto: le righe con risultati cambiano in una sola modifica.
    fn replace_all(&mut self, now: f64) {
        let Some(f) = &self.find else { return };
        let (Some(first), Some(last)) = (f.matches.first(), f.matches.last()) else { return };
        let (start, end) = (first.0.line, last.0.line + 1);
        let mut lines = self.buf.lines[start..end].to_vec();
        for m in f.matches.iter().rev() {
            lines[m.0.line - start].replace_range(m.0.col..m.1.col, &f.replace);
        }
        self.buf.replace_lines(start, end, lines);
        self.changed(now);
    }

    /// ⌃G (`editor.action.gotoLine`): un campo in alto; Invio porta il cursore alla riga.
    fn goto_bar(&mut self, ui: &mut Ui, cx: &Cx, rect: Rect) {
        let Some(text) = &mut self.goto else { return };
        let pal = cx.pal;
        let (n, c) = (self.buf.lines.len(), self.buf.caret);
        let idle = trf!("Riga corrente {}, carattere {}. Digita un numero di riga tra 1 e {}.", c.line + 1, self.buf.chars(c) + 1, n);
        let w = (rect.width() - 40.0).min(480.0_f32.max(crate::ui::text_width(ui.painter(), &idle, font(11.5, 400)) + 20.0));
        let bar = Rect::from_min_size(pos2(rect.center().x - w / 2.0, rect.top() + 6.0), vec2(w, 58.0));
        let p = ui.painter().clone();
        let widget_bg = if pal.dark { hex_a(0x2c2c2f, 0xff) } else { hex_a(0xf5f5f7, 0xff) };
        p.add(egui::epaint::Shadow { offset: [0, 4], blur: 16, spread: 0, color: pal.shadow }.as_shape(bar, 6.0));
        p.rect_filled(bar, 6.0, widget_bg);
        p.rect_stroke(bar, 6.0, Stroke::new(1.0, pal.sep_strong), egui::StrokeKind::Inside);
        ui.interact(bar, Id::unique("tm-code-goto-bar"), egui::Sense::click());
        let fr = Rect::from_min_size(bar.min + vec2(8.0, 7.0), vec2(w - 16.0, 24.0));
        let resp = forms::text_input(ui, cx, fr, goto_id(), text, &trf!("Numero di riga (1–{})", n), true);
        if !resp.has_focus() && !resp.lost_focus() && !ui.memory(|m| m.focused().is_some_and(|f| f != editor_id())) {
            resp.request_focus();
        }
        let target = text.trim().parse::<usize>().ok().map(|l| l.clamp(1, n));
        let hint = match target {
            Some(l) => trf!("Vai alla riga {}.", l),
            None => idle,
        };
        p.text(pos2(fr.left() + 2.0, fr.bottom() + 12.0), Align2::LEFT_CENTER, hint, font(11.5, 400), pal.text2);
        let (enter, esc) = ui.input(|i| (i.key_pressed(Key::Enter), i.key_pressed(Key::Escape)));
        if resp.lost_focus() && (enter || esc) {
            if enter && let Some(l) = target {
                self.buf.move_to(pos(l - 1, 0), false);
                self.reveal = Some(l - 1);
                self.moved = Some(0.0);
            }
            self.goto = None;
            ui.memory_mut(|m| m.request_focus(editor_id()));
        }
    }
}

fn hex_a(rgb: u32, a: u8) -> Color32 { Color32::from_rgba_unmultiplied((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8, a) }

/// La riga colorata: i token di [`tokens`] nei colori e negli stili di `tm-light`/`tm-dark`.
pub(crate) fn highlight(line: &str, pal: &Pal) -> LayoutJob {
    let mut job = LayoutJob::default();
    for (range, kind) in tokens(line) {
        let tk = &pal.tk;
        let (color, bold, italics) = match kind {
            Kind::Plain => (pal.text, false, false),
            Kind::Comment => (tk.comment, false, true),
            Kind::N => (tk.n, false, false),
            Kind::O | Kind::G => (tk.g, true, false),
            Kind::M => (tk.m, true, false),
            Kind::T => (tk.t, true, false),
            Kind::F => (tk.f, false, false),
            Kind::Axis => (tk.axis, true, false),
            Kind::Num => (tk.num, false, false),
            Kind::Arc => (tk.ij, true, false),
            Kind::ArcNum => (tk.ij, false, false),
            Kind::P => (tk.p, false, false),
            Kind::Macro => (tk.sym, false, false),
        };
        let format = TextFormat { font_id: mono(FONT, if bold { 700 } else { 400 }), color, italics, ..Default::default() };
        job.append(&line[range], 0.0, format);
    }
    job
}

/// Il blocco corrente nell'ispettore (`.block-code`): stessa colorazione, a capo nella larghezza data.
pub fn highlight_wrapped(line: &str, pal: &Pal, width: f32) -> LayoutJob {
    let mut job = highlight(line, pal);
    job.wrap.max_width = width;
    job
}

/// La fine di un numero (`\s*[+-]?(\d+\.?\d*|\.\d+)`) che comincia in `i`.
fn number_end(b: &[u8], mut i: usize) -> Option<usize> {
    while i < b.len() && (b[i] == b' ' || b[i] == b'\t') {
        i += 1;
    }
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') {
        i += 1;
    }
    let start = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    if i > start {
        if i < b.len() && b[i] == b'.' {
            i += 1;
            while i < b.len() && b[i].is_ascii_digit() {
                i += 1;
            }
        }
        return Some(i);
    }
    if i < b.len() && b[i] == b'.' && i + 1 < b.len() && b[i + 1].is_ascii_digit() {
        i += 1;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
        return Some(i);
    }
    None
}

const MACRO_WORDS: [&str; 17] = ["WHILE", "IF", "GOTO", "END", "DO", "EQ", "NE", "GT", "LT", "GE", "LE", "AND", "OR", "SIN", "COS", "TAN", "SQRT"];

/// I token di una riga, con le stesse regole, nello stesso ordine, del tokenizer Monarch di
/// `registerGcode` (senza distinzione fra maiuscole e minuscole).
pub fn tokens(line: &str) -> Vec<(std::ops::Range<usize>, Kind)> {
    let b = line.as_bytes();
    let up: Vec<u8> = b.iter().map(u8::to_ascii_uppercase).collect();
    let mut out: Vec<(std::ops::Range<usize>, Kind)> = Vec::new();
    let push = |r: std::ops::Range<usize>, k: Kind, out: &mut Vec<(std::ops::Range<usize>, Kind)>| {
        if let Some(last) = out.last_mut().filter(|(lr, lk)| *lk == k && k == Kind::Plain && lr.end == r.start) {
            last.0.end = r.end;
        } else {
            out.push((r, k));
        }
    };
    let mut i = 0;
    while i < b.len() {
        let c = up[i];
        // Le regole con ^ valgono solo a inizio riga: N, O e : con il loro numero.
        if i == 0 {
            let mut j = 0;
            while j < b.len() && (b[j] == b' ' || b[j] == b'\t') {
                j += 1;
            }
            let k0 = j;
            let mut k = j;
            if k < b.len() && b[k] == b'/' {
                k += 1;
                while k < b.len() && (b[k] == b' ' || b[k] == b'\t') {
                    k += 1;
                }
            }
            if k < b.len() && up[k] == b'N' && k + 1 < b.len() && b[k + 1].is_ascii_digit() {
                let mut e = k + 1;
                while e < b.len() && b[e].is_ascii_digit() {
                    e += 1;
                }
                push(0..e, Kind::N, &mut out);
                i = e;
                continue;
            }
            if k0 < b.len() && (up[k0] == b'O' || up[k0] == b':') && k0 + 1 < b.len() && b[k0 + 1].is_ascii_digit() {
                let mut e = k0 + 1;
                while e < b.len() && b[e].is_ascii_digit() {
                    e += 1;
                }
                push(0..e, Kind::O, &mut out);
                i = e;
                continue;
            }
        }
        if c == b'(' {
            let e = line[i..].find(')').map_or(b.len(), |k| i + k + 1);
            push(i..e, Kind::Comment, &mut out);
            i = e;
            continue;
        }
        if c == b';' {
            push(i..b.len(), Kind::Comment, &mut out);
            break;
        }
        if c == b'%' {
            push(i..i + 1, Kind::O, &mut out);
            i += 1;
            continue;
        }
        let word = |k: Kind| -> Option<(usize, Kind)> { number_end(b, i + 1).map(|e| (e, k)) };
        let simple = match c {
            b'G' => word(Kind::G),
            b'M' => word(Kind::M),
            b'T' => word(Kind::T),
            b'F' | b'S' => word(Kind::F),
            _ => None,
        };
        if let Some((e, k)) = simple {
            push(i..e, k, &mut out);
            i = e;
            continue;
        }
        if b"XYZABCUVW".contains(&c) {
            if let Some(e) = number_end(b, i + 1) {
                push(i..i + 1, Kind::Axis, &mut out);
                push(i + 1..e, Kind::Num, &mut out);
                i = e;
                continue;
            }
        }
        if b"IJKR".contains(&c) {
            if let Some(e) = number_end(b, i + 1) {
                push(i..i + 1, Kind::Arc, &mut out);
                push(i + 1..e, Kind::ArcNum, &mut out);
                i = e;
                continue;
            }
        }
        if b"PQHDLE".contains(&c) {
            if let Some(e) = number_end(b, i + 1) {
                push(i..e, Kind::P, &mut out);
                i = e;
                continue;
            }
        }
        if c == b'#' && i + 1 < b.len() && b[i + 1].is_ascii_digit() {
            let mut e = i + 1;
            while e < b.len() && b[e].is_ascii_digit() {
                e += 1;
            }
            push(i..e, Kind::Macro, &mut out);
            i = e;
            continue;
        }
        if c == b'[' || c == b']' || c == b'=' {
            push(i..i + 1, Kind::Macro, &mut out);
            i += 1;
            continue;
        }
        let is_word = |x: u8| x.is_ascii_alphanumeric() || x == b'_';
        if (i == 0 || !is_word(b[i - 1])) && c.is_ascii_alphabetic() {
            if let Some(w) = MACRO_WORDS.iter().chain(["ABS"].iter()).find(|w| up[i..].starts_with(w.as_bytes()) && up.get(i + w.len()).is_none_or(|&x| !is_word(x))) {
                push(i..i + w.len(), Kind::Macro, &mut out);
                i += w.len();
                continue;
            }
        }
        let e = i + line[i..].chars().next().map_or(1, char::len_utf8);
        push(i..e, Kind::Plain, &mut out);
        i = e;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Le parole come in Monaco: codici con zeri davanti, decimali, numero dell'utensile, nient'altro.
    #[test]
    fn hover_words() {
        let tools = vec![(3.0, "Fresa sferica".to_string(), "Fresa sferica · Ø6 mm".to_string())];
        let h = |line: &str, col| hover_help(line, col, &tools).map(|h| format!("{}{}|{}", h.bold, h.tail, h.lines.join("/")));
        assert_eq!(h("G01 X10", 1).as_deref(), Some("G1 · Interpolazione lineare|"));
        assert_eq!(h("G54.1 P2", 3).as_deref(), Some("G54.1 · Origine pezzo aggiuntiva (P1…P48)|"));
        assert_eq!(h("N10 T03 M06", 5).as_deref(), Some("T03 · Fresa sferica|Fresa sferica · Ø6 mm"));
        assert_eq!(h("N10 T03 M06", 9).as_deref(), Some("M6 · Cambio utensile|"));
        assert_eq!(h("G01 X10", 3), None);
        assert_eq!(h("G01 X10", 5), None);
        assert_eq!(h("T9", 1), None);
    }

    fn kinds(line: &str) -> Vec<(&str, Kind)> {
        tokens(line).into_iter().map(|(r, k)| (&line[r], k)).collect()
    }

    #[test]
    fn a_block_is_coloured_like_monaco() {
        use Kind::*;
        assert_eq!(
            kinds("N10 G1 X-76 Y-40 F1500 (TAGLIO)"),
            vec![("N10", N), (" ", Plain), ("G1", G), (" ", Plain), ("X", Axis), ("-76", Num), (" ", Plain), ("Y", Axis), ("-40", Num), (" ", Plain), ("F1500", F), (" ", Plain), ("(TAGLIO)", Comment)]
        );
        assert_eq!(kinds("O1001"), vec![("O1001", O)]);
        assert_eq!(kinds("G43 H1 M8"), vec![("G43", G), (" ", Plain), ("H1", P), (" ", Plain), ("M8", M)]);
        assert_eq!(kinds("g2 i5. j-.5"), vec![("g2", G), (" ", Plain), ("i", Arc), ("5.", ArcNum), (" ", Plain), ("j", Arc), ("-.5", ArcNum)]);
        assert_eq!(kinds("#1=2"), vec![("#1", Macro), ("=", Macro), ("2", Plain)]);
    }

    #[test]
    fn mixed_line_endings_split_like_the_parser() {
        let mut e = Editor::new();
        e.load("G0 X1\r\nG1 X2\nG1 X3\r\n");
        assert_eq!(e.buf.lines, ["G0 X1", "G1 X2", "G1 X3", ""]);
        assert!(e.take_text().is_none(), "aprire non modifica");
    }

    #[test]
    fn edits_undo_back_to_the_original() {
        let original: Vec<String> = ["G0 X0", "(è°)", "M30"].map(String::from).to_vec();
        let mut b = Buffer::new(original.clone());
        b.move_to(pos(1, "(è".len()), false);
        for c in ["a", "b"] {
            let p = b.caret;
            b.replace(p, p, c, true);
        }
        assert_eq!(b.lines[1], "(èab°)");
        let p = b.caret;
        b.replace(b.prev(p), p, "", true);
        b.move_to(pos(0, 2), false);
        b.move_to(pos(2, 1), true);
        let (s, e) = b.sel();
        b.replace(s, e, "1\nG1 X5\nN", false);
        assert_eq!(b.lines, ["G01", "G1 X5", "N30"]);
        b.replace_lines(0, 3, vec!["N10 G01".into()]);
        while b.undo() {}
        assert_eq!(b.lines, original);
        while b.redo() {}
        assert_eq!(b.lines, ["N10 G01"]);
    }

    /// Clic, digitazione, ⌘Z e «sostituisci tutto» passando da egui come nell'app.
    #[test]
    fn typing_and_undo_through_egui() {
        let ctx = egui::Context::default();
        crate::ui::install_fonts(&ctx, false);
        let (pal, icons) = (crate::theme::light(), crate::ui::Icons::new());
        let cx = Cx { pal: &pal, icons: &icons };
        let mut ed = Editor::new();
        ed.load("G0 X0\r\nM30");
        let body = Rect::from_min_size(pos2(0.0, 40.0), vec2(800.0, 500.0));
        let frame = |ed: &mut Editor, events: Vec<Event>, t: f64| {
            let input = egui::RawInput { events, time: Some(t), screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(800.0, 600.0))), ..Default::default() };
            let mut out = vec![];
            ctx.run_ui(input, |ui| out = ed.show(ui, &cx, body, true)).textures_delta.clear();
            out
        };
        let key = |key, command| Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers: Modifiers { command, mac_cmd: command, ..Default::default() } };
        // Clic a destra del primo blocco: cursore a fine riga.
        let at = pos2(700.0, body.top() + PAD_TOP + 10.0);
        frame(&mut ed, vec![Event::PointerMoved(at)], 0.0);
        frame(&mut ed, vec![Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: true, modifiers: Modifiers::NONE }], 0.1);
        frame(&mut ed, vec![Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed: false, modifiers: Modifiers::NONE }], 0.15);
        assert_eq!(ed.buf.caret, pos(0, 5));
        frame(&mut ed, vec![Event::Text("1".into()), key(Key::Enter, false), Event::Text("M5".into())], 0.2);
        assert_eq!(ed.buf.lines, ["G0 X01", "M5", "M30"]);
        let out = frame(&mut ed, vec![], 1.0);
        assert!(out.iter().any(|e| matches!(e, EditorEvent::Text(t) if t == "G0 X01\r\nM5\r\nM30")));
        frame(&mut ed, vec![key(Key::Z, true), key(Key::Z, true)], 1.1);
        assert_eq!(ed.buf.lines, ["G0 X01", "M30"]);
        frame(&mut ed, vec![key(Key::Z, true), key(Key::Z, true)], 1.2);
        assert_eq!(ed.buf.lines, ["G0 X0", "M30"]);
        ed.open_find();
        ed.find.as_mut().unwrap().query = "x0".into();
        ed.find.as_mut().unwrap().replace = "X9".into();
        frame(&mut ed, vec![], 1.3);
        assert_eq!(ed.find.as_ref().unwrap().matches.len(), 1);
        ed.replace_all(1.3);
        assert_eq!(ed.buf.lines, ["G0 X9", "M30"]);
    }
}
