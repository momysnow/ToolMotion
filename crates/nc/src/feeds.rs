//! Avanzamenti (F) e giri (S) in percentuale. F e S restano validi fino ai successivi: una maschiatura o una filettatura può
//! usare quelli scritti molte righe prima, quindi si legge sempre tutto il programma e si proteggono le parole, non le righe.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::ops::Range;

use crate::i18n::tr;
use crate::js;
use crate::nc::dialect::{IsoFlavor, Language};
use crate::nc_commands::{Context, is_special, mask, named_program};
use crate::tk;

pub const THREAD: &str = tk!("filettature, maschiature, G76 e G88");
pub const OUTSIDE: &str = tk!("usati da un programma fuori dal file");
pub const COMPUTED: &str = tk!("valori calcolati");
pub const MACRO: &str = tk!("argomenti di macro");
pub const PROBE: &str = tk!("tastature");
pub const LIMIT: &str = tk!("limiti di giri");
pub const LIVE: &str = tk!("giri scritti in P");
pub const DWELL: &str = tk!("righe di sosta G4");
pub const SMALL: &str = tk!("valori troppo piccoli per questa percentuale");

/// Il programma con F e S cambiate, quante sono, e quelle lasciate com'erano: riga (da 0) e perché.
#[derive(Clone, Debug, PartialEq)]
pub struct Scaled { pub lines: Vec<String>, pub feeds: usize, pub speeds: usize, pub kept: Vec<(usize, &'static str)> }

/// Una lettera (o una parola come GOTO) con il suo numero; `span` è il numero nella riga, `None` se non è un numero scritto.
struct Token { name: String, span: Option<Range<usize>>, value: f64 }
struct Word { line: usize, speed: bool, span: Option<Range<usize>>, kept: Option<&'static str> }

/// Le parole di codice della riga: fuori commenti, espressioni fra quadre, nomi fra virgolette o fra < e >.
fn tokens(line: &str) -> Vec<Token> {
    let code = re!(r#""[^"]*"|<[^<>]*>"#).replace_all(&mask(line, false), |m: &regex::Captures| " ".repeat(m[0].len())).into_owned();
    let mut depth = 0;
    let code: String = code.chars().flat_map(|c| {
        if c == ']' && depth > 0 { depth -= 1; }
        let inside = depth > 0;
        if c == '[' { depth += 1; }
        std::iter::repeat_n(if inside { ' ' } else { c }, if inside { c.len_utf8() } else { 1 })
    }).collect();
    re!(r"(?i-u)(GOTO|[A-Z_]+)(?:\s*=)?\s*([-+]?(?:\d+\.?\d*|\.\d+))?").captures_iter(&code).map(|m| {
        // S1=500, F2*3: il numero non è il valore.
        let number = m.get(2).filter(|n| !code[n.end()..].trim_start().starts_with(['=', '#', '[', '*', '+', '-']));
        Token { name: m[1].to_uppercase(), span: number.map(|n| n.range()), value: number.map_or(f64::NAN, |n| js::parse_float(n.as_str())) }
    }).collect()
}

/// `raw` alla percentuale `pct`. Senza punto decimale resta un intero: per alcuni controlli il punto cambia il valore.
fn percent(raw: &str, pct: f64) -> String {
    let (sign, digits) = raw.split_at(raw.len() - raw.trim_start_matches(['-', '+']).len());
    let v = js::parse_float(digits) * pct / 100.0;
    let Some(dot) = digits.find('.') else { return format!("{sign}{}", js::fmt(v.round())) };
    let written = digits.len() - dot - 1;
    let places = written.max(match v { v if v < 0.1 => 4, v if v < 10.0 => 3, v if v < 100.0 => 1, _ => 0 });
    let scale = 10f64.powi(places as i32);
    let mut out = format!("{:.places$}", (v * scale).round() / scale);
    if places == 0 { out.push('.'); }
    while out.ends_with('0') && out.len() - out.find('.').unwrap() - 1 > written { out.pop(); }
    format!("{sign}{out}")
}

/// Da dove può venire la F o la S attiva: una parola, quelle scritte da un pezzo di programma chiamato, quella di chi chiama
/// questo pezzo, o una qualsiasi (chiamata calcolata). `Mode`: gli stati che viaggiano con loro lungo i salti.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
enum Source { Word(usize), Part(usize), Caller(usize), Any, Mode(u8) }
const CYCLE: Source = Source::Mode(0);
const G63: Source = Source::Mode(1);
const CW: Source = Source::Mode(2);
const CCW: Source = Source::Mode(3);
const REVERSED: Source = Source::Mode(4);
type Active = [BTreeSet<Source>; 3];
/// Aggiunge `from` a `to`; vero se c'era qualcosa di nuovo.
fn join(to: &mut Active, from: &Active) -> bool {
    let size = |a: &Active| a.iter().map(BTreeSet::len).sum::<usize>();
    let before = size(to);
    for k in 0..3 { to[k].extend(&from[k]); }
    size(to) > before
}
/// Una chiamata: da quale pezzo, a quali (il primo è l'ingresso; nessuno se non si sa) e con quali F e S attive.
struct Call { from: usize, to: Vec<usize>, active: Active }

/// F al `feed` per cento e S allo `speed` per cento nelle righe `rows` di tutto il programma `lines`. Le F e S attive si
/// seguono come fa il controllo: salti, cicli WHILE, sottoprogrammi del file. Nel dubbio una parola resta com'è, e lo si dice.
/// shortcut: un filetto fatto in G1 si riconosce solo se il mandrino si inverte; per una filiera a scatto servirebbe l'utensile.
/// Una macro che esce con M99 P saltando il G67, o da dentro cicli ripetuti, può lasciare una F o S che qui non si vede.
pub fn scale_feeds(lines: &[String], rows: Range<usize>, feed: f64, speed: f64, c: &Context) -> Result<Scaled, String> {
    if c.language != Language::Iso { return Err(tr("comando solo per programmi ISO").into()); }
    let code: Vec<Vec<Token>> = lines.iter().map(|l| tokens(l)).collect();
    let has = |t: &[Token], name: &str, n: f64| t.iter().any(|t| t.name == name && t.value == n);
    let word = |t: &[Token], name: &str| t.iter().any(|t| t.name == name);
    let g = |t: &[Token], list: &[i64]| t.iter().any(|t| t.name == "G" && t.value.is_finite() && list.contains(&(t.value.floor() as i64)));
    let spins = |t: &[Token]| [3.0, 4.0, 13.0, 14.0].iter().any(|n| has(t, "M", *n));
    let milling = code.iter().any(|t| has(t, "M", 6.0));
    if c.flavor == IsoFlavor::Okuma && code.iter().any(|t| ["CALL", "MODIN", "GOTO", "IF"].iter().any(|n| word(t, n))) { return Err(tr("salti e sottoprogrammi Okuma non si seguono").into()); }
    // I codici di filettatura e maschiatura dei torni Okuma sono altri (G71, G77, G78…).
    if c.flavor == IsoFlavor::Okuma && (c.lathe || !milling) { return Err(tr("comando non disponibile per i torni Okuma").into()); }
    let (lathe, haas) = (c.lathe && !milling, c.flavor == IsoFlavor::Haas);
    let pct = [feed, speed];
    let maybe: Vec<bool> = lines.iter().zip(&code).map(|(l, t)| mask(l, false).contains('/') || word(t, "IF")).collect();

    // I pezzi: ogni programma O e quello che segue M30 o M99, dove si arriva solo con un salto o una chiamata.
    let (mut part, mut program) = (0, 0);
    let (mut parts, mut programs, mut heads) = (vec![], vec![], vec![]);
    let mut numbers: HashMap<u64, Vec<usize>> = HashMap::new();
    let mut labels: HashMap<u64, Vec<usize>> = HashMap::new();
    for (i, (l, t)) in lines.iter().zip(&code).enumerate() {
        let text = mask(l, false);
        let head = !text.trim().is_empty() && (is_special(text.trim()) || named_program(&text));
        if head { (part, program) = (part + 1, program + 1); }
        let number = re!(r"(?i)^\s*[O:]\s*(\d+)").captures(&text).map(|m| js::parse_float(&m[1]));
        if let Some(n) = number { numbers.entry(n.to_bits()).or_default().push(part); }
        if let Some(n) = t.first().filter(|t| t.name == "N" && t.span.is_some()) { labels.entry(n.value.to_bits()).or_default().push(i); }
        // «O0001 G90 S3000 M3» è una testata con del codice dopo.
        heads.push(head && !(number.is_some() && (word(t, "G") || word(t, "M"))));
        parts.push(part);
        programs.push(program);
        if !maybe[i] && [2.0, 30.0, 99.0].iter().any(|n| has(t, "M", *n)) { part += 1; }
    }

    // Le parole F e S, e quelle che da sole dicono già di restare.
    let mut words: Vec<Word> = Vec::new();
    let mut own: Vec<Vec<usize>> = Vec::with_capacity(lines.len());
    let mut macro_mode = false;
    for (i, t) in code.iter().enumerate() {
        let mut mine = vec![];
        if g(t, &[66]) { macro_mode = true; }
        if g(t, &[67]) || heads[i] { macro_mode = false; }
        let (macro_call, probe) = (macro_mode || g(t, &[65]), g(t, &[31, 37, 38]));
        for w in t.iter().filter(|_| !heads[i]) {
            let speed = match w.name.as_str() { "F" => false, "S" => true, _ => continue };
            // G4 e G10: una durata o un dato. La S accanto a un M3 invece è vera.
            if g(t, &[10]) || g(t, &[4]) && !speed { continue; }
            // G50 in fresatura annulla la scala.
            let limit = speed && (g(t, &[92]) || g(t, &[50]) && !(milling && !c.lathe && spins(t)) || has(t, "M", 19.0));
            let kept = if macro_call { Some(MACRO) } else if limit { Some(LIMIT) } else if g(t, &[4]) && !spins(t) { Some(DWELL) } else if w.span.is_none() { Some(COMPUTED) } else if probe { Some(PROBE) } else { None };
            if !macro_call && !limit { mine.push(words.len()); }
            words.push(Word { line: i, speed, span: w.span.clone(), kept });
        }
        if word(t, "P") && ([133.0, 134.0].iter().any(|n| has(t, "M", *n)) || haas && [143.0, 144.0].iter().any(|n| has(t, "M", *n))) {
            words.push(Word { line: i, speed: true, span: None, kept: Some(LIVE) });
        }
        own.push(mine);
    }

    // Dove si arriva saltando: le F e S attive alla partenza valgono anche all'arrivo. WHILE … DO n torna su da END n.
    let (mut open, mut loops): (Vec<(f64, usize)>, HashMap<usize, usize>) = (vec![], HashMap::new());
    for (i, t) in code.iter().enumerate() {
        for t in t {
            if t.name == "DO" { open.push((t.value, i)); }
            if t.name == "END" && let Some(at) = open.iter().rposition(|o| o.0 == t.value) { let d = open[at].1; open.truncate(at); loops.insert(i, d); loops.insert(d, i); }
        }
    }
    let mut into: HashMap<usize, Active> = HashMap::new();
    let mut anywhere: HashMap<usize, Active> = HashMap::new();
    let mut calls: BTreeMap<usize, Call> = BTreeMap::new();
    let mut hops: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut locks: BTreeSet<(u8, usize, Source)> = BTreeSet::new();
    // Un salto all'indietro cambia quello che c'era più su: si rilegge finché non cambia più niente.
    // shortcut: un file fatto di migliaia di salti intrecciati si rifiuta dopo qualche secondo, invece di fermare la finestra.
    let start = std::time::Instant::now();
    loop {
        let mut again = false;
        let mut active: Active = Default::default();
        let mut lead_e = false;
        let mut macro_on = false;
        // Mandrino invertito con lo stesso utensile: maschiatura con compensatore scritta in G1.
        let mut tool = f64::NAN;
        for (i, t) in code.iter().enumerate() {
            if i == 0 || parts[i] != parts[i - 1] {
                active = [0, 1, 2].map(|k| if k < 2 { BTreeSet::from([Source::Caller(parts[i])]) } else { BTreeSet::new() });
                (lead_e, tool) = (false, f64::NAN);
            }
            if i % 32 == 0 && start.elapsed().as_secs() >= 4 { return Err(tr("programma con troppi salti da seguire").into()); }
            if let Some(a) = into.get(&i) { join(&mut active, a); }
            if t.first().is_some_and(|t| t.name == "N") && let Some(a) = anywhere.get(&programs[i]) { join(&mut active, a); }
            if heads[i] { continue; }
            let axis = t.iter().any(|t| matches!(t.name.as_str(), "X" | "Y" | "Z" | "U" | "V" | "W" | "A" | "B" | "C"));
            for w in &own[i] {
                let a = &mut active[usize::from(words[*w].speed)];
                if !maybe[i] { a.clear(); }
                a.insert(Source::Word(*w));
            }

            // Nel dubbio è un filetto: G76 e G88 anche in fresatura, G74 se non è di certo la foratura a tratti del tornio, un G calcolato.
            let (moves, flat) = (g(t, &[0, 1, 2, 3]), word(t, "X") || word(t, "Z"));
            let thread = g(t, &[32, 33, 34, 35, 36, 76, 78, 84, 88, 174, 178, 184, 186, 195, 196, 274, 276, 278, 284, 292])
                || !moves && t.iter().any(|t| t.name == "G" && t.span.is_none()) || g(t, &[74]) && !lathe || g(t, &[77]) && milling
                || g(t, &[92]) && (word(t, "F") || lathe && axis) || g(t, &[21]) && !milling && flat && word(t, "F") && !moves
                || g(t, &[95]) && lathe && (haas || word(t, "R")) && word(t, "Z") && !moves;
            if thread { active[2].insert(CYCLE); }
            else if moves || t.iter().any(|t| t.name == "G" && (70.0..90.0).contains(&t.value)) || lathe && g(t, &[90, 94]) { active[2].remove(&CYCLE); }
            let threading = active[2].contains(&CYCLE);
            // E è il passo al posto di F, anche nelle passate che seguono.
            lead_e = threading && (word(t, "E") || lead_e && !word(t, "F"));
            if g(t, &[63]) { active[2].insert(G63); }
            if g(t, &[61, 62, 64]) { active[2].remove(&G63); }
            // T0300 e T0303 sono lo stesso utensile.
            let new = t.iter().find(|t| t.name == "T").map(|t| if !milling && t.value >= 100.0 { (t.value / 100.0).floor() } else { t.value });
            if has(t, "M", 6.0) || !milling && new.is_some_and(|n| n != tool) { for m in [CW, CCW, REVERSED] { active[2].remove(&m); } }
            if let Some(n) = new { tool = n; }
            let way = if has(t, "M", 3.0) || has(t, "M", 13.0) { Some((CW, CCW)) } else if has(t, "M", 4.0) || has(t, "M", 14.0) { Some((CCW, CW)) } else { None };
            let turned = way.is_some_and(|w| active[2].remove(&w.1));
            if let Some(w) = way { active[2].insert(w.0); }
            if turned { active[2].insert(REVERSED); }
            let (reversed, tapping_mode) = (active[2].contains(&REVERSED), active[2].contains(&G63));

            let taps = turned || axis && (threading || (tapping_mode || reversed) && !g(t, &[0]));
            for (k, a) in active.iter().enumerate().take(2) {
                if taps && !(k == 0 && lead_e) { locks.extend(a.iter().map(|s| (0, k, *s))); }
                if k == 0 && g(t, &[31, 37, 38]) { locks.extend(a.iter().map(|s| (2, k, *s))); }
            }

            // Le chiamate: chi è chiamato usa le F e S di adesso e può lasciarne altre.
            let m = |n: f64| has(t, "M", n);
            if m(97.0) || m(98.0) || m(198.0) || g(t, &[65, 66]) {
                let p = t.iter().find(|t| t.name == "P").map_or(f64::NAN, |t| t.value);
                let find = |n: f64| numbers.get(&n.to_bits()).filter(|p| p.len() == 1).map(|p| p[0]);
                let to: Vec<usize> = if m(97.0) { labels.get(&p.to_bits()).into_iter().flatten().filter(|l| programs[**l] == programs[i]).map(|l| parts[*l]).collect() }
                    // P52000: cinque volte O2000. Con O2000 valgono tutti i suoi pezzi.
                    else if m(198.0) { vec![] } else { find(p).or_else(|| if haas || word(t, "L") { None } else { find(p % 10_000.0) }).map_or(vec![], |first| {
                        let program = programs[parts.partition_point(|x| *x < first)];
                        (first..=parts[programs.partition_point(|x| *x <= program) - 1]).collect()
                    }) };
                let probing = g(t, &[65]) && (9800.0..9900.0).contains(&p);
                if !(to.is_empty() && probing) {
                    if to.is_empty() { for (k, a) in active.iter().enumerate().take(2) { locks.extend(a.iter().map(|s| (1, k, *s))); } }
                    let before = active.clone();
                    let after: Vec<Source> = if to.is_empty() && p.is_nan() { vec![Source::Any] } else { to.iter().map(|p| Source::Part(*p)).collect() };
                    for a in &mut active[..2] { a.extend(&after); }
                    // Il sottoprogramma parte con il verso del mandrino di chi chiama; un M97 può entrare in mezzo a un pezzo.
                    let way: BTreeSet<Source> = before[2].iter().copied().filter(|m| [CW, CCW].contains(m)).collect();
                    let entries: Vec<(usize, Active)> = if m(97.0) {
                        // Con L valgono anche le F e S lasciate dalla ripetizione prima.
                        let mut a: Active = [before[0].clone(), before[1].clone(), way];
                        for a in &mut a[..2] { a.extend(&after); }
                        labels.get(&p.to_bits()).into_iter().flatten().filter(|l| programs[**l] == programs[i]).map(|l| (*l, a.clone())).collect()
                    } else { to.first().map(|p| (parts.partition_point(|x| x < p), [BTreeSet::new(), BTreeSet::new(), way])).into_iter().collect() };
                    for (l, a) in entries { again |= join(into.entry(l).or_default(), &a) && l <= i; }
                    // Ciclo, G63 o mandrino invertito già attivi: le F e S del sottoprogramma sono di filetti. Passargli lo stato bloccherebbe anche chi lo chiama per forare.
                    if [CYCLE, G63, REVERSED].iter().any(|m| before[2].contains(m)) { for (k, a) in active.iter().enumerate().take(2) { locks.extend(a.iter().map(|s| (0, k, *s))); } }
                    // Con G66 attivo la macro riparte a ogni posizione del sottoprogramma, con le sue F e S.
                    if macro_on && !g(t, &[65, 66]) { for k in 0..2 { locks.extend(after.iter().map(|s| (0, k, *s))); } }
                    calls.insert(i, Call { from: parts[i], to, active: before });
                }
            }

            if g(t, &[66]) { macro_on = true; }
            if g(t, &[67]) { macro_on = false; }
            let jump = t.iter().find(|t| t.name == "GOTO").or_else(|| if m(99.0) { t.iter().find(|t| t.name == "P") } else { None });
            if let Some(n) = jump {
                let to: Vec<usize> = labels.get(&n.value.to_bits()).into_iter().flatten().copied().filter(|l| m(99.0) || programs[*l] == programs[i]).collect();
                if !m(99.0) { hops.extend(to.iter().map(|l| (parts[i], parts[*l]))); }
                for l in &to { again |= join(into.entry(*l).or_default(), &active) && *l <= i; }
                if to.is_empty() {
                    // Il P calcolato di M99 è una riga di chi chiama, che può essere qualunque programma.
                    for q in if m(99.0) { 0..=program } else { programs[i]..=programs[i] } { again |= join(anywhere.entry(q).or_default(), &active); }
                    if !m(99.0) { hops.extend((0..=part).filter(|q| programs.get(parts.partition_point(|x| x < q)) == Some(&programs[i])).map(|q| (parts[i], q))); }
                }
                if !maybe[i] { active = Default::default(); }
            }
            // Da END si torna a DO; da DO si può uscire subito dopo END.
            if let Some(other) = loops.get(&i) {
                if *other < i { again |= join(into.entry(*other).or_default(), &active); } else { join(into.entry(*other + 1).or_default(), &active); }
            }
        }
        if !again { break; }
    }

    // Ogni parola che può arrivare a un filetto resta com'è: anche quelle di chi chiama, a catena.
    let mut seen: HashSet<(usize, Source)> = HashSet::new();
    for (why, k, source) in locks {
        let why = [THREAD, OUTSIDE, PROBE][usize::from(why)];
        let mut todo = vec![source];
        while let Some(s) = todo.pop() {
            if !seen.insert((k, s)) { continue; }
            match s {
                Source::Word(w) => { words[w].kept.get_or_insert(why); }
                Source::Any => for w in words.iter_mut().filter(|w| usize::from(w.speed) == k) { w.kept.get_or_insert(why); },
                Source::Part(p) => {
                    for w in words.iter_mut().filter(|w| usize::from(w.speed) == k && parts[w.line] == p) { w.kept.get_or_insert(why); }
                    todo.extend(calls.values().filter(|c| c.from == p).flat_map(|c| &c.to).map(|p| Source::Part(*p)));
                    todo.extend(hops.range((p, 0)..=(p, usize::MAX)).map(|h| Source::Part(h.1)));
                }
                // Con una chiamata ripetuta valgono anche quelle che il pezzo ha lasciato la volta prima.
                Source::Caller(p) => for c in calls.values().filter(|c| c.to.first() == Some(&p)) { todo.extend(&c.active[k]); todo.push(Source::Part(p)); },
                Source::Mode(_) => {}
            }
        }
    }

    let mut out = Scaled { lines: lines.to_vec(), feeds: 0, speeds: 0, kept: vec![] };
    // Dall'ultima: le posizioni di quelle prima, sulla stessa riga, restano giuste.
    for w in words.iter().rev().filter(|w| rows.contains(&w.line) && pct[usize::from(w.speed)] != 100.0) {
        if let Some(why) = w.kept { out.kept.push((w.line, why)); continue; }
        let span = w.span.clone().unwrap();
        let old = lines[w.line][span.clone()].to_string();
        let new = percent(&old, pct[usize::from(w.speed)]);
        let (a, b) = (js::parse_float(&old), js::parse_float(&new));
        if a == 0.0 { continue; }
        let wanted = a * pct[usize::from(w.speed)] / 100.0;
        // Un intero piccolo arrotondato può cambiare molto più del voluto: F2 al 125% sarebbe F3.
        if a == b || (b - wanted).abs() > 0.05 * wanted.abs() { out.kept.push((w.line, SMALL)); continue; }
        out.lines[w.line].replace_range(span, &new);
        if w.speed { out.speeds += 1; } else { out.feeds += 1; }
    }
    out.kept.reverse();
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::{ARC, FEED, LatheOptions, ParseOptions, Program, parse_program};

    const MILL: Context = Context { language: Language::Iso, flavor: IsoFlavor::Fanuc, lathe: false };
    const LATHE: Context = Context { lathe: true, ..MILL };
    fn lines(t: &str) -> Vec<String> { t.lines().map(str::to_owned).collect() }
    fn run(t: &str, f: f64, s: f64, c: &Context) -> String { let l = lines(t); scale_feeds(&l, 0..l.len(), f, s, c).unwrap().lines.join("\n") }

    #[test]
    fn numbers_keep_their_form() {
        for (raw, pct, want) in [("200", 110.0, "220"), ("200.", 110.0, "220."), ("0.1", 105.0, "0.105"), (".2", 110.0, "0.22"), ("0.20", 90.0, "0.18"), ("100.0", 110.0, "110.0"),
            ("15", 90.0, "14"), ("0.05", 105.0, "0.0525"), ("1.5", 50.0, "0.75"), ("1", 110.0, "1"), ("-500", 90.0, "-450")] {
            assert_eq!(percent(raw, pct), want, "{raw}");
        }
    }

    #[test]
    fn threads_and_taps_keep_the_words_they_use() {
        // S e F scritte prima della maschiatura, fori ripetuti, e la F che ne resta attiva dopo.
        assert_eq!(run("S3000 M3\nG1 X1 F500\nS500 M3\nF625\nG84 Z-10 R2\nX20\nG80\nG1 X5\nS2000\nG1X9F300", 90.0, 110.0, &MILL),
            "S3300 M3\nG1 X1 F450\nS500 M3\nF625\nG84 Z-10 R2\nX20\nG80\nG1 X5\nS2200\nG1X9F270");
        assert_eq!(run("G97 S800 M3\nF1.5\nG32 Z-20\nG0 X50\nG1 X40 F.2 S900", 110.0, 110.0, &LATHE), "G97 S800 M3\nF1.5\nG32 Z-20\nG0 X50\nG1 X40 F0.22 S990");
        // Tornitura letta con una fresa nel setup; G74 è maschiatura in fresatura e foratura a tratti sul tornio.
        assert_eq!(run("S800\nG92 X29.4 Z-20. F1.5\nX29.\nG0 X50\nS900\nG76 P020060 Q100 R0.05\nG76 X28. Z-20. P900 Q200 F2.", 50.0, 50.0, &MILL), "S800\nG92 X29.4 Z-20. F1.5\nX29.\nG0 X50\nS900\nG76 P020060 Q100 R0.05\nG76 X28. Z-20. P900 Q200 F2.");
        assert_eq!(run("S800\nG74 Z-20. Q8000 F0.1", 50.0, 50.0, &LATHE), "S400\nG74 Z-20. Q8000 F0.05");
        assert_eq!(run("T1 M6\nS800\nG74 Z-20. R2 F800", 50.0, 50.0, &LATHE), "T1 M6\nS800\nG74 Z-20. R2 F800");
        // Con «/» o con un salto le S possibili sono due.
        for t in ["S500\n/S600\nG84 Z-9 F500", "IF[#1EQ1]GOTO 5\nS500\nGOTO 6\nN5 S600\nN6 G84 Z-9 F500"] { assert_eq!(run(t, 90.0, 90.0, &MILL), t); }
        // La S è di chi chiama, l'ha cambiata il sottoprogramma, o la usa un programma che non si vede.
        for t in ["S500 M3\nM97 P100\nM30\nN100 G84 Z-10 R2 F625\nG80\nM99", "O1\nS500\nM98 P2\nG84 Z-9 F500\nM30\nO2\nS600\nM99",
            "O1\nS500 F625\nM98 P9\nM30", "O1\nS500 F625\nM98 P52\nM30\nO52\nM198 P8\nM99", "O1\nS500 M3\nM98 P2\nM30\nO2\n/S600\nG84 Z-10. R2. F625\nG80\nM99"] {
            assert_eq!(run(t, 90.0, 90.0, &MILL), t);
        }
        // Più pezzi: cambia la fresa, non il maschio, anche se il ciclo sta nel sottoprogramma.
        assert_eq!(run("O1\nT1 M6\nS3000 M3\nG1 Z-5. F500\nT2 M6\nS500 M3\nM98 P2\nM30\nO2\nG84 X1. Z-15. R3. F625\nX2.\nG80\nM99", 90.0, 90.0, &MILL),
            "O1\nT1 M6\nS2700 M3\nG1 Z-5. F450\nT2 M6\nS500 M3\nM98 P2\nM30\nO2\nG84 X1. Z-15. R3. F625\nX2.\nG80\nM99");
        // Utensili gemelli, salto all'indietro e WHILE: conta la strada, non l'ordine delle righe. Un salto all'allarme non blocca niente.
        for t in ["IF[#1EQ1]GOTO10\nT5 M6\nS500 M3\nGOTO20\nN10 T15 M6\nS500 M3\nN20 G84 Z-10. F625", "S500 M3\nN5 G84 Z-9. F500\nG80\nS600\nIF[#1LT3]GOTO5\nM30",
            "S500 M3\nWHILE[#1LT3]DO1\nG84 Z-9. F500\nG80\nS600\nEND1\nM30"] { assert_eq!(run(t, 90.0, 90.0, &MILL), t); }
        assert_eq!(run("IF[#1EQ0]GOTO90\nS3000\nG1 X1 F500\nS500\nG84 Z-9. F625\nM30\nN90 #3000=1", 90.0, 90.0, &MILL), "IF[#1EQ0]GOTO90\nS2700\nG1 X1 F450\nS500\nG84 Z-9. F625\nM30\nN90 #3000=1");
        // Maschiatura in G1 con il mandrino che si inverte, e passo scritto con E.
        assert_eq!(run("T0404\nG97 S300 M3\nG0 Z5.\nG1 Z-15. F1.25\nM5\nM4\nG1 Z5. F1.25\nT0101\nG96 S180 M3\nG1 X20. F.2", 90.0, 110.0, &LATHE),
            "T0404\nG97 S300 M3\nG0 Z5.\nG1 Z-15. F1.25\nM5\nM4\nG1 Z5. F1.25\nT0101\nG96 S198 M3\nG1 X20. F0.18");
        assert_eq!(run("G1 X2. F.01\nG97 S800\nG92 X.98 Z-1. E.0714\nX.96", 110.0, 110.0, &LATHE), "G1 X2. F0.011\nG97 S800\nG92 X.98 Z-1. E.0714\nX.96");
        // Stati che passano da chiamate e salti: mandrino invertito, ciclo aperto, G63, G66, uscite diverse dallo stesso sottoprogramma.
        for (t, c) in [("O1\nT0404\nG97 S300 M3\nG0 X0. Z5.\nM98 P2\nG0 X100. Z100.\nM30\nO2\nG1 Z-15. F1.25\nM5\nM4\nG1 Z5. F1.25\nM99", &LATHE),
            ("O1\nT1 M6\nS500 M3\nM97 P100\nM97 P100\n/M30\nGOTO900\nN100 G84 X0. Z-10. R-2. F625.\nG80\nM99\nN900 M30", &MILL),
            ("T1 M6\n#1=1\nS400 M3 F500.\nM97 P100\nG84 Z-10. R2.\nG80\nM30\nN100 IF[#1EQ1]GOTO110\nS600\nM99\nN110 S700 F875.\nM99", &MILL),
            ("O1\nT1 M6\nS500 M3\nM98 P2 L3\nM30\nO2\nG84 X10. Z-10. R-2. F625.\nG80\nIF[#100LT3]GOTO20\nS3000\nM99\nN20 S4000\nM99", &MILL),
            ("O1\nT1 M6\nS500 M3 F625.\nG84 X1. Y1. Z-10. R2.\nM98 P3\nG80\nM30\nO3\nX10.\nS600 F750.\nX20.\nM99", &MILL),
            ("O1\nT1 M6\nS500 M3\nG63\nM98 P2\nG64\nM30\nO2\nG1 Z-10. F625.\nZ5.\nM99", &MILL),
            ("O1\nT1 M6\nG66 P9010\nM98 P3\nG67\nM30\nO3\nS500 F625.\nX20.\nM99\nO9010\nG84 X0. Z-10. R-2.\nG80\nM99", &MILL),
            ("O1\nT1 M6\nM98 P2\nM30\nN20 G84 X5. Z-10. R2.\nG80\nM30\nO2\nS500 M3 F625.\nM99 P#100", &MILL),
            ("T1 M6\nS500 M3\nM97 P100 L2\nM30\nG1 X1.\nN100 G84 X0. Z-10. R-2. F625.\nG80\nS700\nM99", &MILL),
            ("S500 M3\nN20 /S600 M3\nG84 Z-10. F625", &MILL), ("S500 M3\nIF[#1EQ1]GOTON100\nS600\nM30\nN100 G84 X1 Z-9 R2 F600", &MILL)] {
            let after = run(t, 90.0, 90.0, c);
            // S3000 e S600 del ramo senza maschio possono cambiare o restare: conta che nessuna che arriva al maschio cambi.
            for (a, b) in t.lines().zip(after.lines()) { assert!(a == b || a == "S600" && t.contains("GOTON"), "{a} -> {b}\n{t}"); }
        }
        // Le posizioni in comune fra punta e maschio non bloccano la punta.
        assert_eq!(run("O1\nT1 M6\nS3000 M3\nG81 Z-9. R2. F300\nM98 P3\nG80\nT2 M6\nS500 M3\nG84 Z-9. R2. F625\nM98 P3\nG80\nM30\nO3\nX10.\nX20.\nM99", 90.0, 90.0, &MILL),
            "O1\nT1 M6\nS2700 M3\nG81 Z-9. R2. F270\nM98 P3\nG80\nT2 M6\nS500 M3\nG84 Z-9. R2. F625\nM98 P3\nG80\nM30\nO3\nX10.\nX20.\nM99");
        // Righe con altro insieme: sosta e mandrino, testata con codice, scala annullata, origine calcolata.
        assert_eq!(run("O1 G90 S3000 M3\nT1 M6\nM3 S8000 G4 P2000\nG0 G50 S1000 M3\nG0 G[53+#1] X0\nG1 X1 F100", 90.0, 90.0, &MILL),
            "O1 G90 S2700 M3\nT1 M6\nM3 S7200 G4 P2000\nG0 G50 S900 M3\nG0 G[53+#1] X0\nG1 X1 F90");
    }

    #[test]
    fn only_real_feeds_and_speeds_change() {
        let t = "O100 (F100 S100)\n%\nG50 S2500\nG92 S3000\nG4 F2\nG65 P9010 F100 S50\nIF[#1 GT 2]GOTO 9\n#2=ABS[#3]\nM19 S90\nDPRNT[F100]\nM98 <S100>\nG31 Z-5 F50\n;F100";
        assert_eq!(run(t, 50.0, 50.0, &LATHE), t);
        let l = lines("G1 X1 F#1\nS[#2*2]\nF1\nG1X2F200S1000\nF0\nF100\nF2");
        let r = scale_feeds(&l, 0..5, 110.0, 110.0, &MILL).unwrap();
        assert_eq!((r.lines.join("\n").as_str(), r.feeds, r.speeds), ("G1 X1 F#1\nS[#2*2]\nF1\nG1X2F220S1100\nF0\nF100\nF2", 1, 1));
        assert_eq!(r.kept, [(0, COMPUTED), (1, COMPUTED), (2, SMALL)]);
        // Solo la riga della S di una maschiatura: il ciclo sta fuori dalla selezione, ma si vede lo stesso.
        let l = lines("S500 M3\nG84 Z-10 R2 F625");
        assert_eq!(scale_feeds(&l, 0..1, 90.0, 90.0, &MILL).unwrap(), Scaled { lines: l, feeds: 0, speeds: 0, kept: vec![(0, THREAD)] });
        assert_eq!(run("F１００\nſ500\nF100+5", 90.0, 90.0, &MILL), "F１００\nſ500\nF100+5");
        assert_eq!(scale_feeds(&lines("G4 P1. S3000"), 0..1, 90.0, 90.0, &MILL).unwrap().kept, [(0, DWELL)]);
        assert!(scale_feeds(&lines("T1 M6\nS500\nCALL O2"), 0..3, 90.0, 90.0, &Context { flavor: IsoFlavor::Okuma, ..MILL }).is_err());
        for c in [Context { language: Language::Siemens, ..MILL }, Context { flavor: IsoFlavor::Okuma, ..LATHE }] { assert!(scale_feeds(&lines("F100"), 0..1, 90.0, 90.0, &c).is_err()); }
    }

    /// Gli esempi dell'app, letti prima e dopo: stesso percorso, filetti uguali, e il resto alla percentuale chiesta.
    #[test]
    fn samples_move_the_same_with_new_feeds() {
        let mut threads = 0;
        for s in crate::samples::SAMPLES.iter() {
            let d = crate::nc::dialect::detect_language(&s.text, s.file, Default::default(), None);
            if d.language != Language::Iso { continue; }
            let lathe = s.text.contains("G96");
            let read = |t: &str| -> Program { parse_program(t, s.file, ParseOptions { lathe: lathe.then(|| LatheOptions { max_rpm: 4000.0, positions: 12.0 }), ..Default::default() }) };
            let l = lines(&s.text);
            let after = scale_feeds(&l, 0..l.len(), 90.0, 100.0, &Context { language: d.language, flavor: d.flavor, lathe }).unwrap_or_else(|e| panic!("{}: {e}", s.id));
            let (a, b) = (read(&s.text), read(&after.lines.join("\n")));
            assert!(a.moves.len() == b.moves.len() && after.feeds > 0, "{}", s.id);
            for (m, n) in a.moves.iter().zip(&b.moves) {
                assert_eq!((m.line, m.x1, m.y1, m.z1, m.modal.spindle), (n.line, n.x1, n.y1, n.z1, n.modal.spindle), "{}", s.id);
                let thread = [32.0, 76.0, 84.0, 92.0].contains(&m.code);
                threads += usize::from(thread);
                if thread { assert_eq!(m.feed, n.feed, "{} riga {}", s.id, m.line + 1); }
                else if [FEED, ARC].contains(&m.kind) { assert!((n.feed / m.feed - 0.9).abs() < 0.01, "{} riga {}: {} {}", s.id, m.line + 1, m.feed, n.feed); }
            }
        }
        assert!(threads > 0);
    }
}
