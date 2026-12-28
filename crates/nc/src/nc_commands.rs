//! Comandi classici da editor NC. Funzioni pure: ricevono e
//! restituiscono righe di testo. I commenti ( … ) e ; … non vengono mai modificati.

use std::collections::{HashMap, HashSet};

use regex::Regex;
use serde::Serialize;

use crate::i18n::tr;
use crate::js;
use crate::nc::dialect::{IsoFlavor, Language};
use crate::{tk, trf};

fn comment() -> &'static Regex { re!(r"\((?:[^()]|\([^()]*\))*\)?|;.*$") }
fn n_word() -> &'static Regex { re!(r"(?i)^(\s*(?:/\d?\s*)?)N\s*\d+(?:\.\d*)?\s*") }
/// Righe vuote e testate: %…, O1000, <NOME>, $NOME.MIN% (Okuma), N99999999 %NOME (DIN/ISO).
pub(crate) fn is_special(t: &str) -> bool { t.is_empty() || re!(r"(?i)^(?:%|N\s*\d+\s*%\S+\s+G7[01]\b|[O:]\d|O?\s*<|\$\S*%$)").is_match(t) }
/// Testata Okuma con un nome (OFORO): in Siemens una parola sola che comincia per O è un comando.
pub(crate) fn named_program(t: &str) -> bool { re!(r"(?i)^\s*O[A-Z]\w*\s*$").is_match(t) }
fn is_comment_only(t: &str) -> bool { comment().replace_all(t, "").trim().is_empty() && !t.is_empty() }

/// Applica `f` solo alle parti di codice, lasciando intatti i commenti e i nomi fra virgolette.
fn map_code(line: &str, f: impl Fn(&str) -> String) -> String {
    let (mut out, mut last) = (String::new(), 0);
    for m in re!(r#"\((?:[^()]|\([^()]*\))*\)?|;.*$|"[^"]*""#).find_iter(line) {
        out += &f(&line[last..m.start()]);
        out += m.as_str();
        last = m.end();
    }
    out + &f(&line[last..])
}

#[derive(Clone, Copy, Debug)]
pub struct RenumberOptions { pub start: f64, pub step: f64, pub digits: usize, pub skip_comments: bool, pub only_missing: bool }
impl Default for RenumberOptions {
    fn default() -> Self { RenumberOptions { start: 10.0, step: 10.0, digits: 0, skip_comments: true, only_missing: false } }
}

pub fn renumber(lines: &[String], o: RenumberOptions) -> Vec<String> {
    let mut n = o.start;
    // I numeri già scritti non si danno a un'altra riga: un richiamo troverebbe due blocchi.
    let used: HashSet<String> = if o.only_missing { lines.iter().filter_map(|l| re!(r"(?i)^\s*(?:/\d?\s*)?N\s*(\d+(?:\.\d*)?)").captures(l)).map(|m| js::fmt(js::parse_float(&m[1]))).collect() } else { HashSet::new() };
    lines.iter().map(|line| {
        let t = line.trim();
        if is_special(t) || (o.skip_comments && is_comment_only(t)) { return line.clone(); }
        let has = n_word().is_match(line);
        if o.only_missing && has { return line.clone(); }
        let lead = re!(r"^\s*(?:/\d?\s*)?").find(line).unwrap().as_str();
        let rest = if has { n_word().replace(line, "").into_owned() } else { line[lead.len()..].to_string() };
        while o.step > 0.0 && used.contains(&js::fmt(n)) { n += o.step; }
        let label = format!("N{:0>width$}", js::fmt(n), width = o.digits);
        n += o.step;
        if rest.is_empty() { format!("{lead}{label}") } else { format!("{lead}{label} {rest}") }
    }).collect()
}

pub fn remove_numbers(lines: &[String]) -> Vec<String> { lines.iter().map(|l| if is_special(l.trim()) { l.clone() } else { n_word().replace(l, "$1").into_owned() }).collect() }

/// Come l'app legge il programma: decide quali numeri richiamano un blocco N.
#[derive(Clone, Copy, Debug)]
pub struct Context { pub language: Language, pub flavor: IsoFlavor, pub lathe: bool }

/// Un richiamo a un blocco N: P e Q dei profili di tornitura, GOTO, M97 P, M99 P.
#[derive(Clone, Debug, PartialEq)]
pub struct Reference { pub line: usize, pub span: std::ops::Range<usize>, pub target: usize }

/// La riga con spazi al posto dei commenti: le posizioni restano quelle. Con `parens` le parentesi sono codice (Siemens e
/// Heidenhain), e un «;» fra virgolette non apre un commento.
pub(crate) fn mask(line: &str, parens: bool) -> String {
    let (mut out, mut depth, mut quoted) = (String::with_capacity(line.len()), 0usize, false);
    for (i, ch) in line.char_indices() {
        if parens && ch == '"' { quoted = !quoted; }
        if depth == 0 && ch == ';' && !quoted { out.extend(std::iter::repeat_n(' ', line.len() - i)); break; }
        if ch == '(' && !parens { depth += 1; }
        if depth > 0 { out.extend(std::iter::repeat_n(' ', ch.len_utf8())); } else { out.push(ch); }
        if ch == ')' && depth > 0 { depth -= 1; }
    }
    out
}

/// Salti, ripetizioni e profili Siemens legati a un numero N. I salti a un'etichetta scritta nel file (GIRO:) non lo sono.
fn siemens_jump(lines: &[String]) -> Option<usize> {
    let code: Vec<String> = lines.iter().map(|l| mask(l, true).to_uppercase()).collect();
    let labels: HashSet<&str> = code.iter().filter_map(|l| re!(r"^\s*(?:/\d?\s*)?(?:N\d+\s*)?([A-Z_]\w*)\s*:(?:[^=]|$)").captures(l)).map(|c| c.get(1).unwrap().as_str()).filter(|n| !re!(r"^N\d+$").is_match(n)).collect();
    code.iter().position(|l| {
        let l = re!(r"GOTO[FBCS]?\s+([A-Z_]\w*)").replace_all(l, |c: &regex::Captures| if labels.contains(&c[1]) { String::new() } else { c[0].to_string() });
        // Anche le righe in dialetto ISO (G291): P e Q di un profilo, M97 e M99 P.
        re!(r#"GOTO|REPEATB?\s+\w|CALL\b.*\bBLOCK\b|"[^"]*\bN\d+[^"]*"|G\s*291(?:\D|$)"#).is_match(&l) || iso_call(&l)
    })
}
/// Un richiamo ISO in un programma di un altro linguaggio.
fn iso_call(l: &str) -> bool { re!(r"(?i)G\s*0*7[0-3](?:\D.*)?(?:P\s*\d.*Q\s*\d|Q\s*\d.*P\s*\d)|M\s*0*9[79](?:\D.*)?P\s*\d").is_match(l) }

/// I richiami ai blocchi N in ordine di riga e di posizione, ognuno con la riga che il lettore ISO trova (`lathe_labels` e
/// `index`). Errore, con la riga, se uno non si può seguire: un numero cambiato senza il suo richiamo farebbe lavorare un
/// altro pezzo di programma.
/// shortcut: il numero di riga letto con #4114 e confrontato con uno scritto non si vede.
pub fn references(lines: &[String], c: &Context) -> Result<Vec<Reference>, String> {
    fn fail<T>(i: usize, why: &str) -> Result<T, String> { Err(trf!("riga {}: {}", i + 1, why)) }
    match c.language {
        Language::Heidenhain | Language::Mazatrol => return Err(tr("questo linguaggio non usa la N").into()),
        Language::HeidenhainIso => {
            for (i, l) in lines.iter().enumerate() {
                let (whole, l) = (l.trim_end(), mask(l, false));
                // I salti del DIN/ISO vanno alle etichette G98 L, non ai blocchi N: questi sono di un ISO con «*» a fine riga.
                if re!(r"(?i)GOTO|#").is_match(&l) || iso_call(&l) { return fail(i, tr("salto che non so aggiornare")); }
                if !is_special(n_word().replace(&l, "").trim()) && !whole.ends_with('*') && !l.trim_end().ends_with('*') { return fail(i, tr("blocco su più righe")); }
            }
            return Ok(vec![]);
        }
        Language::Siemens => return siemens_jump(lines).map_or(Ok(vec![]), |i| fail(i, tr("salto Siemens che non so aggiornare"))),
        Language::Iso => {}
    }
    let code: Vec<String> = lines.iter().map(|l| mask(l, false)).collect();
    // Le righe di ogni numero N, in ordine.
    let mut blocks: HashMap<i64, Vec<usize>> = HashMap::new();
    for (i, l) in code.iter().enumerate() {
        if let Some(m) = re!(r"(?i)^\s*(?:/\d?\s*)?N\s*(\d+(?:\.\d*)?)").captures(l) {
            let n = js::parse_float(&m[1]);
            if n.fract() == 0.0 { blocks.entry(n as i64).or_default().push(i); }
        }
    }
    let heads: Vec<usize> = (0..lines.len()).filter(|&i| re!(r"(?i)^\s*(?:/\d?\s*)?(?:[O:]\d|O?\s*<)").is_match(&code[i])).collect();
    // Senza M30 né M02 il file può essere un sottoprogramma: la N di M99 P è allora del programma che chiama.
    // Lo è di certo con un solo O9xxx, anche se ha un M30 per un allarme.
    let sub = heads.iter().any(|&i| re!(r"(?i)^\s*[O:]\s*9\d{3}(?:\D|$)").is_match(&code[i]));
    let ends = !sub && code.iter().any(|l| re!(r"(?i)M\s*0*(?:2|30)(?:\D|$)").is_match(l));
    let mut out = Vec::new();
    for (i, l) in code.iter().enumerate() {
        // Il programma O… della riga: le righe prima del primo O appartengono al primo.
        let k = heads.partition_point(|&h| h <= i);
        let (start, end) = (if k <= 1 { 0 } else { heads[k - 1] }, heads.get(k.max(1)).copied().unwrap_or(lines.len()));
        let rows = |n: f64| blocks.get(&(js::round(n) as i64)).map_or(&[][..], |v| &v[v.partition_point(|&j| j < start)..v.partition_point(|&j| j < end)]);
        let has = |g: &Regex| g.is_match(l);
        // Dove va un salto: con più blocchi uguali non si sa quale sceglie il controllo.
        let jump = |n: f64| match rows(n) { [] => fail(i, tr("salto a un blocco N che non c’è")), [one] => Ok(*one), _ => fail(i, tr("salto a una N scritta più volte")) };
        // G65 H80…H86 sono i salti delle vecchie macro Fanuc.
        if has(re!(r"(?i)G\s*0*65(?:\D.*)?H\s*8[0-6](?:\D|$)")) || re!(r"(?i)GOTO").find_iter(l).count() > 1 { return fail(i, tr("salto che non so aggiornare")); }
        if named_program(l) { return fail(i, tr("programma con un nome")); }
        if has(re!(r"(?i)^\s*(?:/\d?\s*)?N[A-Z]")) { return fail(i, tr("etichetta con un nome")); }
        if has(re!(r"(?i)G\s*0*10(?:\D.*)?L\s*5[02](?:\D|$)")) { return fail(i, tr("scrittura di parametri: la N è il loro numero")); }
        // Okuma salta anche con IF […] N100.
        let to = if c.flavor == IsoFlavor::Okuma { re!(r"(?i)(?:GOTO\s*N?|IF\W.*\]\s*N)\s*(\d+\.?)\s*$") } else { re!(r"(?i)GOTO\s*N?\s*(\d+\.?)\s*$") }.captures(l).map(|m| m.get(1).unwrap());
        let body = re!(r"(?i)^\s*(?:/\d?\s*)?(?:N\s*\d+(?:\.\d*)?)?").find(l).map_or(0, |m| m.end());
        if re!(r"(?i)(?:^|[^A-Z])N\s*\d").find_iter(&l[body..]).any(|m| to.is_none_or(|t| body + m.end() <= t.start())) { return fail(i, tr("un altro numero N dentro la riga")); }
        if let Some(v) = to {
            out.push(Reference { line: i, span: v.range(), target: jump(js::parse_float(v.as_str()))? });
        } else if has(re!(r"(?i)GOTO")) {
            return fail(i, tr("salto calcolato"));
        }
        // Gli indirizzi P o Q della riga con un numero scritto; errore se è un'espressione.
        let words = |p: &Regex| -> Result<Vec<(f64, std::ops::Range<usize>)>, String> {
            p.captures_iter(l).map(|m| m.get(1).map(|v| (js::parse_float(v.as_str()), v.range())).ok_or(trf!("riga {}: {}", i + 1, tr("richiamo calcolato")))).collect()
        };
        let (p_word, q_word) = (re!(r"(?i)P\s*(\d+\.?\d*)?"), re!(r"(?i)Q\s*(\d+\.?\d*)?"));
        // M98 e M96 con Q o H: su alcuni controlli sono blocchi N anche questi.
        if has(re!(r"(?i)M\s*0*9[68](?:\D|$)")) && has(re!(r"(?i)[QH]\s*[\d#\[]")) { return fail(i, tr("chiamata con un numero di blocco")); }
        let back = has(re!(r"(?i)M\s*0*99(?:\D|$)"));
        if back || has(re!(r"(?i)M\s*0*97(?:\D|$)")) {
            for (n, span) in words(p_word)? {
                if back && (heads.len() > 1 || !ends) { return fail(i, tr("M99 P può tornare a un altro programma")); }
                out.push(Reference { line: i, span, target: jump(n)? });
            }
        }
        // G73 con Z è foratura: P e Q sono sosta e incremento.
        let cycle = re!(r"(?i)G\s*0*(7[0-3])\.?0*(?:[^\d.]|$)").captures(l).filter(|m| &m[1] != "73" || !has(re!(r"(?i)Z\s*[-+.\d#\[]")));
        if let Some(m) = cycle {
            // Su una fresa contano solo se sono tutti e due blocchi N, e allora manca il tornio.
            let (p, q) = match (c.lathe, words(p_word), words(q_word)) { (true, p, q) => (p?, q?), (false, Ok(p), Ok(q)) => (p, q), _ => continue };
            let ([(p, ps)], [(q, qs)]) = (&p[..], &q[..]) else {
                if c.lathe && c.flavor != IsoFlavor::Okuma && p.len() + q.len() > 0 { return fail(i, tr("P e Q del profilo non chiari")); }
                continue;
            };
            let all = rows(*p);
            let (before, after) = all.split_at(all.partition_point(|&j| j <= i));
            let a = if &m[1] == "70" { before.last().or(after.first()) } else { after.first().or(before.first()) }.copied();
            let b = a.and_then(|a| rows(*q).iter().copied().find(|&j| j >= a));
            // In un altro sistema di codici G72 è la finitura, che cerca il profilo indietro.
            if c.lathe && &m[1] == "72" && all.len() > 1 && !has(re!(r"(?i)[UWDIK]")) { return fail(i, tr("G72 con numeri N ripetuti: sgrossatura o finitura?")); }
            match (a, b, c.lathe) {
                (Some(a), Some(b), true) => out.extend([Reference { line: i, span: ps.clone(), target: a }, Reference { line: i, span: qs.clone(), target: b }]),
                (Some(_), Some(_), false) => return fail(i, tr("P e Q sembrano un profilo: scegli un tornio")),
                (_, _, true) => return fail(i, tr("il profilo indicato da P e Q non c’è")),
                _ => {}
            }
        } else if c.lathe && (has(re!(r"(?i)G\s*[#\[]")) || has(re!(r"(?i)G\s*0*73(?:[^\d.]|$)")) && has(re!(r"(?i)[UWIDK]")) || has(re!(r"(?i)G\s*0*7[45](?:[^\d.]|$)")) && !has(re!(r"(?i)[XZ]")))
            && let (Ok(p), Ok(q)) = (words(p_word), words(q_word)) && p.iter().chain(&q).filter(|w| !rows(w.0).is_empty()).count() > 1
        {
            // Con altri sistemi di codici, o con un G calcolato, è un ciclo di profilo.
            return fail(i, tr("P e Q possono essere un profilo"));
        }
    }
    out.sort_by_key(|r| (r.line, r.span.start));
    Ok(out)
}

/// Le righe nuove, solo se ogni richiamo porta ancora alla riga di prima.
fn checked(before: &[Reference], after: Vec<String>, c: &Context) -> Result<Vec<String>, String> {
    let lost = |i: usize| trf!("riga {}: {}", i + 1, tr("il richiamo porterebbe a un altro blocco"));
    let now = references(&after, c)?;
    match before.iter().zip(&now).find(|(a, b)| (a.line, a.target) != (b.line, b.target)) {
        Some((a, _)) => Err(lost(a.line)),
        None if before.len() != now.len() => Err(lost(before.last().map_or(0, |r| r.line))),
        None => Ok(after),
    }
}

/// `renumber` su tutto il programma, con i richiami che seguono i numeri nuovi. Errore = programma da lasciare com'è.
pub fn renumber_program(lines: &[String], o: RenumberOptions, c: &Context) -> Result<Vec<String>, String> {
    let refs = references(lines, c)?;
    let new = renumber(lines, o);
    let mut patched = lines.to_vec();
    for r in refs.iter().rev() {
        let n = re!(r"(?i)N\s*(\d+(?:\.\d*)?)").captures(&new[r.target]).map_or(f64::NAN, |m| js::parse_float(&m[1]));
        if n > 99_999.0 && new[r.target] != lines[r.target] { return Err(trf!("riga {}: {}", r.line + 1, trf!("N{} ha più di 5 cifre, riduci l’incremento", js::fmt(n)))); }
        patched[r.line].replace_range(r.span.clone(), &js::fmt(n));
    }
    checked(&refs, renumber(&patched, o), c)
}

/// `remove_numbers` su tutto il programma: restano le N richiamate, e quante sono.
pub fn remove_numbers_program(lines: &[String], c: &Context) -> Result<(Vec<String>, usize), String> {
    let refs = references(lines, c)?;
    let kept: std::collections::BTreeSet<usize> = refs.iter().map(|r| r.target).collect();
    let after = remove_numbers(lines).into_iter().enumerate().map(|(i, l)| if kept.contains(&i) { lines[i].clone() } else { l }).collect();
    Ok((checked(&refs, after, c)?, kept.len()))
}

/// Mette «/» (salto blocco) davanti alle righe; se ce l'hanno già tutte lo toglie, con il suo livello. Restano com'erano le
/// righe vuote, %, O… e quelle di solo commento.
pub fn toggle_skip(lines: &[String], c: &Context) -> Result<Vec<String>, String> {
    if !matches!(c.language, Language::Iso | Language::Siemens) { return Err(tr("comando solo per programmi ISO e Siemens").into()); }
    let siemens = c.language == Language::Siemens;
    let skip = re!(r"^(\s*)/\d?\s*");
    let useful = |l: &str| {
        let t = skip.replace(l, "");
        // In Siemens «:20» è un blocco e una riga che comincia per O un comando.
        let head = if siemens { is_special(t.trim()) && !t.trim_start().starts_with([':', 'O', 'o']) } else { is_special(t.trim()) || named_program(&mask(&t, false)) };
        !head && !mask(l, siemens).trim().is_empty()
    };
    // Saltare un solo capo di un ciclo o di un IF su più righe lo lascerebbe aperto.
    let opens = |l: &str| {
        let l = re!(r#""[^"]*""#).replace_all(&mask(l, siemens), "").to_uppercase();
        let one_line = l.contains("GOTO") || (!siemens && (re!(r"THEN\s*\S").is_match(&l) || c.flavor == IsoFlavor::Okuma && !l.contains("THEN")));
        re!(r"(?:^|[^A-Z_$])(?:(?:WHILE|LOOP|FOR|REPEAT|UNTIL|ELSE)(?:[^A-Z_]|$)|DO\s*\d|END(?:IF|WHILE|LOOP|FOR|\s*\d|\s*$))").is_match(&l)
            || (!one_line && re!(r"(?:^|[^A-Z_$])IF(?:[^A-Z_]|$)").is_match(&l))
    };
    if let Some(l) = lines.iter().find(|l| opens(l)) { return Err(trf!("«{}» apre o chiude un ciclo", l.trim())); }
    let on = lines.iter().filter(|l| useful(l)).all(|l| skip.is_match(l));
    Ok(lines.iter().map(|l| {
        if !useful(l) || (!on && skip.is_match(l)) { return l.clone(); }
        let indent = l.len() - l.trim_start().len();
        if on { skip.replace(l, "$1").into_owned() } else { format!("{}/{}", &l[..indent], &l[indent..]) }
    }).collect())
}

pub fn pieces(line: &str) -> Vec<(bool, &str)> {
    let (mut out, mut last) = (Vec::new(), 0);
    for m in comment().find_iter(line) {
        if m.start() > last { out.push((true, &line[last..m.start()])); }
        out.push((false, m.as_str()));
        last = m.end();
    }
    if last < line.len() { out.push((true, &line[last..])); }
    out
}

pub fn add_spaces(lines: &[String]) -> Vec<String> {
    lines.iter().map(|line| {
        let body = line.trim_start();
        let lead = &line[..line.len() - body.len()];
        let parts: Vec<String> = pieces(body).into_iter().map(|(code, text)| {
            if !code { return text.to_string(); }
            if re!(r"[#\[\]=]").is_match(text) { return text.trim().to_string(); }
            re!(r"(?i)[A-Z]\s*[-+]?(?:\d+\.?\d*|\.\d+)|\S+").find_iter(text).map(|w| re!(r"\s+").replace_all(w.as_str(), "").into_owned()).collect::<Vec<_>>().join(" ")
        }).filter(|p| !p.is_empty()).collect();
        format!("{lead}{}", parts.join(" "))
    }).collect()
}

pub fn remove_spaces(lines: &[String]) -> Vec<String> {
    lines.iter().map(|line| pieces(line).into_iter().map(|(code, text)| if code { re!(r"\s+").replace_all(text, "").into_owned() } else { text.to_string() }).collect()).collect()
}

pub fn remove_comments(lines: &[String]) -> Vec<String> {
    lines.iter().filter(|l| !is_comment_only(l.trim())).map(|l| comment().replace_all(l, "").trim_end().to_string()).collect()
}

pub fn remove_blank_lines(lines: &[String]) -> Vec<String> { lines.iter().filter(|l| !l.trim().is_empty()).cloned().collect() }

pub fn to_upper(lines: &[String]) -> Vec<String> { lines.iter().map(|l| map_code(l, |c| c.to_uppercase())).collect() }

/// Rimuove gli zeri superflui: X10.000 → X10., X-0.500 → X-0.5 (`keep_dot`) oppure X10 (compatto).
pub fn trim_zeros(lines: &[String], keep_dot: bool) -> Vec<String> {
    lines.iter().map(|line| map_code(line, |code| {
        // `\d*?0+(?!\d)` di JavaScript: i decimali senza gli zeri finali, se ce ne sono.
        re!(r"([A-Za-z])([-+]?)(\d*)\.(\d*)").replace_all(code, |c: &regex::Captures| {
            let (l, s, i, all) = (&c[1], &c[2], &c[3], &c[4]);
            if !all.ends_with('0') { return c[0].to_string(); }
            let d = all.trim_end_matches('0');
            let i0 = if i.is_empty() { "0" } else { i };
            if !d.is_empty() { format!("{l}{s}{i}.{d}") } else if keep_dot { format!("{l}{s}{i0}.") } else { format!("{l}{s}{i0}") }
        }).into_owned()
    })).collect()
}

#[derive(Clone, Copy, Debug, Default, Serialize)]
pub struct NcCommand {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub id: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub label: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detail: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub icon: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shortcut: Option<&'static str>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sep: Option<bool>,
}
const fn cmd(id: &'static str, label: &'static str, detail: Option<&'static str>, icon: &'static str, shortcut: Option<&'static str>) -> NcCommand {
    NcCommand { id: Some(id), label: Some(label), detail, icon: Some(icon), shortcut, sep: None }
}
const SEP: NcCommand = NcCommand { id: None, label: None, detail: None, icon: None, shortcut: None, sep: Some(true) };
/// I primi comandi, quelli dei casi dorati.
pub const PROTOTYPE_NC_COMMANDS: usize = 10;
pub const NC_COMMANDS: [NcCommand; 13] = [
    cmd("renumber", tk!("Rinumera blocchi…"), Some(tk!("Inserisce o aggiorna i numeri N")), "list-numbers", Some("⌥⌘N")),
    cmd("removeNumbers", tk!("Rimuovi numeri N"), Some(tk!("Toglie N10, N20… a inizio riga")), "list-x", Some("⌥⌘R")),
    SEP,
    cmd("addSpaces", tk!("Aggiungi spazi"), Some("G1X10Y5 → G1 X10 Y5"), "space", None),
    cmd("removeSpaces", tk!("Rimuovi spazi"), Some("G1 X10 Y5 → G1X10Y5"), "space-x", None),
    cmd("trimZeros", tk!("Riduci zeri decimali"), Some("X10.000 → X10."), "zero", None),
    cmd("toUpper", tk!("Maiuscolo"), Some(tk!("Commenti esclusi")), "case", None),
    SEP,
    cmd("removeComments", tk!("Rimuovi commenti"), Some(tk!("( … ) e ; …")), "comment-x", None),
    cmd("removeBlankLines", tk!("Rimuovi righe vuote"), None, "lines", None),
    SEP,
    cmd("toggleSkip", tk!("Metti o togli il salto blocco"), Some(tk!("/ sulle righe selezionate")), "step-fwd", None),
    cmd("scaleFeeds", tk!("Avanzamenti e giri in percentuale…"), Some(tk!("F e S, filetti e maschiature esclusi")), "speed", None),
];

/// `transform` per il linguaggio del programma: fuori dall'ISO le parentesi sono codice e gli spazi separano le parole.
pub fn transform_in(id: &str, lines: &[String], c: &Context) -> Result<Vec<String>, String> {
    match id {
        "removeSpaces" if c.language != Language::Iso || c.flavor == IsoFlavor::Okuma => Err(tr("in questo linguaggio gli spazi servono").into()),
        "removeComments" if c.language != Language::Iso => Ok(lines.iter().filter_map(|l| {
            let code = mask(l, true).trim_end().to_string();
            // «~» e «*» dopo il commento dicono se il blocco continua.
            match l.trim_end().chars().last() {
                Some(e @ ('~' | '*')) if !code.is_empty() && !code.ends_with(e) => Some(format!("{code} {e}")),
                _ => (l.trim().is_empty() || !code.is_empty()).then_some(code),
            }
        }).collect()),
        _ => Ok(transform(id, lines).unwrap_or_else(|| lines.to_vec())),
    }
}

/// Le trasformazioni senza opzioni dei comandi (TRANSFORMS della prima versione).
pub fn transform(id: &str, lines: &[String]) -> Option<Vec<String>> {
    Some(match id {
        "removeNumbers" => remove_numbers(lines), "addSpaces" => add_spaces(lines), "removeSpaces" => remove_spaces(lines),
        "removeComments" => remove_comments(lines), "removeBlankLines" => remove_blank_lines(lines), "toUpper" => to_upper(lines),
        "trimZeros" => trim_zeros(lines, true),
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::{LatheOptions, ParseOptions, parse_program};
    use crate::nc::dialect::{IsoFlavor, Language};

    const LATHE: Context = Context { language: Language::Iso, flavor: IsoFlavor::Fanuc, lathe: true };
    const MILL: Context = Context { lathe: false, ..LATHE };

    fn lines(t: &str) -> Vec<String> { t.lines().map(str::to_owned).collect() }
    /// Quello che la macchina fa: i movimenti con la loro riga, e gli avvisi del lettore.
    fn moves(l: &[String], lathe: bool) -> (Vec<String>, Vec<String>) {
        let o = ParseOptions { lathe: lathe.then(|| LatheOptions { max_rpm: 4000.0, positions: 12.0 }), ..Default::default() };
        let p = parse_program(&l.join("\n"), "prova.nc", o);
        (p.moves.iter().map(|m| format!("{m:?}")).collect(), p.warnings.iter().map(|w| format!("{} {}", w.line, w.message)).collect())
    }

    #[test]
    fn renumbering_keeps_the_same_moves() {
        let mut n = 0;
        for s in crate::samples::SAMPLES.iter() {
            let l = lines(&s.text);
            let lathe = s.text.contains("G71 P");
            let d = crate::nc::dialect::detect_language(&s.text, s.file, Default::default(), None);
            let c = Context { language: d.language, flavor: d.flavor, lathe };
            for o in [RenumberOptions::default(), RenumberOptions { start: 1.0, step: 1.0, digits: 4, ..Default::default() }] {
                let after = renumber_program(&l, o, &c).unwrap_or_else(|e| panic!("{}: {e}", s.id));
                assert_eq!(moves(&after, lathe), moves(&l, lathe), "{}", s.id);
            }
            assert_eq!(moves(&remove_numbers_program(&l, &c).unwrap().0, lathe), moves(&l, lathe), "{}", s.id);
            n += usize::from(lathe);
        }
        assert_eq!(n, 4, "gli esempi con un profilo da N a N");
    }

    #[test]
    fn every_kind_of_reference_follows_its_block() {
        let same = |text: &str, c: &Context| {
            let l = lines(text);
            let before = moves(&l, c.lathe);
            for o in [RenumberOptions { start: 5.0, step: 5.0, ..Default::default() }, RenumberOptions::default()] {
                let after = renumber_program(&l, o, c).unwrap();
                assert_eq!(moves(&after, c.lathe), before, "{after:#?}");
            }
            let (after, _) = remove_numbers_program(&l, c).unwrap();
            assert_eq!(moves(&after, c.lathe), before, "{after:#?}");
            after
        };
        // GOTO con numero scritto in altro modo, salto in un secondo programma O con gli stessi numeri, livello di «/».
        same("O1\nN10 G0 X0 Y0 Z5\n#1=0\n/2N20 #1=#1+1\nG1 X#1 F100 (GOTO 99)\nIF[#1 LT 3]GOTO 0020\nM98 P2\nM30\nO2\nN20 G1 Y9\nGOTO 40\nY50\nN40 Y11\nM99", &MILL);
        same("G0 X0 Y0 Z5\nM97 P100 L2\nX50\nM30\nN100 G91 X10\nM99", &MILL);
        same("G0 X0 Y0 Z5\nM97 P100\nX50\nN7 X60\nM30\nN100 G91 X10\nG90 M99 P7", &MILL);
        // Due profili con gli stessi numeri: G71 cerca in avanti, G70 indietro.
        let twice = same("G97 S1000 M3\nG0 X52. Z2.\nG71 U2. R0.5\nG71 P10 Q20 U0.4 W0.1 F0.25\nN10 G0 X20.\nG1 Z-10. F0.1\nN20 X50.\nG70 P10 Q20\nG0 X52. Z2.\nG71 U2. R0.5\nG71 P10 Q20 F0.2\nN10 G0 X30.\nG1 Z-15.\nN20 X50.\nG70 P10 Q20", &LATHE);
        assert_eq!(twice.iter().filter(|l| l.starts_with('N')).count(), 4);
        // Su una fresa P e Q sono sosta e incremento.
        assert!(renumber_program(&lines("N1 G73 X1 Z-9 R2 Q100 P500 F80"), Default::default(), &MILL).unwrap()[0].ends_with("Q100 P500 F80"));
        assert_eq!(renumber(&lines("/2N10 G0\n/2 G1\n/N5 X1"), Default::default()), ["/2N10 G0", "/2 N20 G1", "/N30 X1"]);
        assert_eq!(remove_numbers(&lines("/2N10 G0")), ["/2G0"]);
        // Q prima di P, attaccata alla parola dopo, e in fondo alla riga.
        for g in ["G71 Q200 P0100U0.4 W0.1 F0.2", "G71 U0.4 W0.1 F0.2 Q200 P100", "G71 Q0200P0100(SGROSSA)"] {
            same(&format!("G97 S1000 M3\nG0 X60. Z2.\nG71 U2. R0.5\n{g}\nN0100 G0 X20.\nG1 Z-10. F0.1\nN200 X58."), &LATHE);
        }
        // Foratura su un tornio: Q e P sono incremento e sosta. Nomi fra < >: ognuno il suo programma.
        let drill = "N1 G0 X0\nN3 G73 Z-20. R2. Q5. P1 F0.1\nN5 G80";
        assert!(renumber_program(&lines(drill), Default::default(), &LATHE).unwrap()[1].ends_with("Z-20. R2. Q5. P1 F0.1"));
        let named = renumber_program(&lines("<MAIN>\nGOTO 200\nN200 M30\n<SUB>\nGOTO 200\nX50\nN200 M99"), Default::default(), &MILL).unwrap();
        assert_eq!((&*named[0], &*named[1], &*named[4]), ("<MAIN>", "N10 GOTO 20", "N30 GOTO 50"));
        let okuma = Context { flavor: IsoFlavor::Okuma, ..MILL };
        assert_eq!(renumber_program(&lines("$A.MIN%\nO1\nIF [VC1 EQ 1] N100\nGOTO N100\nN100 M2"), Default::default(), &okuma).unwrap(), ["$A.MIN%", "O1", "N10 IF [VC1 EQ 1] N30", "N20 GOTO N30", "N30 M2"]);
        assert_eq!(renumber(&lines("G0 X0\n/2N10 X5\nG0 X9"), RenumberOptions { only_missing: true, ..Default::default() }), ["N20 G0 X0", "/2N10 X5", "N30 G0 X9"]);
        // «Solo righe senza numero» non dà un numero già scritto.
        let missing = RenumberOptions { only_missing: true, ..Default::default() };
        assert_eq!(renumber_program(&lines("G0 X1\nGOTO 10\nX2\nN10 X3"), missing, &MILL).unwrap(), ["N20 G0 X1", "N30 GOTO 10", "N40 X2", "N10 X3"]);
    }

    #[test]
    fn other_languages_keep_their_headers_and_labels() {
        let siemens = Context { language: Language::Siemens, ..MILL };
        let din = Context { language: Language::HeidenhainIso, ..MILL };
        let text = "%_N_A_MPF\nN5 GIRO: R1=R1+1\nMSG(\"A;B\")\nIF R1<3 GOTOB GIRO";
        assert_eq!(renumber_program(&lines(text), Default::default(), &siemens).unwrap(), ["%_N_A_MPF", "N10 GIRO: R1=R1+1", "N20 MSG(\"A;B\")", "N30 IF R1<3 GOTOB GIRO"]);
        let text = "%PROVA G71 *\nN1 G00 X+0 *\nN99999999 %PROVA G71 *";
        assert_eq!(renumber_program(&lines(text), Default::default(), &din).unwrap(), ["%PROVA G71 *", "N10 G00 X+0 *", "N99999999 %PROVA G71 *"]);
        assert_eq!(remove_numbers(&lines(text)), ["%PROVA G71 *", "G00 X+0 *", "N99999999 %PROVA G71 *"]);
        // Le parentesi di un ciclo o di una formula non sono commenti.
        assert_eq!(transform_in("removeComments", &lines("CYCLE83(5,0) ;FORO\n; NOTA\n\nX1"), &siemens).unwrap(), ["CYCLE83(5,0)", "", "X1"]);
        let klartext = Context { language: Language::Heidenhain, ..MILL };
        assert_eq!(transform_in("removeComments", &lines("CYCL DEF 200 ~\nQ200=+2 ;DISTANZA ~\nQ201=(Q1+2) ;FONDO"), &klartext).unwrap(), ["CYCL DEF 200 ~", "Q200=+2 ~", "Q201=(Q1+2)"]);
        assert_eq!(transform_in("removeComments", &lines("G1 (TASCA (D10) X50)"), &MILL).unwrap(), ["G1"]);
        assert_eq!(transform_in("trimZeros", &lines("T=\"FRESA_D10.0\" X1.0"), &siemens).unwrap(), ["T=\"FRESA_D10.0\" X1."]);
        assert_eq!(renumber_program(&lines("G00 X+0 ;QUI *\nN9 ;NOTA\nN15 %SOTTO.I *"), Default::default(), &din).unwrap(), ["N10 G00 X+0 ;QUI *", "N20 ;NOTA", "N30 %SOTTO.I *"]);
        assert!(transform_in("removeSpaces", &lines("IF R1>2 GOTOF N40"), &siemens).is_err());
    }

    #[test]
    fn skip_goes_on_and_off() {
        let l = lines("N10 G0 X0\n  /2N20 X5\n(nota)\n%\nO5\n\n X9");
        let on = toggle_skip(&l, &MILL).unwrap();
        assert_eq!(on, lines("/N10 G0 X0\n  /2N20 X5\n(nota)\n%\nO5\n\n /X9"));
        assert_eq!(toggle_skip(&on, &MILL).unwrap(), lines("N10 G0 X0\n  N20 X5\n(nota)\n%\nO5\n\n X9"));
        // Il lettore salta proprio quelle righe.
        let o = ParseOptions { block_skip: true, ..Default::default() };
        assert!(parse_program(&on.join("\n"), "a.nc", o).moves.is_empty());
        for t in ["WHILE[#1 LT 3]DO1", "N5END1", "/#1=1 END 1", "IF R1==2", "IF[#1EQ1]THEN"] { assert!(toggle_skip(&lines(t), &MILL).is_err(), "{t}"); }
        assert!(toggle_skip(&lines("/IF[#1 EQ 1]GOTO 20\nG1 X1 (END)\nIF[#1EQ1]THEN#2=1"), &MILL).is_ok());
        let siemens = Context { language: Language::Siemens, ..MILL };
        for t in ["N30 IF R1==2", "N30WHILE R1<3", "N70ENDIF", "ELSE"] { assert!(toggle_skip(&lines(t), &siemens).is_err(), "{t}"); }
        assert_eq!(toggle_skip(&lines(":20 G1 X1\n%_N_A_SPF\nMSG(\"END OF JOB\")\nENDE: X2"), &siemens).unwrap(), ["/:20 G1 X1", "%_N_A_SPF", "/MSG(\"END OF JOB\")", "/ENDE: X2"]);
        assert!(toggle_skip(&lines("10 L X+1"), &Context { language: Language::Heidenhain, ..MILL }).is_err());
    }

    #[test]
    fn a_reference_it_cannot_follow_stops_everything() {
        let siemens = Context { language: Language::Siemens, ..MILL };
        for (text, c, line) in [
            ("N1 #1=9\nGOTO#1", &MILL, 2), ("GOTO 50\nN1 X1", &MILL, 1), ("N1 X1\nM97 P#3", &MILL, 2), ("O1\nN1 M98 P2\nO2\nN1 M99 P1", &MILL, 4),
            ("X1\nM98 P5 Q10", &MILL, 2), ("G71 P1 Q2 U1\nN1 X1", &LATHE, 1), ("G71 P1 Q2 U1\nN1 X1\nN2 X5", &MILL, 1), ("N1 G0 X1 N2", &MILL, 1),
            ("N1 X1\nIF R1>2 GOTOF N1", &siemens, 2), ("N1 X1\nN2GOTOF N1", &siemens, 2), ("N1 X1\nMSG(\"A;B\") GOTOF N1", &siemens, 2), ("G291\nX1", &siemens, 1), ("GOTOF ALTROVE", &siemens, 1), ("GOTOF N30\nN40 N30: X2", &siemens, 1), ("CALL \"P\" BLOCK N1 TO N2", &siemens, 1),
            ("O9001\nN100 X1\nM99 P100\nM30", &MILL, 3), ("N1 X1\nG65 H80 P1", &MILL, 2), ("N1 X1\nIF[#1EQ1]THEN GOTO 1 ELSE GOTO 1", &MILL, 2), ("G73 X60. Z2. P1 Q2 U4. W1.\nN1 X1\nN2 X5", &LATHE, 1),
            ("X1 *\nG200 Q200=2 ~\nQ201=5 *", &Context { language: Language::HeidenhainIso, ..MILL }, 2), ("O1\nG10 L52\nN1851 P1 R10\nG11", &MILL, 2), ("GOTO 5\nN5 X1\nN5 X2", &MILL, 1),
            ("O9001\nN100 X1\nM99 P100", &MILL, 3), ("M96 P1000 H100", &MILL, 1), ("OFORO\nX1", &MILL, 1), ("G75 P1 Q2 U4.\nN1 X1\nN2 X5", &LATHE, 1), ("G71 P1 D2\nN1 X1", &LATHE, 1),
            ("G72 P1 Q2\nN1 X1\nN2 X5\nN1 X1\nN2 X5", &LATHE, 1), ("CYCLE95(\"N10:N20\",1)", &siemens, 1), ("NLOOP X1", &Context { flavor: IsoFlavor::Okuma, ..MILL }, 1),
        ] {
            let at = format!("riga {line}:");
            for e in [renumber_program(&lines(text), Default::default(), c).unwrap_err(), remove_numbers_program(&lines(text), c).unwrap_err()] { assert!(e.starts_with(&at), "{text}: {e}"); }
        }
        let far = RenumberOptions { start: 99_990.0, ..Default::default() };
        assert!(renumber_program(&lines("GOTO 5\nX1\nN5 X2"), far, &MILL).unwrap_err().contains("5 cifre"));
        assert!(renumber_program(&lines("L X+1"), Default::default(), &Context { language: Language::Heidenhain, ..MILL }).is_err());
    }
}
