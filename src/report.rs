//! Il rapporto della simulazione in testo semplice, da salvare accanto al programma.
// shortcut: niente data nel testo, manca una libreria per l'ora locale su Windows; vale quella del file.

use tm_nc::i18n::tr;
use tm_nc::{js, trf};

use crate::format::{f1, fmt_len, fmt_time, n};
use crate::session::{Outcome, Session};

/// Una misura con la sua voce, allineata alle altre della sezione.
fn row(label: &str, width: usize, value: impl std::fmt::Display) -> String { format!("{:<width$} {value}", format!("{label}:")) }

/// Tutto il rapporto, senza tagli: esito in alto, poi problemi, avvisi, utensili, operazioni, tempi e materiale.
pub fn text(s: &Session) -> String {
    // Prima l'esito: se il controllo finisce in mezzo, un elenco letto prima darebbe un falso «nessun problema».
    let verdict = s.verdict();
    let events = s.event_list();
    let p = &s.program;
    let mut out = vec![
        tr("RAPPORTO DELLA SIMULAZIONE").to_owned(), format!("ToolMotion {}", env!("CARGO_PKG_VERSION")), String::new(),
        row(tr("Programma"), 12, if s.dirty() { trf!("{} (con modifiche non salvate)", s.file_name) } else { s.file_name.clone() }),
        row(tr("Righe"), 12, f1(p.lines.len() as f64)),
        row(tr("Macchina"), 12, tr(&s.machine.name)),
        row(tr("Linguaggio"), 12, s.language_line().0), String::new(),
    ];
    let whole = verdict.outcome == Outcome::Done && verdict.off.is_empty();
    if !whole { out.push(format!("*** {} ***", tr("ATTENZIONE: VERIFICA NON COMPLETA"))); }
    out.push(trf!("ESITO: {}", verdict.text(events.len(), s.blank())));
    // Un esito non completo non dice quanti sono.
    if !whole && !events.is_empty() { out.push(trf!("Problemi trovati: {}", events.len())); }
    let partial = p.warnings.iter().any(|w| w.skipped);
    if partial { out.push(tr("Una parte del programma non è simulata: vedi gli avvisi di lettura.").into()); }
    for (name, list) in [(tr("Controllati"), &verdict.checked), (tr("Non controllati"), &verdict.unchecked)] {
        if list.is_empty() { continue; }
        out.extend([String::new(), format!("{name}:")]);
        out.extend(list.iter().map(|x| format!("  - {}", if verdict.off.contains(x) { trf!("{} (spento nel setup)", x) } else { x.to_string() })));
    }
    out.extend([String::new(), tr("Le righe si contano dall’inizio del file, da 1: non sono i numeri N.").into()]);

    let mut section = |title: String, rows: Vec<String>| {
        if rows.is_empty() { return; }
        out.extend([String::new(), title.clone(), "-".repeat(title.chars().count())]);
        out.extend(rows);
    };
    section(trf!("PROBLEMI ({})", events.len()), events.iter().enumerate().map(|(k, e)| format!("{}. {} · {} · {}", k + 1, e.detail, e.label, trf!("tempo {}", fmt_time(e.time)))).collect());
    section(trf!("AVVISI DI LETTURA ({})", p.warnings.len()), p.warnings.iter().map(|w| {
        let at = if w.count > 1 { trf!("Riga {} e altre {}", w.line + 1, w.count - 1) } else { trf!("Riga {}", w.line + 1) };
        format!("{at} · {}", if w.skipped { trf!("{} [parte non simulata]", w.message) } else { w.message.clone() })
    }).collect());
    section(trf!("UTENSILI ({})", p.tools.len()), p.tools.iter().zip(&s.defs).flat_map(|(t, d)| {
        [format!("T{} · {}", js::fmt(t.hint.num), tm_nc::tools::tool_name(&d.name)), format!("    {}", crate::tool_detail(t, d)), format!("    {}", trf!("prima riga {} · tempo {}", t.first_line + 1, fmt_time(t.time)))]
    }).collect());
    section(trf!("OPERAZIONI ({})", p.operations.len()), p.operations.iter().enumerate().map(|(k, o)| {
        format!("{}. {} · T{} · {} · {}", k + 1, trf!("Righe {}–{}", o.line + 1, o.end_line + 1), js::fmt(p.tools[o.tool].hint.num), tr(&o.name), trf!("da {} a {}", fmt_time(o.t0), fmt_time(o.t1)))
    }).collect());

    let title = |t: &str| if partial { trf!("{}, SOLO LA PARTE SIMULATA", t) } else { t.to_owned() };
    let st = &p.stats;
    let change = p.change_time * p.operations.len() as f64;
    section(title(tr("TEMPI STIMATI")), vec![
        row(tr("Totale"), 17, fmt_time(st.total_time)), row(tr("In lavoro"), 17, fmt_time(st.cut_time)),
        row(tr("In rapido"), 17, fmt_time(st.rapid_time)), row(tr("Cambi utensile"), 17, trf!("{} (cambi: {})", fmt_time(change), p.operations.len())),
    ]);
    let b = st.bounds;
    let mut path = vec![row(tr("In lavoro"), 17, fmt_len(st.cut_length)), row(tr("In rapido"), 17, fmt_len(st.rapid_length)), tr("Ingombro, mm:").into()];
    let x = if tm_nc::machines::is_lathe(&s.machine) { tr("X (raggio)") } else { "X" };
    path.extend([x, "Y", "Z"].iter().enumerate().filter(|(i, _)| b.min[*i].is_finite()).map(|(i, a)| format!("  {a}: {}", trf!("da {} a {}", n(b.min[i], 2), n(b.max[i], 2)))));
    section(title(tr("PERCORSO")), path);
    let cm3 = |mm3: f64| format!("{} cm³", n(mm3 / 1000.0, 1));
    section(title(tr("MATERIALE A FINE PROGRAMMA")), match s.sim.as_ref().and_then(|sim| Some((sim.status().initial, sim.final_volume()?))) {
        Some((v0, v)) => vec![row(tr("Grezzo"), 17, cm3(v0)), row(tr("Asportato"), 17, format!("{} ({}%)", cm3((v0 - v).max(0.0)), n(if v0 > 0.0 { (1.0 - v / v0).max(0.0) * 100.0 } else { 0.0 }, 1))), row(tr("Restante"), 17, cm3(v))],
        None => vec![tr("Non calcolato.").into()],
    });
    out.push(String::new());
    out.join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use tm_nc::machines::{empty_machine_library, find_machine};

    fn open(name: &str, moves: &str, off: &[&str]) -> Session {
        let mut s = Session::new(crate::store::temp_store(&format!("rapporto-{name}")));
        s.open_program(format!("(STOCK MIN X0. Y0. Z-10. MAX X50. Y50. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X-20. Y0. Z5.\n{moves}G0 Z50.\n"), "prova.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        for k in off { s.set_check(k, false); }
        while s.checking() { std::thread::sleep(std::time::Duration::from_millis(5)); }
        s
    }
    const CUT: &str = "G1 Z-2. F1000.\nX60.\n";

    /// «Nessun problema» solo con tutte le verifiche accese e finite, qui e nella pagina Info (stessa frase).
    #[test]
    fn a_partial_check_is_not_clean() {
        let clean = text(&open("pulito", CUT, &[]));
        assert!(clean.contains("ESITO: Nessun problema trovato\n") && !clean.contains("ATTENZIONE") && !clean.contains("PROBLEMI"), "{clean}");
        // 50 × 50 × 10, e una passata larga 5 e profonda 2.
        assert!(clean.contains("Grezzo:           25 cm³\nAsportato:        0,5 cm³ (2%)\nRestante:         24,5 cm³"), "{clean}");
        let all = ["holder", "travel", "collisions"];
        for (name, off, line) in [("una", &all[2..], "ESITO: Verifica parziale, controlli spenti: collisioni della macchina"), ("tutte", &all[..], "ESITO: Verifiche facoltative spente")] {
            let t = text(&open(name, CUT, off));
            assert!(t.contains(&format!("*** ATTENZIONE: VERIFICA NON COMPLETA ***\n{line}\n")) && !t.to_lowercase().contains("nessun problema"), "{t}");
            assert!(t.split("Non controllati:").nth(1).is_some_and(|t| t.contains("  - collisioni della macchina (spento nel setup)\n")), "{t}");
        }
        let t = text(&open("saltata", &format!("M98 P9100\n{CUT}"), &[]));
        assert!(t.contains("*** ATTENZIONE") && !t.contains("Nessun problema") && t.contains("\nRiga 6 · Sottoprogramma O9100") && t.contains("[parte non simulata]"), "{t}");
        let mut s = open("in-corso", CUT, &[]);
        s.machine_check = Some(crate::machine_check::Check::at(Default::default()));
        let t = text(&s);
        assert!(s.checking() && t.contains("*** ATTENZIONE") && t.contains("ESITO: Controllo in corso") && !t.contains("Nessun problema"), "{t}");
    }

    /// Le righe si contano da 1, e l'elenco è intero.
    #[test]
    fn every_problem_with_its_line() {
        let t = text(&open("corsa", "G0 X5000.\nG0 X-20.\n", &[]));
        assert!(t.contains("PROBLEMI (") && t.lines().any(|l| l.contains("Riga 6 ") && l.to_lowercase().contains("corsa")), "{t}");
        let t = text(&open("tanti", &"G0 X5000.\nG0 X-20.\n".repeat(250), &[]));
        assert!(t.contains("\n250. Riga 504 "), "{t}");
    }
}
