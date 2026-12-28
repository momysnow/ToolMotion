//! Torni nel lettore ISO (sistema A di Fanuc, Haas): quote X sul diametro, cicli semplici G90/G92/G94, filettatura
//! G32/G76, sgrossatura e finitura di un profilo G70–G73, cicli a tratti G74/G75. Dentro il lettore la X è sul raggio.
//! Fonti: manuali operatore Fanuc 0i-T (cicli fissi multipli) e Haas per i torni (G70–G76, G90, G92, G94).

use super::{li, Run, Words, DISTANCE};
use crate::gcode::{Decimal, DWELL, FEED, RAPID};
use crate::i18n::tr;
use crate::{js, trf};

/// Punto nel piano del tornio: (X sul raggio, Z), mm.
type P2 = [f64; 2];
const EPS: f64 = 1e-9;

impl Run<'_> {
    /// X sul diametro e U/W incrementali diventano le parole X e Z che il resto del lettore conosce (X sul raggio).
    pub(super) fn lathe_axes(&self, words: &mut Words) {
        let (u, abs, pp) = (self.unit(), self.core.modal.abs, self.core.ppos);
        let base = |k: usize| if abs && pp[k].is_finite() { pp[k] / u } else { 0.0 };
        words[li('X')] = words[li('X')].map(|v| v / 2.0).or(words[li('U')].map(|v| base(0) + v / 2.0));
        words[li('Z')] = words[li('Z')].or(words[li('W')].map(|v| base(2) + v));
        words[li('U')] = None;
        words[li('W')] = None;
    }

    /// G112 (Haas) o G12.1 (Fanuc): da qui X Y sono la punta nel pezzo (come il TCP), il mandrino è l'asse C. All'uscita
    /// (G113, G13.1) si torna a X sul raggio con C dove è.
    // shortcut: X sul diametro come nel resto del programma (Fanuc); se un controllo la vuole sul raggio, una regola del controllo.
    pub(super) fn set_xc(&mut self, on: bool) {
        if self.xc == on { return; }
        self.xc = on;
        let (p, c) = (self.core.ppos, self.core.rot[2].to_radians());
        let q = if on { [p[0] * c.cos(), p[0] * c.sin(), p[2]] } else { [p[0].hypot(p[1]), 0.0, p[2]] };
        if q[0].is_finite() { self.core.ppos = q; self.core.pos = self.core.out(q); }
        self.core.set_tcp(on);
        if on { self.core.set_modal(|m| m.live = true); self.core.use_rotary("C"); }
    }
    /// In G112 una retta o un arco del piano XY a tratti corti, con C all'angolo polare della fine di ognuno: la punta segue
    /// il pezzo e la macchina resta sui suoi assi X e C.
    pub(super) fn xc_move(&mut self, i: usize, words: &Words, target: [f64; 3]) {
        let (motion, a) = (self.motion, self.core.ppos);
        let a = [0, 1, 2].map(|k| if a[k].is_finite() { a[k] } else { target[k] });
        let b = [0, 1, 2].map(|k| if target[k].is_finite() { target[k] } else { a[k] });
        let mut pts: Vec<[f64; 3]> = vec![];
        if motion >= 2.0 {
            let u = self.unit();
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let cw = motion == 2.0;
            let c = match (words[li('R')], words[li('I')].or(words[li('J')])) {
                (Some(r), _) => {
                    let (r, d) = (r * u, dx.hypot(dy));
                    let h = (r * r - d * d / 4.0).max(0.0).sqrt() * if cw == (r > 0.0) { -1.0 } else { 1.0 } / d.max(1e-12);
                    [(a[0] + b[0]) / 2.0 - dy * h, (a[1] + b[1]) / 2.0 + dx * h]
                }
                _ => {
                    let (ci, cj) = (words[li('I')].unwrap_or(0.0) * u, words[li('J')].unwrap_or(0.0) * u);
                    if self.arc_absolute { [ci, cj] } else { [a[0] + ci, a[1] + cj] }
                }
            };
            let (a0, a1) = ((a[1] - c[1]).atan2(a[0] - c[0]), (b[1] - c[1]).atan2(b[0] - c[0]));
            let tau = std::f64::consts::TAU;
            let mut sweep = if cw { -(a0 - a1).rem_euclid(tau) } else { (a1 - a0).rem_euclid(tau) };
            if sweep.abs() < 1e-9 { sweep = if cw { -tau } else { tau }; }
            let rad = (a[0] - c[0]).hypot(a[1] - c[1]);
            let n = ((sweep.abs() * rad / 0.5).ceil() as usize).clamp(4, 2000);
            for k in 1..=n {
                let (f, t) = (k as f64 / n as f64, a0 + sweep * k as f64 / n as f64);
                pts.push([c[0] + rad * t.cos(), c[1] + rad * t.sin(), a[2] + (b[2] - a[2]) * f]);
            }
            if let Some(l) = pts.last_mut() { *l = b; }
        } else {
            // Passo: 1 mm e non più di ~2° attorno al centro (vicino all'asse C gira in fretta).
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l2 = dx * dx + dy * dy;
            let k = if l2 > 0.0 { (-(a[0] * dx + a[1] * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            let near = (a[0] + k * dx).hypot(a[1] + k * dy).max(0.5);
            let len = (l2 + (b[2] - a[2]).powi(2)).sqrt();
            let n = ((len / (0.035 * near).min(1.0)).ceil() as usize).clamp(1, 2000);
            pts.extend((1..=n).map(|k| { let f = k as f64 / n as f64; [0, 1, 2].map(|j| a[j] + (b[j] - a[j]) * f) }));
        }
        let (kind, code) = if motion == 0.0 { (RAPID, 0.0) } else { (FEED, motion) };
        for p in pts {
            let c = self.core.rot[2];
            if p[0].hypot(p[1]) > 1e-6 { self.core.rot[2] = c + (p[1].atan2(p[0]).to_degrees() - c + 180.0).rem_euclid(360.0) - 180.0; }
            self.core.line(i, kind, code, p);
        }
    }

    /// Cicli di foratura radiale con l'utensile motorizzato: Fanuc G87 (foratura), G88 (maschiatura), G89 (alesatura);
    /// Stazione `station` della torretta chiamata alla riga `line` con il commento `comment`: avviso se la torretta non
    /// l'ha o se un commento prima vi ha messo un altro utensile (il simulatore tiene il primo).
    pub(super) fn check_station(&mut self, line: usize, station: i64, comment: &str) {
        let positions = self.opts.lathe.map_or(0.0, |l| l.positions);
        if positions > 0.0 && station as f64 > positions {
            self.core.warn(&format!("station-{station}"), line, &trf!("T{0}: la torretta ha {1} posizioni, la stazione {0} non c'è", station, js::fmt(positions)));
        }
        let name = crate::gcode::describe_tool(station as f64, comment).name;
        if name.is_empty() { return; }
        match self.stations.get(&station) {
            Some(first) if first.to_lowercase() != name.to_lowercase() => {
                let first = first.clone();
                self.core.warn(&format!("same-station-{station}"), line, &trf!("Stazione {}: due utensili diversi, «{}» e poi «{}»; si simula il primo", station, first, name));
            }
            Some(_) => {}
            None => { self.stations.insert(station, name); }
        }
    }

    /// Haas G241–G249 e G195/G196.
    pub(super) fn radial_code(&self, c: f64) -> bool {
        self.lathe && if self.haas { (241.0..=249.0).contains(&c) || c == 195.0 || c == 196.0 } else { (87.0..=89.0).contains(&c) }
    }
    /// Un foro radiale: lungo X verso l'asse, alla Z e alla C dove si trova; X è il fondo. R è la quota del piano di
    /// partenza sul diametro (Haas) o la distanza dal livello iniziale (Fanuc). I movimenti sono nel piano G19, che
    /// la simulazione legge come utensile radiale.
    pub(super) fn radial_cycle(&mut self, i: usize, words: &Words, praw: &str, xyz: [Option<f64>; 3]) {
        let (code, u, pp) = (self.motion, self.unit(), self.core.ppos);
        let init = *self.cycle_init_z.get_or_insert(pp[0]);
        let r = match words[li('R')] { Some(v) => if self.haas { v * u / 2.0 } else { init + v * u }, None => self.cyc_r.unwrap_or(init) };
        let bottom = xyz[0].or(self.cyc_z).unwrap_or(r);
        (self.cyc_r, self.cyc_z) = (Some(r), Some(bottom));
        if let Some(q) = words[li('Q')] { self.cyc_q = (q * u).abs(); }
        if let Some(p) = words[li('P')] { self.cyc_p = if praw.contains('.') { p } else { p / 1000.0 }; }
        let (z, q, back) = (xyz[2].unwrap_or(pp[2]), self.cyc_q, if self.core.modal.retract == 98 { init.max(r) } else { r });
        let plane = self.core.modal.plane;
        self.core.set_modal(|m| { m.plane = 19; m.live = true; });
        let go = |s: &mut Self, kind: u8, x: f64| s.core.line(i, kind, code, [x, f64::NAN, z]);
        go(self, RAPID, init);
        go(self, RAPID, r);
        if (code == 243.0 || code == 87.0) && q > 0.0 {
            // Q minuscolo: al più 1000 tratti (vedi `Core::hole`).
            let (q, mut depth) = (q.max((r - bottom).abs() / 1000.0), r);
            for _ in 0..1000 {
                if depth <= bottom + EPS { break; }
                if depth < r { go(self, RAPID, depth + 0.5); }
                depth = bottom.max(depth - q);
                go(self, FEED, depth);
                if depth > bottom + EPS { go(self, RAPID, r); }
            }
        } else {
            go(self, FEED, bottom);
        }
        if [89.0, 242.0, 248.0, 249.0].contains(&code) && self.cyc_p > 0.0 { self.core.dwell(i, code, self.cyc_p, false); }
        if [88.0, 89.0, 195.0, 196.0, 245.0, 249.0].contains(&code) { go(self, FEED, r); }
        go(self, RAPID, back);
        self.core.set_modal(|m| m.plane = plane);
    }

    fn here(&self) -> P2 { let p = self.core.ppos; [if p[0].is_finite() { p[0] } else { 0.0 }, p[2]] }
    fn go(&mut self, i: usize, kind: u8, code: f64, p: P2) { self.core.line(i, kind, code, [p[0], f64::NAN, p[1]]); }

    /// Movimento di filettatura: F è il passo, quindi mm al giro anche con G98.
    pub(super) fn thread(&mut self, i: usize, code: f64, target: [f64; 3]) {
        let mode = std::mem::replace(&mut self.core.feed_mode, 95);
        self.core.line(i, FEED, code, target);
        self.core.feed_mode = mode;
    }

    /// Valore di un ciclo in mm: scritto senza punto decimale è in millesimi (P, Q, D in micron), come sui controlli.
    fn fine(&self, words: &Words, dec: &[bool; 26], l: char) -> Option<f64> {
        let v = words[li(l)]?;
        let as_written = dec[li(l)] || (self.opts.decimal == Decimal::Fanuc && DISTANCE.contains(l));
        Some(v * self.unit() * if as_written { 1.0 } else if self.core.modal.inch { 0.0001 } else { 0.001 })
    }

    /// G90 tornitura, G92 filettatura, G94 sfacciatura: quattro movimenti che tornano al punto di partenza. Modali:
    /// i blocchi dopo ripetono il ciclo con le sole quote che cambiano. `xyz`: parole del blocco, X già sul raggio.
    pub(super) fn lathe_simple(&mut self, i: usize, words: &Words, xyz: [Option<f64>; 3]) {
        let (code, u, s, abs) = (self.motion, self.unit(), self.here(), self.core.modal.abs);
        if let Some(x) = xyz[0] { self.lathe_mod[0] = Some(if abs { x } else { s[0] + x }); }
        if let Some(z) = xyz[2] { self.lathe_mod[1] = Some(if abs { z } else { s[1] + z }); }
        // Conicità: R (Fanuc), oppure I e K (Haas e Fanuc più vecchi).
        if let Some(r) = words[li('R')].or(words[li(if code == 94.0 { 'K' } else { 'I' })]) { self.lathe_mod[2] = Some(r * u); }
        let (x, z, r) = (self.lathe_mod[0].unwrap_or(s[0]), self.lathe_mod[1].unwrap_or(s[1]), self.lathe_mod[2].unwrap_or(0.0));
        let (first, back) = if code == 94.0 { ([s[0], z + r], [x, s[1]]) } else { ([x + r, s[1]], [s[0], z]) };
        self.go(i, RAPID, code, first);
        if code == 92.0 { self.thread(i, code, [x, f64::NAN, z]); } else { self.go(i, FEED, code, [x, z]); }
        self.go(i, if code == 92.0 { RAPID } else { FEED }, code, back);
        self.go(i, RAPID, code, s);
    }

    /// Cicli G70–G76. Scritti su due blocchi (Fanuc) il primo porta i parametri; lavora quello con il profilo (P Q) o
    /// con il punto di arrivo. Su un blocco solo (Haas, Fanuc più vecchi) i parametri sono D, I, K.
    pub(super) fn lathe_cycle(&mut self, i: usize, code: f64, words: &Words, dec: &[bool; 26]) {
        if self.in_profile { return; }
        let w = |l: char| words[li(l)];
        let works = if code <= 73.0 { w('P').is_some() && w('Q').is_some() } else { ['X', 'U', 'Z', 'W'].iter().any(|l| w(*l).is_some()) };
        if !works { self.lathe_first = Some((code, *words, *dec)); return; }
        let first = self.lathe_first.take().filter(|f| f.0 == code);
        let (u, s) = (self.unit(), self.here());
        // Parametri del primo blocco: quote come sono scritte, oppure in millesimi senza il punto decimale.
        let f1 = |l: char| first.as_ref().and_then(|f| f.1[li(l)]).map(|v| v * u);
        let f1_fine = |l: char| first.as_ref().and_then(|f| self.fine(&f.1, &f.2, l));

        if code >= 74.0 {
            let mut p = *words;
            self.lathe_axes(&mut p);
            let abs = self.core.modal.abs;
            let end = [p[li('X')].map_or(s[0], |v| v * u + if abs { 0.0 } else { s[0] }), p[li('Z')].map_or(s[1], |v| v * u + if abs { 0.0 } else { s[1] })];
            if code == 76.0 {
                // Due blocchi: P = passate di finitura (prime due cifre), Q = passata minima, R = sovrametallo; poi
                // P = altezza del filetto, Q = prima passata, R = conicità. Un blocco: K altezza, D prima passata, I conicità.
                let height = self.fine(words, dec, 'P').or(self.fine(words, dec, 'K')).unwrap_or(0.0).abs();
                let cut = self.fine(words, dec, 'Q').or(self.fine(words, dec, 'D')).unwrap_or(0.0).abs();
                let taper = self.fine(words, dec, 'R').or(self.fine(words, dec, 'I')).unwrap_or(0.0);
                let finish = first.as_ref().and_then(|f| f.1[li('P')]).map_or(1, |p| (js::round(p) as usize / 10000).clamp(1, 99));
                self.lathe_thread(i, end, taper, height, cut, f1_fine('Q').unwrap_or(0.0).abs(), f1_fine('R').unwrap_or(0.0).abs(), finish);
            } else {
                // G74: tratti lungo Z (Q o K) e spostamento in X (P o I). G75: tratti lungo X (P o I), spostamento in Z (Q o K).
                let along_z = self.fine(words, dec, 'Q').or(self.fine(words, dec, 'K')).unwrap_or(0.0).abs();
                let along_x = self.fine(words, dec, 'P').or(self.fine(words, dec, 'I')).unwrap_or(0.0).abs();
                let (peck, shift) = if code == 74.0 { (along_z, along_x) } else { (along_x, along_z) };
                self.lathe_peck(i, code, end, peck, shift, f1_fine('R').unwrap_or(0.0).abs());
            }
            return;
        }

        let Some((a, b)) = self.lathe_labels(i, code, words) else { return };
        if code == 70.0 {
            // Finitura: il profilo com'è scritto, con i suoi F e S, poi ritorno al punto di partenza.
            self.in_profile = true;
            self.run_lines(a, b);
            self.in_profile = false;
            self.go(i, RAPID, 70.0, s);
            return;
        }
        let profile = self.lathe_profile(a, b);
        // Dopo la sgrossatura il programma riprende dal blocco dopo il profilo.
        if b >= i { self.pc = b + 1; }
        if profile.is_empty() { self.core.warn(&format!("profile{i}"), i, tr("Profilo del ciclo senza movimenti: ciclo saltato")); return; }
        // Sovrametallo di finitura: U sul diametro, W lungo Z.
        let allow = [w('U').unwrap_or(0.0) * u / 2.0, w('W').unwrap_or(0.0) * u];
        if code == 73.0 {
            // Fanuc: G73 U W R (distanze in X e Z, numero di passate). Haas: I K D sul blocco del profilo.
            let shift = [f1('U').or(self.fine(words, dec, 'I')).unwrap_or(0.0), f1('W').or(self.fine(words, dec, 'K')).unwrap_or(0.0)];
            // Il numero di passate è un conteggio: se le quote senza punto sono in millesimi, torna intero.
            let passes = first.as_ref().and_then(|f| f.1[li('R')]).map(|r| if r.abs() < 1.0 { r * 1000.0 } else { r }).or(w('D')).unwrap_or(1.0);
            self.lathe_pattern(i, &profile, shift, (js::round(passes) as usize).clamp(1, 1000), allow);
            return;
        }
        // Profondità di passata: D sul blocco del profilo, oppure U (G71) o W (G72) del primo blocco. R = distacco.
        let mut depth = self.fine(words, dec, 'D').or(f1(if code == 71.0 { 'U' } else { 'W' })).unwrap_or(0.0).abs();
        if !(depth > 0.0) {
            self.core.warn(&format!("depth{i}"), i, tr("Ciclo di sgrossatura senza profondità di passata: uso 1 mm"));
            depth = 1.0;
        }
        self.lathe_rough(i, code, &profile, depth, f1('R').unwrap_or(0.5).abs(), allow);
    }

    /// Riga del blocco N cercata nell'ordine dato.
    fn find_n(&self, n: f64, mut order: impl Iterator<Item = usize>) -> Option<usize> {
        order.find(|&l| re!(r"(?i)^\s*(?:/\d?\s*)?N\s*(\d+(?:\.\d*)?)").captures(&self.lines[l]).is_some_and(|c| js::parse_float(&c[1]) == n))
    }

    /// Righe N(P)…N(Q) del profilo. I cicli di sgrossatura lo cercano dopo di sé, la finitura G70 prima: così un
    /// programma che riusa gli stessi numeri N per più profili prende quello giusto.
    fn lathe_labels(&mut self, i: usize, code: f64, words: &Words) -> Option<(usize, usize)> {
        let r = &self.ranges[self.frame.range];
        let (start, end) = (r.start, r.end);
        let (p, q) = (js::round(words[li('P')]?), js::round(words[li('Q')]?));
        let a = if code == 70.0 { self.find_n(p, (start..i).rev().chain(i + 1..end)) } else { self.find_n(p, (i + 1..end).chain(start..i)) };
        let found = a.and_then(|a| Some((a, self.find_n(q, a..end)?))).filter(|(a, b)| !(*a..=*b).contains(&i));
        if found.is_none() { self.core.warn(&format!("profile{i}"), i, tr("Profilo del ciclo non trovato: servono i blocchi N indicati da P e Q")); }
        found
    }

    fn run_lines(&mut self, a: usize, b: usize) {
        for l in a..=b {
            let block = self.block(l);
            if block.empty || block.header.is_some() || block.error.is_some() { continue; }
            if let Err(e) = self.step(&block, l) { self.core.warn(&format!("eval{l}"), l, &trf!("Riga non interpretata: {}", e)); }
        }
    }

    /// Profilo dei blocchi a…b come spezzata (gli archi sono corde). I blocchi sono eseguiti a parte: i movimenti
    /// vengono tolti e lo stato torna com'era, perché F e S scritti nel profilo valgono solo per la finitura G70.
    fn lathe_profile(&mut self, a: usize, b: usize) -> Vec<P2> {
        let c = &self.core;
        let (moves, arcs, events) = (c.moves.len(), c.arcs.len(), c.spindle_events.len());
        let saved = (c.pos, c.ppos, c.feed, c.feed_mode, c.modal.clone(), self.motion);
        self.in_profile = true;
        self.run_lines(a, b);
        self.in_profile = false;
        // Il primo blocco porta dal punto di partenza all'inizio del profilo: la spezzata comincia lì.
        let points = self.core.moves[moves..].iter().filter(|m| m.kind != DWELL).map(|m| [m.x1, m.z1]).collect();
        let c = &mut self.core;
        c.moves.truncate(moves);
        c.arcs.truncate(arcs);
        c.spindle_events.truncate(events);
        (c.pos, c.ppos, c.feed, c.feed_mode, c.modal, self.motion) = saved;
        points
    }

    /// G71 (passate lungo Z, profondità in X) e G72 (passate lungo X, profondità in Z): sgrossa fino al profilo
    /// spostato del sovrametallo, poi lo ripassa e torna al punto di partenza.
    fn lathe_rough(&mut self, i: usize, code: f64, profile: &[P2], depth: f64, back: f64, allow: P2) {
        let s = self.here();
        let (d, c) = if code == 71.0 { (0, 1) } else { (1, 0) }; // asse della profondità, asse del taglio
        let at = |dv: f64, cv: f64| if d == 0 { [dv, cv] } else { [cv, dv] };
        let q: Vec<P2> = profile.iter().map(|p| [p[0] + allow[0], p[1] + allow[1]]).collect();
        let (lo, hi) = q.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[d]), hi.max(p[d])));
        // Esterno: il profilo comincia sotto il punto di partenza e si scende. Interno: si sale. Se comincia alla stessa quota
        // vale il lato in cui si allontana di più.
        let first = profile[0][d] - s[d];
        let (below, above) = profile.iter().fold((0.0f64, 0.0f64), |(b, a), p| (b.max(s[d] - p[d]), a.max(p[d] - s[d])));
        let (dir, far) = if if first.abs() > EPS { first < 0.0 } else { below > above } { (-1.0, lo) } else { (1.0, hi) };
        let cdir = if q[q.len() - 1][c] < s[c] { -1.0 } else { 1.0 };
        // shortcut: profilo che torna indietro (tasche, tipo II): la sgrossatura si ferma alla prima parete e la tasca
        // resta alla ripassata del profilo; sgrossare le tasche quando serve un tempo ciclo fedele.
        if !q.windows(2).all(|w| w[1][d] >= w[0][d] - EPS) && !q.windows(2).all(|w| w[1][d] <= w[0][d] + EPS) {
            self.core.warn(&format!("pocket{i}"), i, tr("Profilo con tasche (tipo II): le tasche non sono sgrossate, solo ripassate lungo il profilo"));
        }
        // Senza una quota di partenza (nessuna Z prima del ciclo) non si sa da dove sgrossare: resta il profilo.
        if !s[d].is_finite() { self.core.warn(&format!("start{i}"), i, tr("Quota di partenza del ciclo sconosciuta: sgrossatura non simulata")); }
        // Profondità minuscola: al più 1000 passate, come in `Core::hole`.
        let (depth, mut level) = (depth.max((far - s[d]).abs() / 1000.0), s[d]);
        while !self.core.ended {
            level += dir * depth;
            // Con una quota NaN il confronto è falso: si esce.
            if !(dir * (far - level) >= EPS) { break; }
            // La passata finisce dove incontra per prima il profilo.
            let end = q.windows(2).filter(|w| (w[0][d] - level) * (w[1][d] - level) <= 0.0 && w[0][d] != w[1][d])
                .map(|w| w[0][c] + (level - w[0][d]) / (w[1][d] - w[0][d]) * (w[1][c] - w[0][c]))
                .min_by(|a, b| (cdir * a).total_cmp(&(cdir * b))).unwrap_or(q[q.len() - 1][c]);
            self.go(i, RAPID, code, at(level, s[c]));
            self.go(i, FEED, code, at(level, end));
            self.go(i, RAPID, code, at(level - dir * back, end - cdir * back));
            self.go(i, RAPID, code, at(level - dir * back, s[c]));
        }
        self.go(i, RAPID, code, q[0]);
        for p in &q[1..] { self.go(i, FEED, code, *p); }
        self.go(i, RAPID, code, s);
    }

    /// G73: il profilo ripetuto `passes` volte, ogni volta più vicino, da `shift` fino al solo sovrametallo.
    fn lathe_pattern(&mut self, i: usize, profile: &[P2], shift: P2, passes: usize, allow: P2) {
        let s = self.here();
        for k in 0..passes {
            let f = if passes > 1 { 1.0 - k as f64 / (passes - 1) as f64 } else { 0.0 };
            let off = [allow[0] + shift[0] * f, allow[1] + shift[1] * f];
            for (n, p) in profile.iter().enumerate() { self.go(i, if n == 0 { RAPID } else { FEED }, 73.0, [p[0] + off[0], p[1] + off[1]]); }
        }
        self.go(i, RAPID, 73.0, s);
    }

    /// G74 (tratti lungo Z, spostamento in X: foratura e gole frontali) e G75 (tratti lungo X, spostamento in Z: gole).
    /// Dopo ogni tratto l'utensile arretra di `back` per rompere il truciolo.
    fn lathe_peck(&mut self, i: usize, code: f64, end: P2, peck: f64, shift: f64, back: f64) {
        let s = self.here();
        let (p, o) = if code == 74.0 { (1, 0) } else { (0, 1) }; // asse dei tratti, asse dello spostamento
        let at = |pv: f64, ov: f64| if p == 0 { [pv, ov] } else { [ov, pv] };
        // Tratti minuscoli: al più 1000, come in `Core::hole`.
        let least = |v: f64, k: usize| if v > 0.0 { v.max((end[k] - s[k]).abs() / 1000.0) } else { v };
        let (peck, shift) = (least(peck, p), least(shift, o));
        let (dir, odir) = (if end[p] < s[p] { -1.0 } else { 1.0 }, if end[o] < s[o] { -1.0 } else { 1.0 });
        let mut side = s[o];
        while !self.core.ended {
            self.go(i, RAPID, code, at(s[p], side));
            let mut v = s[p];
            while dir * (end[p] - v) > EPS && !self.core.ended {
                v = if peck > 0.0 && dir * (end[p] - v) > peck + EPS { v + dir * peck } else { end[p] };
                self.go(i, FEED, code, at(v, side));
                if v != end[p] && back > 0.0 { self.go(i, RAPID, code, at(v - dir * back, side)); }
            }
            self.go(i, RAPID, code, at(s[p], side));
            if !(shift > 0.0) || odir * (end[o] - side) < EPS { break; }
            side = if odir * (end[o] - side) > shift + EPS { side + odir * shift } else { end[o] };
        }
        self.go(i, RAPID, code, s);
    }

    /// G76: filettatura a più passate fino a `end` (X = fondo del filetto). La profondità della passata n è
    /// `cut`·√n (sezione di truciolo costante), mai meno di `min` per passata; poi il sovrametallo e le finiture.
    /// shortcut: avanzamento radiale, senza l'angolo del fianco né lo smusso di uscita; contano per il truciolo, non
    /// per il percorso e i tempi.
    #[allow(clippy::too_many_arguments)]
    fn lathe_thread(&mut self, i: usize, end: P2, taper: f64, height: f64, cut: f64, min: f64, allow: f64, finish: usize) {
        let s = self.here();
        let out = if s[0] >= end[0] { 1.0 } else { -1.0 }; // filetto esterno: il fondo è verso l'asse
        let rough = height - allow;
        let mut depths = Vec::new();
        let mut d = 0.0;
        while cut > 0.0 && depths.len() < 1000 {
            d = (cut * ((depths.len() + 1) as f64).sqrt()).max(d + min);
            if d >= rough - EPS { break; }
            depths.push(d);
        }
        if allow > 0.0 && rough > 0.0 { depths.push(rough); }
        depths.extend(std::iter::repeat_n(height, finish));
        for d in depths {
            let x = end[0] + out * (height - d);
            self.go(i, RAPID, 76.0, [x + taper, s[1]]);
            self.thread(i, 76.0, [x, f64::NAN, end[1]]);
            self.go(i, RAPID, 76.0, [s[0], end[1]]);
            self.go(i, RAPID, 76.0, s);
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::gcode::{parse_program, LatheOptions, ParseOptions, Program, FEED, RAPID};
    use std::collections::BTreeMap;

    /// Cicli senza una Z di partenza o con passi minuscoli: la lettura finisce.
    #[test]
    fn cycles_with_missing_or_tiny_values_end() {
        let read = |body: &str| parse_program(&format!("O1\nT0101\nG96 S200 M3\n{body}\nM30\n"), "t.nc", ParseOptions { lathe: Some(LatheOptions { max_rpm: 4000.0, positions: 0.0 }), ..Default::default() });
        let p = read("G0 X100.\nG72 W2. R0.5\nG72 P10 Q20 U0.4 W0.1 F0.2\nN10 G0 X20. Z-1.\nG1 Z-10.\nN20 X90. Z-30.");
        assert!(p.warnings.iter().any(|w| w.message.starts_with("Quota di partenza")), "{:?}", p.warnings);
        for body in ["G0 X0 Z2.\nG74 R0\nG74 Z-50. Q0.0000000009 F0.1", "G0 X0 Z2.\nG74 X100. Z-50. P0.0000000001 Q0.0000000001 F0.1", "G0 X100. Z2.\nG75 R0\nG75 X100. Z-50. P1. Q0.0000000001 F0.1",
            "G0 X100. Z2.\nG71 U0.0000000001 R0\nG71 P10 Q20 U0.4 W0.1 F0.2\nN10 G0 X20.\nG1 Z-10.\nN20 X90. Z2."] { assert!(read(body).moves.len() < 3_000_000, "{body}"); }
    }

    /// Il programma parte da un punto noto (riga 0), così il primo movimento scritto nel test è il primo letto.
    #[test]
    fn c_axis_live_tools_and_polar_interpolation() {
        let text = &crate::samples::SAMPLES.iter().find(|s| s.id == "cflange").unwrap().text;
        let rotary = Some(vec![crate::nc::core::RotaryAxis { name: "C".into(), min: -360.0, max: 360.0, continuous: true }]);
        let p = parse_program(text, "c.nc", ParseOptions { lathe: Some(LatheOptions { max_rpm: 4000.0, positions: 0.0 }), control: Some("Haas NGC".into()), rotary, ..Default::default() });
        // Senza origini (qui) G28 resta dov'è; nell'app le origini ci sono.
        assert!(p.warnings.iter().all(|w| w.message.starts_with("G28")), "{:?}", p.warnings);
        assert_eq!(p.rotary_axes, ["C"]);
        // Tornitura a mandrino che gira (T1), poi fresa e punte a mandrino fermo (T5, T6, T7).
        for m in p.moves.iter().filter(|m| m.kind == FEED) { assert_eq!(m.modal.live, p.tools[m.tool as usize].hint.num > 1.0, "riga {}", m.line); }
        // Esagono in G112: le corse sono la punta nel pezzo, sui lati dell'esagono di apotema 25 (fresa Ø10 attorno a 40 su chiavi),
        // e a ogni tratto C è l'angolo polare della punta.
        let side_lines = text.lines().position(|l| l.starts_with("X57.735")).unwrap() + 1;
        let hex: Vec<_> = p.moves.iter().filter(|m| m.modal.tcp && (side_lines..side_lines + 6).contains(&m.line)).collect();
        assert!(hex.len() > 60, "{}", hex.len());
        for m in &hex {
            let side = (0..6).map(|k| { let a = (30.0 + 60.0 * k as f64).to_radians(); m.x1 * a.cos() + m.y1 * a.sin() }).fold(f64::MIN, f64::max);
            assert!((side - 25.0).abs() < 1e-3, "{m:?}");
            let c = m.y1.atan2(m.x1).to_degrees();
            assert!(((m.rot[2] - c).rem_euclid(360.0) + 1e-6) % 360.0 < 1e-5, "C {} punta {c}", m.rot[2]);
        }
        assert!((hex.last().unwrap().rot[2] - 360.0).abs() < 1e-6, "un giro intero, senza salti");
        // Quattro fori a r 15, uno per quadrante, con C a 0, 90, 180, 270.
        let holes: Vec<_> = p.moves.iter().filter(|m| m.kind == FEED && !m.modal.tcp && (m.z1 + 12.0).abs() < 1e-9).map(|m| (m.x1, crate::js::round(m.rot[2]))).collect();
        assert_eq!(holes, [(15.0, 0.0), (15.0, 90.0), (15.0, 180.0), (15.0, 270.0)]);
        // Quattro fori radiali G241 a Z−20, dal piano R Ø62 al fondo Ø40, con C a 45, 135, 225, 315.
        let radial: Vec<_> = p.moves.iter().filter(|m| m.kind == FEED && m.modal.radial()).map(|m| (m.x0, m.x1, m.z1, crate::js::round(m.rot[2]))).collect();
        assert_eq!(radial, [(31.0, 20.0, -20.0, 45.0), (31.0, 20.0, -20.0, 135.0), (31.0, 20.0, -20.0, 225.0), (31.0, 20.0, -20.0, 315.0)]);
    }

    #[test]
    fn radial_drilling_cycles() {
        // Fanuc G87: R è la distanza dal livello iniziale (r 30 − 3), X il fondo sul diametro; Q a tratti di 4 mm.
        let p = read("M5\nG0 X60. Z-10.\nG87 X30. R-3. Q4. F0.1\nG80\n");
        let feeds: Vec<_> = p.moves.iter().filter(|m| m.kind == FEED).map(|m| (m.x1, m.z1, m.modal.radial())).collect();
        assert_eq!(feeds, [(23.0, -10.0, true), (19.0, -10.0, true), (15.0, -10.0, true)]);
        assert_eq!(p.moves.last().map(|m| (m.x1, m.modal.radial())), Some((30.0, true)));
        // Q minuscolo: il ciclo finisce comunque, in 1000 tratti fino al fondo, radiale e assiale.
        for prog in ["M5\nG0 X60. Z-10.\nG87 X30. R-3. Q0.000000000001 F0.1\nG80\n", "G0 X0. Z5.\nG83 Z-12. R2. Q0.000000000001 F0.1\nG80\n"] {
            let p = read(prog);
            let feeds: Vec<_> = p.moves.iter().filter(|m| m.kind == FEED).collect();
            assert_eq!(feeds.len(), 1000);
            assert!(feeds.last().is_some_and(|m| (m.x1 - 15.0).abs() < 1e-9 || (m.z1 + 12.0).abs() < 1e-9));
        }
    }

    fn read(text: &str) -> Program {
        parse_program(&format!("G0 X200. Z100.\n{text}"), "tornio.nc", ParseOptions { lathe: Some(LatheOptions { max_rpm: 4000.0, positions: 0.0 }), control: Some("Fanuc".into()), ..Default::default() })
    }
    /// Movimenti come (tipo, X sul raggio, Z) arrotondati al micron.
    fn path(p: &Program) -> Vec<(u8, f64, f64)> {
        let r = |v: f64| (v * 1000.0).round() / 1000.0;
        p.moves.iter().map(|m| (m.kind, r(m.x1), r(m.z1))).collect()
    }
    fn near(a: f64, b: f64) -> bool { (a - b).abs() < 0.01 }

    /// Barenatura con l'ultimo punto alla X di partenza, o appena oltre: si sgrossa verso l'esterno. Lo stesso al contrario.
    #[test]
    fn roughing_side_ignores_the_return_to_the_start() {
        for (start, first, end, u, levels) in [(29.0, 40.0, 29.0, -0.4, vec![16.5, 18.5]), (29.0, 40.0, 28.0, -0.4, vec![16.5, 18.5]), (44.0, 34.0, 44.0, 0.4, vec![20.0, 18.0]), (44.0, 34.0, 45.0, 0.4, vec![20.0, 18.0]),
            // Conta da che parte comincia il profilo, non dove finisce: un esterno che parte sotto il diametro finale, un foro con l'ultimo punto sotto.
            (50.0, 40.0, 80.0, 0.4, vec![23.0, 21.0]), (28.0, 34.0, 20.0, -0.4, vec![16.0])] {
            let p = read(&format!("G0 X{start}. Z2.\nG71 U2. R0.5\nG71 P100 Q200 U{u} W0.1 F0.2\nN100 G0 X{first}.\nG1 Z-20. F0.1\nN200 X{end}.\n"));
            let rough: Vec<f64> = p.moves.iter().filter(|m| m.kind == FEED && m.x0 == m.x1).map(|m| m.x1).collect();
            assert!(rough.len() == levels.len() + 1 && rough.iter().zip(&levels).all(|(a, b)| near(*a, *b)), "X{start} → X{end}: {rough:?}");
        }
    }

    #[test]
    fn diameter_words_tools_and_feeds() {
        let p = read("O1000\nG21 G40 G99\nT0101 (CNMG SGROSSATORE)\nG50 S2500\nG96 S200 M3\nG0 X50. Z2.\nG1 Z-10. F0.2\nU10. W-5.\nG3 X70. Z-20. R5.\nG0 X50. Z0.\nG1 X20. F0.1\nX0.\nG97 S1000\nG98 G1 Z-1. F100.\nT0100\nM30\n");
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        // T0101 è l'utensile 1 e il cambio avviene senza M6; T0100 toglie solo il correttore.
        assert_eq!((p.tools.len(), p.tools[0].hint.num), (1, 1.0));
        let m = &p.moves;
        // X sul diametro: X50 è il raggio 25. U e W sono incrementali, U sul diametro. La Y resta sull'asse.
        assert_eq!(path(&p)[..3], [(RAPID, 25.0, 2.0), (FEED, 25.0, -10.0), (FEED, 30.0, -15.0)]);
        assert!(m.iter().all(|m| m.y0 == 0.0 && m.y1 == 0.0 && m.modal.plane == 18));
        // G3 nel piano ZX: raccordo convesso di raggio 5 con centro (X30, Z-20).
        let arc: Vec<_> = m.iter().filter(|m| m.code == 3.0).collect();
        assert!(arc.len() > 2 && arc.iter().all(|m| near((m.x1 - 30.0).hypot(m.z1 + 20.0), 5.0) && m.x1 >= 30.0 && m.z1 >= -20.0));
        assert_eq!((arc.last().unwrap().x1, arc.last().unwrap().z1), (35.0, -20.0));
        // G96 S200 con G99: a Ø50 sono 1273 giri/min, quindi F0.2 = 254,6 mm/min.
        assert!(near(m[1].feed, 0.2 * 200_000.0 / (std::f64::consts::PI * 50.0)) && m[1].modal.css);
        // Sfacciatura: giri al raggio medio (Ø35 → 1819), poi il limite di G50 S2500 verso il centro.
        let face: Vec<_> = m.iter().filter(|m| m.line >= 11 && m.line <= 12).collect();
        assert!(near(face[0].feed, 0.1 * 200_000.0 / (std::f64::consts::PI * 35.0)) && near(face[1].feed, 250.0), "{} {}", face[0].feed, face[1].feed);
        // G97 e G98: giri fissi e mm/min.
        let last = m.last().unwrap();
        assert!(last.feed == 100.0 && !last.modal.css && last.modal.spindle == 1000.0);
    }

    #[test]
    fn simple_cycles_are_modal() {
        let p = read("G97 S500 M3\nG0 X60. Z2.\nG90 X50. Z-30. F0.2\nX46.\nG0 X60. Z2.\nG94 X20. Z-2. F0.15\nG0 X32. Z5.\nG92 X29.4 Z-20. F1.5\nX29.\nG1 X40. F0.1\n");
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        let m = path(&p);
        assert_eq!(m[1..9], [
            (RAPID, 25.0, 2.0), (FEED, 25.0, -30.0), (FEED, 30.0, -30.0), (RAPID, 30.0, 2.0),
            (RAPID, 23.0, 2.0), (FEED, 23.0, -30.0), (FEED, 30.0, -30.0), (RAPID, 30.0, 2.0),
        ]);
        assert_eq!(m[9..13], [(RAPID, 30.0, -2.0), (FEED, 10.0, -2.0), (FEED, 10.0, 2.0), (RAPID, 30.0, 2.0)]);
        assert_eq!(m[14..18], [(RAPID, 14.7, 5.0), (FEED, 14.7, -20.0), (RAPID, 16.0, -20.0), (RAPID, 16.0, 5.0)]);
        assert_eq!(m[18..], [(RAPID, 14.5, 5.0), (FEED, 14.5, -20.0), (RAPID, 16.0, -20.0), (RAPID, 16.0, 5.0), (FEED, 20.0, 5.0)]);
        // Filettatura: F è il passo, 1,5 mm al giro a 500 giri.
        assert_eq!((p.moves[15].feed, p.moves[15].code), (750.0, 92.0));
    }

    #[test]
    fn roughing_follows_the_profile_then_finishing() {
        let text = "G97 S1000 M3\nG0 X52. Z2.\nG71 U2. R0.5\nG71 P10 Q20 U0.4 W0.1 F0.25\nN10 G0 X20.\nG1 Z-10. F0.1\nX40. Z-20.\nN20 X50.\nG70 P10 Q20\nG0 X100. Z50.\n";
        let p = read(text);
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        let m = path(&p);
        // Sette passate da X48 a X24 (sul diametro), ognuna fino al profilo spostato del sovrametallo.
        let cuts: Vec<_> = (0..7).map(|k| m[1 + 4 * k + 1]).collect();
        assert_eq!(cuts, [(FEED, 24.0, -19.9), (FEED, 22.0, -19.9), (FEED, 20.0, -19.7), (FEED, 18.0, -17.7), (FEED, 16.0, -15.7), (FEED, 14.0, -13.7), (FEED, 12.0, -11.7)]);
        assert_eq!(m[1..5], [(RAPID, 24.0, 2.0), (FEED, 24.0, -19.9), (RAPID, 24.5, -19.4), (RAPID, 24.5, 2.0)]);
        // Ripassata del profilo con il sovrametallo e ritorno; F0.1 del profilo non vale in sgrossatura.
        assert_eq!(m[29..34], [(RAPID, 10.2, 2.1), (FEED, 10.2, -9.9), (FEED, 20.2, -19.9), (FEED, 25.2, -19.9), (RAPID, 26.0, 2.0)]);
        assert!(p.moves[1..34].iter().all(|m| m.code == 71.0 && m.line == 4 && (m.kind == RAPID || m.feed == 250.0)));
        // Il profilo non è eseguito tra G71 e G70; G70 lo percorre com'è scritto, con il suo F, e torna alla partenza.
        assert_eq!(m[34..], [(RAPID, 10.0, 2.0), (FEED, 10.0, -10.0), (FEED, 20.0, -20.0), (FEED, 25.0, -20.0), (RAPID, 26.0, 2.0), (RAPID, 50.0, 50.0)]);
        assert_eq!((p.moves[35].feed, p.moves[35].line), (100.0, 6));

        // Interno: il profilo sta sopra il punto di partenza e le passate salgono. D = profondità su un blocco solo.
        let bore = read("G97 S1000 M3\nG0 X16. Z2.\nG71 P10 Q20 U-0.4 W0.1 D2. F0.2\nN10 G0 X40.\nG1 Z-10.\nX30. Z-15.\nN20 X18.\n");
        let b = path(&bore);
        assert_eq!(b[1..3], [(RAPID, 10.0, 2.0), (FEED, 10.0, -14.9)]);
        // Cinque passate (X20…X36): tre arrivano allo spallamento a Z-14,9, due si fermano prima sul cono.
        let cuts: Vec<_> = (0..5).map(|k| b[1 + 4 * k + 1]).collect();
        assert_eq!(cuts, [(FEED, 10.0, -14.9), (FEED, 12.0, -14.9), (FEED, 14.0, -14.9), (FEED, 16.0, -13.7), (FEED, 18.0, -11.7)]);
        assert_eq!(b[21..], [(RAPID, 19.8, 2.1), (FEED, 19.8, -9.9), (FEED, 14.8, -14.9), (FEED, 8.8, -14.9), (RAPID, 8.0, 2.0)]);

        // Tasche e profili mancanti: avviso, mai un blocco.
        let pocket = read("G97 S1000 M3\nG0 X52. Z2.\nG71 U2. R0.5\nG71 P10 Q20 F0.2\nN10 G0 X30.\nG1 Z-10.\nX20. Z-15.\nZ-20.\nN20 X50.\n");
        assert!(pocket.warnings.iter().any(|w| w.message.contains("tasche")));
        let lost = read("G0 X52. Z2.\nN10 G70 P10 Q20\nN20 G1 X40. F0.1\nG71 P70 Q80 D1.\n");
        assert_eq!(lost.warnings.iter().filter(|w| w.message.contains("non trovato")).count(), 2);
    }

    #[test]
    fn facing_and_pattern_roughing() {
        let face = read("G97 S1000 M3\nG0 X62. Z2.\nG72 W2. R0.5\nG72 P30 Q40 F0.2\nN30 G0 Z-6.\nG1 X40.\nN40 Z0.\n");
        assert!(face.warnings.is_empty(), "{:?}", face.warnings);
        let m = path(&face);
        assert_eq!(m[1..5], [(RAPID, 31.0, 0.0), (FEED, 20.0, 0.0), (RAPID, 20.5, 0.5), (RAPID, 31.0, 0.5)]);
        assert_eq!(m[13..], [(RAPID, 31.0, -6.0), (FEED, 20.0, -6.0), (FEED, 20.0, 0.0), (RAPID, 31.0, 2.0)]);

        let rep = read("G97 S1000 M3\nG0 X60. Z5.\nG73 U4. W2. R3\nG73 P50 Q60 U0.4 W0.1 F0.2\nN50 G0 X20. Z1.\nG1 Z-10.\nN60 X40. Z-20.\n");
        assert!(rep.warnings.is_empty(), "{:?}", rep.warnings);
        let m = path(&rep);
        assert_eq!(m[1..4], [(RAPID, 14.2, 3.1), (FEED, 14.2, -7.9), (FEED, 24.2, -17.9)]);
        assert_eq!(m[7..], [(RAPID, 10.2, 1.1), (FEED, 10.2, -9.9), (FEED, 20.2, -19.9), (RAPID, 30.0, 5.0)]);
    }

    #[test]
    fn peck_groove_and_thread_cycles() {
        let drill = read("G97 S1000 M3\nG0 X0. Z3.\nG74 R1.\nG74 Z-20. Q8000 F0.1\n");
        assert!(drill.warnings.is_empty(), "{:?}", drill.warnings);
        assert_eq!(path(&drill)[1..], [(FEED, 0.0, -5.0), (RAPID, 0.0, -4.0), (FEED, 0.0, -13.0), (RAPID, 0.0, -12.0), (FEED, 0.0, -20.0), (RAPID, 0.0, 3.0)]);

        let groove = read("G97 S1000 M3\nG0 X52. Z-10.\nG75 R0.5\nG75 X40. Z-16. P3000 Q2500 F0.08\n");
        let m = path(&groove);
        assert_eq!(m[1..5], [(FEED, 23.0, -10.0), (RAPID, 23.5, -10.0), (FEED, 20.0, -10.0), (RAPID, 26.0, -10.0)]);
        let plunges: Vec<f64> = m.iter().filter(|m| m.0 == FEED && m.1 == 20.0).map(|m| m.2).collect();
        assert_eq!((plunges, *m.last().unwrap()), (vec![-10.0, -12.5, -15.0, -16.0], (RAPID, 26.0, -10.0)));

        let thread = read("G97 S800 M3\nG0 X32. Z5.\nG76 P020060 Q100 R0.05\nG76 X28.2 Z-25. P900 Q400 F1.5\n");
        assert!(thread.warnings.is_empty(), "{:?}", thread.warnings);
        let m = path(&thread);
        // Passate a 0,4·√n fino al sovrametallo di 0,05, poi due finiture sul fondo (X28,2 sul diametro).
        let roots: Vec<f64> = m.iter().filter(|m| m.0 == FEED).map(|m| m.1).collect();
        assert_eq!(roots, [14.6, 14.434, 14.307, 14.2, 14.15, 14.1, 14.1]);
        assert_eq!(m[1..5], [(RAPID, 14.6, 5.0), (FEED, 14.6, -25.0), (RAPID, 16.0, -25.0), (RAPID, 16.0, 5.0)]);
        assert_eq!(thread.moves[2].feed, 1200.0);
        // Foratura G83 su un tornio Fanuc: R è la distanza dal piano iniziale (Z5 − 3 = Z2), non una quota.
        let hole = read("G97 S1000 M3\nG0 X0. Z5.\nG83 Z-20. R-3. Q5. F0.1\nG80\n");
        let h = path(&hole);
        assert_eq!((h[1], h.iter().map(|m| m.2).fold(f64::INFINITY, f64::min), *h.last().unwrap()), ((RAPID, 0.0, 2.0), -20.0, (RAPID, 0.0, 5.0)));
        // Su un blocco solo (Haas): K altezza, D prima passata.
        let haas = read("G97 S800 M3\nG0 X32. Z5.\nG76 X28.2 Z-25. K0.9 D0.4 F1.5\n");
        assert_eq!(path(&haas).iter().filter(|m| m.0 == FEED).count(), 6);
    }

    /// Un programma intero come lo scrive un tornitore: sfacciatura, sgrossatura e finitura del profilo, gola, filetto.
    const SHAFT: &str = r"%
O2001 (ALBERINO PROVA)
(GREZZO D50 L100)
G21 G40 G99
G28 U0 W0
(SFACCIATURA E SGROSSATURA)
T0101 (SGROSSATORE CNMG 120408)
G50 S3000
G96 S180 M3
G0 X54. Z2. M8
G94 X-1.6 Z0. F0.2
G0 X52. Z2.
G71 U2. R0.5
G71 P100 Q200 U0.4 W0.1 F0.3
N100 G0 X16.
G1 Z0. F0.12
X20. Z-2.
Z-20.
X28.
G3 X36. Z-24. R4.
G1 Z-40.
X44. Z-48.
Z-60.
N200 X52.
G28 U0 W0
T0303 (FINITORE DNMG 150404)
G96 S220 M3
G0 X52. Z2.
G70 P100 Q200
G28 U0 W0
T0505 (TRONCATORE GOLA 3MM)
G97 S800 M3
G0 X38. Z-34.
G75 R0.5
G75 X30. Z-32. P2000 Q2000 F0.06
G28 U0 W0
T0707 (FILETTATORE 60 GRADI)
G97 S1000 M3
G0 X24. Z4.
G76 P020060 Q100 R0.05
G76 X17.546 Z-17. P1227 Q400 F2.
G28 U0 W0
M9
M5
M30
%
";

    /// Stazioni: una che la torretta a 4 posizioni non ha, e la stessa stazione con due utensili; lo stesso utensile
    /// con un altro correttore (T0102) va bene.
    #[test]
    fn turret_stations_are_checked() {
        let text = "T0101 (SGROSSATORE CNMG)\nG0 X50. Z2.\nT0505 (TRONCATORE)\nG0 X50. Z2.\nT0102 (SGROSSATORE CNMG)\nG0 X50. Z2.\nT0101 (PUNTA D10)\nG0 X0. Z2.\n";
        let p = parse_program(text, "t.nc", ParseOptions { lathe: Some(LatheOptions { max_rpm: 4000.0, positions: 4.0 }), control: Some("Fanuc".into()), ..Default::default() });
        let w: Vec<(usize, &str)> = p.warnings.iter().map(|w| (w.line, w.message.as_str())).collect();
        assert_eq!(w.len(), 2, "{w:?}");
        assert!(w[0].0 == 2 && w[0].1.contains("4 posizioni"), "{w:?}");
        assert!(w[1].0 == 6 && w[1].1.contains("«Sgrossatore cnmg» e poi «Punta d10»"), "{w:?}");
    }

    #[test]
    fn whole_program_reads_clean() {
        let origins = BTreeMap::from([("G54".to_string(), [-165.0, 0.0, -595.0])]);
        let p = parse_program(SHAFT, "alberino.nc", ParseOptions { lathe: Some(LatheOptions { max_rpm: 4000.0, positions: 0.0 }), control: Some("Fanuc".into()), origins: Some(origins), ..Default::default() });
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        assert_eq!(p.tools.iter().map(|t| (t.hint.num, t.hint.name.as_str())).collect::<Vec<_>>(), [(1.0, "Sgrossatore cnmg 120408"), (3.0, "Finitore dnmg 150404"), (5.0, "Troncatore gola 3mm"), (7.0, "Filettatore 60 gradi")]);
        assert_eq!((p.operations.len(), p.moves.len(), p.operations[0].name.as_str()), (4, 151, "Sfacciatura e sgrossatura"));
        // La barra dal commento GREZZO D50 L100: faccia a +1 (Z0 sfacciata dalla G94), 100 mm verso il mandrino.
        let bar = crate::setup::lathe_stock(&p);
        assert_eq!((bar.min, bar.max), ([-25.0, -25.0, -99.0], [25.0, 25.0, 1.0]));
        // Nessun avanzamento fuori dal pezzo: dentro Ø52,4, tra Z-60 e il punto di attacco del filetto.
        assert!(p.moves.iter().filter(|m| m.kind == FEED).all(|m| m.x1 >= -0.8 && m.x1 <= 26.2 + 1e-9 && m.z1 >= -60.0 - 1e-9 && m.z1 <= 2.0));
        // La finitura arriva sul profilo: Ø20, Ø36 e Ø44 alle loro quote.
        let finish: Vec<_> = path(&p)[p.operations[1].start_move..p.operations[1].end_move].to_vec();
        for q in [(FEED, 10.0, -20.0), (FEED, 18.0, -40.0), (FEED, 22.0, -60.0)] { assert!(finish.contains(&q), "{q:?}"); }
    }

    #[test]
    fn profile_labels_with_minimum_units() {
        // Haas con le quote senza punto in unità minime: P100 Q200 restano i blocchi N del profilo.
        let text = "G0 X54. Z2.\nG71 P100 Q200 U0.4 W0.1 D2. F0.3\nN100 G0 X20.\nG1 Z-20. F0.1\nN200 X54.\nG70 P100 Q200\n";
        let p = parse_program(text, "h.nc", ParseOptions { lathe: Some(LatheOptions::default()), control: Some("Haas NGC".into()), decimal: crate::gcode::Decimal::Fanuc, ..Default::default() });
        assert!(p.warnings.iter().all(|w| !w.message.contains("Profilo")), "{:?}", p.warnings);
        assert!(path(&p).contains(&(FEED, 10.0, -20.0)), "{:?}", path(&p));
    }

    #[test]
    fn tool_change_pause_in_the_timeline() {
        let text = "G0 X100. Z50.\nT0101\nG0 X40. Z2.\nT0202\nG0 X60. Z2.\nM30\n";
        let read = |change| parse_program(text, "t.nc", ParseOptions { lathe: Some(LatheOptions::default()), change_time: change, ..Default::default() });
        let (a, b) = (read(None), read(Some(1.5)));
        assert_eq!(b.operations.len(), 2);
        assert!((b.stats.total_time - a.stats.total_time - 3.0).abs() < 1e-9);
        // La seconda operazione parte 1,5 s dopo la fine della prima; nella pausa la torretta è ferma col nuovo utensile.
        let k = b.operations[1].start_move;
        let m = &b.moves[k];
        assert!((m.t0 - b.moves[k - 1].t1 - 1.5).abs() < 1e-9 && (b.operations[1].t0 - m.t0).abs() < 1e-9);
        let p = crate::gcode::pose_at(&b, m.t0 - 0.7).unwrap();
        assert_eq!((p.index, p.x, p.z, m.tool), (k, m.x0, m.z0, 1));
    }

    #[test]
    fn reference_return_and_mill_reading_unchanged() {
        // G28 U0 W0: ritorno allo zero macchina dei due assi, con l'origine del tornio piano.
        let options = ParseOptions { lathe: Some(LatheOptions::default()), origins: Some(BTreeMap::from([("G54".to_string(), [-165.0, 0.0, -595.0])])), ..Default::default() };
        let p = parse_program("G0 X40. Z2.\nG28 U0 W0\n", "t.nc", options);
        assert_eq!(*path(&p).last().unwrap(), (RAPID, 165.0, 595.0));
        // Un programma da fresa (M6) su un tornio: lo si dice.
        let m6 = parse_program("T1 M6\nG0 X10. Y5. Z2.\n", "f.nc", ParseOptions { lathe: Some(LatheOptions::default()), ..Default::default() });
        assert!(m6.warnings.iter().any(|w| w.message.contains("sembra da fresa")));
        // Senza tornio gli stessi codici restano quelli delle frese: X non dimezzata, G90 assoluto.
        let mill = parse_program("G90 G0 X50. Y0 Z2.\nG1 Z-1. F100.\n", "f.nc", ParseOptions::default());
        assert_eq!((mill.moves[0].x1, mill.moves[0].modal.plane, mill.moves.len()), (50.0, 17, 2));
        // Un programma non ISO su un tornio: lo si dice.
        let other = parse_program("0 BEGIN PGM A MM\n1 L X+10 Y+0 Z+5 FMAX\n2 END PGM A MM\n", "a.h", ParseOptions { lathe: Some(LatheOptions::default()), ..Default::default() });
        assert!(other.warnings.iter().any(|w| w.message.contains("Tornio")));
    }
}
