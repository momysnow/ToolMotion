//! La finestra Impostazioni: lingua e aspetto. Una scelta vale subito; «Chiudi» non deve confermare nulla.

use egui::{Context, Id};
use tm_nc::i18n::{self, LANGS, tr};

use crate::App;
use crate::forms::{self, Btn, Modal};
use crate::ui::{self, Cx, Seg};

impl App {
    pub fn open_settings(&mut self) {
        // I nomi delle lingue sono scritti nella loro: per il cinese servono i suoi caratteri.
        ui::install_fonts(&self.ctx, true);
        self.push_window(crate::windows::Win::Settings);
    }

    /// Lingua di tutta l'interfaccia, da subito e per i prossimi avvii.
    pub fn set_language(&mut self, l: i18n::Lang) {
        if l == i18n::lang() { return; }
        i18n::set_lang(l);
        self.s.store.set("language", LANGS[l as usize].1);
        #[cfg(target_os = "macos")]
        if let Some(m) = &mut self.native_menu { m.retranslate(); }
        self.s.retranslate();
        self.retranslated();
    }

    pub fn settings_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool) -> bool {
        let m = Modal { title: tr("Impostazioni"), subtitle: None, width: 440.0, height: 0.0, foot: true, side: None };
        let (mut answer, mut language, mut theme) = (None, None, None);
        let now = LANGS.iter().position(|l| l.0 == i18n::lang()).unwrap_or(0);
        let look = match self.prefs.theme.as_deref() { None => 0, Some("dark") => 2, Some(_) => 1 };
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| {
                let r = f.row(tr("Lingua"), None);
                let names: Vec<String> = LANGS.iter().map(|l| l.2.to_string()).collect();
                language = self.select(f.ui, cx, r, id.with("language"), &names, now, true);
                let r = f.row(tr("Aspetto"), None);
                theme = ui::segmented(f.ui, cx, r, "settings-theme", &[Seg::Text(tr("Sistema")), Seg::Text(tr("Chiaro")), Seg::Text(tr("Scuro"))], look, 12.0);
            });
            answer = forms::foot_buttons(ui, cx, foot.unwrap(), id, &[(tr("Chiudi"), Btn::Primary, true)]).0;
        });
        if let Some(i) = language { self.set_language(LANGS[i].0); }
        if let Some(i) = theme { self.set_theme([None, Some("light"), Some("dark")][i]); }
        !(closed || answer.is_some() || (top && ctx.input(|i| i.key_pressed(egui::Key::Enter))))
    }
}
