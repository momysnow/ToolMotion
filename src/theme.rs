//! I colori di ToolMotion, presi uno a uno dai fogli di stile della prima versione
//! (`:root` e `[data-theme="dark"]`) e dal tema dell'editor.

use egui::Color32;

pub fn hex(rgb: u32) -> Color32 {
    Color32::from_rgb((rgb >> 16) as u8, (rgb >> 8) as u8, rgb as u8)
}

fn rgba(r: u8, g: u8, b: u8, a: f32) -> Color32 {
    Color32::from_rgba_unmultiplied(r, g, b, (a * 255.0).round() as u8)
}

/// Il colore del codice per classe di token (`--tk-*`).
pub struct Tokens {
    pub comment: Color32,
    pub n: Color32,
    pub g: Color32,
    pub m: Color32,
    pub t: Color32,
    pub f: Color32,
    pub axis: Color32,
    pub num: Color32,
    pub ij: Color32,
    pub p: Color32,
    pub sym: Color32,
}

pub struct Pal {
    pub dark: bool,
    pub accent: Color32,
    pub accent_strong: Color32,
    pub accent_soft: Color32,
    pub bg_side: Color32,
    pub bg_content: Color32,
    pub bg_elevated: Color32,
    pub vp_top: Color32,
    pub vp_bottom: Color32,
    pub text: Color32,
    pub text2: Color32,
    pub text3: Color32,
    pub sep: Color32,
    pub sep_strong: Color32,
    pub fill: Color32,
    pub fill_hover: Color32,
    pub fill2: Color32,
    pub on_accent: Color32,
    pub accent_softer: Color32,
    pub seg_on: Color32,
    pub seg_shadow: Color32,
    pub glass: Color32,
    pub glass_border: Color32,
    pub shadow: Color32,
    pub red: Color32,
    pub orange: Color32,
    pub green: Color32,
    pub tk: Tokens,
    /// Editor: numeri di riga, riga attiva, riga del cursore, testo dei suggerimenti in linea.
    pub line_num: Color32,
    pub line_num_active: Color32,
    pub line_highlight: Color32,
    pub lens: Color32,
}

/// I colori dei marcatori utensile (`.tm-c0` … `.tm-c9`), gli stessi nel tema chiaro e scuro.
pub const TOOL_COLORS: [u32; 10] = [0x0a84ff, 0xff9f0a, 0x30d158, 0xbf5af2, 0x64d2ff, 0xffd60a, 0x5e5ce6, 0x66d4cf, 0xac8e68, 0xff6482];

pub fn tool_color(i: usize) -> Color32 {
    hex(TOOL_COLORS[i % TOOL_COLORS.len()])
}

pub fn light() -> Pal {
    Pal {
        dark: false,
        accent: hex(0x2a9fd8),
        accent_strong: hex(0x1479ab),
        accent_soft: rgba(42, 159, 216, 0.13),
        bg_side: hex(0xf3f3f5),
        bg_content: hex(0xffffff),
        bg_elevated: hex(0xffffff),
        vp_top: hex(0xfbfbfd),
        vp_bottom: hex(0xe4e6ea),
        text: hex(0x1d1d1f),
        text2: hex(0x6e6e73),
        text3: hex(0xa1a1a6),
        sep: rgba(0, 0, 0, 0.08),
        sep_strong: rgba(0, 0, 0, 0.13),
        fill: rgba(118, 118, 128, 0.12),
        fill_hover: rgba(118, 118, 128, 0.16),
        fill2: rgba(118, 118, 128, 0.08),
        on_accent: hex(0xffffff),
        accent_softer: rgba(42, 159, 216, 0.07),
        seg_on: hex(0xffffff),
        seg_shadow: rgba(0, 0, 0, 0.12),
        glass: rgba(255, 255, 255, 0.72),
        glass_border: rgba(0, 0, 0, 0.07),
        shadow: rgba(0, 0, 0, 0.10),
        red: hex(0xff3b30),
        orange: hex(0xff9500),
        green: hex(0x34c759),
        tk: Tokens {
            comment: hex(0x6c7986),
            n: hex(0xaeaeb2),
            g: hex(0xad3da4),
            m: hex(0x804fb8),
            t: hex(0x248a3d),
            f: hex(0xc65d07),
            axis: hex(0x1d1d1f),
            num: hex(0x1c49c9),
            ij: hex(0x0f6fa0),
            p: hex(0x6e6e73),
            sym: hex(0xc41a16),
        },
        line_num: hex(0xb9b9be),
        line_num_active: hex(0x6e6e73),
        line_highlight: rgba(0, 0, 0, 6.0 / 255.0),
        lens: hex(0x8e8e93),
    }
}

pub fn dark() -> Pal {
    Pal {
        dark: true,
        accent: hex(0x5ac2ef),
        accent_strong: hex(0x8fd8f5),
        accent_soft: rgba(114, 201, 238, 0.18),
        bg_side: hex(0x212124),
        bg_content: hex(0x1a1a1c),
        bg_elevated: hex(0x2c2c2f),
        vp_top: hex(0x2a2b2f),
        vp_bottom: hex(0x151618),
        text: hex(0xf5f5f7),
        text2: hex(0x98989f),
        text3: hex(0x636368),
        sep: rgba(255, 255, 255, 0.07),
        sep_strong: rgba(255, 255, 255, 0.12),
        fill: rgba(118, 118, 128, 0.24),
        fill_hover: rgba(118, 118, 128, 0.32),
        fill2: rgba(118, 118, 128, 0.14),
        on_accent: hex(0x06222f),
        accent_softer: rgba(114, 201, 238, 0.09),
        seg_on: hex(0x636366),
        seg_shadow: rgba(0, 0, 0, 0.4),
        glass: rgba(38, 38, 42, 0.72),
        glass_border: rgba(255, 255, 255, 0.08),
        shadow: rgba(0, 0, 0, 0.45),
        red: hex(0xff453a),
        orange: hex(0xff9f0a),
        green: hex(0x30d158),
        tk: Tokens {
            comment: hex(0x7f8c98),
            n: hex(0x5a5a5f),
            g: hex(0xff7ab2),
            m: hex(0xb281eb),
            t: hex(0x78c2b3),
            f: hex(0xffa14f),
            axis: hex(0xf5f5f7),
            num: hex(0xd9c97c),
            ij: hex(0x6bdfff),
            p: hex(0xa3a3a8),
            sym: hex(0xff8170),
        },
        line_num: hex(0x4e4e53),
        line_num_active: hex(0x98989f),
        line_highlight: rgba(255, 255, 255, 8.0 / 255.0),
        lens: hex(0x77777d),
    }
}

/// `color-mix(in srgb, a k%, b)`.
pub fn mix(a: Color32, b: Color32, k: f32) -> Color32 {
    let l = |x: u8, y: u8| (f32::from(x) * k + f32::from(y) * (1.0 - k)).round() as u8;
    let [ar, ag, ab, aa] = a.to_srgba_unmultiplied();
    let [br, bg, bb, ba] = b.to_srgba_unmultiplied();
    Color32::from_rgba_unmultiplied(l(ar, br), l(ag, bg), l(ab, bb), l(aa, ba))
}
