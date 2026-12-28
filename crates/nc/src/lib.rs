//! Lettura dei programmi NC di ToolMotion: stessi numeri e avvisi della prima versione, in TypeScript (`tests/golden.rs`).

/// Espressione regolare compilata una volta sola.
#[macro_export]
macro_rules! re {
    ($s:expr) => {{
        static R: std::sync::LazyLock<regex::Regex> = std::sync::LazyLock::new(|| regex::Regex::new($s).unwrap());
        &*R
    }};
}

/// Terna di coordinate in mm.
pub type Vec3 = [f64; 3];

pub mod collide;
pub mod engine_cuts;
pub mod feeds;
pub mod gcode;
pub mod i18n;
pub mod js;
pub mod kinematics;
pub mod lathe_tools;
pub mod machine_chain;
pub mod machine_kinematics;
pub mod machine_svg;
pub mod machines;
pub mod models;
pub mod nc_commands;
pub mod package;
pub mod samples;
pub mod setup;
pub mod tools;
pub mod vise;
pub mod nc;
