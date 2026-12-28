//! Casi di riferimento congelati: ogni file di `golden/cases` è una chiamata con il risultato della prima versione
//! dell'app (nc-core, in TypeScript). Qui devono uscire gli stessi valori, numeri entro 1e-9 relativo.

use serde_json::Value;
use std::collections::{BTreeMap, HashMap};
use tm_nc::gcode::{parse_program, Decimal, ParseOptions};
use tm_nc::nc::core::RotaryAxis;
use tm_nc::nc::dialect::Dialect;

/// Prima differenza tra `want` (TypeScript) e `got` (Rust), con il percorso del campo.
pub fn diff(path: &str, want: &Value, got: &Value) -> Option<String> {
    match (want, got) {
        (Value::Number(a), Value::Number(b)) => {
            let (a, b) = (a.as_f64().unwrap(), b.as_f64().unwrap());
            ((a - b).abs() > 1e-9 * a.abs().max(b.abs()).max(1.0)).then(|| format!("{path}: {a} ≠ {b}"))
        }
        (Value::Object(a), Value::Object(b)) => {
            for (k, v) in a { if let Some(d) = diff(&format!("{path}.{k}"), v, b.get(k).unwrap_or(&Value::Null)) { return Some(d); } }
            b.keys().find(|k| !a.contains_key(*k)).map(|k| format!("{path}.{k}: in più"))
        }
        (Value::Array(a), Value::Array(b)) => {
            if a.len() != b.len() { return Some(format!("{path}: lunghezza {} ≠ {}", a.len(), b.len())); }
            a.iter().zip(b).enumerate().find_map(|(k, (x, y))| diff(&format!("{path}[{k}]"), x, y))
        }
        (Value::String(a), Value::String(b)) if is_uid(a) && is_uid(b) => None,
        // Gli SVG delle macchine numerano i marcatori in ordine di chiamata (ms1X, ms2X…): il numero non conta.
        (Value::String(a), Value::String(b)) if a.starts_with("<svg") => {
            let ids = |s: &str| regex::Regex::new(r"\bms\d+([XYZR])\b").unwrap().replace_all(s, "ms$1").into_owned();
            let (a, b) = (ids(a), ids(b));
            (a != b).then(|| { let k = a.bytes().zip(b.bytes()).take_while(|(x, y)| x == y).count(); format!("{path}: …{} ≠ …{}", &a[k.saturating_sub(60)..(k + 60).min(a.len())], &b[k.saturating_sub(60)..(k + 60).min(b.len())]) })
        }
        _ => (want != got).then(|| format!("{path}: {want} ≠ {got}")),
    }
}

/// Gli id casuali (uid) non si confrontano: nei casi registrati sono `uid-N`, qui UUID.
fn is_uid(s: &str) -> bool {
    let uuid = s.len() == 36 && s.chars().enumerate().all(|(k, c)| if [8, 13, 18, 23].contains(&k) { c == '-' } else { c.is_ascii_hexdigit() });
    uuid || s.strip_prefix("uid-").is_some_and(|n| !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()))
}

pub fn cases(kind: &str) -> Vec<(String, Value)> {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/golden/cases");
    let mut out: Vec<(String, Value)> = std::fs::read_dir(dir).unwrap().filter_map(|e| {
        let p = e.ok()?.path();
        let name = p.file_name()?.to_str()?.to_string();
        name.starts_with(&format!("{kind}-")).then(|| (name, serde_json::from_str(&std::fs::read_to_string(&p).unwrap()).unwrap()))
    }).collect();
    out.sort_by(|a, b| a.0.cmp(&b.0));
    out
}

fn options(o: &Value, radii: &Value) -> ParseOptions {
    let s = |k: &str| o.get(k).and_then(Value::as_str);
    let radii: Option<HashMap<i64, Option<f64>>> = radii.as_object().map(|m| m.iter().map(|(k, v)| (k.parse().unwrap(), v.as_f64())).collect());
    ParseOptions {
        rapid_rate: o.get("rapidRate").and_then(Value::as_f64), change_time: None,
        dialect: s("dialect").map_or(Dialect::Auto, |d| serde_json::from_value(Value::String(d.into())).unwrap()),
        control: s("control").map(String::from),
        decimal: if s("decimal") == Some("fanuc") { Decimal::Fanuc } else { Decimal::Calculator },
        block_skip: o.get("blockSkip").and_then(Value::as_bool).unwrap_or(false),
        origins: o.get("origins").and_then(Value::as_object).map(|m| m.iter().map(|(k, v)| (k.clone(), serde_json::from_value(v.clone()).unwrap())).collect::<BTreeMap<_, _>>()),
        compensation: o.get("compensation").and_then(Value::as_bool),
        tool_radius: radii.map(|r| Box::new(move |n: f64| r.get(&(n as i64)).copied().flatten()) as Box<dyn Fn(f64) -> Option<f64> + Send>),
        rotary: o.get("rotary").and_then(Value::as_array).map(|a| a.iter().map(|r| RotaryAxis {
            name: r["name"].as_str().unwrap().into(), min: r["min"].as_f64().unwrap_or(-1e9), max: r["max"].as_f64().unwrap_or(1e9), continuous: r["continuous"].as_bool().unwrap_or(false),
        }).collect()),
        lathe: None, machine: None,
    }
}

#[test]
fn parse_matches_nc_core() {
    let (mut ok, mut failed) = (0, Vec::new());
    for (file, case) in cases("parse") {
        let input = &case["input"];
        let text = input["text"].as_str().unwrap();
        let name = input["name"].as_str().unwrap_or("Programma");
        let opts = options(&input["options"], &input["radii"]);
        let program = parse_program(text, name, opts);
        let mut got = serde_json::to_value(&program).unwrap();
        got.as_object_mut().unwrap().remove("lines");
        // L'avviso sulle quote in unità minime è arrivato dopo: nei casi di riferimento non c'è.
        if let Some(w) = got["warnings"].as_array_mut() { w.retain(|w| !w["message"].as_str().is_some_and(|m| m.starts_with("Quote senza punto"))); }
        match diff("", &case["output"], &got) {
            None => ok += 1,
            Some(d) => failed.push(format!("{file} ({name}): {d}")),
        }
    }
    eprintln!("parse: {ok} uguali, {} diversi", failed.len());
    assert!(failed.is_empty(), "{ok} uguali, {} diversi:\n{}", failed.len(), failed.join("\n"));
}

// ---------------------------------------------------------------- le altre funzioni esportate

type Out = Option<Result<Value, String>>;
fn ok<T: serde::Serialize>(v: T) -> Out { Some(Ok(serde_json::to_value(v).unwrap())) }
fn res<T: serde::Serialize>(v: Result<T, String>) -> Out { Some(v.map(|v| serde_json::to_value(v).unwrap())) }
fn de<T: serde::de::DeserializeOwned>(v: &Value) -> T { serde_json::from_value(v.clone()).unwrap_or_else(|e| panic!("argomento non leggibile ({e}): {v}")) }

/// Chiama la funzione Rust che corrisponde a `kind` con gli argomenti registrati; None se non è ancora portata.
/// Le funzioni che modificano un argomento lo riscrivono in `a` (confrontato con `after` del caso).
fn call(kind: &str, a: &mut [Value]) -> Out {
    use tm_nc::{gcode::*, kinematics::*, machine_chain::*, machine_kinematics::*, machines::*, models::*, nc_commands::*, setup::*, tools::*};
    /// La parte di un modello che le funzioni geometriche leggono.
    #[derive(serde::Deserialize)]
    struct Mt { mesh: Mesh, transform: ModelTransform }
    let mts = |v: &Value| de::<Vec<Mt>>(v);
    // Un programma senza movimenti ha riquadri ±Infinity, registrati come null: qui non contano.
    let program = |v: &Value| -> Program {
        let mut v = v.clone();
        for b in ["bounds", "cutBounds"] { for e in ["min", "max"] { for x in v["stats"][b][e].as_array_mut().into_iter().flatten() { if x.is_null() { *x = 0.into(); } } } }
        de(&v)
    };
    let arg = |k: usize| a.get(k).unwrap_or(&Value::Null);
    let s = |k: usize| arg(k).as_str().unwrap_or_default().to_string();
    let f = |k: usize| arg(k).as_f64().unwrap_or(f64::NAN);
    match kind {
        "describeTool" => ok(describe_tool(f(0), &s(1))),
        "detectLanguage" => {
            let dialect = arg(2).as_str().map_or(Dialect::Auto, |d| de(&Value::String(d.into())));
            ok(tm_nc::nc::dialect::detect_language(&s(0), &s(1), dialect, arg(3).as_str()))
        }
        "moveAt" => ok(move_at(&de(arg(0)), f(1))),
        "poseAt" => {
            let p: Program = de(arg(0));
            ok(pose_at(&p, f(1)).map(|q| serde_json::json!({ "index": q.index, "move": p.moves[q.index], "fraction": q.fraction, "x": q.x, "y": q.y, "z": q.z })))
        }
        "operationAt" => ok(operation_at(&de(arg(0)), f(1) as usize)),
        "placeProgram" => {
            let mut p: Program = de(arg(0));
            let r = place_program(&mut p, &de(arg(1)));
            a[0] = serde_json::to_value(&p).unwrap();
            ok(r)
        }
        "newMachine" => ok(new_machine(arg(0).as_str().unwrap_or("my-machines"))),
        "syncAxes" => ok(sync_axes(&de(arg(0)))),
        "validateMachine" => res(validate_machine(arg(0))),
        "rotaryAxesFor" => ok(rotary_axes_for(&s(0))),
        "isHeadAxis" => ok(is_head_axis(&s(0), &s(1))),
        "axis" => ok(axis(&de(arg(0)), &s(1))),
        "linearAxis" => ok(linear_axis(&de(arg(0)), &s(1))),
        "rapidRate" => ok(rapid_rate(&de(arg(0)))),
        "travel" => ok(travel(&de(arg(0)), &s(1))),
        "machineSummary" => ok(machine_summary(&de(arg(0)))),
        "isBaseMachine" => ok(is_base_machine(&s(0))),
        "emptyMachineLibrary" => ok(empty_machine_library()),
        // Un id sconosciuto dà la macchina predefinita, che in quest'app è quella con il modello 3D.
        "findMachine" if arg(0) == "inesistente" => { assert_eq!(find_machine(arg(0).as_str(), &empty_machine_library()).id, tm_nc::machines::DEFAULT_MACHINE_ID); ok(find_machine(Some("base-vmc-3x-m"), &empty_machine_library())) }
        "findMachine" => ok(find_machine(arg(0).as_str(), &if arg(1).is_null() { empty_machine_library() } else { de(arg(1)) })),
        "copyMachine" => ok(copy_machine(&de(arg(0)), &s(1))),
        "exportMachines" => ok(serde_json::from_str::<Value>(&export_machines(&de::<Vec<Machine>>(arg(0)))).unwrap()),
        "importMachinesJson" => res(import_machines_json(&s(0), &s(1))),
        "newTool" => ok(new_tool(&s(0), f(1), arg(2).as_str(), arg(3).as_str())),
        "validateTool" => res(validate_tool(arg(0))),
        "isBaseTool" => ok(is_base_tool(&s(0))),
        "copyTool" => res(copy_tool(&de(arg(0)), &s(1), f(2))),
        "nextToolNumber" => ok(next_tool_number(&de::<Vec<Tool>>(arg(0)), &s(1))),
        "emptyToolLibraryData" => ok(empty_tool_library_data()),
        "exportLibrary" => ok(serde_json::from_str::<Value>(&export_library(&de(arg(0)), arg(1).as_str())).unwrap()),
        "importLibraryJson" => res(import_library_json(&s(0), &de(arg(1)))),
        "toolFromComment" => {
            // Un test di nc-core la chiama con (numero, commento): i campi mancanti sono undefined.
            let v = arg(0);
            let g = |k: &str| v[k].as_f64().unwrap_or(f64::NAN);
            let hint = ToolHint { num: g("num"), comment: String::new(), name: v["name"].as_str().unwrap_or("").into(), dia: g("dia"),
                kind: if v["type"].is_string() { de(&v["type"]) } else { SimToolType::Flat }, cr: g("cr"), angle: g("angle") };
            res(tool_from_comment(&hint))
        }
        "renumber" | "trimZeros" | "addSpaces" | "removeSpaces" | "removeNumbers" | "removeComments" | "removeBlankLines" | "toUpper" => {
            let lines: Vec<String> = de(arg(0));
            let o = arg(1);
            ok(match kind {
                "renumber" => {
                    let d = RenumberOptions::default();
                    renumber(&lines, RenumberOptions { start: o["start"].as_f64().unwrap_or(d.start), step: o["step"].as_f64().unwrap_or(d.step),
                        digits: o["digits"].as_u64().map_or(d.digits, |x| x as usize), skip_comments: o["skipComments"].as_bool().unwrap_or(d.skip_comments),
                        only_missing: o["onlyMissing"].as_bool().unwrap_or(d.only_missing) })
                }
                "trimZeros" => trim_zeros(&lines, o["keepDot"].as_bool().unwrap_or(true)),
                _ => transform(kind, &lines).unwrap(),
            })
        }
        "toolAxis" => ok(tool_axis(de(arg(0)))),
        "isVertical" => ok(is_vertical(de(arg(0)))),
        "machineChain" => ok(machine_chain(&de(arg(0)))),
        "chainToolAxis" => ok(chain_tool_axis(&de(arg(0)), &de(arg(1)))),
        "kinematicModel" => ok(kinematic_model(de::<Option<Machine>>(arg(0)).as_ref(), de::<Option<Vec<String>>>(arg(1)).as_deref())),
        "workTip" => ok(work_tip(&de(arg(0)), de(arg(1)), de(arg(2)), f(3), arg(4).as_bool().unwrap())),
        "machineAxes" => ok(machine_axes(&de(arg(0)), de(arg(1)), de(arg(2)), f(3), arg(4).as_bool().unwrap(), de(arg(5)))),
        "createModel" => {
            let o = arg(0);
            let mut m = create_model(o["name"].as_str().unwrap(), de(&o["mesh"]), if o["role"].is_null() { ModelRole::Stock } else { de(&o["role"]) });
            if let Some(x) = o["format"].as_str() { m.format = x.into(); }
            if let Some(x) = o["units"].as_str() { m.units = x.into(); }
            if !o["transform"].is_null() { m.transform = de(&o["transform"]); }
            ok(m)
        }
        "triangleCount" => ok(triangle_count(&de(arg(0)))),
        "boxMesh" => ok(box_mesh(de(arg(0)), de(arg(1)))),
        "mergeBoxes" => ok(merge_boxes(&de::<Vec<(tm_nc::Vec3, tm_nc::Vec3)>>(arg(0)))),
        "modelBounds" => { let m: Mt = de(arg(0)); ok(model_bounds(&m.mesh, &m.transform, arg(1)["withPosition"].as_bool().unwrap_or(true))) }
        "unionBounds" => ok(union_bounds(mts(arg(0)).iter().map(|m| (&m.mesh, &m.transform)))),
        "rasterize" => ok(rasterize(mts(arg(0)).iter().map(|m| (&m.mesh, &m.transform)), &de(arg(1)))),
        "parseStl" => res(parse_stl(&de::<Vec<u8>>(arg(0)))),
        "alignModel" => {
            let mut m: Model = de(arg(0));
            align_model(&mut m, de(arg(1)), de(arg(2)), de(arg(3)), if arg(4).is_null() { [0.0; 3] } else { de(arg(4)) });
            a[0] = serde_json::to_value(&m).unwrap();
            ok(Value::Null)
        }
        "engineParts" => ok(tm_nc::engine_cuts::engine_parts(de::<Option<Tool>>(arg(0)).as_ref())),
        "triangleSoup" => {
            let (p, n) = tm_nc::engine_cuts::triangle_soup(mts(arg(0)).iter().map(|m| (&m.mesh, &m.transform)));
            let f = |v: Vec<f32>| v.into_iter().map(f64::from).collect::<Vec<_>>();
            ok(serde_json::json!({ "positions": f(p), "normals": f(n) }))
        }
        "gaugeLength" => ok(gauge_length(de::<Option<Tool>>(arg(0)).as_ref())),
        "defaultSetup" => ok(default_setup(&program(arg(0)), &de(arg(1)))),
        "wcsOffsets" => ok(wcs_offsets(&de(&arg(0)["wcs"]))),
        "machineChecks" => ok(machine_checks(&program(arg(0)), de(&arg(1)["g54"]), de::<Option<Machine>>(arg(2)).as_ref(), &de::<Vec<Option<Tool>>>(arg(3)),
            if arg(4).is_null() { RotaryMode::Auto } else { de(arg(4)) })),
        "machineSvg" => {
            let o = arg(1);
            ok(tm_nc::machine_svg::machine_svg(&de(arg(0)), o["width"].as_f64().unwrap_or(280.0), o["height"].as_f64().unwrap_or(200.0), o["detail"].as_bool()))
        }
        _ => None,
    }
}

#[test]
fn functions_match_nc_core() {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/golden/cases");
    let mut kinds: Vec<String> = std::fs::read_dir(dir).unwrap().filter_map(|e| {
        let name = e.ok()?.file_name().into_string().ok()?;
        Some(name.rsplit_once('-')?.0.to_string())
    }).filter(|k| k != "parse" && k != "constants").collect();
    kinds.sort();
    kinds.dedup();
    let (mut ok, mut failed, mut todo) = (0, Vec::new(), Vec::new());
    for kind in kinds {
        for (file, case) in cases(&kind) {
            let mut args = case["input"]["args"].as_array().unwrap().clone();
            let Some(got) = call(&kind, &mut args) else { todo.push(kind.clone()); break };
            if let Some(after) = case["input"].get("after") {
                if let Some(d) = diff("(argomenti dopo)", after, &Value::Array(args)) { failed.push(format!("{file}: {d}")); continue; }
            }
            let got = match got { Ok(v) => v, Err(e) => serde_json::json!({ "throws": e }) };
            // exportMachines & co.: il testo JSON si confronta come dato.
            let want = match &case["output"] { Value::String(t) if t.starts_with('{') => serde_json::from_str(t).unwrap(), w => w.clone() };
            match diff("", &want, &got) { None => ok += 1, Some(d) => failed.push(format!("{file}: {d}")) }
        }
    }
    eprintln!("funzioni: {ok} uguali, {} diverse; da portare: {}", failed.len(), todo.join(" "));
    assert!(failed.is_empty(), "{} diverse:\n{}", failed.len(), failed.join("\n"));
}

#[test]
fn constants_match_nc_core() {
    use tm_nc::nc::dialect::{flavor_name, language_name, IsoFlavor::*, Language::*};
    // Macchina predefinita, macchina e G54 degli esempi: in quest'app sono quelle con il modello 3D.
    let without_machine = |samples: &Value| Value::from_iter(samples.as_array().unwrap().iter().cloned().map(|mut s| {
        if let Some(o) = s["setup"].as_object_mut() { o.remove("machineId"); o.remove("g54"); }
        // La barra del 4 assi è più lunga: 50 mm oltre lo zero, da stringere nell'autocentrante.
        // Le quote intere hanno il punto: senza, molti controlli le leggono in millesimi.
        let text = s["text"].as_str().unwrap().replace("(STOCK MIN X-50 ", "(STOCK MIN X-2 ");
        s["text"] = regex::Regex::new(r"([XYZIJKRQABC]-?\d+)\.([^\d]|$)").unwrap().replace_all(&text, "$1$2").into_owned().into();
        s
    }));
    let mut want = cases("constants")[0].1["output"].clone();
    want["SAMPLES"] = without_machine(&want["SAMPLES"]);
    let want = &want;
    let got = serde_json::json!({
        "CONTROLS": tm_nc::machines::CONTROLS,
        "STRUCTURES": tm_nc::machines::STRUCTURES.iter().map(|(k, v)| (k.to_string(), Value::from(*v))).collect::<serde_json::Map<_, _>>(),
        "KINEMATICS": tm_nc::machines::KINEMATICS.iter().map(|(k, v)| (k.to_string(), Value::from(*v))).collect::<serde_json::Map<_, _>>(),
        // CT40 e CT50 (Haas) aggiunti dopo: nei casi di riferimento non ci sono.
        "TAPERS": tm_nc::machines::TAPERS.into_iter().filter(|t| !t.starts_with("CT")).collect::<Vec<_>>(),
        "DEFAULT_HEAD_PIVOT": tm_nc::machines::DEFAULT_HEAD_PIVOT,
        "BASE_MACHINE_LIBRARY": tm_nc::machines::BASE_MACHINE_LIBRARY,
        "BASE_MACHINES": tm_nc::machines::BASE_MACHINES[..tm_nc::machines::PROTOTYPE_BASE_MACHINES],
        "MACHINES_FILE_FORMAT": tm_nc::machines::MACHINES_FILE_FORMAT,
        "CAD_TOOL_TYPES": tm_nc::tools::CAD_TOOL_TYPES.iter().map(|(k, v)| (k.to_string(), Value::from(*v))).collect::<serde_json::Map<_, _>>(),
        "COOLANTS": tm_nc::tools::COOLANTS,
        "HOLDER_TYPES": tm_nc::tools::HOLDER_TYPES.iter().map(|(k, v)| (k.to_string(), Value::from(*v))).collect::<serde_json::Map<_, _>>(),
        "BASE_HOLDERS": *tm_nc::tools::BASE_HOLDERS,
        "BASE_LIBRARY_ID": tm_nc::tools::BASE_LIBRARY_ID,
        "BASE_DRILLS_ID": tm_nc::tools::BASE_DRILLS_ID,
        // La libreria di base del tornio è solo di quest'app.
        "BASE_LIBRARIES": tm_nc::tools::base_libraries()[..2],
        // Gli utensili di base aggiunti dopo: nei casi di riferimento non ci sono.
        "BASE_TOOLS": tm_nc::tools::BASE_TOOLS[..tm_nc::tools::PROTOTYPE_BASE_TOOLS],
        "USER_LIBRARY_ID": tm_nc::tools::USER_LIBRARY_ID,
        "TOOLS_FILE_FORMAT": tm_nc::tools::TOOLS_FILE_FORMAT,
        // Il salto blocco è solo in quest'app.
        "NC_COMMANDS": tm_nc::nc_commands::NC_COMMANDS[..tm_nc::nc_commands::PROTOTYPE_NC_COMMANDS],
        "DEG": tm_nc::kinematics::DEG,
        "EMPTY_MODEL": tm_nc::machine_kinematics::KinematicModel::default(),
        "ROLES": tm_nc::models::ROLES[..3].iter().map(|(k, v)| (k.to_string(), Value::from(*v))).collect::<serde_json::Map<_, _>>(),
        "ROLE_COLORS": tm_nc::models::ROLE_COLORS[..3].iter().map(|(k, v)| (k.to_string(), Value::from(*v))).collect::<serde_json::Map<_, _>>(),
        "MODEL_ACCEPT": tm_nc::models::MODEL_ACCEPT,
        "STOCK_MODES": tm_nc::setup::STOCK_MODES,
        "SAMPLES": without_machine(&serde_json::to_value(&tm_nc::samples::SAMPLES[..tm_nc::samples::PROTOTYPE_SAMPLES]).unwrap()),
        "RAPID": tm_nc::gcode::RAPID, "FEED": tm_nc::gcode::FEED, "ARC": tm_nc::gcode::ARC, "DWELL": tm_nc::gcode::DWELL,
        "DEFAULT_RAPID": tm_nc::gcode::DEFAULT_RAPID,
        "TOOL_TYPES": tm_nc::gcode::TOOL_TYPES,
        "TOOL_COLORS": tm_nc::gcode::TOOL_COLORS,
        "BASE_MACHINE_LIBRARIES": tm_nc::machines::BASE_MACHINE_LIBRARIES.map(|(id, name)| serde_json::json!({ "id": id, "name": name, "base": true })),
        "DIALECTS": tm_nc::nc::dialect::DIALECTS,
        "LANGUAGE_NAMES": ([Iso, Siemens, Heidenhain, HeidenhainIso, Mazatrol].map(|l| (serde_json::to_value(l).unwrap().as_str().unwrap().to_string(), Value::from(language_name(l)))).into_iter().collect::<serde_json::Map<_, _>>()),
        "FLAVOR_NAMES": ([Fanuc, Haas, Okuma, Mazak, Fidia, Selca, Generic].map(|f| (serde_json::to_value(f).unwrap().as_str().unwrap().to_string(), Value::from(flavor_name(f)))).into_iter().collect::<serde_json::Map<_, _>>()),
    });
    let mut failed = Vec::new();
    for (k, v) in got.as_object().unwrap() { if let Some(d) = diff(k, &want[k], v) { failed.push(d); } }
    assert!(failed.is_empty(), "{}", failed.join("\n"));
}
