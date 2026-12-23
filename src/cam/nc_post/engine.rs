//! Runs a post script (JavaScript, boa) over the events of a program.
//!
//! The script has no access to files, network or time: it gets the program
//! and its events as plain values and returns text through `writeln`. A
//! script that loops too long or recurses too deep is stopped.

use boa_engine::{Context, Source};

/// Loop iterations one run may take.
const LOOP_LIMIT: u64 = 20_000_000;
const RECURSION_LIMIT: usize = 512;

/// Functions every script can use, and the driver that calls its handlers.
const PRELUDE: &str = r#"
var __out = [];
function writeln(s) { __out.push(String(s)); }
function __Refusal(m) { this.message = m; }
function refuse(m) { throw new __Refusal(String(m)); }
var __inch = false;
var __options = {};
// The chosen value of a setting declared in `properties`.
function property(id) {
  if (Object.prototype.hasOwnProperty.call(__options, id)) return __options[id];
  throw new Error("no property " + id);
}
// v with d decimals, no "-0". In a program in inches a length needs more of
// them: 3 or 4 become 5 (0.00001 inch).
function fixed(v, d) { if (__inch && d >= 3) d = Math.max(d + 1, 5); var s = Number(v).toFixed(d); return /^-0\.?0*$/.test(s) ? s.substring(1) : s; }
// Trailing zeros and the dot dropped: 10.5000 -> 10.5, 10.000 -> 10.
function trim(s) { s = String(s); if (s.indexOf(".") >= 0) s = s.replace(/0+$/, "").replace(/\.$/, ""); return s === "-0" ? "0" : s; }
// Printable ASCII: "→" as "->", others as "?"; no parentheses.
function ascii(s) {
  return String(s).replace(/→/g, "->").replace(/[()]/g, " ").replace(/[^\x20-\x7E]/g, "?");
}
function __handler(t) { return "on" + t.charAt(0).toUpperCase() + t.substring(1); }
function __run(program, events) {
  try {
    __inch = program.unit === "inch";
    __options = program.options || {};
    if (typeof onOpen === "function") onOpen(program);
    for (var i = 0; i < events.length; i++) {
      var e = events[i];
      var h = globalThis[__handler(e.type)];
      if (typeof h !== "function") {
        if (typeof onEvent === "function") { onEvent(e); continue; }
        return JSON.stringify({ missing: e.type });
      }
      h(e);
    }
    if (typeof onClose === "function") onClose(program);
    return JSON.stringify({ out: __out.join("\n") + (__out.length ? "\n" : "") });
  } catch (x) {
    if (x instanceof __Refusal) return JSON.stringify({ refused: x.message });
    return JSON.stringify({ error: String(x && x.message ? x.message : x) });
  }
}
"#;

fn context() -> Context {
    let mut ctx = Context::default();
    let limits = ctx.runtime_limits_mut();
    limits.set_loop_iteration_limit(LOOP_LIMIT);
    limits.set_recursion_limit(RECURSION_LIMIT);
    ctx
}

fn eval(ctx: &mut Context, src: &str) -> Result<String, String> {
    let v = ctx.eval(Source::from_bytes(src)).map_err(|e| e.to_string())?;
    let s = v.to_string(ctx).map_err(|e| e.to_string())?;
    Ok(s.to_std_string_escaped())
}

/// The script's declarations: `description`, `capabilities` and `properties`
/// (JSON; the properties as a list, each with its `id`).
pub fn declarations(source: &str) -> Result<(String, String, String), String> {
    let mut ctx = context();
    eval(&mut ctx, PRELUDE)?;
    eval(&mut ctx, source)?;
    let d = eval(&mut ctx, "typeof description === 'string' ? description : ''")?;
    let c = eval(&mut ctx, "JSON.stringify(typeof capabilities === 'object' && capabilities ? capabilities : {})")?;
    let p = eval(
        &mut ctx,
        "JSON.stringify(typeof properties === 'object' && properties ? Object.keys(properties).map(function(k) { return Object.assign({}, properties[k], { id: k }); }) : [])",
    )?;
    Ok((d, c, p))
}

/// Outcome of a run.
#[derive(Debug, Clone, PartialEq, serde::Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Outcome {
    #[serde(default)]
    pub out: Option<String>,
    #[serde(default)]
    pub refused: Option<String>,
    #[serde(default)]
    pub error: Option<String>,
    #[serde(default)]
    pub missing: Option<String>,
}

/// Run `source` over `program` / `events` (JSON texts).
pub fn run(source: &str, program_json: &str, events_json: &str) -> Result<Outcome, String> {
    let mut ctx = context();
    eval(&mut ctx, PRELUDE)?;
    eval(&mut ctx, source)?;
    let res = eval(&mut ctx, &format!("__run({program_json}, {events_json})"))?;
    serde_json::from_str(&res).map_err(|e| e.to_string())
}
