mod api;
mod canon;
mod checks;
mod compile;
mod critic;
mod demo;
mod lang;
mod limbs;
mod mcp;
mod physics;
mod recipes;
mod render;
mod rig;
mod svg;
mod video;
#[cfg(test)]
mod tests;

use serde_json::{json, Value};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first() else { usage(); return };
    if cmd == "mcp" { mcp::serve(); return; }
    if cmd == "-h" || cmd == "--help" { usage(); return; }
    // flags: --key value (or -s for --session, -o for --out); bare words fill the command's main argument
    let mut a = serde_json::Map::new();
    let mut pos: Vec<String> = vec![];
    let mut i = 1;
    while i < args.len() {
        let x = &args[i];
        let key = match x.as_str() { "-s" => Some("session".to_string()), "-o" => Some("out".to_string()), "-n" => Some("n".to_string()), k if k.starts_with("--") => Some(k[2..].to_string()), _ => None };
        match key {
            Some(k) if k == "json" => { a.insert(k, json!(true)); }
            // switches: bare `--follow`, or `--follow true|false`
            Some(k) if matches!(k.as_str(), "follow" | "open" | "mannequin") => {
                match args.get(i + 1).map(|v| v.as_str()) { Some(v @ ("true" | "false")) => { a.insert(k, json!(v == "true")); i += 1; } _ => { a.insert(k, json!(true)); } }
            }
            Some(k) => { i += 1; match args.get(i) { Some(v) => { a.insert(k, json!(v)); } None => { eprintln!("ERR --{k} needs a value"); std::process::exit(2); } } }
            None => pos.push(x.clone()),
        }
        i += 1;
    }
    let main_arg = match cmd.as_str() { "op" => "text", "set" => "text", "rig_map" | "new" => "rig", "look" => "time", "checkpoint" | "rollback" => "name", "compile" => "script", "demo_rig" => "style", "critique" => "intent", _ => "" };
    if matches!(cmd.as_str(), "set" | "del" | "expand") && !pos.is_empty() && !a.contains_key("n") { a.insert("n".into(), json!(pos.remove(0))); }
    if !main_arg.is_empty() && !pos.is_empty() && !a.contains_key(main_arg) { a.insert(main_arg.into(), json!(pos.join(" "))); }
    match api::call(cmd, &Value::Object(a)) {
        Ok(t) => println!("{t}"),
        Err(e) => { println!("ERR {e}"); std::process::exit(1); }
    }
}

fn usage() {
    println!("jm: text-to-motion core.\nUsage: jm COMMAND [-s SESSION] [MAIN ARGUMENT] [--option value]. Options marked * are required; the main\nargument (statement text, rig path, time, name) can be given bare, e.g.  jm op -s roar 'at 1s {{ head bend 20 }}'\n  jm set -s roar 7 'at 1s ...'    jm look -s roar 0.5s,0.9s    jm new -s roar rig.json\nCommands:\n  mcp          run the MCP server on stdio");
    for (n, d, p) in api::TOOLS { println!("  {n:<12} {d}\n               {}", p.iter().map(|x| format!("--{}{}", x.0, if x.2 { "*" } else { "" })).collect::<Vec<_>>().join(" ")); }
    println!("  compile      one-shot: --script* --rig* [--profile] [--out clip.json] [--svg sheet.svg]\n  demo_rig     write a synthetic test rig: --style mixamo|ue --out*\nSessions live in ./.jm/<session> (or $JM_HOME).");
}
