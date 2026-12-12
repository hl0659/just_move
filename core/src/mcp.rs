//! Minimal MCP server over stdio (newline-delimited JSON-RPC 2.0), exposing api::TOOLS.
use crate::api;
use serde_json::{json, Value};
use std::io::{BufRead, Write};

pub fn serve() {
    let stdin = std::io::stdin();
    let mut out = std::io::stdout();
    for line in stdin.lock().lines() {
        let Ok(line) = line else { break };
        if line.trim().is_empty() { continue; }
        let Ok(req) = serde_json::from_str::<Value>(&line) else {
            let _ = writeln!(out, "{}", json!({"jsonrpc": "2.0", "id": null, "error": {"code": -32700, "message": "parse error"}}));
            continue;
        };
        let id = req.get("id").cloned();
        let method = req["method"].as_str().unwrap_or("");
        let result: Result<Value, (i64, String)> = match method {
            "initialize" => Ok(json!({
                "protocolVersion": req["params"]["protocolVersion"].as_str().unwrap_or("2024-11-05"),
                "capabilities": {"tools": {}},
                "serverInfo": {"name": "just-move", "version": env!("CARGO_PKG_VERSION")},
                "instructions": "Animate rigs from text. Call 'jm_help' first, then 'jm_host_rig' (or 'jm_new'), then build the motion one 'jm_op' at a time and read each report."
            })),
            "ping" => Ok(json!({})),
            "tools/list" => Ok(json!({"tools": api::TOOLS.iter().map(|(name, desc, params)| {
                let props: serde_json::Map<String, Value> = params.iter().map(|(p, d, _)| {
                    let ty = match *p {
                        "n" | "size" | "max_triangles" | "start_frame" | "every" | "timeout" => "integer",
                        "json" | "mannequin" | "follow" | "open" | "inline" | "status" => "boolean",
                        _ => "string",
                    };
                    (p.to_string(), json!({"type": ty, "description": d}))
                }).collect();
                let req: Vec<&str> = params.iter().filter(|p| p.2).map(|p| p.0).collect();
                json!({"name": format!("jm_{name}"), "description": desc, "inputSchema": {"type": "object", "properties": props, "required": req}})
            }).collect::<Vec<_>>()})),
            "tools/call" => {
                let name = req["params"]["name"].as_str().unwrap_or("");
                let args = req["params"].get("arguments").cloned().unwrap_or(json!({}));
                let tool = name.strip_prefix("jm_").unwrap_or(name);
                if !api::TOOLS.iter().any(|t| t.0 == tool) { Err((-32602, format!("unknown tool '{name}'"))) }
                else if tool == "render" {
                    match guarded(|| api::render_bytes(&args)) {
                        Ok((png, what)) => Ok(json!({"content": [{"type": "image", "data": b64(&png), "mimeType": "image/png"}, {"type": "text", "text": what}], "isError": false})),
                        Err(e) => Ok(json!({"content": [{"type": "text", "text": format!("ERR {e}")}], "isError": true})),
                    }
                }
                else if tool == "critique" && (args["inline"] == true || args["inline"] == "true") && args.get("verdict").is_none() {
                    let dir = std::path::PathBuf::from(std::env::var("JM_HOME").unwrap_or(".jm".into())).join(args["session"].as_str().unwrap_or("default"));
                    match api::critique(&dir, &args) {
                        Ok((text, images)) => {
                            let prompt = images.first().and_then(|p| std::fs::read_to_string(p.with_file_name("prompt.md")).ok()).unwrap_or_default();
                            let mut content = vec![json!({"type": "text", "text": format!("{text}\n\n---\n{prompt}")})];
                            for p in &images { if let Ok(b) = std::fs::read(p) { content.push(json!({"type": "image", "data": b64(&b), "mimeType": if p.extension().is_some_and(|e| e == "jpg" || e == "jpeg") { "image/jpeg" } else { "image/png" }})); } }
                            Ok(json!({"content": content, "isError": false}))
                        }
                        Err(e) => Ok(json!({"content": [{"type": "text", "text": format!("ERR {e}")}], "isError": true})),
                    }
                }
                else {
                    let (text, is_err) = match guarded(|| api::call(tool, &args)) { Ok(t) => (t, false), Err(e) => (format!("ERR {e}"), true) };
                    Ok(json!({"content": [{"type": "text", "text": text}], "isError": is_err}))
                }
            }
            m if m.starts_with("notifications/") => continue,
            _ => Err((-32601, format!("method '{method}' not found"))),
        };
        let Some(id) = id else { continue };
        let msg = match result { Ok(r) => json!({"jsonrpc": "2.0", "id": id, "result": r}), Err((c, m)) => json!({"jsonrpc": "2.0", "id": id, "error": {"code": c, "message": m}}) };
        let _ = writeln!(out, "{msg}");
        let _ = out.flush();
    }
}

/// A bug that panics inside one tool call must not take the whole MCP server (and the model's
/// session) down with it: report it as a tool error instead.
fn guarded<T>(f: impl FnOnce() -> Result<T, String>) -> Result<T, String> {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(f)) {
        Ok(r) => r,
        Err(p) => {
            let msg = p.downcast_ref::<&str>().map(|s| s.to_string()).or_else(|| p.downcast_ref::<String>().cloned()).unwrap_or_else(|| "unknown panic".into());
            Err(format!("internal error in jm (please report): {msg}. Nothing was changed by this call if it failed during compile; 'undo' restores the previous script otherwise"))
        }
    }
}

fn b64(data: &[u8]) -> String {
    const T: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    let mut out = String::with_capacity(data.len() * 4 / 3 + 4);
    for ch in data.chunks(3) {
        let n = (ch[0] as u32) << 16 | (*ch.get(1).unwrap_or(&0) as u32) << 8 | *ch.get(2).unwrap_or(&0) as u32;
        out.push(T[(n >> 18) as usize & 63] as char);
        out.push(T[(n >> 12) as usize & 63] as char);
        out.push(if ch.len() > 1 { T[(n >> 6) as usize & 63] as char } else { '=' });
        out.push(if ch.len() > 2 { T[n as usize & 63] as char } else { '=' });
    }
    out
}
