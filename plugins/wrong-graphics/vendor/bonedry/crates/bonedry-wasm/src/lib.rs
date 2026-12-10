use bonedry_cli::mcp::{handle_tool_call, tools_list_schema};
use bonedry_cli::BoneDryEngine;
use bonedry_core::dsl::{render_gbnf, render_spec, SpecTopic};
use bonedry_core::ExportArtifact;
use serde_json::{json, Value};
use std::path::PathBuf;
use std::slice;
use std::sync::{Mutex, OnceLock};

struct WasmSession {
    engine: BoneDryEngine,
    last_response: Vec<u8>,
    last_artifacts: Vec<(Vec<u8>, Vec<u8>)>, // (path_utf8, bytes)
}

static SESSIONS: OnceLock<Mutex<Vec<WasmSession>>> = OnceLock::new();

fn sessions() -> &'static Mutex<Vec<WasmSession>> {
    SESSIONS.get_or_init(|| Mutex::new(Vec::new()))
}

#[no_mangle]
pub extern "C" fn bonedry_alloc(len: usize) -> *mut u8 {
    let mut buf = Vec::<u8>::with_capacity(len.max(1));
    let ptr = buf.as_mut_ptr();
    std::mem::forget(buf);
    ptr
}

/// # Safety
/// `ptr` must have been allocated by `bonedry_alloc(len)`.
#[no_mangle]
pub unsafe extern "C" fn bonedry_dealloc(ptr: *mut u8, len: usize) {
    if !ptr.is_null() && len > 0 {
        let _ = Vec::from_raw_parts(ptr, 0, len);
    }
}

#[no_mangle]
pub extern "C" fn bonedry_session_new() -> u32 {
    let mut guard = sessions().lock().unwrap();
    let id = guard.len() as u32;
    guard.push(WasmSession {
        engine: BoneDryEngine::new_in_memory(),
        last_response: Vec::new(),
        last_artifacts: Vec::new(),
    });
    id
}

/// # Safety
/// Pointers must reference valid UTF-8 path and raw file bytes inside WASM linear memory.
#[no_mangle]
pub unsafe extern "C" fn bonedry_mount_file(
    sid: u32,
    path_ptr: *const u8,
    path_len: usize,
    data_ptr: *const u8,
    data_len: usize,
) -> i32 {
    let path_bytes = slice::from_raw_parts(path_ptr, path_len);
    let Ok(path_str) = std::str::from_utf8(path_bytes) else {
        return -1;
    };
    let data = if data_len > 0 && !data_ptr.is_null() {
        slice::from_raw_parts(data_ptr, data_len).to_vec()
    } else {
        Vec::new()
    };
    let mut guard = sessions().lock().unwrap();
    let Some(sess) = guard.get_mut(sid as usize) else {
        return -2;
    };
    sess.engine.mount_file(path_str.to_string(), data);
    0
}

fn dispatch_command(engine: &mut BoneDryEngine, req: &Value) -> Value {
    let cmd = req["cmd"].as_str().unwrap_or("");
    match cmd {
        "spec" => {
            let topic = req["topic"]
                .as_str()
                .and_then(SpecTopic::from_flag)
                .unwrap_or(SpecTopic::Core);
            json!({ "ok": true, "text": render_spec(topic) })
        }
        "spec_gbnf" => json!({ "ok": true, "text": render_gbnf() }),
        "addons" => json!({ "ok": true, "result": engine.registry.manifests() }),
        "tools_list" => json!({ "ok": true, "result": tools_list_schema() }),
        "inspect" => json!({ "ok": true, "result": engine.inspect_json() }),
        "eval" => {
            let code = req["code"].as_str().unwrap_or("");
            let strict = req["strict"].as_bool().unwrap_or(false);
            engine.deny_warnings = req["deny_warnings"].as_bool().unwrap_or(false);
            let outs: Vec<PathBuf> = req["out"]
                .as_array()
                .map(|arr| {
                    arr.iter()
                        .filter_map(|v| v.as_str().map(PathBuf::from))
                        .collect()
                })
                .unwrap_or_default();
            match engine.eval_script(code, strict, &outs, None) {
                Ok(out) => json!({ "ok": true, "result": out }),
                Err(e) => json!({ "ok": false, "error": e }),
            }
        }
        "mcp_tool" => match handle_tool_call(engine, &req["params"]) {
            Ok(v) => json!({ "ok": true, "result": v }),
            Err(e) => json!({ "ok": false, "error": e }),
        },
        other => json!({ "ok": false, "error": format!("unknown wasm command '{other}'") }),
    }
}

/// # Safety
/// `req_ptr..req_ptr+req_len` must be valid UTF-8 JSON inside WASM memory.
#[no_mangle]
pub unsafe extern "C" fn bonedry_call_json(
    sid: u32,
    req_ptr: *const u8,
    req_len: usize,
) -> u32 {
    let req_bytes = slice::from_raw_parts(req_ptr, req_len);
    let mut guard = sessions().lock().unwrap();
    let Some(sess) = guard.get_mut(sid as usize) else {
        return 0;
    };

    let resp_val = match std::str::from_utf8(req_bytes)
        .map_err(|e| e.to_string())
        .and_then(|s| serde_json::from_str::<Value>(s).map_err(|e| e.to_string()))
    {
        Ok(req) => dispatch_command(&mut sess.engine, &req),
        Err(e) => json!({ "ok": false, "error": format!("invalid json request: {e}") }),
    };

    let captured: Vec<ExportArtifact> = sess.engine.take_captured_outputs();
    sess.last_artifacts = captured
        .into_iter()
        .map(|a| (a.path.to_string_lossy().into_owned().into_bytes(), a.bytes))
        .collect();

    sess.last_response = serde_json::to_vec(&resp_val).unwrap_or_default();
    sess.last_response.len() as u32
}

#[no_mangle]
pub extern "C" fn bonedry_response_ptr(sid: u32) -> *const u8 {
    let guard = sessions().lock().unwrap();
    guard
        .get(sid as usize)
        .map(|s| s.last_response.as_ptr())
        .unwrap_or(std::ptr::null())
}

#[no_mangle]
pub extern "C" fn bonedry_artifact_count(sid: u32) -> u32 {
    let guard = sessions().lock().unwrap();
    guard
        .get(sid as usize)
        .map(|s| s.last_artifacts.len() as u32)
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn bonedry_artifact_path_ptr(sid: u32, idx: u32) -> *const u8 {
    let guard = sessions().lock().unwrap();
    guard
        .get(sid as usize)
        .and_then(|s| s.last_artifacts.get(idx as usize))
        .map(|a| a.0.as_ptr())
        .unwrap_or(std::ptr::null())
}

#[no_mangle]
pub extern "C" fn bonedry_artifact_path_len(sid: u32, idx: u32) -> u32 {
    let guard = sessions().lock().unwrap();
    guard
        .get(sid as usize)
        .and_then(|s| s.last_artifacts.get(idx as usize))
        .map(|a| a.0.len() as u32)
        .unwrap_or(0)
}

#[no_mangle]
pub extern "C" fn bonedry_artifact_data_ptr(sid: u32, idx: u32) -> *const u8 {
    let guard = sessions().lock().unwrap();
    guard
        .get(sid as usize)
        .and_then(|s| s.last_artifacts.get(idx as usize))
        .map(|a| a.1.as_ptr())
        .unwrap_or(std::ptr::null())
}

#[no_mangle]
pub extern "C" fn bonedry_artifact_data_len(sid: u32, idx: u32) -> u32 {
    let guard = sessions().lock().unwrap();
    guard
        .get(sid as usize)
        .and_then(|s| s.last_artifacts.get(idx as usize))
        .map(|a| a.1.len() as u32)
        .unwrap_or(0)
}
