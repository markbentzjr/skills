use bonedry_cli::BoneDryEngine;
use bonedry_export::import_glb_bytes;
use serde_json::{json, Value};
use std::io::{BufRead, BufReader, Write};
use std::path::PathBuf;
use std::process::{Command, Stdio};

fn workspace_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

/// End-to-end verification of:
/// 1. Real Forma-authored 4-DOF robot arm `.glb` + obstacle pillar (`examples/forma_planner/arm.glb`).
/// 2. Generic arbitrary-rig `PufferEnvExporter` emitting self-contained `BoneDryRigPufferEnv` with
///    embedded `RIG_SPEC_JSON` (4 DOFs, 1 obstacle, obs=15, act=4).
/// 3. Pure-Rust Bollo quintic `policy_blend(...)` smoothly splicing procedural warm-up -> trained
///    `forma_arm_reach_ppo.bdpol.json` RL policy -> smooth home return with zero swept-CCD errors
///    and zero pose pops across the blend seam!
/// 4. Generic 1920x1540 12-frame + 4-trajectory `.telemetry.png` sheet + `.glb`/`.mjcf`/`.usda`
///    export preserving flat, uniquely named rigid link nodes matching Forma Goal Planner &
///    `rigid-stack`'s `validate_animated_asset` contract.
#[test]
fn forma_arm_generic_rl_policy_blend_and_telemetry_sheet() {
    let root = workspace_root();
    let arm_glb_path = root.join("examples/forma_planner/arm.glb");
    let policy_path = root.join("examples/policies/forma_arm_reach_ppo.bdpol.json");
    assert!(arm_glb_path.is_file(), "missing {}", arm_glb_path.display());
    assert!(policy_path.is_file(), "missing {}", policy_path.display());

    let mut engine = BoneDryEngine::new_in_memory();
    let script = format!(
        r#"
        asm = load("{}")
        rig = asm | rig_from_parts(root="base", name="forma_arm_4dof", density=2700)
          | joint("j_yaw",      parent="base",      child="turret",     type="hinge", anchor=(0, 0, 0.082), axis=(0, 0, 1), range=(-160, 160), damping=0.25)
          | joint("j_shoulder", parent="turret",    child="upper_arm",  type="hinge", anchor=(0, 0, 0.200), axis=(0, 1, 0), range=(-65, 85),   damping=0.25)
          | joint("j_elbow",    parent="upper_arm", child="forearm",    type="hinge", anchor=(0, 0, 0.480), axis=(0, 1, 0), range=(-110, 95),  damping=0.20)
          | joint("j_wrist",    parent="forearm",   child="wrist_tool", type="hinge", anchor=(0.26, 0, 0.480), axis=(0, 1, 0), range=(-110, 110), damping=0.15)
          | joint("j_pillar",   parent="base",      child="pillar",     type="fixed", anchor=(0.20, 0.22, 0.04))

        clip = rig | animate(name="arm_proc_to_rl", duration=0.8, fps=30, loop=false)
          | actuate("j_yaw", from=0, to=-28, ease="smoothstep")
          | actuate("j_shoulder", from=0, to=12, ease="smoothstep")
          | policy_blend(
              policy="{}",
              duration=6.0,
              blend=0.25,
              seed=42,
              end_effector="wrist_tool",
              targets=[(0.30, -0.22, 0.44), (0.08, 0.34, 0.48), (-0.22, 0.24, 0.44)],
              return_home=true,
              label="Forma Arm RL"
            )
          | lint(swept_collision=true, ldlj=false)
        "#,
        arm_glb_path.display(),
        policy_path.display()
    );

    let outs = vec![
        PathBuf::from("arm_rl.glb"),
        PathBuf::from("arm.puffer.py"),
        PathBuf::from("arm.mjcf"),
        PathBuf::from("arm.usda"),
        PathBuf::from("arm.telemetry.png"),
    ];
    let eval_out = engine.eval_script(&script, true, &outs, None).unwrap();
    assert_eq!(eval_out.links, 6);
    assert_eq!(eval_out.joints, 5);
    assert!(
        eval_out.clip_frames.unwrap_or(0) >= 150,
        "expected combined proc+RL+return_home clip >= 150 frames, got {:?}",
        eval_out.clip_frames
    );

    // Verify zero pose pop across the Bollo quintic blend seam (around frame 24 = 0.8s)
    let active_key = engine
        .store
        .current
        .active_clip
        .as_ref()
        .expect("missing active_clip key");
    let clip = engine
        .store
        .current
        .clips
        .get(active_key)
        .expect("missing active clip");
    let wrist_track = clip
        .link_tracks
        .iter()
        .find(|t| t.link_name == "wrist_tool")
        .expect("missing wrist_tool track");
    let mut max_step_jump = 0.0f64;
    for w in wrist_track.positions.windows(2) {
        let d = (w[1] - w[0]).length();
        if d > max_step_jump {
            max_step_jump = d;
        }
    }
    assert!(
        max_step_jump < 0.08,
        "Bollo quintic policy_blend had excessive frame jump: {max_step_jump:.4} m"
    );

    let arts = engine.take_captured_outputs();

    // 1. Generic `.puffer.py` embeds RigRlSpec JSON for arbitrary rig
    let py = std::str::from_utf8(
        &arts
            .iter()
            .find(|a| a.path == PathBuf::from("arm.puffer.py"))
            .unwrap()
            .bytes,
    )
    .unwrap();
    assert!(py.contains("BoneDryRigPufferEnv"));
    assert!(py.contains("RIG_SPEC_JSON"));
    assert!(py.contains("\"forma_arm_4dof\""));
    assert!(py.contains("bonedry_puffer_rig_step"));

    // 2. `.glb` preserves all 6 Forma part names cleanly
    let glb_bytes = &arts
        .iter()
        .find(|a| a.path == PathBuf::from("arm_rl.glb"))
        .unwrap()
        .bytes;
    let rt_parts = import_glb_bytes(glb_bytes).unwrap();
    assert_eq!(rt_parts.len(), 6);
    for expected in ["base", "turret", "upper_arm", "forearm", "wrist_tool", "pillar"] {
        assert!(
            rt_parts.iter().any(|p| p.name == expected),
            "missing Forma link '{expected}' in exported GLB"
        );
    }

    // 3. `.telemetry.png` is valid 1920x1540 PNG matching Forma Goal Planner `png_size`
    let png = &arts
        .iter()
        .find(|a| a.path == PathBuf::from("arm.telemetry.png"))
        .unwrap()
        .bytes;
    assert!(png.len() > 20_000, "telemetry PNG unexpectedly small: {} B", png.len());
    assert_eq!(&png[..8], b"\x89PNG\r\n\x1a\n");
    let w = u32::from_be_bytes([png[16], png[17], png[18], png[19]]);
    let h = u32::from_be_bytes([png[20], png[21], png[22], png[23]]);
    assert_eq!((w, h), (1920, 1540));

    // 4. `.mjcf` & `.usda` exported cleanly
    let mjcf = std::str::from_utf8(
        &arts
            .iter()
            .find(|a| a.path == PathBuf::from("arm.mjcf"))
            .unwrap()
            .bytes,
    )
    .unwrap();
    assert!(mjcf.contains("<mujoco"));
    assert!(mjcf.contains("j_yaw"));
    let usda = std::str::from_utf8(
        &arts
            .iter()
            .find(|a| a.path == PathBuf::from("arm.usda"))
            .unwrap()
            .bytes,
    )
    .unwrap();
    assert!(usda.contains("#usda 1.0"));
}

/// Drive the compiled `bonedry mcp` binary over real stdio JSON-RPC 2.0 using the EXACT
/// protocol Forma's Goal Planner (`examples/goal-planner/product_plan.py` & `rigid-stack/stack.py`)
/// speaks: `initialize`, `notifications/initialized`, `ping`, `tools/list`, `tx(reset)`,
/// `eval(code=..., strict=true, out=[...])` with relative output paths inside a private product cwd,
/// AND Forma-style `export(path="...")`.
#[test]
fn forma_goal_planner_stdio_mcp_protocol_contract() {
    let root = workspace_root();
    let arm_glb = root.join("examples/forma_planner/arm.glb");
    let policy = root.join("examples/policies/forma_arm_reach_ppo.bdpol.json");

    let tmp_dir = std::env::temp_dir().join(format!("bonedry_gp_test_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp_dir);
    std::fs::create_dir_all(&tmp_dir).unwrap();

    let bin = env!("CARGO_BIN_EXE_bonedry");
    let mut child = Command::new(bin)
        .arg("mcp")
        .current_dir(&tmp_dir)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("failed to spawn `bonedry mcp`");

    let mut stdin = child.stdin.take().unwrap();
    let mut reader = BufReader::new(child.stdout.take().unwrap());

    fn rpc(
        stdin: &mut std::process::ChildStdin,
        reader: &mut BufReader<std::process::ChildStdout>,
        id: u64,
        method: &str,
        params: Value,
    ) -> Value {
        let req = json!({"jsonrpc": "2.0", "id": id, "method": method, "params": params});
        writeln!(stdin, "{req}").unwrap();
        stdin.flush().unwrap();
        let mut line = String::new();
        reader.read_line(&mut line).unwrap();
        let resp: Value = serde_json::from_str(&line).expect("invalid JSON-RPC response");
        assert_eq!(resp["id"], json!(id));
        assert!(resp.get("error").is_none(), "unexpected RPC error: {resp}");
        resp["result"].clone()
    }

    // 1. Handshake + ping + catalog (`tools/list`)
    let init = rpc(
        &mut stdin,
        &mut reader,
        1,
        "initialize",
        json!({"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "goal-planner", "version": "1"}}),
    );
    assert_eq!(init["serverInfo"]["name"], "bonedry");
    writeln!(
        stdin,
        "{}",
        json!({"jsonrpc": "2.0", "method": "notifications/initialized"})
    )
    .unwrap();
    stdin.flush().unwrap();

    let _pong = rpc(&mut stdin, &mut reader, 2, "ping", json!({}));
    let catalog = rpc(&mut stdin, &mut reader, 3, "tools/list", json!({}));
    let tool_names: Vec<&str> = catalog["tools"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|t| t["name"].as_str())
        .collect();
    assert_eq!(tool_names, vec!["eval", "inspect", "tx", "export"]);

    // 2. `tx(action="reset")` + `eval(code=..., strict=true, out=[relative paths])`
    let _reset = rpc(&mut stdin, &mut reader, 4, "tools/call", json!({"name": "tx", "arguments": {"action": "reset"}}));
    let code = format!(
        "asm = load(\"{}\")\n\
         rig = asm | rig_from_parts(root=\"base\", name=\"forma_arm_4dof\")\n\
           | joint(\"j_yaw\", parent=\"base\", child=\"turret\", type=\"hinge\", anchor=(0,0,0.082), axis=(0,0,1), range=(-160,160))\n\
           | joint(\"j_shoulder\", parent=\"turret\", child=\"upper_arm\", type=\"hinge\", anchor=(0,0,0.200), axis=(0,1,0), range=(-65,85))\n\
           | joint(\"j_elbow\", parent=\"upper_arm\", child=\"forearm\", type=\"hinge\", anchor=(0,0,0.480), axis=(0,1,0), range=(-110,95))\n\
           | joint(\"j_wrist\", parent=\"forearm\", child=\"wrist_tool\", type=\"hinge\", anchor=(0.26,0,0.480), axis=(0,1,0), range=(-110,110))\n\
           | joint(\"j_pillar\", parent=\"base\", child=\"pillar\", type=\"fixed\", anchor=(0.20,0.22,0.04))\n\
         clip = rig | animate(name=\"gp_rl\", duration=2.5, fps=30, loop=false)\n\
           | policy_rollout(policy=\"{}\", seed=42, end_effector=\"wrist_tool\")\n\
           | lint(swept_collision=true, ldlj=false)",
        arm_glb.display(),
        policy.display()
    );
    let ev = rpc(
        &mut stdin,
        &mut reader,
        5,
        "tools/call",
        json!({
            "name": "eval",
            "arguments": {
                "code": code,
                "strict": true,
                "out": ["arm_rl.glb", "arm.puffer.py", "arm.telemetry.png"]
            }
        }),
    );
    assert!(
        !ev.get("isError").and_then(|v| v.as_bool()).unwrap_or(false),
        "MCP eval returned error: {ev}"
    );

    // 3. Forma-style `export(path="extra.mjcf")`
    let ex = rpc(
        &mut stdin,
        &mut reader,
        6,
        "tools/call",
        json!({"name": "export", "arguments": {"path": "extra.mjcf"}}),
    );
    assert!(
        !ex.get("isError").and_then(|v| v.as_bool()).unwrap_or(false),
        "MCP export(path=...) returned error: {ex}"
    );

    drop(stdin);
    let status = child.wait().unwrap();
    assert!(status.success());

    // Verify all files materialized inside the product cwd and are non-empty
    for fname in ["arm_rl.glb", "arm.puffer.py", "arm.telemetry.png", "extra.mjcf"] {
        let p = tmp_dir.join(fname);
        let meta = std::fs::metadata(&p).unwrap_or_else(|e| panic!("missing {fname}: {e}"));
        assert!(meta.len() > 100, "{fname} too small ({} B)", meta.len());
    }
    let _ = std::fs::remove_dir_all(&tmp_dir);
}
