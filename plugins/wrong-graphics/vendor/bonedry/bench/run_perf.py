#!/usr/bin/env python3
"""
Deterministic Head-to-Head System Performance, Footprint, Inertia & Token Budget Benchmark.
Compares:
  - Blender 5.3.0 headless (bpy)
  - Python (trimesh + scipy + numpy)
  - BoneDry Native (target/release/bonedry)
  - BoneDry WASM (node npm/bin/bonedry.mjs)

All timings measure true cold-start process wall-clock time (ms) and exact Peak RSS (MB)
via `/usr/bin/time -l` (macOS), and verify every produced output against `bench/oracle.py`.
Writes machine-readable results to `bench/results/perf_summary.json` using relative paths only.
"""
import json
import os
import platform
import re
import statistics
import subprocess
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parent.parent
BLENDER = "/Applications/Blender.app/Contents/MacOS/Blender"
BONEDRY = str(ROOT / "target" / "release" / "bonedry")
BONEDRY_WASM_CLI = str(ROOT / "npm" / "bin" / "bonedry.mjs")


def run_timed(cmd, runs=5, env=None):
    """Run command cold `runs` times under `/usr/bin/time -l`, returning median ms & peak RSS MB."""
    times_ms = []
    rss_mb = []
    merged_env = os.environ.copy()
    if env:
        merged_env.update(env)
    for _ in range(runs):
        t0 = time.perf_counter()
        proc = subprocess.run(
            ["/usr/bin/time", "-l", *cmd],
            cwd=str(ROOT),
            env=merged_env,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if proc.returncode != 0:
            raise RuntimeError(f"Command failed ({proc.returncode}): {' '.join(cmd)}\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}")
        m = re.search(r"(\d+)\s+maximum resident set size", proc.stderr)
        rss = int(m.group(1)) / (1024.0 * 1024.0) if m else 0.0
        times_ms.append(dt_ms)
        rss_mb.append(rss)
    return {
        "median_ms": round(statistics.median(times_ms), 2),
        "min_ms": round(min(times_ms), 2),
        "max_ms": round(max(times_ms), 2),
        "peak_rss_mb": round(statistics.median(rss_mb), 2),
        "runs": runs,
    }


def grade_oracle(task, glb_path, extra_path=None):
    cmd = [sys.executable, str(ROOT / "bench" / "oracle.py"), task, str(glb_path)]
    if extra_path is not None:
        cmd.append(str(extra_path))
    p = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True)
    res = json.loads(p.stdout)
    if not res.get("pass"):
        raise RuntimeError(f"Oracle FAILED for {task} ({glb_path}): {res}")
    return res


def dir_size_mb(path: Path) -> float:
    p = subprocess.run(["du", "-sk", str(path)], capture_output=True, text=True, check=True)
    kb = int(p.stdout.split()[0])
    return round(kb / 1024.0, 2)


def measure_inertia_accuracy(urdf_path: Path):
    """Compare BoneDry Blow & Binstock (2004) exact polyhedral inertia vs trimesh on forma_gearbox.glb."""
    ref_scene = trimesh.load(ROOT / "bench" / "fixtures" / "forma_gearbox.glb")
    root = ET.parse(urdf_path).getroot()
    parts = {}
    max_mass_err = 0.0
    max_inertia_err = 0.0
    for lk in root.findall("link"):
        name = lk.attrib["name"]
        inert = lk.find("inertial")
        if inert is None or name not in ref_scene.geometry:
            continue
        bd_mass = float(inert.find("mass").attrib["value"])
        in_el = inert.find("inertia")
        bd_I = np.array([
            [float(in_el.attrib["ixx"]), float(in_el.attrib["ixy"]), float(in_el.attrib["ixz"])],
            [float(in_el.attrib["ixy"]), float(in_el.attrib["iyy"]), float(in_el.attrib["iyz"])],
            [float(in_el.attrib["ixz"]), float(in_el.attrib["iyz"]), float(in_el.attrib["izz"])],
        ], dtype=np.float64)
        bd_eigs = np.sort(np.linalg.eigvalsh(bd_I))

        geom = ref_scene.geometry[name]
        tm_mass = abs(float(geom.volume)) * 7850.0
        tm_I = geom.moment_inertia * 7850.0
        tm_eigs = np.sort(np.linalg.eigvalsh(tm_I))

        mass_rel = abs(bd_mass - tm_mass) / max(1e-12, tm_mass)
        eig_rel = float(np.max(np.abs(bd_eigs - tm_eigs) / np.maximum(1e-12, np.abs(tm_eigs))))
        max_mass_err = max(max_mass_err, mass_rel)
        max_inertia_err = max(max_inertia_err, eig_rel)
        parts[name] = {
            "bonedry_mass_kg": round(bd_mass, 6),
            "trimesh_mass_kg": round(tm_mass, 6),
            "mass_rel_err": round(mass_rel, 8),
            "principal_inertia_rel_err": round(eig_rel, 8),
        }
    return {
        "parts": parts,
        "max_mass_rel_err": round(max_mass_err, 8),
        "max_principal_inertia_rel_err": round(max_inertia_err, 8),
    }


def measure_token_budgets():
    """Measure exact o200k_base token counts for BoneDry DSL spec, GBNF, MCP schema, and baseline scripts."""
    os.environ.setdefault("TIKTOKEN_CACHE_DIR", "/tmp/tiktoken_cache")
    import tiktoken
    enc = tiktoken.get_encoding("o200k_base")

    spec_txt = subprocess.run([BONEDRY, "spec"], cwd=str(ROOT), capture_output=True, text=True, check=True).stdout
    gbnf_txt = subprocess.run([BONEDRY, "spec", "--gbnf"], cwd=str(ROOT), capture_output=True, text=True, check=True).stdout

    # Query live `bonedry mcp` tools/list JSON-RPC
    mcp_req = (
        json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "bench", "version": "1"}}}) + "\n" +
        json.dumps({"jsonrpc": "2.0", "id": 2, "method": "tools/list", "params": {}}) + "\n"
    )
    mcp_out = subprocess.run([BONEDRY, "mcp"], input=mcp_req, cwd=str(ROOT), capture_output=True, text=True, check=True).stdout
    tools_line = [ln for ln in mcp_out.strip().splitlines() if '"id":2' in ln or '"id": 2' in ln][-1]

    bd_t2 = (ROOT / "bench" / "baselines" / "bonedry_t2_gearbox.bd").read_text()
    bl_t2 = (ROOT / "bench" / "baselines" / "blender_t2_gearbox.py").read_text()
    py_t2 = (ROOT / "bench" / "baselines" / "python_t2_gearbox.py").read_text()

    return {
        "tokenizer": "o200k_base",
        "bonedry_spec_tokens": len(enc.encode(spec_txt)),
        "bonedry_gbnf_tokens": len(enc.encode(gbnf_txt)),
        "bonedry_mcp_tools_list_tokens": len(enc.encode(tools_line)),
        "t2_bonedry_script_tokens": len(enc.encode(bd_t2)),
        "t2_blender_script_tokens": len(enc.encode(bl_t2)),
        "t2_python_script_tokens": len(enc.encode(py_t2)),
    }


def main():
    tmp = Path(tempfile.mkdtemp(prefix="bonedry_perf_"))
    b_cfg = tmp / "blender_cfg"
    b_cfg.mkdir(exist_ok=True)
    b_env = {"BLENDER_USER_CONFIG": str(b_cfg)}

    results = {
        "system": {
            "os": f"{platform.system()} {platform.release()}",
            "arch": platform.machine(),
            "python": platform.python_version(),
            "blender": "5.3.0",
        },
        "footprint": {
            "blender_app_mb": dir_size_mb(Path("/Applications/Blender.app")),
            "bonedry_native_mb": round((ROOT / "target" / "release" / "bonedry").stat().st_size / (1024 * 1024), 2),
            "bonedry_wasm_kb": round((ROOT / "npm" / "wasm" / "bonedry.wasm").stat().st_size / 1024, 1),
        },
        "t2_head_to_head": {},
        "bonedry_suite": {},
    }

    # --- 1. T2 Head-to-Head (Forma 2:1 Gearbox Import + Exact Inertia URDF + 61-frame Rigged GLB) ---
    print("Running T2: BoneDry Native...")
    bd_glb, bd_urdf = tmp / "bd_t2.glb", tmp / "bd_t2.urdf"
    bd_t2_stats = run_timed(
        [BONEDRY, "eval", "--strict", "--in", "bench/fixtures/forma_gearbox.glb", "--out", str(bd_glb), "--out", str(bd_urdf), "bench/baselines/bonedry_t2_gearbox.bd"],
        runs=5,
    )
    bd_t2_oracle = grade_oracle("T2", bd_glb, bd_urdf)
    results["t2_head_to_head"]["bonedry_native"] = {**bd_t2_stats, "oracle": bd_t2_oracle}

    print("Running T2: BoneDry WASM (Node)...")
    w_glb, w_urdf = tmp / "wasm_t2.glb", tmp / "wasm_t2.urdf"
    wasm_t2_stats = run_timed(
        ["node", BONEDRY_WASM_CLI, "eval", "--strict", "--in", "bench/fixtures/forma_gearbox.glb", "--out", str(w_glb), "--out", str(w_urdf), "bench/baselines/bonedry_t2_gearbox.bd"],
        runs=5,
    )
    wasm_t2_oracle = grade_oracle("T2", w_glb, w_urdf)
    results["t2_head_to_head"]["bonedry_wasm"] = {**wasm_t2_stats, "oracle": wasm_t2_oracle}

    print("Running T2: Python (trimesh + scipy)...")
    py_glb, py_urdf = tmp / "py_t2.glb", tmp / "py_t2.urdf"
    py_t2_stats = run_timed(
        [sys.executable, "bench/baselines/python_t2_gearbox.py", "bench/fixtures/forma_gearbox.glb", str(py_glb), str(py_urdf)],
        runs=5,
    )
    py_t2_oracle = grade_oracle("T2", py_glb, py_urdf)
    results["t2_head_to_head"]["python_trimesh_scipy"] = {**py_t2_stats, "oracle": py_t2_oracle}

    print("Running T2: Blender 5.3.0 headless (bpy)...")
    bl_glb, bl_urdf = tmp / "bl_t2.glb", tmp / "bl_t2.urdf"
    bl_t2_stats = run_timed(
        [BLENDER, "--background", "--factory-startup", "--python", "bench/baselines/blender_t2_gearbox.py", "--",
         "bench/fixtures/forma_gearbox.glb", str(bl_glb), str(bl_urdf)],
        runs=3,
        env=b_env,
    )
    bl_t2_oracle = grade_oracle("T2", bl_glb, bl_urdf)
    results["t2_head_to_head"]["blender_bpy"] = {**bl_t2_stats, "oracle": bl_t2_oracle}

    # --- 2. Full BoneDry Native Suite across T1..T5 ---
    suite_defs = [
        ("T1_four_bar", "T1", "examples/four_bar.bd", None),
        ("T2_forma_gearbox", "T2", "bench/baselines/bonedry_t2_gearbox.bd", True),
        ("T3_ik_robot_arm", "T3", "examples/ik_robot_arm.bd", None),
        ("T4_swept_ccd", "T4", "bench/baselines/bonedry_t4_swept.bd", None),
        ("T5_biped_gvb_walk", "T5", "examples/biped_walk.bd", None),
    ]
    for key, task, script, need_urdf in suite_defs:
        print(f"Running BoneDry Native suite: {key}...")
        og = tmp / f"{key}.glb"
        cmd = [BONEDRY, "eval", "--strict", "--out", str(og)]
        ou = None
        if need_urdf:
            ou = tmp / f"{key}.urdf"
            cmd += ["--in", "bench/fixtures/forma_gearbox.glb", "--out", str(ou)]
        cmd.append(script)
        st = run_timed(cmd, runs=5)
        orc = grade_oracle(task, og, ou)
        results["bonedry_suite"][key] = {**st, "oracle": orc}

    # --- 3. Exact Polyhedral Inertia Oracle (Blow & Binstock vs trimesh) ---
    print("Verifying exact polyhedral inertia vs trimesh...")
    results["inertia_accuracy"] = measure_inertia_accuracy(bd_urdf)

    # --- 4. Exact o200k_base Token Budgets ---
    print("Measuring exact o200k_base token budgets...")
    results["token_budgets"] = measure_token_budgets()

    # Compute key headline speedups
    bd_ms = results["t2_head_to_head"]["bonedry_native"]["median_ms"]
    bl_ms = results["t2_head_to_head"]["blender_bpy"]["median_ms"]
    py_ms = results["t2_head_to_head"]["python_trimesh_scipy"]["median_ms"]
    bd_rss = results["t2_head_to_head"]["bonedry_native"]["peak_rss_mb"]
    bl_rss = results["t2_head_to_head"]["blender_bpy"]["peak_rss_mb"]
    py_rss = results["t2_head_to_head"]["python_trimesh_scipy"]["peak_rss_mb"]
    results["headline_ratios"] = {
        "speedup_vs_blender": round(bl_ms / max(0.01, bd_ms), 1),
        "speedup_vs_python": round(py_ms / max(0.01, bd_ms), 1),
        "memory_reduction_vs_blender": round(bl_rss / max(0.01, bd_rss), 1),
        "memory_reduction_vs_python": round(py_rss / max(0.01, bd_rss), 1),
        "binary_reduction_vs_blender": round(results["footprint"]["blender_app_mb"] / max(0.01, results["footprint"]["bonedry_native_mb"]), 1),
    }

    out_path = ROOT / "bench" / "results" / "perf_summary.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(results, indent=2) + "\n")
    print(f"\nSaved {out_path.relative_to(ROOT)}")
    print(json.dumps(results["headline_ratios"], indent=2))
    print(json.dumps({k: {"ms": v["median_ms"], "rss_mb": v["peak_rss_mb"]} for k, v in results["t2_head_to_head"].items()}, indent=2))


if __name__ == "__main__":
    main()
