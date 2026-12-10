#!/usr/bin/env python3
"""
Independent verifier & aggregator for the 24-trial Blind Multi-Model LLM Ablation.
Re-executes every saved attempt (`turn_1..turn_3`) for all 3 models x 4 tasks x 2 conditions,
grades every attempt symmetrically with `bench/oracle.py`, measures cold-start execution latency,
and counts exact `o200k_base` code tokens via `tiktoken`.

Outputs sanitized machine-readable results to `bench/results/llm_ablation.json`
(zero absolute personal paths).
"""
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BONEDRY = str(ROOT / "target" / "release" / "bonedry")
BLENDER = "/Applications/Blender.app/Contents/MacOS/Blender"

MODELS = ["flash_lite", "flash", "pro"]
TASKS = ["T1", "T2", "T3", "T4"]
CONDS = ["python_blender", "bonedry"]


def find_trial_dir(trial_id: str) -> Path:
    p1 = ROOT / ".bench_ablation" / trial_id
    if p1.exists():
        return p1
    p2 = Path("/tmp/bd_ablation") / trial_id
    if p2.exists():
        return p2
    return p1


def run_oracle(task: str, glb: Path, urdf: Path = None):
    if not glb.exists():
        return {"pass": False, "error": "out.glb not produced"}
    cmd = [sys.executable, str(ROOT / "bench" / "oracle.py"), task, str(glb)]
    if task == "T2":
        cmd.append(str(urdf) if urdf else "")
    p = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True)
    try:
        return json.loads(p.stdout)
    except Exception:
        return {"pass": False, "error": f"oracle error: {p.stderr.strip() or p.stdout.strip()}"}


def eval_turn(trial_dir: Path, task: str, cond: str, turn: int):
    ext = "bd" if cond == "bonedry" else "py"
    script = trial_dir / f"turn_{turn}.{ext}"
    if not script.exists():
        return None
    code = script.read_text(encoding="utf-8", errors="replace")

    tmp = Path(tempfile.mkdtemp(prefix=f"grade_{task}_{cond}_t{turn}_"))
    out_glb = tmp / "out.glb"
    out_urdf = tmp / "out.urdf"

    if cond == "bonedry":
        cmd = [BONEDRY, "eval", "--strict", "--out", str(out_glb)]
        if task == "T2":
            cmd += ["--in", "bench/fixtures/forma_gearbox.glb", "--out", str(out_urdf)]
        cmd.append(str(script))
        t0 = time.perf_counter()
        proc = subprocess.run(cmd, cwd=str(ROOT), capture_output=True, text=True, timeout=60)
        ms = (time.perf_counter() - t0) * 1000.0
        if proc.returncode != 0:
            orc = {"pass": False, "error": (proc.stderr or proc.stdout).strip()[:300]}
        else:
            orc = run_oracle(task, out_glb, out_urdf if task == "T2" else None)
        shutil.rmtree(tmp, ignore_errors=True)
        return {
            "turn": turn,
            "code": code,
            "exec_ms": round(ms, 2),
            "exit_code": proc.returncode,
            "passed": bool(orc.get("pass")),
            "oracle": orc,
        }
    else:
        # Determine whether script uses Blender bpy or pure Python
        cmd_hint_file = trial_dir / f"turn_{turn}.cmd"
        cmd_hint = cmd_hint_file.read_text().strip().lower() if cmd_hint_file.exists() else ""
        uses_blender = ("import bpy" in code) or ("blender" in cmd_hint and "python3" not in cmd_hint)

        # Redirect hardcoded trial_dir paths to fresh tmp dir so every turn is graded cleanly in isolation
        patched = code.replace(str(trial_dir), str(tmp))
        rel_dir = f".bench_ablation/{trial_dir.name}"
        patched = patched.replace(rel_dir, str(tmp))
        patched = patched.replace(f"/tmp/bd_ablation/{trial_dir.name}", str(tmp))
        run_script = tmp / f"run_turn_{turn}.py"
        run_script.write_text(patched, encoding="utf-8")

        env = os.environ.copy()
        if uses_blender:
            bcfg = tmp / "bcfg"
            bcfg.mkdir(exist_ok=True)
            env["BLENDER_USER_CONFIG"] = str(bcfg)
            cmd = [BLENDER, "--background", "--factory-startup", "--python", str(run_script)]
        else:
            cmd = [sys.executable, str(run_script)]

        t0 = time.perf_counter()
        try:
            proc = subprocess.run(cmd, cwd=str(ROOT), env=env, capture_output=True, text=True, timeout=90)
            ms = (time.perf_counter() - t0) * 1000.0
            rc = proc.returncode
            err_msg = (proc.stderr or proc.stdout).strip()[:300]
        except subprocess.TimeoutExpired:
            ms = 90000.0
            rc = 124
            err_msg = "timeout (90s)"

        if rc != 0 or not out_glb.exists():
            orc = {"pass": False, "error": err_msg or "out.glb missing"}
        else:
            orc = run_oracle(task, out_glb, out_urdf if task == "T2" else None)

        shutil.rmtree(tmp, ignore_errors=True)
        return {
            "turn": turn,
            "code": code,
            "runtime": "blender_bpy" if uses_blender else "python_trimesh_scipy",
            "exec_ms": round(ms, 2),
            "exit_code": rc,
            "passed": bool(orc.get("pass")),
            "oracle": orc,
        }


def main():
    os.environ.setdefault("TIKTOKEN_CACHE_DIR", "/tmp/tiktoken_cache")
    import tiktoken
    enc = tiktoken.get_encoding("o200k_base")

    trials = []
    for model in MODELS:
        for task in TASKS:
            for cond in CONDS:
                trial_id = f"{model}__{task}__{cond}"
                tdir = find_trial_dir(trial_id)
                print(f"Grading {trial_id}...", flush=True)

                turn_results = []
                for k in (1, 2, 3):
                    r = eval_turn(tdir, task, cond, k)
                    if r is None:
                        continue
                    r["tokens_o200k"] = len(enc.encode(r["code"]))
                    r["lines"] = len(r["code"].strip().splitlines())
                    del r["code"]
                    turn_results.append(r)
                    if r["passed"]:
                        break

                pass_at_1 = bool(turn_results and turn_results[0]["passed"])
                pass_at_3 = any(r["passed"] for r in turn_results)
                first_pass = next((r["turn"] for r in turn_results if r["passed"]), None)
                t1_tok = turn_results[0]["tokens_o200k"] if turn_results else 0
                cum_tok = sum(r["tokens_o200k"] for r in turn_results)
                final_r = turn_results[-1] if turn_results else None

                trials.append({
                    "trial_id": trial_id,
                    "model": model,
                    "task": task,
                    "condition": cond,
                    "pass_at_1": pass_at_1,
                    "pass_at_3": pass_at_3,
                    "turns_to_pass": first_pass,
                    "turns_attempted": len(turn_results),
                    "turn1_tokens": t1_tok,
                    "cumulative_tokens": cum_tok,
                    "final_lines": final_r["lines"] if final_r else 0,
                    "final_exec_ms": final_r["exec_ms"] if final_r else None,
                    "runtime": final_r.get("runtime", "bonedry_native") if final_r else None,
                    "final_oracle": final_r["oracle"] if final_r else {"pass": False, "error": "no turns found"},
                    "turns": turn_results,
                })

    def summarize(subset):
        n = len(subset)
        if n == 0:
            return {}
        p1 = sum(1 for t in subset if t["pass_at_1"])
        p3 = sum(1 for t in subset if t["pass_at_3"])
        t1_toks = [t["turn1_tokens"] for t in subset if t["turn1_tokens"] > 0]
        cum_toks = [t["cumulative_tokens"] for t in subset if t["cumulative_tokens"] > 0]
        ms_vals = [t["final_exec_ms"] for t in subset if t["final_exec_ms"] is not None]
        lines_vals = [t["final_lines"] for t in subset if t["final_lines"] > 0]
        return {
            "n": n,
            "pass_at_1_count": p1,
            "pass_at_1_pct": round(100.0 * p1 / n, 1),
            "pass_at_3_count": p3,
            "pass_at_3_pct": round(100.0 * p3 / n, 1),
            "avg_turn1_tokens": round(statistics.mean(t1_toks), 1) if t1_toks else 0.0,
            "avg_cumulative_tokens": round(statistics.mean(cum_toks), 1) if cum_toks else 0.0,
            "avg_lines": round(statistics.mean(lines_vals), 1) if lines_vals else 0.0,
            "median_exec_ms": round(statistics.median(ms_vals), 2) if ms_vals else None,
        }

    summary = {
        "overall": {c: summarize([t for t in trials if t["condition"] == c]) for c in CONDS},
        "by_model": {
            m: {c: summarize([t for t in trials if t["model"] == m and t["condition"] == c]) for c in CONDS}
            for m in MODELS
        },
        "by_task": {
            tk: {c: summarize([t for t in trials if t["task"] == tk and t["condition"] == c]) for c in CONDS}
            for tk in TASKS
        },
    }

    out = {
        "tokenizer": "o200k_base",
        "models": MODELS,
        "tasks": TASKS,
        "conditions": CONDS,
        "max_turns": 3,
        "summary": summary,
        "trials": trials,
    }
    out_path = ROOT / "bench" / "results" / "llm_ablation.json"
    out_path.write_text(json.dumps(out, indent=2) + "\n")
    print(f"\nSaved {out_path.relative_to(ROOT)}")
    print(json.dumps(summary["overall"], indent=2))
    print("\nBy model:")
    print(json.dumps(summary["by_model"], indent=2))


if __name__ == "__main__":
    main()
