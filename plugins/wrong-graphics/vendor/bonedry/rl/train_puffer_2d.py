#!/usr/bin/env python3
"""Train a compact (~45 KB) PPO MLP policy on ANY BoneDry 2D `.puffer2d.py` rig env.

Benchmarks raw pure-Rust C-ABI throughput (`bonedry_puffer_rig2d_*`), runs vectorized PPO
training on CPU, evaluates untrained vs trained reach error on fresh deterministic seeds,
and exports a zero-dependency `.bdpol.json` policy ready for native BoneDry 2D CLI / WASM
rollouts (`policy_rollout` / `policy_blend`).
"""
import argparse
import importlib.util
import json
import math
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn


class RunningNorm:
    def __init__(self, shape):
        self.mean = np.zeros(shape, dtype=np.float64)
        self.var = np.ones(shape, dtype=np.float64)
        self.count = 1e-4

    def update(self, x):
        x = np.asarray(x, dtype=np.float64)
        bm = x.mean(axis=0)
        bv = x.var(axis=0)
        bc = x.shape[0]
        delta = bm - self.mean
        tot = self.count + bc
        self.mean = self.mean + delta * bc / tot
        m2 = self.var * self.count + bv * bc + np.square(delta) * self.count * bc / tot
        self.var = m2 / tot
        self.count = tot

    def normalize(self, x):
        std = np.sqrt(np.maximum(self.var, 1e-6))
        return np.clip((x - self.mean) / std, -10.0, 10.0).astype(np.float32)


class ActorCritic(nn.Module):
    def __init__(self, obs_dim, act_dim, hidden=64):
        super().__init__()
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.Tanh(),
            nn.Linear(hidden, hidden),
            nn.Tanh(),
            nn.Linear(hidden, act_dim),
            nn.Tanh(),
        )
        self.critic = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.Tanh(),
            nn.Linear(hidden, hidden),
            nn.Tanh(),
            nn.Linear(hidden, 1),
        )
        self.log_std = nn.Parameter(torch.full((act_dim,), -0.45))
        for m in self.modules():
            if isinstance(m, nn.Linear):
                nn.init.orthogonal_(m.weight, gain=math.sqrt(2.0))
                nn.init.zeros_(m.bias)
        nn.init.orthogonal_(self.actor[-2].weight, gain=0.05)
        nn.init.orthogonal_(self.critic[-1].weight, gain=1.0)

    def get_action_and_value(self, x, action=None):
        mean = self.actor(x)
        std = torch.exp(self.log_std.clamp(-2.4, 0.35)).expand_as(mean)
        dist = torch.distributions.Normal(mean, std)
        if action is None:
            action = dist.sample()
        return action, dist.log_prob(action).sum(-1), dist.entropy().sum(-1), self.critic(x).squeeze(-1)


def load_puffer2d_module(path: Path):
    spec = importlib.util.spec_from_file_location("bonedry_rig2d_env_mod", str(path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def benchmark_raw_sps(env_cls, lib_path: str | None, num_envs=128, steps=400):
    env = env_cls(num_envs=num_envs, seed=1, lib_path=lib_path)
    env.reset()
    acts = np.zeros((num_envs, env.act_dim), dtype=np.float32)
    t0 = time.perf_counter()
    for _ in range(steps):
        env.step(acts)
    dt = max(time.perf_counter() - t0, 1e-9)
    env.close()
    return (num_envs * steps) / dt


@torch.no_grad()
def evaluate_policy(env_cls, model: ActorCritic, norm: RunningNorm, lib_path: str | None, seed=777, num_envs=64, steps=180):
    env = env_cls(num_envs=num_envs, seed=seed, lib_path=lib_path)
    obs = env.reset().copy()
    best_dist = np.full(num_envs, 1e9, dtype=np.float64)
    for _ in range(steps):
        x = torch.from_numpy(norm.normalize(obs))
        act = model.actor(x).numpy()
        obs, _, _ = env.step(act)
        obs = obs.copy()
        # Last 2 elements of obs are delta_xy = target - ee
        dist = np.linalg.norm(obs[:, -2:], axis=1)
        best_dist = np.minimum(best_dist, dist)
    env.close()
    final_dist = np.linalg.norm(obs[:, -2:], axis=1)
    success_rate = float(np.mean(best_dist < 0.08))
    return success_rate, float(np.mean(final_dist)), float(np.mean(best_dist))


def export_bdpol(model: ActorCritic, norm: RunningNorm, rig_spec: dict, total_steps: int, sps: float, success_rate: float, out_path: Path):
    linears = [m for m in model.actor if isinstance(m, nn.Linear)]
    layers = []
    for lin in linears:
        w = lin.weight.detach().cpu().numpy().astype(np.float64)
        b = lin.bias.detach().cpu().numpy().astype(np.float64)
        layers.append({
            "in_dim": int(w.shape[1]),
            "out_dim": int(w.shape[0]),
            "weights": [round(float(v), 6) for v in w.reshape(-1)],
            "bias": [round(float(v), 6) for v in b.reshape(-1)],
            "activation": "tanh",
        })
    payload = {
        "format": "bdpol/1.0",
        "obs_dim": int(norm.mean.shape[0]),
        "act_dim": int(linears[-1].out_features),
        "obs_mean": [round(float(v), 6) for v in norm.mean],
        "obs_std": [round(float(v), 6) for v in np.sqrt(np.maximum(norm.var, 1e-6))],
        "layers": layers,
        "metadata": {
            "trainer": "bonedry-puffer-rig2d-ppo",
            "env_name": f"BoneDryRig2D-{rig_spec.get('rig_name', 'custom')}",
            "total_steps": int(total_steps),
            "sps": round(float(sps), 1),
            "eval_survival_rate": round(float(success_rate), 4),
        },
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, separators=(",", ":")))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--env-py", required=True, help="Path to BoneDry-exported .puffer2d.py")
    ap.add_argument("--out", required=True, help="Output .bdpol.json path")
    ap.add_argument("--lib", default=None, help="Optional explicit path to libbonedry_puffer")
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--rollout-steps", type=int, default=64)
    ap.add_argument("--updates", type=int, default=90)
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    np.random.seed(args.seed)

    mod = load_puffer2d_module(Path(args.env_py))
    rig_spec = json.loads(mod.RIG2D_SPEC_JSON)
    env_cls = mod.BoneDry2DPufferEnv

    raw_sps = benchmark_raw_sps(env_cls, args.lib, num_envs=args.num_envs)
    print(f"[bonedry-puffer2d] Raw C-ABI throughput ({args.num_envs} envs): {raw_sps:,.0f} steps/sec")

    env = env_cls(num_envs=args.num_envs, seed=args.seed, lib_path=args.lib)
    obs_dim, act_dim = env.obs_dim, env.act_dim
    model = ActorCritic(obs_dim, act_dim, hidden=64)
    norm = RunningNorm(obs_dim)
    opt = torch.optim.Adam(model.parameters(), lr=3e-3, eps=1e-5)

    obs = env.reset().copy()
    norm.update(obs)
    pre_succ, pre_err, pre_best = evaluate_policy(env_cls, model, norm, args.lib)
    print(f"[eval BEFORE] success={pre_succ*100:.1f}%  mean_final_err={pre_err*100:.1f} cm  best_err={pre_best*100:.1f} cm")

    n_envs = args.num_envs
    T = args.rollout_steps
    total_steps = 0
    t_start = time.perf_counter()

    for upd in range(1, args.updates + 1):
        b_obs = np.zeros((T, n_envs, obs_dim), dtype=np.float32)
        b_act = np.zeros((T, n_envs, act_dim), dtype=np.float32)
        b_logp = np.zeros((T, n_envs), dtype=np.float32)
        b_rew = np.zeros((T, n_envs), dtype=np.float32)
        b_done = np.zeros((T, n_envs), dtype=np.float32)
        b_val = np.zeros((T, n_envs), dtype=np.float32)

        for t in range(T):
            norm.update(obs)
            n_obs = norm.normalize(obs)
            b_obs[t] = n_obs
            with torch.no_grad():
                a, lp, _, v = model.get_action_and_value(torch.from_numpy(n_obs))
            a_np = a.numpy()
            b_act[t] = a_np
            b_logp[t] = lp.numpy()
            b_val[t] = v.numpy()
            nxt, r, d = env.step(a_np)
            b_rew[t] = r
            b_done[t] = d.astype(np.float32)
            obs = nxt.copy()
            total_steps += n_envs

        with torch.no_grad():
            next_val = model.critic(torch.from_numpy(norm.normalize(obs))).squeeze(-1).numpy()

        adv = np.zeros_like(b_rew)
        last_gae = np.zeros(n_envs, dtype=np.float32)
        for t in reversed(range(T)):
            nt = 1.0 - b_done[t]
            nv = next_val if t == T - 1 else b_val[t + 1]
            delta = b_rew[t] + 0.98 * nv * nt - b_val[t]
            last_gae = delta + 0.98 * 0.95 * nt * last_gae
            adv[t] = last_gae
        ret = adv + b_val

        f_obs = torch.from_numpy(b_obs.reshape(-1, obs_dim))
        f_act = torch.from_numpy(b_act.reshape(-1, act_dim))
        f_logp = torch.from_numpy(b_logp.reshape(-1))
        f_adv = torch.from_numpy(adv.reshape(-1))
        f_adv = (f_adv - f_adv.mean()) / (f_adv.std() + 1e-8)
        f_ret = torch.from_numpy(ret.reshape(-1))

        batch = T * n_envs
        mb = 512
        for _ in range(4):
            perm = torch.randperm(batch)
            for s in range(0, batch, mb):
                idx = perm[s : s + mb]
                _, new_lp, ent, val = model.get_action_and_value(f_obs[idx], f_act[idx])
                ratio = (new_lp - f_logp[idx]).exp()
                p1 = -f_adv[idx] * ratio
                p2 = -f_adv[idx] * ratio.clamp(0.8, 1.2)
                loss = torch.max(p1, p2).mean() + 0.5 * ((val - f_ret[idx]) ** 2).mean() - 0.004 * ent.mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), 0.5)
                opt.step()

        if upd % 30 == 0 or upd == args.updates:
            sps = total_steps / max(time.perf_counter() - t_start, 1e-9)
            print(f"  upd {upd:3d}/{args.updates} | steps={total_steps:,} | PPO SPS={sps:,.0f} | mean_rew={b_rew.mean():.3f}")

    train_sps = total_steps / max(time.perf_counter() - t_start, 1e-9)
    post_succ, post_err, post_best = evaluate_policy(env_cls, model, norm, args.lib)
    print(f"[eval AFTER ] success={post_succ*100:.1f}%  mean_final_err={post_err*100:.1f} cm  best_err={post_best*100:.1f} cm")
    env.close()

    out_path = Path(args.out)
    export_bdpol(model, norm, rig_spec, total_steps, raw_sps, post_succ, out_path)
    print(f"Saved {out_path} ({out_path.stat().st_size / 1024:.1f} KB) | train_sps={train_sps:,.0f}")


if __name__ == "__main__":
    main()
