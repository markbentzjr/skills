#!/usr/bin/env python3
"""Train a compact (~55 KB) PPO MLP policy on ANY BoneDry-exported `.puffer.py` generic rig env.

Uses `bonedry-puffer`'s generic pure-Rust C-ABI (`bonedry_puffer_rig_*`) for multi-million raw
env steps/sec on CPU, evaluates untrained vs trained success rate and obstacle clearance on
fresh deterministic seeds, and exports a zero-dependency `.bdpol.json` policy ready for native
BoneDry CLI / WASM / Forma Goal Planner rollouts (`policy_rollout` / `policy_blend`).
"""
import argparse
import importlib.util
import json
import math
import os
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
        batch_mean = x.mean(axis=0)
        batch_var = x.var(axis=0)
        batch_count = x.shape[0]
        delta = batch_mean - self.mean
        tot = self.count + batch_count
        new_mean = self.mean + delta * batch_count / tot
        m_a = self.var * self.count
        m_b = batch_var * batch_count
        m2 = m_a + m_b + np.square(delta) * self.count * batch_count / tot
        self.mean = new_mean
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
        log_prob = dist.log_prob(action).sum(-1)
        entropy = dist.entropy().sum(-1)
        value = self.critic(x).squeeze(-1)
        return action, log_prob, entropy, value


def load_puffer_module(puffer_py_path: Path):
    spec = importlib.util.spec_from_file_location("bonedry_rig_env_mod", str(puffer_py_path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def export_bdpol(model: ActorCritic, norm: RunningNorm, rig_spec: dict, total_steps: int, sps: float, eval_rate: float, out_path: Path):
    linears = [m for m in model.actor if isinstance(m, nn.Linear)]
    layers = []
    for i, lin in enumerate(linears):
        w = lin.weight.detach().cpu().numpy().astype(np.float64)
        b = lin.bias.detach().cpu().numpy().astype(np.float64)
        layers.append({
            "in_dim": int(w.shape[1]),
            "out_dim": int(w.shape[0]),
            "weights": [round(float(v), 6) for v in w.reshape(-1)],
            "bias": [round(float(v), 6) for v in b.reshape(-1)],
            "activation": "tanh",
        })
    ee_idx = int(rig_spec.get("ee_link", 0))
    ee_name = rig_spec["links"][ee_idx]["name"] if rig_spec.get("links") else ""
    payload = {
        "format": "bdpol/1.0",
        "obs_dim": int(norm.mean.shape[0]),
        "act_dim": int(linears[-1].out_features),
        "obs_mean": [round(float(v), 6) for v in norm.mean],
        "obs_std": [round(float(v), 6) for v in np.sqrt(np.maximum(norm.var, 1e-6))],
        "layers": layers,
        "metadata": {
            "trainer": "bonedry-puffer-rig-ppo",
            "env_name": f"BoneDryRig-{rig_spec.get('rig_name', 'custom')}",
            "total_steps": int(total_steps),
            "sps": round(float(sps), 1),
            "eval_survival_rate": round(float(eval_rate), 4),
            "task": rig_spec.get("task", "reach"),
            "end_effector": ee_name,
            "joint_names": list(rig_spec.get("actuated_joints", [])),
        },
    }
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(payload, separators=(",", ":")))


@torch.no_grad()
def evaluate_policy(env_cls, model: ActorCritic, norm: RunningNorm, n_eval=64, seed=9001, lib_path=None):
    env = env_cls(num_envs=n_eval, seed=seed, lib_path=lib_path)
    obs, _ = env.reset()
    max_steps = int(env.spec.get("max_steps", 180))
    success_ep = np.zeros(n_eval, dtype=bool)
    min_dist_ep = np.full(n_eval, 10.0, dtype=np.float32)
    min_clr_ep = np.full(n_eval, 10.0, dtype=np.float32)
    for _ in range(max_steps):
        x = torch.from_numpy(norm.normalize(obs))
        act = model.actor(x).numpy()
        obs, _rew, done, _trunc, _ = env.step(act)
        min_dist_ep = np.minimum(min_dist_ep, env.distances)
        min_clr_ep = np.minimum(min_clr_ep, env.clearances)
        success_ep |= (env.successes > 0)
    env.close()
    return float(success_ep.mean()), float(min_dist_ep.mean()), float(min_clr_ep.min()), int((min_clr_ep < 0.0).sum())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--env-py", required=True, help="Path to BoneDry-exported .puffer.py")
    ap.add_argument("--out", required=True, help="Output .bdpol.json policy path")
    ap.add_argument("--lib", default=None, help="Path to libbonedry_puffer.{dylib,so}")
    ap.add_argument("--num-envs", type=int, default=128)
    ap.add_argument("--updates", type=int, default=420)
    ap.add_argument("--rollout-steps", type=int, default=128)
    ap.add_argument("--hidden", type=int, default=64)
    ap.add_argument("--seed", type=int, default=42)
    args = ap.parse_args()

    torch.manual_seed(args.seed)
    np.random.seed(args.seed)
    torch.set_num_threads(4)

    mod = load_puffer_module(Path(args.env_py))
    env_cls = mod.BoneDryRigPufferEnv
    env = env_cls(num_envs=args.num_envs, seed=args.seed, lib_path=args.lib)
    obs_dim, act_dim = env.obs_dim, env.act_dim

    # Raw C-ABI throughput benchmark (zero Python/PyTorch overhead)
    t_b0 = time.perf_counter()
    z_act = np.zeros((args.num_envs, act_dim), dtype=np.float32)
    env.reset()
    for _ in range(500):
        env.step(z_act)
    raw_sps = (500 * args.num_envs) / (time.perf_counter() - t_b0)
    print(f"[bonedry-puffer] Generic rig `{env.spec['rig_name']}` (obs={obs_dim}, act={act_dim}) raw C-ABI speed: {raw_sps:,.0f} steps/sec")

    model = ActorCritic(obs_dim, act_dim, hidden=args.hidden)
    norm = RunningNorm(obs_dim)
    opt = torch.optim.Adam(model.parameters(), lr=1.4e-3, eps=1e-5)

    # Baseline untrained evaluation
    base_succ, base_dist, base_clr, base_cols = evaluate_policy(env_cls, model, norm, n_eval=64, seed=9001, lib_path=args.lib)
    print(f"[baseline untrained] reach_success={base_succ*100:.1f}%  mean_min_err={base_dist*100:.1f}cm  collisions={base_cols}/64")

    obs, _ = env.reset()
    norm.update(obs)
    N, T = args.num_envs, args.rollout_steps
    gamma, gae_lam = 0.99, 0.95
    clip_coef = 0.2

    b_obs = np.zeros((T, N, obs_dim), dtype=np.float32)
    b_act = np.zeros((T, N, act_dim), dtype=np.float32)
    b_logp = np.zeros((T, N), dtype=np.float32)
    b_rew = np.zeros((T, N), dtype=np.float32)
    b_done = np.zeros((T, N), dtype=np.float32)
    b_val = np.zeros((T, N), dtype=np.float32)

    t0 = time.perf_counter()
    total_steps = 0
    best_succ = -1.0

    for upd in range(1, args.updates + 1):
        frac = 1.0 - (upd - 1) / args.updates
        for pg in opt.param_groups:
            pg["lr"] = max(1.5e-4, 1.4e-3 * frac)

        for t in range(T):
            norm.update(obs)
            x_norm = norm.normalize(obs)
            b_obs[t] = x_norm
            with torch.no_grad():
                act_t, logp_t, _ent, val_t = model.get_action_and_value(torch.from_numpy(x_norm))
            act_np = np.clip(act_t.numpy(), -1.0, 1.0)
            b_act[t] = act_np
            b_logp[t] = logp_t.numpy()
            b_val[t] = val_t.numpy()

            obs, rew, done, _trunc, _ = env.step(act_np)
            b_rew[t] = rew
            b_done[t] = done.astype(np.float32)
            total_steps += N

        with torch.no_grad():
            next_val = model.critic(torch.from_numpy(norm.normalize(obs))).squeeze(-1).numpy()

        adv = np.zeros((T, N), dtype=np.float32)
        lastgaelam = np.zeros(N, dtype=np.float32)
        for t in reversed(range(T)):
            next_nonterm = 1.0 - b_done[t]
            next_v = next_val if t == T - 1 else b_val[t + 1]
            delta = b_rew[t] + gamma * next_v * next_nonterm - b_val[t]
            lastgaelam = delta + gamma * gae_lam * next_nonterm * lastgaelam
            adv[t] = lastgaelam
        ret = adv + b_val

        f_obs = torch.from_numpy(b_obs.reshape(-1, obs_dim))
        f_act = torch.from_numpy(b_act.reshape(-1, act_dim))
        f_logp = torch.from_numpy(b_logp.reshape(-1))
        f_adv = torch.from_numpy(adv.reshape(-1))
        f_adv = (f_adv - f_adv.mean()) / (f_adv.std() + 1e-8)
        f_ret = torch.from_numpy(ret.reshape(-1))

        bs = T * N
        mb = 1024
        idx = np.arange(bs)
        for _ in range(4):
            np.random.shuffle(idx)
            for start in range(0, bs, mb):
                bi = idx[start:start + mb]
                _, new_logp, ent, new_val = model.get_action_and_value(f_obs[bi], f_act[bi])
                ratio = torch.exp(new_logp - f_logp[bi])
                pg1 = -f_adv[bi] * ratio
                pg2 = -f_adv[bi] * torch.clamp(ratio, 1.0 - clip_coef, 1.0 + clip_coef)
                pg_loss = torch.max(pg1, pg2).mean()
                v_loss = 0.5 * ((new_val - f_ret[bi]) ** 2).mean()
                loss = pg_loss + 0.5 * v_loss - 0.002 * ent.mean()
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), 0.5)
                opt.step()

        if upd % 40 == 0 or upd == args.updates:
            elapsed = time.perf_counter() - t0
            sps = total_steps / elapsed
            succ, mdist, mclr, cols = evaluate_policy(env_cls, model, norm, n_eval=64, seed=9001, lib_path=args.lib)
            print(f"[upd {upd:3d}/{args.updates}] steps={total_steps:,} sps={sps:,.0f} eval_reach={succ*100:.1f}% mean_min_err={mdist*100:.1f}cm min_clr={mclr*100:.1f}cm cols={cols}/64")
            if succ >= best_succ:
                best_succ = succ
                export_bdpol(model, norm, env.spec, total_steps, sps, succ, Path(args.out))

    env.close()
    print(f"Saved best policy (eval_reach={best_succ*100:.1f}%) to {args.out}")


if __name__ == "__main__":
    main()
