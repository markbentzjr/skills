#!/usr/bin/env python3
"""
Train a real Foot-Scrambling Push-Recovery Balance PPO policy using BoneDry's
native Rust PufferLib C-ABI vectorized environment (`libbonedry_puffer.{dylib,so}`).

1. Exports `humanoid_balance_rig` -> `balance.puffer.py` + `balance.mjcf` via `bonedry eval`.
2. Benchmarks raw native Rust C-ABI vectorized stepping throughput (SPS).
3. Verifies untrained random policy baseline (falls rapidly on first shove).
4. Trains a 2x64 Tanh MLP Actor-Critic via clipped PPO + GAE + obs running normalization.
5. Exports trained weights to compact zero-runtime `examples/policies/balance_ppo.bdpol.json`.
"""
import importlib.util
import json
import subprocess
import sys
import time
from pathlib import Path
import numpy as np
import torch
import torch.nn as nn

ROOT = Path(__file__).resolve().parent.parent
BONEDRY = ROOT / "target" / "release" / "bonedry"
OUT_POLICY = ROOT / "examples" / "policies" / "balance_ppo.bdpol.json"


class RunningMeanStd:
    def __init__(self, shape):
        self.mean = np.zeros(shape, dtype=np.float64)
        self.var = np.ones(shape, dtype=np.float64)
        self.count = 1e-4

    def update(self, x: np.ndarray):
        batch_mean = np.mean(x, axis=0)
        batch_var = np.var(x, axis=0)
        batch_count = x.shape[0]
        delta = batch_mean - self.mean
        tot_count = self.count + batch_count
        new_mean = self.mean + delta * batch_count / tot_count
        m_a = self.var * self.count
        m_b = batch_var * batch_count
        M2 = m_a + m_b + np.square(delta) * self.count * batch_count / tot_count
        self.mean = new_mean
        self.var = M2 / tot_count
        self.count = tot_count

    def normalize(self, x: np.ndarray) -> np.ndarray:
        return np.clip((x - self.mean) / np.sqrt(self.var + 1e-6), -10.0, 10.0).astype(np.float32)


class ActorCritic(nn.Module):
    def __init__(self, obs_dim: int, act_dim: int, hidden: int = 64):
        super().__init__()
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, hidden),
            nn.Tanh(),
            nn.Linear(hidden, hidden),
            nn.Tanh(),
            nn.Linear(hidden, act_dim),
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
                nn.init.orthogonal_(m.weight, gain=np.sqrt(2.0))
                nn.init.zeros_(m.bias)
        nn.init.orthogonal_(self.actor[-1].weight, gain=0.05)
        nn.init.orthogonal_(self.critic[-1].weight, gain=1.0)

    def get_action_and_value(self, x, action=None):
        mean = self.actor(x)
        std = torch.exp(self.log_std.clamp(-2.2, 0.4)).expand_as(mean)
        dist = torch.distributions.Normal(mean, std)
        if action is None:
            action = dist.sample()
        log_prob = dist.log_prob(action).sum(-1)
        entropy = dist.entropy().sum(-1)
        value = self.critic(x).squeeze(-1)
        return action, log_prob, entropy, value


def export_bdpol(model: ActorCritic, rms: RunningMeanStd, path: Path, meta: dict):
    layers = []
    linear_layers = [m for m in model.actor if isinstance(m, nn.Linear)]
    for idx, lin in enumerate(linear_layers):
        act = "tanh" if idx < len(linear_layers) - 1 else "linear"
        w = lin.weight.detach().cpu().numpy().astype(np.float64)
        b = lin.bias.detach().cpu().numpy().astype(np.float64)
        layers.append({
            "in_dim": int(w.shape[1]),
            "out_dim": int(w.shape[0]),
            "weights": [round(float(v), 6) for v in w.reshape(-1)],
            "bias": [round(float(v), 6) for v in b.reshape(-1)],
            "activation": act,
        })
    payload = {
        "format": "bonedry-mlp-v1",
        "obs_dim": int(rms.mean.shape[0]),
        "act_dim": int(linear_layers[-1].out_features),
        "obs_mean": [round(float(v), 6) for v in rms.mean],
        "obs_std": [round(float(v), 6) for v in np.sqrt(rms.var + 1e-6)],
        "layers": layers,
        "metadata": meta,
    }
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, separators=(",", ":")))
    print(f"Exported pure-Rust policy -> {path.relative_to(ROOT)} ({path.stat().st_size / 1024:.1f} KB)")


def main():
    torch.manual_seed(42)
    np.random.seed(42)
    torch.set_num_threads(4)

    # 1. Generate PufferLib env wrapper + MuJoCo MJCF directly from BoneDry CLI!
    gen_dir = ROOT / "rl" / "generated"
    gen_dir.mkdir(parents=True, exist_ok=True)
    puffer_py = gen_dir / "balance.puffer.py"
    mjcf_xml = gen_dir / "balance.mjcf"
    subprocess.run(
        [
            str(BONEDRY), "eval",
            "-e", 'rig = humanoid_balance_rig("balance_walker")',
            "--out", str(puffer_py),
            "--out", str(mjcf_xml),
        ],
        cwd=str(ROOT),
        check=True,
        stdout=subprocess.DEVNULL,
    )
    print(f"Generated {puffer_py.relative_to(ROOT)} and {mjcf_xml.relative_to(ROOT)} via bonedry-puffer addon")

    spec = importlib.util.spec_from_file_location("bonedry_puffer_env", puffer_py)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    num_envs = 128
    env = mod.BoneDryBalancePufferEnv(num_envs=num_envs, seed=42, shove_scale=0.68)

    # 2. Benchmark raw native Rust C-ABI stepping throughput (SPS)
    obs, _ = env.reset()
    zeros = np.zeros((num_envs, env.act_dim), dtype=np.float32)
    t_b0 = time.perf_counter()
    for _ in range(500):
        env.step(zeros)
    dt_b = time.perf_counter() - t_b0
    raw_sps = (500 * num_envs) / dt_b
    print(f"Native Rust PufferEnv C-ABI throughput: {raw_sps:,.0f} steps/sec ({num_envs} envs)")

    # 3. Verify untrained random baseline falls on shoves
    obs, _ = env.reset()
    untrained_done, untrained_fell = 0, 0
    for _ in range(250):
        rand_act = np.random.uniform(-1.0, 1.0, size=(num_envs, env.act_dim)).astype(np.float32)
        _, _, term, _, _ = env.step(rand_act)
        mask = term > 0
        untrained_done += int(np.sum(mask))
        untrained_fell += int(np.sum(env.fells[mask] > 0))
    untrained_surv = 100.0 * (1.0 - untrained_fell / max(1, untrained_done))
    print(f"Untrained random policy survival: {untrained_surv:.1f}% ({untrained_done - untrained_fell}/{untrained_done} episodes)")

    # 4. Train PPO policy (PuffeRL-style vectorized rollout + GAE + clipped surrogate)
    obs, _ = env.reset()
    rms = RunningMeanStd(env.obs_dim)
    rms.update(obs)
    model = ActorCritic(env.obs_dim, env.act_dim, hidden=64)
    opt = torch.optim.Adam(model.parameters(), lr=3e-3, eps=1e-5)

    horizon = 128
    num_updates = 380
    total_env_steps = num_updates * horizon * num_envs
    batch_size = horizon * num_envs
    minibatch_size = 1024
    gamma, gae_lambda = 0.99, 0.95
    clip_coef, ent_coef, vf_coef = 0.2, 0.004, 0.5

    obs_buf = np.zeros((horizon, num_envs, env.obs_dim), dtype=np.float32)
    act_buf = np.zeros((horizon, num_envs, env.act_dim), dtype=np.float32)
    logp_buf = np.zeros((horizon, num_envs), dtype=np.float32)
    rew_buf = np.zeros((horizon, num_envs), dtype=np.float32)
    done_buf = np.zeros((horizon, num_envs), dtype=np.float32)
    val_buf = np.zeros((horizon, num_envs), dtype=np.float32)

    t_train0 = time.perf_counter()
    last_surv = 0.0
    best_surv = -1.0
    best_state = None
    best_rms = None

    for upd in range(1, num_updates + 1):
        # Cosine LR schedule from 2.5e-3 down to 2e-4
        frac = 0.5 * (1.0 + np.cos(np.pi * (upd - 1) / num_updates))
        opt.param_groups[0]["lr"] = 2e-4 + (2.5e-3 - 2e-4) * frac

        ep_done = 0
        ep_fell = 0
        ep_steps_sum = 0

        for t in range(horizon):
            if upd <= 120:
                rms.update(obs)
            obs_norm = rms.normalize(obs)
            obs_buf[t] = obs_norm
            with torch.no_grad():
                obs_t = torch.from_numpy(obs_norm)
                act_t, logp_t, _, val_t = model.get_action_and_value(obs_t)
            act_np = act_t.numpy()
            act_buf[t] = act_np
            logp_buf[t] = logp_t.numpy()
            val_buf[t] = val_t.numpy()

            next_obs, rew, term, _, _ = env.step(np.clip(act_np, -1.0, 1.0))
            rew_buf[t] = rew
            done_buf[t] = term.astype(np.float32)
            mask = term > 0
            if np.any(mask):
                ep_done += int(np.sum(mask))
                ep_fell += int(np.sum(env.fells[mask] > 0))
                ep_steps_sum += int(np.sum(env.steps[mask]))
            obs = next_obs

        with torch.no_grad():
            next_val = model.critic(torch.from_numpy(rms.normalize(obs))).squeeze(-1).numpy()

        adv = np.zeros_like(rew_buf)
        lastgaelam = np.zeros(num_envs, dtype=np.float32)
        for t in reversed(range(horizon)):
            next_nonterm = 1.0 - done_buf[t]
            next_v = next_val if t == horizon - 1 else val_buf[t + 1]
            delta = rew_buf[t] + gamma * next_v * next_nonterm - val_buf[t]
            lastgaelam = delta + gamma * gae_lambda * next_nonterm * lastgaelam
            adv[t] = lastgaelam
        ret = adv + val_buf

        b_obs = torch.from_numpy(obs_buf.reshape(batch_size, env.obs_dim))
        b_act = torch.from_numpy(act_buf.reshape(batch_size, env.act_dim))
        b_logp = torch.from_numpy(logp_buf.reshape(batch_size))
        b_adv = torch.from_numpy(adv.reshape(batch_size))
        b_ret = torch.from_numpy(ret.reshape(batch_size))

        inds = np.arange(batch_size)
        for _epoch in range(4):
            np.random.shuffle(inds)
            for start in range(0, batch_size, minibatch_size):
                mb = inds[start:start + minibatch_size]
                _, new_logp, entropy, new_val = model.get_action_and_value(b_obs[mb], b_act[mb])
                ratio = (new_logp - b_logp[mb]).exp()
                mb_adv = b_adv[mb]
                mb_adv = (mb_adv - mb_adv.mean()) / (mb_adv.std() + 1e-8)
                pg_loss1 = -mb_adv * ratio
                pg_loss2 = -mb_adv * torch.clamp(ratio, 1.0 - clip_coef, 1.0 + clip_coef)
                pg_loss = torch.max(pg_loss1, pg_loss2).mean()
                v_loss = 0.5 * ((new_val - b_ret[mb]) ** 2).mean()
                loss = pg_loss - ent_coef * entropy.mean() + vf_coef * v_loss
                opt.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(model.parameters(), 0.5)
                opt.step()

        if ep_done >= 8:
            surv_now = 100.0 * (1.0 - ep_fell / ep_done)
            last_surv = surv_now
            if surv_now >= best_surv:
                best_surv = surv_now
                best_state = {k: v.detach().cpu().clone() for k, v in model.state_dict().items()}
                best_rms = (rms.mean.copy(), rms.var.copy())

        if upd % 30 == 0 or upd == 1 or upd == num_updates:
            elapsed = time.perf_counter() - t_train0
            sps = (upd * batch_size) / max(1e-6, elapsed)
            avg_st = ep_steps_sum / max(1, ep_done)
            print(
                f"upd {upd:3d}/{num_updates} | steps={upd * batch_size:7,d} | "
                f"sps={sps:7,.0f} | mean_rew={rew_buf.mean():+.3f} | "
                f"survival={last_surv:5.1f}% (best {best_surv:5.1f}%) | avg_steps={avg_st:4.1f}",
                flush=True,
            )

    if best_state is not None:
        model.load_state_dict(best_state)
        rms.mean, rms.var = best_rms

    # Deterministic eval across 64 fresh seeds at shove_scale=0.65
    eval_env = mod.BoneDryBalancePufferEnv(num_envs=64, seed=9999, shove_scale=0.65)
    e_obs, _ = eval_env.reset()
    e_done, e_fell, e_steps = 0, 0, 0
    for _ in range(260):
        with torch.no_grad():
            e_act = model.actor(torch.from_numpy(rms.normalize(e_obs))).clamp(-1.0, 1.0).numpy()
        e_obs, _, e_term, _, _ = eval_env.step(e_act)
        mask = e_term > 0
        if np.any(mask):
            e_done += int(np.sum(mask))
            e_fell += int(np.sum(eval_env.fells[mask] > 0))
            e_steps += int(np.sum(eval_env.steps[mask]))
    det_surv = 100.0 * (1.0 - e_fell / max(1, e_done))
    print(f"Deterministic eval (shove=0.65x, 64 seeds): survival={det_surv:.1f}% ({e_done - e_fell}/{e_done}), avg_steps={e_steps/max(1,e_done):.1f}")
    eval_env.close()

    train_elapsed = time.perf_counter() - t_train0
    train_sps = total_env_steps / max(1e-6, train_elapsed)
    env.close()

    export_bdpol(
        model,
        rms,
        OUT_POLICY,
        {
            "trainer": "BoneDry-Puffer PPO (2x64 Tanh MLP)",
            "env_name": "BoneDryBalancePufferEnv",
            "total_steps": int(total_env_steps),
            "sps": round(float(train_sps), 1),
            "raw_c_abi_sps": round(float(raw_sps), 1),
            "untrained_survival_pct": round(float(untrained_surv), 1),
            "eval_survival_rate": round(float(det_surv / 100.0), 4),
        },
    )


if __name__ == "__main__":
    main()
