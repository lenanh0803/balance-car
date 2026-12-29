"""
R7 RL Training Pipeline (SAC & PPO Comparison across 3 Random Seeds).
- Strictly separates Train (DR seeds 101, 102, 103) and Validation (fixed 12 scenarios, seed=2026).
- Saves best checkpoint based ONLY on Validation return (no test leakage!).
- Exports learning curve data CSV + publication plot results/figures/fig03_rl_learning_curves.png.
"""

from __future__ import annotations

import json
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import torch
from stable_baselines3 import PPO, SAC
from stable_baselines3.common.callbacks import BaseCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.utils import set_random_seed

from ai_rl.env.twsbr_env import TWSBREnv


VAL_SCENARIOS = [
    # 12 fixed validation scenarios (seed=2026) independent from Train & Test
    {"theta0_deg": 8.0, "x_ref": 0.0, "push_f": 0.0, "mass_scale": 1.00},
    {"theta0_deg": -10.0, "x_ref": 0.0, "push_f": 0.0, "mass_scale": 1.00},
    {"theta0_deg": 14.0, "x_ref": 0.0, "push_f": 0.0, "mass_scale": 1.15},
    {"theta0_deg": -14.0, "x_ref": 0.0, "push_f": 0.0, "mass_scale": 0.90},
    {"theta0_deg": 4.0, "x_ref": 0.0, "push_f": 0.85, "mass_scale": 1.00},
    {"theta0_deg": -4.0, "x_ref": 0.0, "push_f": -0.85, "mass_scale": 1.20},
    {"theta0_deg": 6.0, "x_ref": 0.4, "push_f": 0.0, "mass_scale": 1.00},
    {"theta0_deg": -6.0, "x_ref": -0.4, "push_f": 0.0, "mass_scale": 1.10},
    {"theta0_deg": 12.0, "x_ref": 0.3, "push_f": 0.70, "mass_scale": 1.25},
    {"theta0_deg": -12.0, "x_ref": -0.3, "push_f": -0.70, "mass_scale": 1.25},
    {"theta0_deg": 0.0, "x_ref": 0.5, "push_f": 0.60, "mass_scale": 1.30},
    {"theta0_deg": 16.0, "x_ref": 0.0, "push_f": 0.0, "mass_scale": 1.00},
]


def evaluate_on_validation(model, eval_env: TWSBREnv) -> Tuple[float, float]:
    """Evaluate deterministic policy across 12 fixed validation episodes."""
    returns = []
    survived = 0
    for idx, sc in enumerate(VAL_SCENARIOS):
        obs, _ = eval_env.reset(
            seed=2026 + idx,
            options={
                "init_state": [0.0, 0.0, np.deg2rad(sc["theta0_deg"]), 0.0],
                "x_ref": sc["x_ref"],
                "no_random_events": True,
            },
        )
        # Apply scenario mass scale & deterministic push at t=1.5s
        eval_env.params.m_p = eval_env.base_params.m_p * sc["mass_scale"]
        eval_env.params.i_p = eval_env.base_params.i_p * sc["mass_scale"]
        eval_env.dyn.p = eval_env.params
        if sc["push_f"] != 0.0:
            eval_env.push_start_step = 300
            eval_env.push_end_step = 320
            eval_env.push_force = sc["push_f"]

        ep_ret = 0.0
        done = False
        fallen = False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, r, term, trunc, info = eval_env.step(action)
            ep_ret += r
            fallen = fallen or bool(info.get("fallen", False))
            done = term or trunc
        returns.append(ep_ret)
        if not fallen:
            survived += 1
    return float(np.mean(returns)), survived / len(VAL_SCENARIOS)


class ValidationCheckpointCallback(BaseCallback):
    """Logs validation return every eval_freq steps and saves best checkpoint."""

    def __init__(
        self,
        eval_env: TWSBREnv,
        eval_freq: int,
        save_path: Path,
        algo_name: str,
        seed: int,
    ):
        super().__init__(verbose=0)
        self.eval_env = eval_env
        self.eval_freq = eval_freq
        self.save_path = save_path
        self.algo_name = algo_name
        self.seed = seed
        self.best_val_return = -1e9
        self.history: List[Dict[str, float]] = []

    def _on_step(self) -> bool:
        if self.num_timesteps % self.eval_freq == 0:
            val_ret, surv = evaluate_on_validation(self.model, self.eval_env)
            self.history.append(
                {
                    "algo": self.algo_name,
                    "seed": self.seed,
                    "timesteps": self.num_timesteps,
                    "val_return": val_ret,
                    "val_survival": surv,
                }
            )
            if val_ret > self.best_val_return:
                self.best_val_return = val_ret
                self.model.save(str(self.save_path))
            print(
                f"  [{self.algo_name} seed={self.seed}] step={self.num_timesteps:6d} | "
                f"val_return={val_ret:7.1f} | survival={surv*100:5.1f}% | best={self.best_val_return:7.1f}",
                flush=True,
            )
        return True


def train_all() -> None:
    torch.set_num_threads(4)
    weights_dir = ROOT / "ai_rl" / "weights"
    weights_dir.mkdir(parents=True, exist_ok=True)

    train_seeds = [101, 102, 103]
    sac_steps = 45_000
    ppo_steps = 120_000
    all_logs: List[Dict[str, float]] = []

    best_sac_score = -1e9
    best_sac_path = None
    best_ppo_score = -1e9
    best_ppo_path = None

    t0 = time.time()
    # --- 1. Train SAC (3 seeds) ---
    for seed in train_seeds:
        set_random_seed(seed)
        train_env = Monitor(TWSBREnv(domain_randomization=True, max_steps=600, seed=seed))
        eval_env = TWSBREnv(domain_randomization=False, max_steps=600, seed=2026)

        ckpt = weights_dir / f"sac_seed{seed}.zip"
        cb = ValidationCheckpointCallback(eval_env, eval_freq=5_000, save_path=ckpt, algo_name="SAC", seed=seed)

        model = SAC(
            "MlpPolicy",
            train_env,
            learning_rate=3e-4,
            buffer_size=80_000,
            learning_starts=1_500,
            batch_size=256,
            tau=0.005,
            gamma=0.99,
            train_freq=1,
            gradient_steps=1,
            policy_kwargs={"net_arch": [64, 64]},
            seed=seed,
            device="cpu",
            verbose=0,
        )
        print(f"=== Training SAC (seed={seed}, steps={sac_steps}) ===", flush=True)
        model.learn(total_timesteps=sac_steps, callback=cb)
        all_logs.extend(cb.history)
        if cb.best_val_return > best_sac_score:
            best_sac_score = cb.best_val_return
            best_sac_path = ckpt

    # --- 2. Train PPO (3 seeds for scientific comparison) ---
    for seed in train_seeds:
        set_random_seed(seed)
        train_env = Monitor(TWSBREnv(domain_randomization=True, max_steps=600, seed=seed))
        eval_env = TWSBREnv(domain_randomization=False, max_steps=600, seed=2026)

        ckpt = weights_dir / f"ppo_seed{seed}.zip"
        cb = ValidationCheckpointCallback(eval_env, eval_freq=10_000, save_path=ckpt, algo_name="PPO", seed=seed)

        model = PPO(
            "MlpPolicy",
            train_env,
            learning_rate=3e-4,
            n_steps=2048,
            batch_size=128,
            n_epochs=10,
            gamma=0.99,
            gae_lambda=0.95,
            clip_range=0.2,
            policy_kwargs={"net_arch": {"pi": [64, 64], "vf": [64, 64]}},
            seed=seed,
            device="cpu",
            verbose=0,
        )
        print(f"=== Training PPO (seed={seed}, steps={ppo_steps}) ===", flush=True)
        model.learn(total_timesteps=ppo_steps, callback=cb)
        all_logs.extend(cb.history)
        if cb.best_val_return > best_ppo_score:
            best_ppo_score = cb.best_val_return
            best_ppo_path = ckpt

    # Copy best models to canonical paths
    import shutil
    if best_sac_path is not None:
        shutil.copy2(best_sac_path, weights_dir / "best_sac.zip")
    if best_ppo_path is not None:
        shutil.copy2(best_ppo_path, weights_dir / "best_ppo.zip")

    df = pd.DataFrame(all_logs)
    log_csv = ROOT / "results" / "sim_logs" / "rl_learning_curves.csv"
    df.to_csv(log_csv, index=False)

    # Save training metadata
    meta = {
        "train_seeds": train_seeds,
        "val_seed": 2026,
        "sac_steps_per_seed": sac_steps,
        "ppo_steps_per_seed": ppo_steps,
        "best_sac_val_return": best_sac_score,
        "best_sac_source": str(best_sac_path.name) if best_sac_path else None,
        "best_ppo_val_return": best_ppo_score,
        "best_ppo_source": str(best_ppo_path.name) if best_ppo_path else None,
        "elapsed_sec": round(time.time() - t0, 1),
    }
    with open(weights_dir / "training_meta.json", "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)

    # Plot Learning Curves (Mean +/- Std across 3 seeds)
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.5))
    colors = {"SAC": "#2563eb", "PPO": "#dc2626"}

    for algo in ["SAC", "PPO"]:
        sub = df[df["algo"] == algo]
        grp = sub.groupby("timesteps").agg(
            ret_mean=("val_return", "mean"),
            ret_std=("val_return", "std"),
            surv_mean=("val_survival", "mean"),
            surv_std=("val_survival", "std"),
        ).reset_index()

        x_k = grp["timesteps"] / 1000.0
        c = colors[algo]
        axes[0].plot(x_k, grp["ret_mean"], lw=2.2, color=c, label=f"{algo} (3 seeds)")
        axes[0].fill_between(
            x_k,
            grp["ret_mean"] - grp["ret_std"].fillna(0),
            grp["ret_mean"] + grp["ret_std"].fillna(0),
            color=c,
            alpha=0.18,
        )

        axes[1].plot(x_k, grp["surv_mean"] * 100.0, lw=2.2, color=c, label=f"{algo} (3 seeds)")
        axes[1].fill_between(
            x_k,
            np.clip((grp["surv_mean"] - grp["surv_std"].fillna(0)) * 100.0, 0, 100),
            np.clip((grp["surv_mean"] + grp["surv_std"].fillna(0)) * 100.0, 0, 100),
            color=c,
            alpha=0.18,
        )

    axes[0].set_title("Đường cong học RL trên tập Validation (Mean ± Std)")
    axes[0].set_xlabel("Bước huấn luyện [×1000 steps]")
    axes[0].set_ylabel("Validation Episode Return")
    axes[0].grid(True, alpha=0.35)
    axes[0].legend(loc="lower right")

    axes[1].set_title("Tỷ lệ sống sót trên 12 kịch bản Validation")
    axes[1].set_xlabel("Bước huấn luyện [×1000 steps]")
    axes[1].set_ylabel("Tỷ lệ sống sót [%]")
    axes[1].set_ylim(-5, 108)
    axes[1].grid(True, alpha=0.35)
    axes[1].legend(loc="lower right")

    plt.tight_layout()
    out_fig = ROOT / "results" / "figures" / "fig03_rl_learning_curves.png"
    plt.savefig(out_fig, dpi=220)
    plt.close()
    print(f"=== RL Training Complete in {meta['elapsed_sec']}s | Saved {out_fig} ===", flush=True)


if __name__ == "__main__":
    train_all()
