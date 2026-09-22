r"""Sequence behaviour cloning of the analytic teacher into a recurrent actor (LSTM).

An RNN cannot inherit the MLP warm start (its head consumes the hidden state, not the raw
observation), so it is distilled from the teacher over *sequences*: roll the teacher out, then run
truncated BPTT windows of 32 steps and regress its rate commands (MSE) and its trigger (BCE).

Why bother: the target's rotation carries a 0.35 Hz wobble, i.e. a ~2.9 s period.  A policy that
only sees the current frame cannot know the wobble phase, and stacking 20 frames measurably hurt
(see the acceptance record).  The hidden state is the right place for that estimate.

    .venv-isaaclab\Scripts\python.exe isaac\autoaim\train_autoaim_bc_rnn.py \
        --num_envs 256 --rollout_steps 400 --out logs\isaac_autoaim\autoaim_bc_rnn.pt
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import torch
from tensordict import TensorDict

THIS = Path(__file__).resolve().parent
REPO = THIS.parents[1]
sys.path.insert(0, str(THIS))

from rsl_rl.models import RNNModel  # noqa: E402

from autoaim_vec import DrCfg  # noqa: E402
from autoaim_vecenv import AutoAimVecEnv, obs_proportional  # noqa: E402


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser()
    p.add_argument("--num_envs", type=int, default=256)
    p.add_argument("--rollout_steps", type=int, default=400)
    p.add_argument("--epochs", type=int, default=15)
    p.add_argument("--window", type=int, default=32, help="truncated BPTT window")
    p.add_argument("--batch_envs", type=int, default=64)
    p.add_argument("--learning_rate", type=float, default=1.0e-3)
    p.add_argument("--teacher_k", type=float, default=4.0)
    p.add_argument("--teacher_tol", type=float, default=0.02)
    p.add_argument("--spin_scale", type=float, default=1.0)
    p.add_argument("--rnn_hidden", type=int, default=128)
    p.add_argument("--rnn_type", default="lstm")
    p.add_argument("--fire_pos_weight", type=float, default=6.0,
                   help="the teacher fires only ~6%% of the time; without a positive-class weight "
                        "the BCE collapses to 'never fire' (measured: 0.22 shots per episode)")
    p.add_argument("--no_dr", action="store_true")
    p.add_argument("--seed", type=int, default=7)
    p.add_argument("--device", default="cuda" if torch.cuda.is_available() else "cpu")
    p.add_argument("--out", default=str(REPO / "logs" / "isaac_autoaim" / "autoaim_bc_rnn.pt"))
    return p.parse_args()


def main() -> None:
    args = parse_args()
    torch.manual_seed(args.seed)
    env = AutoAimVecEnv(num_envs=args.num_envs, device=args.device,
                        dr=DrCfg(enabled=not args.no_dr), seed=args.seed, reward_scale=0.05)
    env.core.spin_scale = args.spin_scale
    t0 = time.perf_counter()
    obs_seq, act_seq = [], []
    env.reset()
    for _ in range(args.rollout_steps):
        td = env.get_observations()
        a = obs_proportional(env, k=args.teacher_k, tol=args.teacher_tol)
        obs_seq.append(td["policy"].clone())
        act_seq.append(a.clone())
        env.step(a)
    obs = torch.stack(obs_seq)                       # (T, N, D)
    act = torch.stack(act_seq)                       # (T, N, 3)
    teacher = {
        "aim_err_deg": None,
        "hits": env.core.total_hits, "shots": env.core.total_shots,
        "hit_rate": env.core.total_hits / max(env.core.total_shots, 1.0),
    }
    print(f"[bc-rnn] teacher rollout {obs.shape} in {time.perf_counter() - t0:.1f}s "
          + json.dumps(teacher), flush=True)

    sample = TensorDict({"policy": obs[0]}, batch_size=[args.num_envs]).to(args.device)
    actor = RNNModel(sample, {"actor": ["policy"], "critic": ["policy"]}, "actor", 3,
                     hidden_dims=[256, 128], activation="elu", obs_normalization=False,
                     rnn_type=args.rnn_type, rnn_hidden_dim=args.rnn_hidden,
                     rnn_num_layers=1,
                     distribution_cfg={"class_name": "GaussianDistribution", "init_std": 0.02,
                                       "std_type": "scalar"}).to(args.device)
    opt = torch.optim.Adam(actor.parameters(), lr=args.learning_rate)
    obs = obs.to(args.device)
    act = act.to(args.device)
    T, N, _ = obs.shape
    n_windows = max(1, args.window)
    for epoch in range(args.epochs):
        perm = torch.randperm(N, device=args.device)
        total, count = 0.0, 0
        for start in range(0, N, args.batch_envs):
            idx = perm[start:start + args.batch_envs]
            for w in range(0, T, n_windows):
                t1 = min(w + n_windows, T)
                actor.rnn.reset()
                losses = []
                for t in range(w, t1):
                    batch = TensorDict({"policy": obs[t, idx]}, batch_size=[idx.numel()])
                    pred = actor(batch)
                    target = act[t, idx]
                    losses.append(10.0 * torch.nn.functional.mse_loss(pred[:, :2], target[:, :2])
                                  + torch.nn.functional.binary_cross_entropy_with_logits(
                                      pred[:, 2], (target[:, 2] + 1.0) * 0.5,
                                      pos_weight=torch.tensor(args.fire_pos_weight,
                                                              device=pred.device)))
                loss = torch.stack(losses).mean()
                opt.zero_grad()
                loss.backward()
                torch.nn.utils.clip_grad_norm_(actor.parameters(), 1.0)
                opt.step()
                total += float(loss) * idx.numel()
                count += int(idx.numel())
        if epoch % 3 == 2 or epoch == 0:
            print(f"[bc-rnn] epoch {epoch + 1}/{args.epochs} loss={total / max(count, 1):.5f}",
                  flush=True)
    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    torch.save({"actor": actor.state_dict(), "meta": {"args": vars(args), "teacher": teacher}},
               args.out)
    print("[bc-rnn] saved " + args.out, flush=True)


if __name__ == "__main__":
    main()
