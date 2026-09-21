#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""离线复现 C 板云台 yaw 轴的双环跟随与参数敏感性.

只依赖 numpy / pandas. 默认流程:
  1. 读取 build_artifacts/autoaim_live_*.csv;
  2. 以录制的 ref_yaw 为输入, 1 kHz 重放控制器+机械对象, 对比录制 yaw;
  3. 对 0.5/1/2 rad/s 峰值的正弦目标跑 kp15/18/25/30 与前馈;
  4. 做 0.2 rad 限速阶跃的超调/稳态抖动测试;
  5. 扫描 kp, 给出由持续振荡定义的临界 kp 估计.

输出均写到本脚本同目录的 s1_*.csv.
运行:
  python analysis/sim/s1_plant.py
"""

from __future__ import annotations

import argparse
import glob
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Tuple

import numpy as np
import pandas as pd


DT = 0.001
CTRL_RATE_HZ = 1000.0
WRAP = 2.0 * math.pi
REPO_ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = Path(__file__).resolve().parent
DATA_GLOB = str(REPO_ROOT / "build_artifacts" / "autoaim_live_*.csv")

# 由非前馈录制段拟合得到. tau_act 是未建入原始说明的 5 ms 执行/电流环等效滞后.
PLANT = {
    "inertia": 0.040,             # kg*m^2, 输出端
    "viscous": 0.10,              # N*m*s/rad
    "static_friction": 0.35,      # N*m
    "v_eps": 0.01,                # rad/s, 粘滞/脱开模型正则速度
    "actuator_tau": 0.005,        # s, 一阶执行滞后
}

# 录制数据的拟合/留出划分. _ff 文件不进入当前参数基线.
TRAIN_FILES = {
    "autoaim_live_20260922_round5.csv",
    "autoaim_live_20260922_round6.csv",
    "autoaim_live_20260922_round11_usb3.csv",
    "autoaim_live_20260922_round12_usb3_40fps.csv",
}
FF_FILES = {
    "autoaim_live_20260922_round7_ff.csv",
    "autoaim_live_20260922_round8_ff.csv",
}

# 控制参数. 25/30 档按建议同时取 kd=kp/100, 避免只升 P 改变阻尼的混淆.
SCENARIOS = {
    "kp15_ff0": (15.0, 0.15, 0.0),
    "kp18_ff0": (18.0, 0.18, 0.0),
    "kp15_ff04": (15.0, 0.15, 0.4),
    "kp18_ff04": (18.0, 0.18, 0.4),
    "kp15_ff08": (15.0, 0.15, 0.8),
    "kp18_ff08": (18.0, 0.18, 0.8),
    "kp25_ff0": (25.0, 0.25, 0.0),
    "kp30_ff0": (30.0, 0.30, 0.0),
    "kp25_ff08": (25.0, 0.25, 0.8),
    "kp30_ff08": (30.0, 0.30, 0.8),
}


class PID:
    """逐字实现 sentry_control::Pid.

    注意源码的 D 项是 kd*(e_k-e_{k-1}), 不除 dt; 积分项也是每拍累加.
    """

    def __init__(self, kp: float, ki: float, kd: float,
                 max_out: float, max_iout: float, d_cutoff_hz: float = 50.0):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_out = float(max_out)
        self.max_iout = float(max_iout)
        self.d_cutoff_hz = float(d_cutoff_hz)
        self.rc = (1.0 / (2.0 * math.pi * d_cutoff_hz)
                   if d_cutoff_hz > 0.0 else 0.0)
        self.reset()

    def reset(self) -> None:
        self.integral = 0.0
        self.last_error = 0.0
        self.last_deriv = 0.0
        self.out = 0.0
        self.initialized = False

    def calc(self, setpoint: float, feedback: float, dt: float = DT) -> float:
        return self.calc_error(setpoint - feedback, dt)

    def calc_error(self, error: float, dt: float = DT) -> float:
        p_term = self.kp * error

        d_term = 0.0
        if self.initialized and self.kd != 0.0:
            raw = self.kd * (error - self.last_error)
            if self.rc > 0.0:
                alpha = dt / (self.rc + dt)
                d_term = self.last_deriv + alpha * (raw - self.last_deriv)
                self.last_deriv = d_term
            else:
                d_term = raw
                self.last_deriv = raw
        else:
            self.last_deriv = 0.0

        next_integral = self.integral + self.ki * error
        if self.max_iout > 0.0:
            next_integral = float(np.clip(next_integral, -self.max_iout, self.max_iout))
        else:
            next_integral = 0.0

        unclamped = p_term + next_integral + d_term
        out = float(np.clip(unclamped, -self.max_out, self.max_out))
        pushing_further = ((unclamped > self.max_out and error > 0.0) or
                           (unclamped < -self.max_out and error < 0.0))
        if not pushing_further:
            self.integral = next_integral

        self.out = out
        self.last_error = error
        self.initialized = True
        return out


@dataclass
class LogRun:
    name: str
    t: np.ndarray
    ref: np.ndarray
    yaw: np.ndarray
    yaw_vel: np.ndarray
    tracking: np.ndarray
    split: str


def wrap_pi(x):
    return (x + math.pi) % WRAP - math.pi


def pearson(x: np.ndarray, y: np.ndarray) -> float:
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    if x.size < 2 or np.std(x) < 1e-12 or np.std(y) < 1e-12:
        return float("nan")
    return float(np.corrcoef(x, y)[0, 1])


def split_mask(name: str) -> str:
    if name in TRAIN_FILES:
        return "train"
    if name in FF_FILES:
        return "ff_aux"
    return "validation"


def load_runs() -> List[LogRun]:
    runs: List[LogRun] = []
    for path in sorted(glob.glob(DATA_GLOB)):
        name = os.path.basename(path)
        df = pd.read_csv(path, low_memory=False)
        required = {"t", "yaw", "ref_yaw", "yaw_vel", "out_active", "aim_mode", "ctrl"}
        missing = required.difference(df.columns)
        if missing:
            raise RuntimeError(f"{name}: missing columns {sorted(missing)}")

        t = pd.to_numeric(df["t"], errors="coerce").to_numpy(float)
        yaw = pd.to_numeric(df["yaw"], errors="coerce").to_numpy(float)
        ref = pd.to_numeric(df["ref_yaw"], errors="coerce").to_numpy(float)
        yaw_vel = pd.to_numeric(df["yaw_vel"], errors="coerce").to_numpy(float)
        active = pd.to_numeric(df["out_active"], errors="coerce").to_numpy(float) > 0.5
        aim_mode = pd.to_numeric(df["aim_mode"], errors="coerce").to_numpy(float)
        ctrl = pd.to_numeric(df["ctrl"], errors="coerce").to_numpy(float)
        tracking = (aim_mode == 1.0) & (ctrl > 0.5)

        ok = (np.isfinite(t) & np.isfinite(yaw) & np.isfinite(ref) &
              np.isfinite(yaw_vel) & active)
        start = None
        blocks: List[Tuple[int, int]] = []
        for i in range(len(df)):
            if not ok[i]:
                if start is not None:
                    blocks.append((start, i - 1))
                    start = None
                continue
            if start is None:
                start = i
            if (i == len(df) - 1 or not ok[i + 1] or
                    (t[i + 1] - t[i]) > 0.05):
                blocks.append((start, i))
                start = None

        for a, b in blocks:
            if b - a + 1 < 30:
                continue
            idx = np.arange(a, b + 1)
            mark = tracking[idx]
            if int(mark.sum()) < 80:
                continue
            runs.append(LogRun(
                name=name,
                t=t[idx].copy(),
                ref=np.unwrap(ref[idx]),
                yaw=np.unwrap(yaw[idx]),
                yaw_vel=yaw_vel[idx].copy(),
                tracking=mark.copy(),
                split=split_mask(name),
            ))
    return runs


def simulate_reference(t: np.ndarray, ref: np.ndarray, *,
                       y0: float = 0.0, v0: float = 0.0,
                       kp: float = 15.0, ki: float = 0.008, kd: float = 0.15,
                       angle_max_out: float = 3.0, angle_max_iout: float = 0.1,
                       vel_kp: float = 1.482, vel_ki: float = 1.482e-4,
                       vel_kd: float = 0.01, torque_limit: float = 1.0,
                       torque_slew: float = 20.0,
                       stiction_comp: float = 0.35,
                       ff_gain: float = 0.0, ff_filter: float = 0.1,
                       ff_window: float = 0.02, ff_limit: float = 2.0,
                       plant: Dict[str, float] | None = None):
    """在给定参考序列上运行 1 kHz 双环+机械对象.

    参数的单位与 sentry.yaml/gimbal_controller_node.cpp 一致.
    返回 yaw/velocity/applied_torque/command_torque/vel_cmd.
    """
    ref = np.asarray(ref, dtype=float)
    t = np.asarray(t, dtype=float)
    if ref.shape != t.shape or ref.size < 2:
        raise ValueError("ref and t must be equal-length arrays")
    dt = float(np.median(np.diff(t)))
    if abs(dt - DT) > 1e-9:
        raise ValueError(f"simulation must be 1 kHz, got dt={dt}")

    p = dict(PLANT if plant is None else plant)
    J = float(p["inertia"])
    B = float(p["viscous"])
    fs = float(p["static_friction"])
    v_eps = float(p["v_eps"])
    act_tau = float(p.get("actuator_tau", 0.0))

    angle_pid = PID(kp, ki, kd, angle_max_out, angle_max_iout, 50.0)
    vel_pid = PID(vel_kp, vel_ki, vel_kd, torque_limit, 0.02, 50.0)

    y = float(y0)
    v = float(v0)
    applied = 0.0
    previous_cmd = 0.0
    ff_value = 0.0
    ff_raw = 0.0
    ff_prev = float(ref[0])
    ff_prev_t = float(t[0])

    n = ref.size
    out_y = np.empty(n)
    out_v = np.empty(n)
    out_tau = np.empty(n)
    out_cmd = np.empty(n)
    out_vcmd = np.empty(n)

    for k in range(n):
        error = float(wrap_pi(ref[k] - y))

        if ff_gain != 0.0:
            if k == 0:
                ff_prev = float(ref[k])
                ff_prev_t = float(t[k])
                ff_raw = 0.0
            elif t[k] - ff_prev_t >= ff_window:
                span = float(t[k] - ff_prev_t)
                ff_raw = float(wrap_pi(ref[k] - ff_prev) / span)
                ff_prev = float(ref[k])
                ff_prev_t = float(t[k])
            alpha = dt / (ff_filter + dt) if ff_filter > 0.0 else 1.0
            ff_value += alpha * (ff_raw - ff_value)
            feedforward = float(np.clip(ff_gain * ff_value, -ff_limit, ff_limit))
        else:
            feedforward = 0.0

        vel_cmd = float(np.clip(
            angle_pid.calc_error(error, dt) + feedforward,
            -angle_max_out, angle_max_out))
        cmd = float(vel_pid.calc(vel_cmd, v, dt))
        cmd = float(np.clip(cmd, -torque_limit, torque_limit))

        # 源码的 yaw 静摩擦补偿: 有误差且阀几乎不动时补一个固定方向力矩.
        if stiction_comp > 0.0 and abs(error) > 0.01 and abs(v) < 0.1:
            cmd += stiction_comp * (1.0 if error > 0.0 else -1.0)

        # 题面给出的最终 N*m 硬限幅. 限速率在硬限幅之后.
        cmd = float(np.clip(cmd, -torque_limit, torque_limit))
        max_delta = torque_slew * min(dt, 0.02)
        cmd = float(np.clip(cmd, previous_cmd - max_delta, previous_cmd + max_delta))
        previous_cmd = cmd

        if act_tau > 0.0:
            applied += dt * (cmd - applied) / act_tau
        else:
            applied = cmd

        # 小惯量+静摩擦: |v| 很小且力矩不足以脱开时粘住, 否则 Coulomb+粘滞.
        if abs(v) < v_eps and abs(applied) <= fs:
            v = 0.0
        else:
            if v > 0.0:
                direction = 1.0
            elif v < 0.0:
                direction = -1.0
            else:
                direction = 1.0 if applied > 0.0 else -1.0
            dv = (applied - B * v - fs * direction) / J
            v += dt * dv

        y += dt * v
        out_y[k] = y
        out_v[k] = v
        out_tau[k] = applied
        out_cmd[k] = cmd
        out_vcmd[k] = vel_cmd

    return {
        "t": t,
        "ref": ref,
        "yaw": out_y,
        "velocity": out_v,
        "torque": out_tau,
        "torque_cmd": out_cmd,
        "vel_cmd": out_vcmd,
    }


def replay_log_run(run: LogRun, *, ff_gain: float = 0.0, plant=None):
    n = int(math.ceil((run.t[-1] - run.t[0]) / DT)) + 1
    tt = run.t[0] + np.arange(n, dtype=float) * DT
    rr = np.interp(tt, run.t, run.ref)
    sim = simulate_reference(tt, rr, y0=float(run.yaw[0]), v0=float(run.yaw_vel[0]),
                             ff_gain=ff_gain, plant=plant)
    sim["yaw_log"] = np.interp(run.t, tt, sim["yaw"])
    return sim


def replay_metrics(run: LogRun, sim, settle_sec: float = 0.2) -> Dict[str, float]:
    mask = run.tracking & ((run.t - run.t[0]) >= settle_sec)
    if int(mask.sum()) < 20:
        mask = run.tracking.copy()
    y_sim = sim["yaw_log"][mask]
    y_rec = run.yaw[mask]
    e_ref = wrap_pi(run.ref[mask] - y_sim)
    d = y_sim - y_rec
    return {
        "n": int(mask.sum()),
        "rmse_yaw_rad": float(np.sqrt(np.mean(d * d))),
        "correlation": pearson(y_rec, y_sim),
        "mean_bias_rad": float(np.mean(d)),
        "centered_rmse_rad": float(np.std(d)),
        "mae_yaw_rad": float(np.mean(np.abs(d))),
        "p90_yaw_rad": float(np.percentile(np.abs(d), 90)),
        "sim_ref_error_rms_rad": float(np.sqrt(np.mean(e_ref * e_ref))),
        "rec_ref_error_rms_rad": float(np.sqrt(np.mean(
            wrap_pi(run.ref[mask] - y_rec) ** 2))),
    }


def infer_ff_gain(run: LogRun, *, plant=None) -> Tuple[float, float]:
    best_gain, best_rmse = 0.0, float("inf")
    for gain in np.arange(0.0, 1.21, 0.2):
        sim = replay_log_run(run, ff_gain=float(gain), plant=plant)
        m = replay_metrics(run, sim)
        if m["rmse_yaw_rad"] < best_rmse:
            best_gain, best_rmse = float(gain), float(m["rmse_yaw_rad"])
    return best_gain, best_rmse


def run_validation(runs: Sequence[LogRun], *, include_ff_aux: bool = True):
    rows = []
    for run in runs:
        if run.split == "ff_aux":
            if not include_ff_aux:
                continue
            ff_gain, _ = infer_ff_gain(run)
        else:
            ff_gain = 0.0
        sim = replay_log_run(run, ff_gain=ff_gain)
        m = replay_metrics(run, sim)
        rows.append({
            "file": run.name,
            "split": run.split,
            "ff_gain_inferred": ff_gain,
            **m,
        })
    detail = pd.DataFrame(rows)
    detail.to_csv(OUT_DIR / "s1_validation.csv", index=False, encoding="utf-8-sig")

    # 汇总只使用当前参数基线的非前馈文件.
    summary_rows = []
    for split in ("train", "validation", "nonff_all"):
        vals = []
        recs = []
        sims = []
        selected = detail[detail["split"].isin(["train", "validation"])]
        if split != "nonff_all":
            selected = selected[selected["split"] == split]
        for _, row in selected.iterrows():
            run = next(r for r in runs if r.name == row["file"])
            sim = replay_log_run(run, ff_gain=float(row["ff_gain_inferred"]))
            mask = run.tracking & ((run.t - run.t[0]) >= 0.2)
            y_sim = sim["yaw_log"][mask]
            y_rec = run.yaw[mask]
            vals.extend((y_sim - y_rec).tolist())
            recs.extend(y_rec.tolist())
            sims.extend(y_sim.tolist())
        d = np.asarray(vals, dtype=float)
        summary_rows.append({
            "scope": split,
            "n": int(d.size),
            "rmse_yaw_rad": float(np.sqrt(np.mean(d * d))) if d.size else float("nan"),
            "correlation": pearson(np.asarray(recs), np.asarray(sims)),
            "mean_bias_rad": float(np.mean(d)) if d.size else float("nan"),
            "centered_rmse_rad": float(np.std(d)) if d.size else float("nan"),
        })
    summary = pd.DataFrame(summary_rows)
    summary.to_csv(OUT_DIR / "s1_validation_summary.csv", index=False,
                   encoding="utf-8-sig")
    return detail, summary


def sine_reference(freq_hz: float, peak_rate_rad_s: float, duration: float = 10.0):
    n = int(round(duration / DT)) + 1
    t = np.arange(n, dtype=float) * DT
    amp = peak_rate_rad_s / (2.0 * math.pi * freq_hz)
    # r'(t)=peak_rate*sin(2*pi*f*t), r(0)=0, r'(0)=0
    ref = amp * (1.0 - np.cos(2.0 * math.pi * freq_hz * t))
    return t, ref


def harmonic_residual_rms(t: np.ndarray, error: np.ndarray, freq_hz: float) -> float:
    if error.size < 20:
        return float("nan")
    w = 2.0 * math.pi * freq_hz
    x = np.column_stack([
        np.ones_like(t),
        np.sin(w * t),
        np.cos(w * t),
    ])
    beta, *_ = np.linalg.lstsq(x, error, rcond=None)
    resid = error - x @ beta
    return float(np.sqrt(np.mean(resid * resid)))


def following_metrics(t: np.ndarray, ref: np.ndarray, sim: dict,
                      freq_hz: float, settle_sec: float = 3.0) -> Dict[str, float]:
    mask = t >= settle_sec
    e = wrap_pi(ref[mask] - sim["yaw"][mask])
    tau = sim["torque_cmd"][mask]
    vcmd = sim["vel_cmd"][mask]
    return {
        "error_rms_rad": float(np.sqrt(np.mean(e * e))),
        "mae_rad": float(np.mean(np.abs(e))),
        "p90_abs_error_rad": float(np.percentile(np.abs(e), 90)),
        "max_abs_error_rad": float(np.max(np.abs(e))),
        "steady_harmonic_rms_rad": harmonic_residual_rms(t[mask], e, freq_hz),
        "max_abs_torque_nm": float(np.max(np.abs(tau))),
        "torque_sat_fraction": float(np.mean(np.abs(tau) >= 0.999)),
        "max_abs_vel_cmd_rad_s": float(np.max(np.abs(vcmd))),
        "vel_cmd_sat_fraction": float(np.mean(np.abs(vcmd) >= 2.999)),
    }


def run_following_sweep():
    rows = []
    for freq in (0.5, 1.0):
        for peak_rate in (0.5, 1.0, 2.0):
            t, ref = sine_reference(freq, peak_rate)
            for name, (kp, kd, ff_gain) in SCENARIOS.items():
                sim = simulate_reference(t, ref, kp=kp, kd=kd,
                                         ff_gain=ff_gain, ff_filter=0.1,
                                         ff_window=0.02)
                rows.append({
                    "frequency_hz": freq,
                    "target_peak_rate_rad_s": peak_rate,
                    "scenario": name,
                    "kp": kp,
                    "kd": kd,
                    "ff_gain": ff_gain,
                    "ff_filter_s": 0.1,
                    **following_metrics(t, ref, sim, freq),
                })
    df = pd.DataFrame(rows)
    df.to_csv(OUT_DIR / "s1_following_error.csv", index=False,
              encoding="utf-8-sig")
    return df


def step_reference(step_rad: float = 0.2, slew_rad_s: float = 6.0,
                   duration: float = 5.0):
    n = int(round(duration / DT)) + 1
    t = np.arange(n, dtype=float) * DT
    ref = np.minimum(step_rad, slew_rad_s * t)
    return t, ref


def step_metrics(t: np.ndarray, ref: np.ndarray, sim: dict,
                 step_rad: float = 0.2) -> Dict[str, float]:
    y = sim["yaw"]
    peak = float(np.max(y - ref))
    overshoot_final = float(max(peak / step_rad, 0.0))
    band = 0.05 * step_rad
    outside = np.where(np.abs(y - step_rad) > band)[0]
    settle_5 = float(t[outside[-1] + 1]) if outside.size and outside[-1] + 1 < len(t) else 0.0
    tail = y[t >= 3.0]
    tail_jitter = float(np.sqrt(np.mean((tail - np.mean(tail)) ** 2))) if tail.size else float("nan")
    return {
        "overshoot_percent": 100.0 * overshoot_final,
        "overshoot_rad": float(max(peak, 0.0)),
        "settle_5pct_s": settle_5,
        "tail_jitter_rms_rad": tail_jitter,
        "tail_peak_to_peak_rad": float(np.ptp(tail)) if tail.size else float("nan"),
    }


def run_feedforward_step():
    rows = []
    t, ref = step_reference()
    for kp, kd in ((15.0, 0.15), (18.0, 0.18), (25.0, 0.25), (30.0, 0.30)):
        for ff_gain in (0.0, 0.4, 0.8):
            sim = simulate_reference(t, ref, kp=kp, kd=kd,
                                     ff_gain=ff_gain, ff_filter=0.1,
                                     ff_window=0.02)
            rows.append({
                "kp": kp,
                "kd": kd,
                "ff_gain": ff_gain,
                "ff_filter_s": 0.1,
                "step_rad": 0.2,
                **step_metrics(t, ref, sim),
            })
    df = pd.DataFrame(rows)
    df.to_csv(OUT_DIR / "s1_feedforward_step.csv", index=False,
              encoding="utf-8-sig")
    return df


def run_kp_sweep():
    kps = [15, 18, 20, 22, 24, 25, 26, 28, 30, 35, 40, 45, 50, 52, 54,
           56, 58, 60, 65, 70, 80]
    t_sine, r_sine = sine_reference(1.0, 2.0)
    t_step, r_step = step_reference()
    rows = []
    for act_tau in (0.005, 0.010, 0.020):
        plant = dict(PLANT)
        plant["actuator_tau"] = act_tau
        for kp in kps:
            kd = 0.01 * kp
            sine_sim = simulate_reference(t_sine, r_sine, kp=kp, kd=kd,
                                          ff_gain=0.0, plant=plant)
            step_sim = simulate_reference(t_step, r_step, kp=kp, kd=kd,
                                          ff_gain=0.0, plant=plant)
            sm = following_metrics(t_sine, r_sine, sine_sim, 1.0)
            tm = step_metrics(t_step, r_step, step_sim)
            rows.append({
                "actuator_tau_s": act_tau,
                "kp": float(kp),
                "kd": kd,
                "sine_error_rms_rad": sm["error_rms_rad"],
                "sine_harmonic_jitter_rms_rad": sm["steady_harmonic_rms_rad"],
                "step_overshoot_percent": tm["overshoot_percent"],
                "step_tail_jitter_rms_rad": tm["tail_jitter_rms_rad"],
                "step_tail_p2p_rad": tm["tail_peak_to_peak_rad"],
            })
    df = pd.DataFrame(rows)
    df.to_csv(OUT_DIR / "s1_kp_sweep.csv", index=False, encoding="utf-8-sig")

    critical = []
    for act_tau, group in df.groupby("actuator_tau_s", sort=True):
        g = group.sort_values("kp")
        above = g[g["step_tail_jitter_rms_rad"] > 0.005]
        if above.empty:
            estimate = float("nan")
        else:
            cur = above.iloc[0]
            below = g[g["kp"] < cur["kp"]]
            if below.empty:
                estimate = float(cur["kp"])
            else:
                prev = below.iloc[-1]
                y0 = float(prev["step_tail_jitter_rms_rad"])
                y1 = float(cur["step_tail_jitter_rms_rad"])
                frac = (0.005 - y0) / (y1 - y0) if y1 != y0 else 0.0
                estimate = float(prev["kp"] + frac * (cur["kp"] - prev["kp"]))
        critical.append({
            "actuator_tau_s": float(act_tau),
            "critical_kp_estimate": estimate,
            "criterion": "step tail jitter RMS > 0.005 rad",
        })
    cdf = pd.DataFrame(critical)
    cdf.to_csv(OUT_DIR / "s1_kp_critical.csv", index=False,
               encoding="utf-8-sig")
    return df, cdf


def run_sensitivity():
    """扭矩上限和 FF 低通延迟的单项敏感性."""
    rows = []
    t_sine, r_sine = sine_reference(1.0, 2.0)
    t_step, r_step = step_reference()

    for torque_limit in (1.0, 1.5, 2.0, 3.0):
        sim_sine = simulate_reference(
            t_sine, r_sine, kp=18.0, kd=0.18, ff_gain=0.8,
            ff_filter=0.1, ff_window=0.02, torque_limit=torque_limit)
        sm = following_metrics(t_sine, r_sine, sim_sine, 1.0)
        sim_step = simulate_reference(
            t_step, r_step, kp=18.0, kd=0.18, ff_gain=0.8,
            ff_filter=0.1, ff_window=0.02, torque_limit=torque_limit)
        tm = step_metrics(t_step, r_step, sim_step)
        rows.append({
            "kind": "torque_limit",
            "value": torque_limit,
            "sine_error_rms_rad": sm["error_rms_rad"],
            "sine_harmonic_jitter_rms_rad": sm["steady_harmonic_rms_rad"],
            "step_overshoot_percent": tm["overshoot_percent"],
        })

    for ff_filter in (0.10, 0.05, 0.02, 0.0):
        sim_sine = simulate_reference(
            t_sine, r_sine, kp=18.0, kd=0.18, ff_gain=0.8,
            ff_filter=ff_filter, ff_window=0.02, torque_limit=1.0)
        sm = following_metrics(t_sine, r_sine, sim_sine, 1.0)
        sim_step = simulate_reference(
            t_step, r_step, kp=18.0, kd=0.18, ff_gain=0.8,
            ff_filter=ff_filter, ff_window=0.02, torque_limit=1.0)
        tm = step_metrics(t_step, r_step, sim_step)
        rows.append({
            "kind": "ff_filter_s",
            "value": ff_filter,
            "sine_error_rms_rad": sm["error_rms_rad"],
            "sine_harmonic_jitter_rms_rad": sm["steady_harmonic_rms_rad"],
            "step_overshoot_percent": tm["overshoot_percent"],
        })

    df = pd.DataFrame(rows)
    df.to_csv(OUT_DIR / "s1_sensitivity.csv", index=False,
              encoding="utf-8-sig")
    return df

def fmt_table(df: pd.DataFrame, cols: Sequence[str]) -> str:
    return df[list(cols)].to_string(index=False, float_format=lambda x: f"{x:.4f}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-ff-aux", action="store_true",
                        help="skip fitting unknown FF gain in *_ff*.csv")
    args = parser.parse_args()

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    runs = load_runs()
    if not runs:
        raise SystemExit("no usable autoaim_live_*.csv runs found")

    val_detail, val_summary = run_validation(
        runs, include_ff_aux=not args.skip_ff_aux)
    follow = run_following_sweep()
    ff_step = run_feedforward_step()
    kp_sweep, kp_critical = run_kp_sweep()
    sensitivity = run_sensitivity()

    print("\n[1] Validation: replay recorded ref_yaw -> simulated yaw")
    print(val_summary.to_string(index=False, float_format=lambda x: f"{x:.6f}"))
    if not args.skip_ff_aux:
        aux = val_detail[val_detail["split"] == "ff_aux"]
        if not aux.empty:
            print("\nAuxiliary *_ff* fits (unknown configured FF gain):")
            print(aux[["file", "ff_gain_inferred", "rmse_yaw_rad",
                       "correlation"]].to_string(index=False,
                                                 float_format=lambda x: f"{x:.4f}"))

    print("\n[2] Sinusoidal target angular velocity: steady-state RMS error (rad)")
    core_names = ["kp15_ff0", "kp18_ff0", "kp18_ff04", "kp18_ff08",
                  "kp25_ff0", "kp30_ff0", "kp30_ff08"]
    core = follow[follow["scenario"].isin(core_names)]
    pivot = core.pivot_table(index=["frequency_hz", "target_peak_rate_rad_s"],
                             columns="scenario", values="error_rms_rad")
    print(pivot.to_string(float_format=lambda x: f"{x:.4f}"))

    print("\n[3] Feedforward step test: overshoot and steady jitter")
    ff_small = ff_step[ff_step["kp"].isin([15.0, 18.0])]
    print(fmt_table(ff_small, ["kp", "ff_gain", "overshoot_percent",
                               "overshoot_rad", "settle_5pct_s",
                               "tail_jitter_rms_rad"]))

    print("\n[4] kp sweep: kp=25/30 at calibrated 5 ms actuator lag")
    k25 = kp_sweep[(kp_sweep["actuator_tau_s"] == 0.005) &
                   (kp_sweep["kp"].isin([18.0, 25.0, 30.0]))]
    print(fmt_table(k25, ["kp", "sine_error_rms_rad",
                          "sine_harmonic_jitter_rms_rad",
                          "step_overshoot_percent",
                          "step_tail_jitter_rms_rad"]))
    print("\nCritical sustained-oscillation kp estimates:")
    print(kp_critical.to_string(index=False, float_format=lambda x: f"{x:.3f}"))

    print("\n[5] Sensitivity: kp18 + ff0.8, 1 Hz / 2 rad/s sine and 0.2 rad step")
    print(sensitivity.to_string(index=False, float_format=lambda x: f"{x:.4f}"))

    print(f"\nCSV outputs written to: {OUT_DIR}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())




