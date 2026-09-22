r"""Batched (torch/GPU) RM auto-aim task -- the workhorse behind the Isaac Lab training run.

``autoaim_core.py`` is the single-environment, pure-python reference and stays the source of
truth for the semantics: irregular 4-plate rotation, gimbal rate/acceleration limits, ballistic
lead + drop solution, perception noise / latency / dropout, the segment-vs-plate hit test and the
reward.  This module re-implements exactly those semantics with torch tensors so that
``num_envs`` episodes advance in lockstep on the GPU -- a python-per-env loop is unusable at the
4096 environments this task wants.

Frozen interface (``autoaim_env.py`` / ``train_autoaim_ppo.py`` are written against it)::

    core = VecAutoAimCore(num_envs=4096, device="cuda", seed=0)
    core.obs_dim            # 42
    core.action_dim         # 3
    core.num_envs, core.dt, core.max_episode_steps
    core.reset()            # all envs
    core.reset(env_ids)     # subset, torch.LongTensor (the Isaac wrapper resets per env_id)
    out = core.step(action) # action (N,3) float32: [:,:2] in [-1,1] = rate cmds, [:,2] > 0 = fire
    out.obs (N,obs_dim) / out.reward (N,) / out.terminated (N,) bool / out.truncated (N,) bool
    out.info = {hits, shots, misses, aim_error_rad, episode_time_s, killed, hit_rate}

Observation (42 floats; every plate feature is expressed in the gimbal **yaw frame**, i.e. after
rotating the world by ``-yaw``, so azimuth/elevation are exactly what the gimbal still has to
move)::

    [ yaw, pitch, yaw_rate, pitch_rate, fire_timer, t_normalised, tracking,   # 7
      4 x (visible, azimuth, elevation, range, range_rate,                # 4 x 8 = 32
           azimuth_rate, elevation_rate, age_since_seen),
      last_action(3) ]                                                    # 3   -> 41

The plate measurements carry the noise, latency and dropout of ``PerceptionModel`` -- the policy
sees what the real ``detector -> PnP -> tracker`` chain would hand the fire controller, never the
ground truth.  The *reward*, in contrast, is scored against the ground-truth lead point, exactly
as in the reference implementation.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import torch

from autoaim_core import AutoAimConfig, GRAVITY_MPS2

__all__ = ["VecAutoAimCore", "VecStep"]

_UP = (0.0, 0.0, 1.0)
_RANGE_SCALE = 0.1          # 1/m: ranges are ~3-8 m
_AGE_CLAMP_S = 1.0
_RATE_CLAMP = 20.0          # rad/s, generous: only there to keep the obs bounded
_PREDICT_HORIZON_S = 0.6    # ballistic look-ahead used by the rotation-model intercept


@dataclass
class DrCfg:
    """Domain randomisation measured on the real robot, not guessed.

    Every range comes from the problem log in ``refs/polar-upper-computer-control`` (yaw error
    decomposition, target-loss report, false-target replay, pitch/yaw tuning runs).  The mapping
    table is in ``docs/AUTOAIM_DR_FROM_REAL_LOGS.md``.  ``DrCfg(enabled=False)`` restores the
    clean analytic task the CPU tests and the solvability bench use.
    """

    enabled: bool = True
    # --- perception chain: Hik camera -> detector -> PnP -> EKF -> bridge ---
    latency_s: tuple = (0.040, 0.120)      # measured equivalent delay 57-85 ms, 120 ms worst case
    update_hz: tuple = (24.0, 45.0)        # 24 fps camera, 40 fps run in the log
    pos_sigma_m: tuple = (0.004, 0.020)
    angle_sigma_rad: tuple = (0.002, 0.020)  # "相机 0.006~0.02 rad 级方向抖动"
    glitch_p: tuple = (0.010, 0.050)       # single-frame dropout per camera frame
    loss_per_s: tuple = (0.05, 0.20)       # long target loss events per second
    loss_dur_s: tuple = (0.30, 3.00)       # measured: median 0.69 s, max 5.98 s
    false_per_s: tuple = (0.20, 1.50)      # measured 49.1 false targets per minute
    false_angle_rad: tuple = (0.20, 0.80)  # measured jump p50 22.6 deg / p90 44.7 deg
    false_dur_s: tuple = (0.13, 0.44)      # measured duration p50/p90 = 130/438 ms
    reacq_confirm_s: tuple = (0.15, 0.35)  # reacq_confirm_sec 0.25 s in the fix
    hold_last_s: tuple = (0.30, 1.00)      # loss_hold 0.30 s, reacq_max_hold 1.0 s
    # --- gimbal: yaw almost frictionless, pitch lags under gravity ---
    bandwidth_hz: tuple = (0.8, 1.9)       # measured closed loop: -45 deg at ~1.0 Hz
    pitch_bandwidth_hz: tuple = (0.6, 1.4)  # pitch lags behind yaw (gravity load + stiction)
    yaw_rate_max: tuple = (1.6, 3.0)       # measured |yaw rate| p95 = 1.6-2.8 rad/s
    pitch_rate_max: tuple = (1.0, 2.5)
    yaw_acc_max: tuple = (60.0, 200.0)
    pitch_acc_max: tuple = (40.0, 150.0)
    gain_err: tuple = (0.85, 1.15)         # CAN scaling / endianness class of faults
    yaw_bias_rad: tuple = (0.0, 0.010)     # IMU zero / installation offset per run
    pitch_bias_rad: tuple = (0.0, 0.010)
    cross_talk: tuple = (0.0, 0.05)        # BMI088 pitch/roll axis-mapping error
    feedback_quant_rad: tuple = (0.0004, 0.0020)   # 250-1000 Hz feedback quantisation
    # --- industrial camera: small sensor + long focal length --------------------------------
    # Real RM cameras span a wide range: a small-sensor long-focal lens gives a narrow field of
    # view (30 deg) with fine angular resolution, a wide lens gives 70 deg with coarse resolution.
    # The camera is bore-aligned, so a narrow FOV also means a plate drops out of frame as soon as
    # the bore is off target -- that trade-off is what the policy has to learn.
    fov_h_deg: tuple = (30.0, 70.0)
    image_px: tuple = (640.0, 1920.0)      # horizontal resolution
    pixel_sigma_px: tuple = (0.4, 1.5)     # detector + PnP noise, in pixels
    frame_margin_px: tuple = (0.0, 60.0)   # detections this close to the border are dropped
    # --- torque-level actuator: what the axis can actually deliver ---
    # j_* in kg.m^2.  Anchor: the log's "0.2 N.m -> 3 rad/s in 0.03 s on yaw" implies
    # J = 0.2 / (3/0.03) = 0.002 kg.m^2, and the velocity loop gain follows from the measured
    # closed-loop bandwidth (tau = J / kp).  Torque ceilings and the 20 N.m/s slew are the numbers
    # the team tuned on the real gimbal; the reversal measurement "+0.5 -> -1.0 N.m took 0.375 s at
    # 4 N.m/s" is what the low end of torque_slew reproduces.
    j_yaw: tuple = (0.0015, 0.0040)
    j_pitch: tuple = (0.0020, 0.0060)
    # The *velocity* loop is an order faster than the 1.0-1.9 Hz closed-loop angle bandwidth the
    # log measured -- that outer number now emerges from the policy's own gains on top of this
    # inner loop.  kp = J / tau_vel, ki = kp / vel_integral_s (the real PID has conditional
    # integration + an output clamp, which is what lets it break stiction at all).
    vel_bandwidth_hz: tuple = (3.0, 15.0)
    vel_integral_s: tuple = (0.05, 0.25)
    vel_int_limit: tuple = (0.05, 0.50)     # rad, the anti-windup clamp
    torque_max_yaw: tuple = (0.50, 1.50)
    torque_max_pitch: tuple = (0.30, 1.00)
    torque_slew_yaw: tuple = (4.0, 20.0)   # N.m/s; yaw_max_torque_slew_nm_s = 20 in the log
    torque_slew_pitch: tuple = (3.0, 15.0)
    friction_yaw: tuple = (0.003, 0.020)   # yaw is "almost frictionless" in the log
    friction_pitch: tuple = (0.010, 0.050)  # pitch carries gravity + stiction
    stiction_yaw: tuple = (0.005, 0.030)
    stiction_pitch: tuple = (0.020, 0.080)
    gravity_torque_pitch: tuple = (0.0, 0.15)   # from the pitch-id gravity feedforward run
    # --- ballistics / fire control ---
    # The real workflow is "chronograph the launcher, write the number into the fire control"
    # (the reference config exposes `bullet_speed`).  So the *configured* value is randomised per
    # robot and the *true* muzzle speed is that value plus a small residual spread.  Modelling it
    # as a flat 22-28 m/s against a fixed 25 m/s assumption cost 20 points of hit rate in the OOD
    # sweep (32.5% -> 12.8% at 20 m/s), i.e. it was simulating a mis-calibrated gun, not a hard
    # situation.
    bullet_speed_nominal: tuple = (23.8, 26.3)
    bullet_speed_spread: tuple = (0.02, 0.05)
    fire_delay_s: tuple = (0.0, 0.020)     # trigger -> muzzle, plus delay_ms compensation


@dataclass
class VecStep:
    obs: torch.Tensor
    reward: torch.Tensor
    terminated: torch.Tensor
    truncated: torch.Tensor
    info: dict


class VecAutoAimCore:
    """``num_envs`` independent auto-aim episodes advanced in lockstep on one device."""

    def __init__(
        self,
        num_envs: int,
        config: AutoAimConfig | None = None,
        device: str | torch.device = "cuda",
        seed: int = 0,
        max_projectiles: int = 32,
        episode_seconds: float = 6.0,
        hits_to_kill: int = 0,
        use_rotation_intercept: bool = True,
        dr: DrCfg | None = None,
        reward_scale: float = 1.0,
    ) -> None:
        self.cfg = config or AutoAimConfig()
        self.dr = dr if dr is not None else DrCfg()
        # Episode returns of -700 make the critic's job hopeless with a stock MLP; scaling the
        # reward into O(1) is the difference between "PPO drifts to saturation" and "PPO learns"
        # (measured: 1.0 -> the bore walks away, 0.05 -> reward climbs).
        self.reward_scale = float(reward_scale)
        self.num_envs = int(num_envs)
        self.device = torch.device(device)
        self.dt = 0.01
        self.max_episode_steps = max(1, int(round(episode_seconds / self.dt)))
        self.max_projectiles = int(max_projectiles)
        self.hits_to_kill = int(hits_to_kill)   # 0 = never end an episode early on hits
        # A constant-velocity lead (autoaim_core's reference solve) is useless against a 2-14 rad/s
        # spinning ring: over a 0.2 s flight the plate turns ~1.5 rad.  The reward reference is
        # therefore the *rotation-model* intercept (what the reference repo's EKF + fire control
        # actually computes); `use_rotation_intercept=False` restores the naive lead for A/B.
        self.use_rotation_intercept = bool(use_rotation_intercept)
        # Curriculum hook: multiplies the sampled spin range at every reset (0.5 = half speed).
        # 1.0 is the production task; the training script ramps it up over the first iterations.
        self.spin_scale = 1.0
        self.n_armor = int(self.cfg.armor_count)
        self.gravity = float(GRAVITY_MPS2)
        self.action_dim = 3
        self.theta_armor = 2.0 * math.pi / self.n_armor
        self.latency_steps = max(0, int(round(self.cfg.perception_latency_s / self.dt)))
        # Worst-case latency over the randomisation range drives the ring-buffer depth.
        self.max_latency_steps = max(
            self.latency_steps,
            int(math.ceil(self.dr.latency_s[1] / self.dt)) if self.dr.enabled else 0,
        )
        # 7 base (the real message carries a `tracking` flag -- the policy needs it), 10 per plate
        # (8 geometry features + the fire-control ballistic lead), 3 previous action.
        self.plate_feature_dim = 10
        self.obs_dim = 7 + self.plate_feature_dim * self.n_armor + 3
        self._gen = torch.Generator(device=self.device)
        self._gen.manual_seed(int(seed))
        self._alloc_state()
        self.reset()

    # -- allocation / reset ---------------------------------------------------------------
    def _f(self, *shape: int) -> torch.Tensor:
        return torch.zeros(*shape, device=self.device, dtype=torch.float32)

    def _rand(self, *shape: int) -> torch.Tensor:
        return torch.rand(*shape, device=self.device, generator=self._gen)

    def _randn(self, *shape: int) -> torch.Tensor:
        return torch.randn(*shape, device=self.device, generator=self._gen)

    def _alloc_state(self) -> None:
        n, dev = self.num_envs, self.device
        self.t = self._f(n)
        self.episode_step = torch.zeros(n, dtype=torch.long, device=dev)
        self.tgt_angle = self._f(n)
        self.tgt_speed = self._f(n)
        self.tgt_phase = self._f(n)
        self.tgt_amp = self._f(n)
        self.tgt_base = self._f(n)
        self.tgt_dir = self._f(n)
        self.tgt_dist = self._f(n)
        self.yaw = self._f(n)
        self.pitch = self._f(n)
        self.yaw_rate = self._f(n)
        self.pitch_rate = self._f(n)
        self.fire_timer = self._f(n)
        self.shots = self._f(n)
        self.hits = self._f(n)
        self.misses = self._f(n)
        self.ep_reward = self._f(n)
        self.last_action = self._f(n, self.action_dim)
        self.last_seen = self._f(n, self.n_armor)
        self.proj_pos = self._f(n, self.max_projectiles, 3)
        self.proj_vel = self._f(n, self.max_projectiles, 3)
        self.proj_age = self._f(n, self.max_projectiles)
        self.proj_alive = torch.zeros(n, self.max_projectiles, dtype=torch.bool, device=dev)
        self.terminated = torch.zeros(n, dtype=torch.bool, device=dev)
        self.truncated = torch.zeros(n, dtype=torch.bool, device=dev)
        self.obs = self._f(n, self.obs_dim)
        self._hist: list[torch.Tensor] = []
        self._hist_stamp: list[torch.Tensor] = []   # acquisition time of each buffered frame
        self.meas_age = self._f(n)                  # age of the frame the observation is built from
        self.last_live = torch.zeros(n, dtype=torch.bool, device=dev)
        self.dr_f_px = self._f(n)              # focal length in pixels (from FOV + resolution)
        self.dr_half_px = self._f(n)           # half image extent, pixels
        self.dr_margin_px = self._f(n)
        self.dr_pixel_sigma = self._f(n)
        self.meas_delayed = self._f(n, self.n_armor, 7)
        self._info: dict = {}
        # -- domain randomisation: per-episode hardware/chain parameters -------------------
        self.dr_latency_steps = torch.zeros(n, dtype=torch.long, device=dev)
        self.dr_update_steps = torch.ones(n, dtype=torch.long, device=dev)
        self.frames_to_update = torch.zeros(n, dtype=torch.long, device=dev)
        for name in ("pos_sigma", "angle_sigma", "glitch_p", "loss_rate", "loss_dur",
                     "false_rate", "false_angle", "false_dur", "reacq_confirm", "hold_last",
                     "bandwidth", "tau", "yaw_rate_max", "pitch_rate_max", "yaw_acc_max",
                     "pitch_acc_max", "yaw_gain", "pitch_gain", "yaw_bias", "pitch_bias",
                     "cross", "quant", "bullet_speed", "fire_delay"):
            setattr(self, "dr_" + name, self._f(n))
        self.dr_pitch_tau = self._f(n)
        for name in ("j_yaw", "j_pitch", "yaw_kp", "pitch_kp", "torque_max_yaw",
                     "torque_max_pitch", "torque_slew_yaw", "torque_slew_pitch",
                     "friction_yaw", "friction_pitch", "stiction_yaw", "stiction_pitch",
                     "gravity_pitch", "yaw_ki", "pitch_ki", "int_limit"):
            setattr(self, "dr_" + name, self._f(n))
        self.dr_bullet_nominal = self._f(n)
        self.int_yaw = self._f(n)
        self.int_pitch = self._f(n)
        self.loss_timer = self._f(n)
        self.hold_timer = self._f(n)
        self.confirm_timer = self._f(n)
        self.false_timer = self._f(n)
        self.false_delta = self._f(n)
        self.false_plate = torch.zeros(n, dtype=torch.long, device=dev)
        self.tracking = torch.zeros(n, dtype=torch.bool, device=dev)
        self.fire_pending = torch.zeros(n, dtype=torch.bool, device=dev)
        self.meas_frame = self._f(n, self.n_armor, 7)
        self.yaw_meas = self._f(n)
        self.pitch_meas = self._f(n)
        self.pending_fire = self._f(n)      # trigger -> muzzle delay, in seconds
        self.torque_yaw = self._f(n)        # current commanded torque, N.m
        self.torque_pitch = self._f(n)
        # Lifetime counters (never reset with an episode) so evaluation can diff them.
        self.total_hits = 0.0
        self.total_shots = 0.0
        self.total_misses = 0.0

    def reset(self, env_ids: torch.Tensor | None = None) -> torch.Tensor:
        cfg = self.cfg
        if env_ids is None:
            idx = torch.arange(self.num_envs, device=self.device)
        else:
            idx = torch.as_tensor(env_ids, device=self.device, dtype=torch.long).flatten()
        m = int(idx.numel())
        if m == 0:
            return self.obs
        u = lambda a, b: a + (b - a) * self._rand(m)  # noqa: E731
        self.t[idx] = 0.0
        self.episode_step[idx] = 0
        # log-uniform distance: 0.4-8 m spans two decades, and a uniform draw would put 5% of the
        # environments below 0.8 m.  Equal weight per octave keeps the point-blank regime trained.
        log_lo = math.log(max(cfg.target_distance_min_m, 1e-3))
        log_hi = math.log(max(cfg.target_distance_max_m, cfg.target_distance_min_m * 1.01))
        # tgt_dist is the ring *centre* distance; the config range is measured to the nearest plate
        self.tgt_dist[idx] = cfg.armor_ring_radius_m + torch.exp(
            log_lo + (log_hi - log_lo) * self._rand(m))
        self.tgt_base[idx] = u(
            cfg.spin_speed_min_rad_s * self.spin_scale, cfg.spin_speed_max_rad_s * self.spin_scale
        )
        self.tgt_dir[idx] = torch.where(self._rand(m) < 0.75,
                                        torch.ones(m, device=self.device),
                                        -torch.ones(m, device=self.device))
        self.tgt_amp[idx] = 0.35 * self.tgt_base[idx]
        self.tgt_phase[idx] = u(0.0, 2.0 * math.pi)
        self.tgt_angle[idx] = u(-math.pi, math.pi)
        self.tgt_speed[idx] = self.tgt_dir[idx] * self.tgt_base[idx]
        self.yaw[idx] = u(-0.4, 0.4)
        self.pitch[idx] = 0.0
        self.yaw_rate[idx] = 0.0
        self.pitch_rate[idx] = 0.0
        self.fire_timer[idx] = 0.0
        self.shots[idx] = 0.0
        self.hits[idx] = 0.0
        self.misses[idx] = 0.0
        self.ep_reward[idx] = 0.0
        self.last_action[idx] = 0.0
        self.last_seen[idx] = 0.0
        self.proj_alive[idx] = False
        self.proj_age[idx] = 0.0
        self.terminated[idx] = False
        self.truncated[idx] = False
        # --- domain randomisation: resample the whole hardware/chain per episode --------
        self.dr_yaw_rate_max[idx] = self._sample(idx, "yaw_rate_max", cfg.yaw_rate_max_rad_s)
        self.dr_pitch_rate_max[idx] = self._sample(idx, "pitch_rate_max", cfg.pitch_rate_max_rad_s)
        self.dr_yaw_acc_max[idx] = self._sample(idx, "yaw_acc_max", cfg.yaw_acc_max_rad_s2)
        self.dr_pitch_acc_max[idx] = self._sample(idx, "pitch_acc_max", cfg.pitch_acc_max_rad_s2)
        self.dr_yaw_gain[idx] = self._sample(idx, "gain_err", 1.0)
        self.dr_pitch_gain[idx] = self._sample(idx, "gain_err", 1.0)
        self.dr_yaw_bias[idx] = self._sample(idx, "yaw_bias_rad", 0.0)
        self.dr_pitch_bias[idx] = self._sample(idx, "pitch_bias_rad", 0.0)
        self.dr_cross[idx] = self._sample(idx, "cross_talk", 0.0)
        self.dr_quant[idx] = self._sample(idx, "feedback_quant_rad", 0.0)
        self.dr_bullet_speed[idx] = self._sample(idx, "bullet_speed_nominal", cfg.bullet_speed_mps)
        self.dr_bullet_nominal[idx] = self._sample(idx, "bullet_speed_nominal", cfg.bullet_speed_mps)
        spread = self._sample(idx, "bullet_speed_spread", 0.0)
        self.dr_bullet_speed[idx] = self.dr_bullet_nominal[idx] * (
            1.0 + (2.0 * self._rand(m) - 1.0) * spread
        )
        self.dr_fire_delay[idx] = self._sample(idx, "fire_delay_s", 0.0)
        bandwidth = self._sample(idx, "bandwidth_hz", 1.0e6)
        self.dr_bandwidth[idx] = bandwidth
        self.dr_tau[idx] = 1.0 / (2.0 * math.pi * bandwidth.clamp_min(1e-3))
        self.dr_pitch_tau[idx] = 1.0 / (
            2.0 * math.pi * self._sample(idx, "pitch_bandwidth_hz", 1.0e6).clamp_min(1e-3)
        )
        # torque chain: J and the velocity-loop gain are sampled so that the closed-loop
        # bandwidth still matches the measured 0.8-1.9 Hz (pitch 0.6-1.4 Hz), while the torque
        # ceilings, their slew rate, friction/stiction and the pitch gravity load are independent.
        self.dr_j_yaw[idx] = self._sample(idx, "j_yaw", 1.0e-6)
        self.dr_j_pitch[idx] = self._sample(idx, "j_pitch", 1.0e-6)
        tau_vel = 1.0 / (2.0 * math.pi * self._sample(idx, "vel_bandwidth_hz", 1.0e6))
        tau_vel_p = 1.0 / (2.0 * math.pi * self._sample(idx, "vel_bandwidth_hz", 1.0e6))
        kp_yaw = self.dr_j_yaw[idx] / tau_vel.clamp_min(1e-4)
        kp_pitch = self.dr_j_pitch[idx] / tau_vel_p.clamp_min(1e-4)
        big = torch.full_like(kp_yaw, 1.0e6)
        self.dr_yaw_kp[idx] = kp_yaw if self.dr.enabled else big
        self.dr_pitch_kp[idx] = kp_pitch if self.dr.enabled else big
        self.dr_yaw_ki[idx] = self.dr_yaw_kp[idx] / self._sample(idx, "vel_integral_s", 1.0e-6)
        self.dr_pitch_ki[idx] = self.dr_pitch_kp[idx] / self._sample(idx, "vel_integral_s", 1.0e-6)
        self.dr_int_limit[idx] = self._sample(idx, "vel_int_limit", 1.0e6)
        self.int_yaw[idx] = 0.0
        self.int_pitch[idx] = 0.0
        if not self.dr.enabled:
            # clean analytic task: pure P with an effectively infinite gain, i.e. exactly the
            # previous "rate moves to the command under the acceleration limit" behaviour.
            self.dr_yaw_ki[idx] = 0.0
            self.dr_pitch_ki[idx] = 0.0
        self.dr_torque_max_yaw[idx] = self._sample(idx, "torque_max_yaw", 1.0e6)
        self.dr_torque_max_pitch[idx] = self._sample(idx, "torque_max_pitch", 1.0e6)
        self.dr_torque_slew_yaw[idx] = self._sample(idx, "torque_slew_yaw", 1.0e6)
        self.dr_torque_slew_pitch[idx] = self._sample(idx, "torque_slew_pitch", 1.0e6)
        self.dr_friction_yaw[idx] = self._sample(idx, "friction_yaw", 0.0)
        self.dr_friction_pitch[idx] = self._sample(idx, "friction_pitch", 0.0)
        self.dr_stiction_yaw[idx] = self._sample(idx, "stiction_yaw", 0.0)
        self.dr_stiction_pitch[idx] = self._sample(idx, "stiction_pitch", 0.0)
        self.dr_gravity_pitch[idx] = self._sample(idx, "gravity_torque_pitch", 0.0)
        image_px = self._sample(idx, "image_px", 1280.0)
        fov = torch.deg2rad(self._sample(idx, "fov_h_deg", 55.0))
        self.dr_half_px[idx] = image_px * 0.5
        self.dr_f_px[idx] = (image_px * 0.5) / torch.tan(fov * 0.5).clamp_min(1e-3)
        self.dr_margin_px[idx] = self._sample(idx, "frame_margin_px", 0.0)
        self.dr_pixel_sigma[idx] = self._sample(idx, "pixel_sigma_px", 0.8)
        self.torque_yaw[idx] = 0.0
        self.torque_pitch[idx] = 0.0
        self.dr_pos_sigma[idx] = self._sample(idx, "pos_sigma_m", cfg.perception_pos_sigma_m)
        self.dr_angle_sigma[idx] = self._sample(idx, "angle_sigma_rad", cfg.perception_angle_sigma_rad)
        self.dr_glitch_p[idx] = self._sample(idx, "glitch_p", cfg.perception_dropout_p)
        self.dr_loss_rate[idx] = self._sample(idx, "loss_per_s", 0.0)
        self.dr_loss_dur[idx] = self._sample(idx, "loss_dur_s", 0.0)
        self.dr_false_rate[idx] = self._sample(idx, "false_per_s", 0.0)
        self.dr_false_angle[idx] = self._sample(idx, "false_angle_rad", 0.0)
        self.dr_false_dur[idx] = self._sample(idx, "false_dur_s", 0.0)
        self.dr_reacq_confirm[idx] = self._sample(idx, "reacq_confirm_s", 0.0)
        self.dr_hold_last[idx] = self._sample(idx, "hold_last_s", 0.0)
        lat_s = self._sample(idx, "latency_s", cfg.perception_latency_s)
        self.dr_latency_steps[idx] = (lat_s / self.dt).round().long().clamp(0, self.max_latency_steps)
        hz = self._sample(idx, "update_hz", 1.0 / self.dt)
        self.dr_update_steps[idx] = (1.0 / (hz * self.dt)).round().long().clamp(1, 20)
        self.loss_timer[idx] = 0.0
        self.hold_timer[idx] = 0.0
        self.confirm_timer[idx] = 0.0
        self.false_timer[idx] = 0.0
        self.false_delta[idx] = 0.0
        self.false_plate[idx] = 0
        self.frames_to_update[idx] = 0
        self.tracking[idx] = True          # episodes start mid-engagement, already locked
        self.fire_pending[idx] = False
        self.pending_fire[idx] = 0.0
        self.yaw_meas[idx] = self.yaw[idx] + self.dr_yaw_bias[idx]
        self.pitch_meas[idx] = self.pitch[idx] + self.dr_pitch_bias[idx]
        fresh = self._detector_frame()
        self.meas_frame[idx] = fresh[idx]
        self.meas_delayed[idx] = fresh[idx]
        for frame in self._hist:
            frame[idx] = fresh[idx]
        for stamp in self._hist_stamp:
            stamp[idx] = self.t[idx]
        self.meas_age[idx] = 0.0
        self._refresh_obs(idx)
        return self.obs

    def _sample(self, idx: torch.Tensor, key: str, clean: float) -> torch.Tensor:
        """Uniform sample of one ``DrCfg`` range; ``clean`` is used when DR is disabled."""

        m = int(idx.numel())
        if not self.dr.enabled:
            return torch.full((m,), float(clean), device=self.device)
        lo, hi = getattr(self.dr, key)
        return lo + (hi - lo) * self._rand(m)

    # -- kinematics -----------------------------------------------------------------------
    def _armor_geometry(
        self, idx: torch.Tensor | None = None
    ) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor, torch.Tensor]:
        """(center, plate_pos, plate_normal, plate_vel), each ``(m, K, 3)``."""

        cfg = self.cfg
        if idx is None:
            ang, dist, spd = self.tgt_angle, self.tgt_dist, self.tgt_speed
        else:
            ang, dist, spd = self.tgt_angle[idx], self.tgt_dist[idx], self.tgt_speed[idx]
        k = self.n_armor
        offs = torch.arange(k, device=self.device, dtype=torch.float32) * self.theta_armor
        phi = ang[:, None] + offs[None, :]
        normal = torch.stack((torch.cos(phi), torch.sin(phi), torch.zeros_like(phi)), dim=-1)
        center = torch.stack(
            (dist, torch.zeros_like(dist), torch.full_like(dist, cfg.armor_center_height_m)), dim=-1
        )
        pos = center[:, None, :] + cfg.armor_ring_radius_m * normal
        r = pos - center[:, None, :]
        vel = torch.stack(
            (-spd[:, None] * r[..., 1], spd[:, None] * r[..., 0], torch.zeros_like(r[..., 0])),
            dim=-1,
        )
        return center, pos, normal, vel

    def _aim_dir(self, idx: torch.Tensor | None = None) -> torch.Tensor:
        yaw = self.yaw if idx is None else self.yaw[idx]
        pitch = self.pitch if idx is None else self.pitch[idx]
        cp = torch.cos(pitch)
        return torch.stack((cp * torch.cos(yaw), cp * torch.sin(yaw), torch.sin(pitch)), dim=-1)

    def _muzzle(self, idx: torch.Tensor | None = None) -> torch.Tensor:
        up = self._aim_dir(idx) * self.cfg.muzzle_offset_m
        up = up.clone()
        up[..., 2] = up[..., 2] + self.cfg.muzzle_height_m
        return up

    def target_center(self, idx: torch.Tensor | None = None) -> torch.Tensor:
        cfg = self.cfg
        dist = self.tgt_dist if idx is None else self.tgt_dist[idx]
        return torch.stack(
            (dist, torch.zeros_like(dist), torch.full_like(dist, cfg.armor_center_height_m)), dim=-1
        )

    # -- perception (detector + PnP + tracker emulation) ----------------------------------
    def _detector_frame(self) -> torch.Tensor:
        """One camera frame through detector+PnP: world-frame ``(N, K, 7)`` = rel, vel, visible.

        Noise is per environment (``dr_pos_sigma`` / ``dr_angle_sigma``), so it stays constant for
        an episode while the camera/detector chain is fixed.
        """

        cfg = self.cfg
        muzzle = self._muzzle()
        _, pos, normal, vel = self._armor_geometry()
        rel = pos - muzzle[:, None, :]
        dist = rel.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        facing = (normal * (-rel / dist)).sum(-1)
        # camera model: the lens is bore-aligned, so the field of view decides what the detector can
        # even see.  A long-focal small-sensor lens (30 deg) resolves fine but loses the plate as
        # soon as the bore is off; a 70 deg wide lens keeps it in frame with coarser resolution.
        cp, sp = torch.cos(self.pitch), torch.sin(self.pitch)
        cy_, sy_ = torch.cos(self.yaw), torch.sin(self.yaw)
        forward = torch.stack((cp * cy_, cp * sy_, sp), dim=-1)[:, None, :]
        right = torch.stack((-sy_, cy_, torch.zeros_like(self.yaw)), dim=-1)[:, None, :]
        up = torch.cross(forward.expand_as(rel), right.expand_as(rel), dim=-1)
        depth = (rel * forward).sum(-1)
        u = self.dr_f_px[:, None] * (rel * right).sum(-1) / depth.clamp_min(1e-6) \
            + self.dr_half_px[:, None]
        v = self.dr_half_px[:, None] - self.dr_f_px[:, None] * (rel * up).sum(-1) \
            / depth.clamp_min(1e-6)
        edge = (self.dr_half_px - self.dr_margin_px)[:, None]
        in_frame = ((depth > 0.05) & ((u - self.dr_half_px[:, None]).abs() <= edge)
                    & ((v - self.dr_half_px[:, None]).abs() <= edge))
        visible = (facing > cfg.visibility_cos_threshold) & in_frame
        noisy = rel + self._randn(*rel.shape) * self.dr_pos_sigma[:, None, None]
        norm = noisy.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        up = torch.tensor(_UP, device=self.device).expand_as(noisy)
        tangent = torch.cross(noisy / norm, up, dim=-1)
        tangent = tangent / tangent.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        # pixel noise -> angular noise through the focal length (the physical chain)
        sigma_angle = torch.sqrt(
            self.dr_angle_sigma ** 2
            + (self.dr_pixel_sigma / self.dr_f_px.clamp_min(1e-3)) ** 2
        )
        noisy = noisy + (
            tangent
            * norm
            * self._randn(*visible.shape).unsqueeze(-1)
            * sigma_angle[:, None, None]
        )
        visible = visible & (~(self._rand(*visible.shape) < self.dr_glitch_p[:, None]))
        vel = vel + self._randn(*vel.shape) * 0.05
        vis = visible.float().unsqueeze(-1)
        return torch.cat((noisy * vis, vel * vis, vis), dim=-1)

    def _measure(self) -> torch.Tensor:
        """Alias kept for tests/bench: one detector frame, no tracker state."""

        return self._detector_frame()

    def _tracker_frame(self) -> torch.Tensor:
        """Detector + PnP + EKF + bridge: refresh rate, glitches, long loss, hold, false targets.

        Everything here is a measured behaviour of the real chain (see ``DrCfg``):

        * the camera updates at 24-45 Hz, so the policy sees a zero-order hold between frames;
        * a single frame can be dropped (``glitch_p``, "滤掉 0/1 抖动");
        * long target loss is real: median 0.69 s, max 5.98 s, and the bridge keeps publishing the
          last direction for ``hold_last_s`` (0.3-1.0 s) before the gimbal is allowed to search;
        * re-acquisition needs ``reacq_confirm_s`` (0.25 s in the fix) of continuous detection;
        * false targets (49/min measured) drag a *single* plate away by 20-45 deg for 0.13-0.44 s.
        """

        n, dev, dt = self.num_envs, self.device, self.dt
        refresh = self.frames_to_update <= 0
        frame_dt = self.dr_update_steps.float() * dt
        detect = self._detector_frame()
        glitch = refresh & (self._rand(n) < self.dr_glitch_p)
        # 1. long loss: starts only while we still believe we are tracking
        start_loss = refresh & (~glitch) & self.tracking & (
            self._rand(n) < (self.dr_loss_rate * frame_dt).clamp_max(0.9)
        )
        self.loss_timer = torch.where(
            start_loss, self.dr_loss_dur, (self.loss_timer - dt).clamp_min(0.0)
        )
        self.hold_timer = torch.where(
            start_loss, self.dr_hold_last, (self.hold_timer - dt).clamp_min(0.0)
        )
        self.tracking = self.tracking & (~start_loss)
        lost = self.loss_timer > 0.0
        live = refresh & (~glitch) & (~lost)
        # 2. re-acquisition: 'good' frames must persist for reacq_confirm_s before we track again
        seen = (detect[..., 6] > 0.5).any(dim=1)
        self.confirm_timer = torch.where(
            (~self.tracking) & (~lost) & refresh & (~glitch) & seen,
            torch.where(self.confirm_timer > 0.0, self.confirm_timer,
                        self.dr_reacq_confirm.clamp_min(dt)),
            (self.confirm_timer - dt).clamp_min(0.0),
        )
        recovered = (~self.tracking) & (~lost) & (self.confirm_timer <= 0.0)
        self.tracking = self.tracking | recovered
        # 3. report: a new camera frame when one arrives, otherwise the zero-order hold of the last
        #    one.  Getting this wrong is expensive: an earlier version blanked every non-refresh
        #    step, so at 24-45 fps the policy was blind for two of every three 100 Hz ticks.
        hold_frame = (~lost) & (~live)          # between camera frames: keep the last measurement
        frozen = lost & (self.hold_timer > 0.0)  # target lost: keep publishing for hold_last_s
        report = torch.where(live[:, None, None], detect, self.meas_frame)
        self.meas_frame = torch.where(live[:, None, None], detect, self.meas_frame)
        show = (live | hold_frame | frozen)[:, None, None]
        report = report * show
        self.last_live = live
        # 4. false target: one plate displaced for 0.13-0.44 s (geometry check is the defence)
        start_false = live & (self._rand(n) < (self.dr_false_rate * frame_dt).clamp_max(0.9))
        self.false_timer = torch.where(
            start_false, self.dr_false_dur, (self.false_timer - dt).clamp_min(0.0)
        )
        self.false_plate = torch.where(
            start_false, (self._rand(n) * self.n_armor).long().clamp_max(self.n_armor - 1),
            self.false_plate,
        )
        self.false_delta = torch.where(
            start_false, (2.0 * self._rand(n) - 1.0) * self.dr_false_angle, self.false_delta
        )
        delta = torch.where(self.false_timer > 0.0, self.false_delta, torch.zeros_like(self.false_delta))
        cos, sin = torch.cos(delta)[:, None], torch.sin(delta)[:, None]
        rel, vel = report[..., 0:3], report[..., 3:6]
        spun = torch.stack(
            (rel[..., 0] * cos - rel[..., 1] * sin,
             rel[..., 0] * sin + rel[..., 1] * cos, rel[..., 2]), dim=-1
        ) - rel
        spun_v = torch.stack(
            (vel[..., 0] * cos - vel[..., 1] * sin,
             vel[..., 0] * sin + vel[..., 1] * cos, vel[..., 2]), dim=-1
        ) - vel
        patch = torch.cat((spun, spun_v, torch.zeros_like(report[..., 6:7])), dim=-1)
        pick = torch.zeros(n, self.n_armor, 1, device=dev)
        pick.scatter_(1, self.false_plate.view(n, 1, 1), 1.0)
        report = report + patch * pick * (self.false_timer > 0.0)[:, None, None].float()
        self.frames_to_update = torch.where(
            refresh, self.dr_update_steps, (self.frames_to_update - 1).clamp_min(0)
        )
        return report

    def _plate_features(self, meas: torch.Tensor) -> torch.Tensor:
        """``(N, K*8)``: visible, azimuth, elevation, range, rates, age -- in the yaw frame."""

        rel = meas[..., 0:3]
        vel = meas[..., 3:6]
        vis = meas[..., 6:7]
        # NOTE: a gain-0.15..0.6 tracker was tried here and measured *worse* (36.8% -> 34.6% hits).
        # That is a modelling artefact worth remembering: this detector reports a near-perfect
        # velocity (0.05 m/s noise), so filtering only adds lag.  A real PnP gives position only and
        # the EKF earns its keep by differentiating noisy positions -- that is the faithful upgrade
        # to make before claiming a tracker is needed (see docs/AUTOAIM_ACCEPTANCE_20260922.md §4).
        # The PnP/camera chain reports angles against the *measured* IMU attitude, so the bias and
        # quantisation of the feedback path show up here exactly like they do on the real robot.
        cy = torch.cos(self.yaw_meas)[:, None]
        sy = torch.sin(self.yaw_meas)[:, None]
        rx = rel[..., 0] * cy + rel[..., 1] * sy
        ry = -rel[..., 0] * sy + rel[..., 1] * cy
        rz = rel[..., 2]
        vx = vel[..., 0] * cy + vel[..., 1] * sy
        vy = -vel[..., 0] * sy + vel[..., 1] * cy
        vz = vel[..., 2]
        rho2 = (rx * rx + ry * ry).clamp_min(1e-12)
        rho = torch.sqrt(rho2)
        rng = torch.sqrt(rho2 + rz * rz).clamp_min(1e-6)
        # Both angles are relative to the BORE (this is what a camera/PnP chain reports: the
        # target direction in the gimbal frame), so the policy's own pitch action shows up in the
        # elevation feature.  Leaving elevation absolute made the elevation unobservable to the
        # controller -- a hand-written P loop then walked the pitch into the +35 deg limit while
        # the features never changed.  The rates are likewise line-of-sight rates in the gimbal
        # frame, i.e. minus the axis rates the IMU gyro measures.
        az = torch.atan2(ry, rx)
        el = torch.atan2(rz, rho) - self.pitch_meas[:, None]
        range_rate = (vx * rx + vy * ry + vz * rz) / rng
        az_rate = (vy * rx - vx * ry) / rho2 - self.yaw_rate[:, None]
        el_rate = ((vz * rho2 - rz * (vx * rx + vy * ry)) / (rho * (rho2 + rz * rz))
                   - self.pitch_rate[:, None])
        age = (self.t[:, None] - self.last_seen).clamp(0.0, _AGE_CLAMP_S)
        # Ballistic lead the real fire-control block hands to the gimbal, computed from the
        # *measured* state only.  It propagates the plate with the estimated ring rotation rate
        # instead of assuming constant velocity: over a 0.2-0.3 s flight a 2-14 rad/s ring turns
        # the velocity vector, which is exactly why a constant-velocity lead plateaus at ~2.8 deg
        # of error and ~15% hits no matter the loop gain (measured: k=1..8 all plateaued).
        center = self.target_center() - self._muzzle()                 # world, (N, 3)
        c_of = torch.cos(self.yaw_meas)
        s_of = torch.sin(self.yaw_meas)
        ctr_x = (center[:, 0] * c_of + center[:, 1] * s_of)[:, None]
        ctr_y = (-center[:, 0] * s_of + center[:, 1] * c_of)[:, None]
        ctr_z = center[:, 2][:, None]
        rx0, ry0 = rx - ctr_x, ry - ctr_y
        radius2 = (rx0 * rx0 + ry0 * ry0).clamp_min(1e-9)
        # Single-frame ring-rate estimate.  A filtered (EMA) version was measured *worse*
        # (39.0% vs 39.9% hits): the target's rate carries a 0.35 Hz wobble by design, so the lag a
        # filter adds costs about as much as the 0.16 rad/s noise it removes.  Keeping the
        # instantaneous estimate is the right call for an *irregularly* rotating target.
        omega = (rx0 * vy - ry0 * vx) / radius2
        # The measurement is `meas_age` seconds old (40-120 ms of pipeline latency plus the
        # zero-order hold).  The real bridge compensates its `delay_ms` and the EKF predicts the
        # state to "now", so the lead must be propagated over age + flight time -- using a stale
        # frame as if it were current left a systematic 3-4 deg error on a fast target.
        # the fire control uses the *configured* muzzle speed (calibrated per robot), not the true one
        flight_s = (rng / self.dr_bullet_nominal[:, None].clamp_min(1e-3)).clamp_max(1.0) \
            + self.meas_age[:, None]
        for _ in range(2):                                           # iterate flight time
            ang = omega * flight_s
            ca, sa = torch.cos(ang), torch.sin(ang)
            px = ctr_x + rx0 * ca - ry0 * sa
            py = ctr_y + rx0 * sa + ry0 * ca
            pz = ctr_z + (rz - ctr_z) + self._drop(flight_s)
            flight_s = torch.sqrt(px * px + py * py + pz * pz).clamp_min(1e-6) / \
                self.dr_bullet_nominal[:, None].clamp_min(1e-3)
        lead_az = torch.atan2(py, px)
        lead_el = torch.atan2(pz, torch.sqrt(px * px + py * py).clamp_min(1e-6))
        lead_el = lead_el - self.pitch_meas[:, None]
        feats = torch.stack(
            (
                vis[..., 0],
                az,
                el,
                rng * _RANGE_SCALE,
                (range_rate * _RANGE_SCALE).clamp(-_RATE_CLAMP, _RATE_CLAMP),
                az_rate.clamp(-_RATE_CLAMP, _RATE_CLAMP),
                el_rate.clamp(-_RATE_CLAMP, _RATE_CLAMP),
                age,
                lead_az,
                lead_el,
            ),
            dim=-1,
        )
        return (feats * vis).reshape(-1, self.n_armor * self.plate_feature_dim)

    def _refresh_obs(self, idx: torch.Tensor | None = None) -> None:
        base = torch.stack(
            (
                self.yaw_meas,
                self.pitch_meas,
                self.yaw_rate,
                self.pitch_rate,
                self.fire_timer,
                (self.t / (self.dt * self.max_episode_steps)).clamp(0.0, 1.0),
                self.tracking.to(torch.float32),
            ),
            dim=-1,
        )
        full = torch.cat((base, self._plate_features(self.meas_delayed), self.last_action), dim=-1)
        if idx is None:
            self.obs.copy_(full)
        else:
            self.obs[idx] = full[idx]

    # -- ballistics / scoring -------------------------------------------------------------
    def _drop(self, flight_s: torch.Tensor) -> torch.Tensor:
        drag = self.cfg.drag_coefficient
        if drag <= 0.0:
            return 0.5 * self.gravity * flight_s * flight_s
        return (self.gravity / (drag * drag)) * (
            torch.exp(-drag * flight_s) + drag * flight_s - 1.0
        )

    def lead_point(self) -> torch.Tensor:
        """Ground-truth lead + drop point of the closest plate, ``(N, 3)`` (reward reference)."""

        cfg = self.cfg
        muzzle = self._muzzle()
        _, pos, _, vel = self._armor_geometry()
        sel = (pos - muzzle[:, None, :]).norm(dim=-1).argmin(dim=1)
        ar = torch.arange(self.num_envs, device=self.device)
        tgt_p, tgt_v = pos[ar, sel], vel[ar, sel]
        aim = tgt_p.clone()
        for _ in range(3):
            t = (aim - muzzle).norm(dim=-1).clamp_min(1e-6) / self.dr_bullet_nominal.clamp_min(1e-3)
            aim = tgt_p + tgt_v * t[:, None]
            aim[:, 2] = aim[:, 2] + self._drop(t)
        return aim

    def aim_error_rad(self) -> torch.Tensor:
        """Angle between the bore and the ground-truth lead point, ``(N,)`` in radians."""

        aim = (self.intercept_point()[0] if self.use_rotation_intercept else self.lead_point())
        aim = aim - self._muzzle()
        axis = self._aim_dir()
        cos = (axis * aim).sum(-1) / (axis.norm(dim=-1) * aim.norm(dim=-1)).clamp_min(1e-9)
        return torch.acos(cos.clamp(-1.0, 1.0))

    def intercept_point(self) -> tuple[torch.Tensor, torch.Tensor]:
        """Model-based intercept of the plate that is easiest to swing onto, ``(N,3)`` + index.

        The plate angle is propagated with the current rotation rate (``angle + speed * t``) and
        the flight time is solved by fixed-point iteration, including gravity drop.  This is the
        reachable aim point: the sine wobble and the random reversals stay unpredictable, which is
        what the policy has to cope with.
        """

        cfg = self.cfg
        muzzle = self._muzzle()
        center = self.target_center()
        k = self.n_armor
        offs = torch.arange(k, device=self.device, dtype=torch.float32) * self.theta_armor
        horizon = int(round(_PREDICT_HORIZON_S / self.dt))
        angles, _ = self._rotation_rollout(horizon)
        t = torch.full((self.num_envs, k), 0.1, device=self.device)
        aim = torch.zeros(self.num_envs, k, 3, device=self.device)
        for _ in range(4):
            idx = (t / self.dt).round().long().clamp(0, horizon)
            phi = angles.gather(1, idx) + offs[None, :]
            normal = torch.stack((torch.cos(phi), torch.sin(phi), torch.zeros_like(phi)), dim=-1)
            pos = center[:, None, :] + cfg.armor_ring_radius_m * normal
            t = (pos - muzzle[:, None, :]).norm(dim=-1).clamp_min(1e-6) / \
                self.dr_bullet_nominal[:, None].clamp_min(1e-3)
            aim = pos + torch.stack(
                (torch.zeros_like(pos[..., 0]), torch.zeros_like(pos[..., 1]), self._drop(t)), dim=-1
            )
        axis = self._aim_dir()[:, None, :]
        dirs = aim - muzzle[:, None, :]
        dirs = dirs / dirs.norm(dim=-1, keepdim=True).clamp_min(1e-9)
        best = (dirs * axis).sum(-1).argmax(dim=1)
        ar = torch.arange(self.num_envs, device=self.device)
        return aim[ar, best], best

    def _rotation_rollout(self, horizon: int) -> tuple[torch.Tensor, torch.Tensor]:
        """Model-true future rotation, no random reversals: ``(N, horizon+1)`` angle and speed.

        The random flips (``spin_flip_prob_per_s``) stay unpredictable on purpose -- everything else
        (sine wobble, first-order slew) is propagated exactly as ``step`` does, so the reward
        reference is a point a competent controller can actually reach.
        """

        cfg = self.cfg
        angles = [self.tgt_angle]
        speeds = [self.tgt_speed]
        phase = self.tgt_phase
        speed = self.tgt_speed
        angle = self.tgt_angle
        for _ in range(horizon):
            phase = phase + 2.0 * math.pi * cfg.spin_modulation_hz * self.dt
            want = self.tgt_dir * (self.tgt_base + self.tgt_amp * torch.sin(phase))
            speed = speed + (want - speed) * min(1.0, cfg.spin_slew_per_s * self.dt)
            angle = angle + speed * self.dt
            angles.append(angle)
            speeds.append(speed)
        return torch.stack(angles, dim=1), torch.stack(speeds, dim=1)

    def _hit_plate_index(self) -> torch.Tensor:
        """Plate each live projectile crossed this step, ``(N, M)`` int64, -1 = none."""

        cfg = self.cfg
        _, plate_pos, plate_normal, _ = self._armor_geometry()
        end = self.proj_pos
        delta = self.proj_vel * self.dt                       # matches autoaim_core.plate_hit
        start = end - delta
        seg = delta[:, :, None, :]
        nrm = plate_normal[:, None, :, :]
        denom = (seg * nrm).sum(-1)
        num = ((plate_pos[:, None, :, :] - start[:, :, None, :]) * nrm).sum(-1)
        safe = torch.where(denom.abs() < 1e-9, torch.full_like(denom, 1e-9), denom)
        tpar = num / safe
        valid = (denom.abs() >= 1e-9) & (tpar >= 0.0) & (tpar <= 1.0) & self.proj_alive[:, :, None]
        point = start[:, :, None, :] + seg * tpar[..., None]
        rel = point - plate_pos[:, None, :, :]
        up = torch.tensor(_UP, device=self.device).expand_as(rel)
        tangent = torch.cross(up, nrm, dim=-1)
        tangent = tangent / tangent.norm(dim=-1, keepdim=True).clamp_min(1e-6)
        inside = ((rel * tangent).sum(-1).abs() <= cfg.armor_width_m / 2 + cfg.bullet_radius_m) & (
            (rel * up).sum(-1).abs() <= cfg.armor_height_m / 2 + cfg.bullet_radius_m
        )
        hit = valid & inside
        any_hit = hit.any(-1)
        first = hit.float().argmax(-1)
        return torch.where(any_hit, first, torch.full_like(first, -1))

    # -- main loop -------------------------------------------------------------------------
    def step(self, action: torch.Tensor) -> VecStep:
        cfg, n, dev = self.cfg, self.num_envs, self.device
        a = torch.as_tensor(action, device=dev, dtype=torch.float32)
        a = a.unsqueeze(0).clamp(-1.0, 1.0) if a.dim() == 1 else a.clamp(-1.0, 1.0)
        self.t = self.t + self.dt
        self.episode_step = self.episode_step + 1
        self.fire_timer = (self.fire_timer - self.dt).clamp_min(0.0)

        # 1. irregular rotation: random base speed + sine wobble + probabilistic reversals
        flip = self._rand(n) < cfg.spin_flip_prob_per_s * self.dt
        lo = cfg.spin_speed_min_rad_s * self.spin_scale
        hi = cfg.spin_speed_max_rad_s * self.spin_scale
        new_base = lo + (hi - lo) * self._rand(n)
        self.tgt_dir = torch.where(flip, -self.tgt_dir, self.tgt_dir)
        self.tgt_base = torch.where(flip, new_base, self.tgt_base)
        self.tgt_amp = torch.where(flip, 0.35 * self.tgt_base, self.tgt_amp)
        phase = self.tgt_phase + 2.0 * math.pi * cfg.spin_modulation_hz * self.dt
        self.tgt_phase = torch.where(flip, 2.0 * math.pi * self._rand(n), phase)
        want = self.tgt_dir * (self.tgt_base + self.tgt_amp * torch.sin(self.tgt_phase))
        want = torch.where(flip, self.tgt_dir * self.tgt_base, want)
        self.tgt_speed = self.tgt_speed + (want - self.tgt_speed) * min(
            1.0, cfg.spin_slew_per_s * self.dt
        )
        self.tgt_angle = self.tgt_angle + self.tgt_speed * self.dt

        # 2. perception (pre-step gimbal, exactly like the reference AutoAimCore.step)
        fresh = self._tracker_frame()
        self.last_seen = torch.where(fresh[..., 6] > 0.5, self.t[:, None], self.last_seen)

        # 3. gimbal: command -> velocity-loop PI -> torque ceiling + torque slew -> friction /
        #    stiction / pitch gravity -> acceleration -> rate cap.  All of those are randomised, so
        #    the policy has to cope with a weak motor, a slow torque build-up, a sticky axis or a
        #    heavy inertia -- not merely with a speed limit.
        # The action is a *fraction of the axis' own maximum rate*, not of the reference fire
        # control's 10 rad/s.  Scaling by 10 while the real axis does 1.6-2.8 rad/s forced the
        # policy to emit O(0.02-0.2) commands, where a std of 0.05 is a 25% perturbation and the
        # REINFORCE gradient blows up as 1/sigma -- measured as PPO driving the bore away while a
        # hand-written controller on the same observation scored 13% hits.
        yaw_cmd = (a[:, 0] * self.dr_yaw_gain + self.dr_cross * a[:, 1]) * self.dr_yaw_rate_max
        pitch_cmd = (a[:, 1] * self.dr_pitch_gain) * self.dr_pitch_rate_max
        yaw_cmd = yaw_cmd.clamp(-self.dr_yaw_rate_max, self.dr_yaw_rate_max)
        pitch_cmd = pitch_cmd.clamp(-self.dr_pitch_rate_max, self.dr_pitch_rate_max)
        err_y, err_p = yaw_cmd - self.yaw_rate, pitch_cmd - self.pitch_rate
        self.int_yaw = (self.int_yaw + err_y * self.dt).clamp(-self.dr_int_limit, self.dr_int_limit)
        self.int_pitch = (self.int_pitch + err_p * self.dt).clamp(-self.dr_int_limit, self.dr_int_limit)
        torque_cmd_y = (self.dr_yaw_kp * err_y + self.dr_yaw_ki * self.int_yaw).clamp(
            -self.dr_torque_max_yaw, self.dr_torque_max_yaw)
        torque_cmd_p = (self.dr_pitch_kp * err_p + self.dr_pitch_ki * self.int_pitch).clamp(
            -self.dr_torque_max_pitch, self.dr_torque_max_pitch)
        self.torque_yaw = self.torque_yaw + (torque_cmd_y - self.torque_yaw).clamp(
            -self.dr_torque_slew_yaw * self.dt, self.dr_torque_slew_yaw * self.dt)
        self.torque_pitch = self.torque_pitch + (torque_cmd_p - self.torque_pitch).clamp(
            -self.dr_torque_slew_pitch * self.dt, self.dr_torque_slew_pitch * self.dt)
        acc_y = ((self.torque_yaw - self.dr_friction_yaw * torch.tanh(self.yaw_rate / 0.05))
                 / self.dr_j_yaw).clamp(-self.dr_yaw_acc_max, self.dr_yaw_acc_max)
        acc_p = ((self.torque_pitch - self.dr_friction_pitch * torch.tanh(self.pitch_rate / 0.05)
                  - self.dr_gravity_pitch)
                 / self.dr_j_pitch).clamp(-self.dr_pitch_acc_max, self.dr_pitch_acc_max)
        rate_y = (self.yaw_rate + acc_y * self.dt).clamp(-self.dr_yaw_rate_max, self.dr_yaw_rate_max)
        rate_p = (self.pitch_rate + acc_p * self.dt).clamp(
            -self.dr_pitch_rate_max, self.dr_pitch_rate_max)
        # stiction: at rest and below the break-away torque the axis simply does not move
        self.yaw_rate = torch.where(
            (self.yaw_rate.abs() < 1e-3) & (self.torque_yaw.abs() < self.dr_stiction_yaw),
            torch.zeros_like(rate_y), rate_y)
        self.pitch_rate = torch.where(
            (self.pitch_rate.abs() < 1e-3) & (self.torque_pitch.abs() < self.dr_stiction_pitch),
            torch.zeros_like(rate_p), rate_p)
        self.yaw = self.yaw + self.yaw_rate * self.dt
        self.pitch = (self.pitch + self.pitch_rate * self.dt).clamp(cfg.pitch_min_rad, cfg.pitch_max_rad)
        self.pitch_rate = torch.where(
            (self.pitch <= cfg.pitch_min_rad) | (self.pitch >= cfg.pitch_max_rad),
            torch.zeros_like(self.pitch_rate),
            self.pitch_rate,
        )
        # encoder/IMU feedback as the controller sees it: quantised and biased by the mounting
        q = self.dr_quant.clamp_min(1e-9)
        self.yaw_meas = torch.round((self.yaw + self.dr_yaw_bias) / q) * q
        self.pitch_meas = torch.round((self.pitch + self.dr_pitch_bias) / q) * q

        reward = cfg.time_penalty + cfg.energy_penalty * (self.yaw_rate.abs() + self.pitch_rate.abs())

        # 4. firing: trigger -> cooldown -> trigger-to-muzzle delay -> first free projectile slot
        want_fire = (a[:, 2] > 0.0) & (self.fire_timer <= 0.0)
        self.fire_timer = torch.where(
            want_fire, torch.full_like(self.fire_timer, cfg.fire_cooldown_s), self.fire_timer
        )
        self.fire_pending = self.fire_pending | want_fire
        self.pending_fire = torch.where(want_fire, self.dr_fire_delay, self.pending_fire)
        release = self.fire_pending & (self.pending_fire <= 0.0)
        free = ~self.proj_alive
        spawn = release & free.any(dim=1)
        ar = torch.arange(n, device=dev)
        if bool(spawn.any()):
            si, sl = ar[spawn], free.float().argmax(dim=1)[spawn]
            self.proj_pos[si, sl] = self._muzzle()[si]
            self.proj_vel[si, sl] = self._aim_dir()[si] * self.dr_bullet_speed[si].unsqueeze(-1)
            self.proj_age[si, sl] = 0.0
            self.proj_alive[si, sl] = True
            self.shots[si] = self.shots[si] + 1.0
            self.total_shots += float(si.numel())
        self.fire_pending = self.fire_pending & (~release)
        self.pending_fire = torch.where(
            release, torch.zeros_like(self.pending_fire), (self.pending_fire - self.dt).clamp_min(0.0)
        )

        error = self.aim_error_rad()
        # The aim-error shaping is gated by the tracking flag -- exactly the fix the real stack
        # needed.  Without the gate the agent discovers the same pathology the robot log records
        # ("丢目标后云台大幅度转动、完全丢掉目标"): while blind, sweeping the bore lowers the
        # *expected* aim error, so "swing wildly" beats "hold still and wait for re-acquisition".
        tracking = self.tracking.to(torch.float32)
        reward = reward + cfg.aim_error_scale * error * tracking
        misused_trigger = spawn & (
            (error > math.radians(cfg.misaligned_fire_threshold_deg)) | (tracking < 0.5)
        )
        reward = reward + cfg.fire_when_misaligned_penalty * misused_trigger.float()

        # 5. projectiles: integrate (position, drag, gravity), then resolve hits / misses
        was = self.proj_alive.clone()
        self.proj_pos = self.proj_pos + self.proj_vel * self.dt
        if cfg.drag_coefficient > 0.0:
            self.proj_vel = self.proj_vel * math.exp(-cfg.drag_coefficient * self.dt)
        self.proj_vel = self.proj_vel.clone()
        self.proj_vel[..., 2] = self.proj_vel[..., 2] - self.gravity * self.dt
        self.proj_age = self.proj_age + self.dt
        plate = self._hit_plate_index()
        hit = (plate >= 0) & was
        missed = (~hit) & was & ((self.proj_age > cfg.projectile_ttl_s) | (self.proj_pos[..., 2] < 0.0))
        self.proj_alive = was & (~hit) & (~missed)
        self.hits = self.hits + hit.float().sum(dim=1)
        self.misses = self.misses + missed.float().sum(dim=1)
        self.total_hits += float(hit.float().sum())
        self.total_misses += float(missed.float().sum())
        reward = reward + cfg.hit_reward * hit.float().sum(dim=1) + cfg.miss_penalty * missed.float().sum(dim=1)

        # 6. episode bookkeeping + next observation
        self.truncated = self.episode_step >= self.max_episode_steps
        if self.hits_to_kill > 0:
            self.terminated = self.hits >= self.hits_to_kill
        reward = reward * self.reward_scale        # see reward_scale in __init__
        self.ep_reward = self.ep_reward + reward
        self.last_action = a
        self._hist.append(fresh)
        self._hist_stamp.append(self.t.clone())
        if len(self._hist) > self.max_latency_steps + 1:
            self._hist.pop(0)
            self._hist_stamp.pop(0)
        depth = len(self._hist)
        if depth > 1:
            frames = torch.stack(self._hist[-depth:], dim=0)          # (D, N, K, 7), last = newest
            # per-env latency: index from the newest frame (0 = current)
            lat = self.dr_latency_steps.clamp_max(depth - 1)
            pick = (depth - 1) - lat
            ar = torch.arange(n, device=dev)
            self.meas_delayed = frames[pick, ar].clone()
            self.meas_age = (self.t - torch.stack(self._hist_stamp[-depth:], dim=0)[pick, ar]
                             ).clamp_min(0.0)
        else:
            self.meas_delayed = fresh.clone()
            self.meas_age = torch.zeros_like(self.meas_age)
        self._refresh_obs()
        self._info = {
            "hits": self.hits,
            "shots": self.shots,
            "misses": self.misses,
            "aim_error_rad": error,
            "episode_time_s": self.t,
            "episode_reward": self.ep_reward,
            "killed": self.terminated,
            "hit_rate": self.hits / self.shots.clamp_min(1.0),
            # batch-level hit rate (what the training log should print: per-env ratios are
            # useless for PPO logging -- a few envs that never align drag the mean to ~0.14).
            "hit_rate_batch": self.hits.sum() / self.shots.sum().clamp_min(1.0),
            "tracking_frac": self.tracking.to(torch.float32).mean(),
            "blind_triggers": (spawn & (tracking < 0.5)).float().sum(),
        }
        return VecStep(self.obs.clone(), reward, self.terminated, self.truncated, self._info)


if __name__ == "__main__":      # throughput + solvability smoke (no Isaac, torch only)
    import time

    dev = "cuda" if torch.cuda.is_available() else "cpu"
    n = 4096 if dev == "cuda" else 128
    core = VecAutoAimCore(n, device=dev, seed=1234)
    print(
        f"[smoke] device={dev} envs={n} obs_dim={core.obs_dim} "
        f"episode_steps={core.max_episode_steps} latency_steps={core.latency_steps}"
    )
    idle = torch.zeros(n, core.action_dim, device=core.device)
    idle[:, 2] = -1.0
    out = core.step(idle)
    print(f"[smoke] obs={tuple(out.obs.shape)} reward={float(out.reward.mean()):+.5f}")
    steps = 300
    t0 = time.perf_counter()
    for _ in range(steps):
        out = core.step(idle)
    el = time.perf_counter() - t0
    print(
        f"[smoke] idle throughput {steps * n / el:,.0f} env-steps/s "
        f"({steps / el:,.0f} control steps/s, {el / steps * 1000:.2f} ms/step)"
    )
    ar = torch.arange(n, device=core.device)
    core.reset()
    for i in range(600):
        aim = core.intercept_point()[0] - core._muzzle()
        yaw_d = torch.atan2(aim[:, 1], aim[:, 0])
        pitch_d = torch.atan2(aim[:, 2], aim[:, :2].norm(dim=-1))
        dy = torch.remainder(yaw_d - core.yaw + math.pi, 2.0 * math.pi) - math.pi
        dp = pitch_d - core.pitch
        aligned = (dy.abs() < 0.02) & (dp.abs() < 0.02) & (ar % 5 == 0)
        cmd = torch.stack(
            (dy * 2.0, dp * 2.0, torch.where(aligned, 1.0, -1.0).to(core.device)), dim=-1
        )
        out = core.step(cmd)
    info = out.info
    print(
        f"[smoke] lead-chasing oracle: hits/env={float(info['hits'].mean()):.2f} "
        f"shots/env={float(info['shots'].mean()):.2f} "
        f"hit_rate={float(core.hits.sum() / core.shots.sum().clamp_min(1.0)):.3f} "
        f"(mean-of-ratios {float(info['hit_rate'].mean()):.3f}) "
        f"aim_error={float(info['aim_error_rad'].mean()):.4f} rad"
    )
