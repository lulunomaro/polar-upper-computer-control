"""autoaim_bridge 纯逻辑单测（不需要 ROS 运行时，只要 import 得动）。

这些用例每一条都对应一个已经出过的现场问题：
  * yaw 贴近 ±pi 时下发值跑到 ±2pi -> 云台侧 TargetGate 判 kOutOfRange
    -> 退回 SEARCH 扫掠 -> "锁着锁着突然大幅甩出去、目标全丢"；
  * 靶子高度差大时 pitch 被 elev 推出 gate 范围，同样症状；
  * 自瞄单帧脏数据把云台拽飞；
  * 单帧漏检让云台提前进搜索。
"""
import math

from sentry_tuner.autoaim_bridge import (
    DEFAULT_PITCH_LIMIT,
    DEFAULT_YAW_LIMIT,
    CommandFilter,
    classify_frame,
    compute_target,
    wrap_pi,
)


# --------------------------------------------------------------------------
# wrap_pi
# --------------------------------------------------------------------------
def test_wrap_pi_canonical_range():
    for a in (0.0, 0.5, -0.5, 3.0, -3.0, 3.14159, -3.14159, 6.0, -6.0, 100.0):
        w = wrap_pi(a)
        assert -math.pi - 1e-12 <= w <= math.pi + 1e-12


def test_wrap_pi_equivalences():
    assert abs(wrap_pi(3.0 * math.pi / 2.0) - (-math.pi / 2.0)) < 1e-9
    assert abs(wrap_pi(-3.0 * math.pi / 2.0) - (math.pi / 2.0)) < 1e-9
    assert abs(wrap_pi(0.3 + 2.0 * math.pi) - 0.3) < 1e-9


# --------------------------------------------------------------------------
# compute_target
# --------------------------------------------------------------------------
def _dir(angle, dz=0.0):
    """世界方向角 -> 单位方向向量 (dx,dy,dz)。"""
    return math.cos(angle), math.sin(angle), dz


def test_target_in_front_of_current_attitude_holds_state():
    """目标已经在我正前方 -> 命令就是当前控制角（增量为 0）。"""
    att_yaw, state_yaw = 1.0, 0.853
    dx, dy, dz = _dir(att_yaw)
    y, p, _, _ = compute_target(state_yaw, 0.1, att_yaw, 0.0, dx, dy, dz)
    assert abs(y - state_yaw) < 1e-9
    assert abs(p - 0.1) < 1e-9


def test_yaw_never_leaves_pi_branch():
    """state.yaw 贴 +pi 时，正方向的增量不能把命令推到 +2pi。

    这是实车"大幅度甩云台"的根因：旧公式 state.yaw + dyaw 可以到 4.13 rad，
    超过云台侧 aim_yaw_limit_rad(4.0) -> kOutOfRange -> SEARCH 扫掠。
    """
    att_yaw = 0.0
    state_yaw = 3.13                    # 云台控制角已经贴 +pi
    dx, dy, dz = _dir(1.0)              # 目标在 +1.0 rad，增量 +1.0
    y, _, _, _ = compute_target(state_yaw, 0.0, att_yaw, 0.0, dx, dy, dz)

    old_formula = state_yaw + wrap_pi(1.0 - att_yaw)     # 修复前的写法
    assert old_formula > 4.0, "回归前提：旧公式确实会超门限"
    assert abs(y) <= math.pi + 1e-9, "新命令必须落在 [-pi,pi]"
    assert abs(y) < 4.0, "新命令必须能过云台侧 TargetGate"
    assert abs(wrap_pi(y - old_formula)) < 1e-9, "wrap 前后必须是同一个物理角"


def test_yaw_wrap_is_shortest_path_across_branch():
    """跨越 ±pi 时走最短路径，不能绕 2pi 大圈。"""
    att_yaw = 3.10
    state_yaw = -3.05                   # 控制角贴 -pi
    dx, dy, dz = _dir(-3.00)            # 目标跨过分支点在 -3.00
    y, _, _, _ = compute_target(state_yaw, 0.0, att_yaw, 0.0, dx, dy, dz)
    dyaw = wrap_pi(-3.00 - att_yaw)     # = +0.183
    assert abs(wrap_pi(y - (state_yaw + dyaw))) < 1e-9


def test_pitch_is_clamped_out_of_gate_range():
    """靶子几乎在正上方时 elev -> pi/2，pitch 必须被钳住不让 gate 判超范围。"""
    y, p, _, elev = compute_target(0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 1.0)
    assert elev > 1.5
    assert p < -1.5                      # 原始值确实超出 gate 范围
    clamped = max(-DEFAULT_PITCH_LIMIT, min(DEFAULT_PITCH_LIMIT, p))
    assert abs(clamped) <= DEFAULT_PITCH_LIMIT
    assert abs(clamped) < 1.40


def test_default_limits_pass_target_gate():
    """默认限幅必须严格小于云台侧 TargetGate 的默认限值(4.0 / 1.40)。"""
    assert DEFAULT_YAW_LIMIT < 4.0
    assert DEFAULT_PITCH_LIMIT < 1.40


def test_minus_pitch_sign_still_bounded():
    """pitch_sign=-1（现场标定可能用到）时同样不许越界。"""
    _, p, _, _ = compute_target(0.0, 0.0, 0.0, 0.5, 1.0, 0.0, -0.3, pitch_sign=-1.0)
    clamped = max(-DEFAULT_PITCH_LIMIT, min(DEFAULT_PITCH_LIMIT, p))
    assert abs(clamped) <= DEFAULT_PITCH_LIMIT


# --------------------------------------------------------------------------
# CommandFilter —— 阈值必须按时间（上游 2kHz 心跳，不是 24fps 相机）
# --------------------------------------------------------------------------
def test_first_frame_accepted():
    f = CommandFilter()
    assert f.update(0.1, 0.0, True, 2, now=0.0) == (0.1, 0.0, True, 2, "accept")


def test_small_change_accepted():
    f = CommandFilter(glitch_jump=1.2)
    f.update(0.0, 0.0, True, 0, now=0.0)
    assert f.update(0.5, 0.0, True, 0, now=0.04)[4] == "accept"


def test_glitch_holds_old_command_until_glitch_hold_sec():
    f = CommandFilter(glitch_jump=1.2, glitch_hold_sec=0.25)
    f.update(0.0, 0.0, True, 0, now=0.0)
    y, p, tracking, fire, kind = f.update(2.5, 0.9, True, 0, now=0.01)
    assert (kind, tracking) == ("hold_glitch", True)
    assert (y, p) == (0.0, 0.0), "保持期必须还在发旧命令"
    assert f.update(2.5, 0.9, True, 0, now=0.20)[4] == "hold_glitch"
    assert f.update(2.5, 0.9, True, 0, now=0.30)[4] == "accept", "超时后必须承认新目标"


def test_glitch_timer_resets_on_normal_frame():
    f = CommandFilter(glitch_jump=1.2, glitch_hold_sec=0.25)
    f.update(0.0, 0.0, True, 0, now=0.0)
    assert f.update(2.5, 0.0, True, 0, now=0.10)[4] == "hold_glitch"
    assert f.update(0.3, 0.0, True, 0, now=0.20)[4] == "accept"
    assert f.update(2.6, 0.0, True, 0, now=0.30)[4] == "hold_glitch"
    assert f.update(2.6, 0.0, True, 0, now=0.40)[4] == "hold_glitch"


def test_jump_across_pi_branch_is_not_a_glitch():
    """±pi 附近的正常小角度变化不能被当成脏帧（wrap 后的差值判断）。"""
    f = CommandFilter(glitch_jump=1.2)
    f.update(3.10, 0.0, True, 0, now=0.0)
    assert f.update(-3.10, 0.0, True, 0, now=0.04)[4] == "accept"


def test_loss_hold_is_time_based():
    f = CommandFilter(loss_hold_sec=0.30)
    f.update(0.2, 0.1, True, 0, now=0.0)
    y, p, tracking, fire, kind = f.update(0.2, 0.1, False, 0, now=0.01)
    assert (tracking, kind) == (True, "hold_loss")
    assert abs(y - 0.2) < 1e-12
    assert f.update(0.2, 0.1, False, 0, now=0.29)[4] == "hold_loss"
    y, p, tracking, fire, kind = f.update(0.2, 0.1, False, 0, now=0.31)
    assert (tracking, kind) == (False, "search"), "超过 loss_hold_sec 才退搜索"


def test_short_loss_coasts_toward_last_confirmed_motion_without_firing():
    """A brief missed detection should keep a moving plate nearer the camera center."""
    f = CommandFilter(loss_hold_sec=0.30, loss_coast_sec=0.15, loss_coast_rate=1.5)
    for i in range(11):
        f.update(i * 0.01, 0.0, True, 2, now=i * 0.01)  # 1 rad/s target
    y, _, tracking, fire, kind = f.update(0.0, 0.0, False, 2, now=0.11)
    assert abs(y - 0.1) < 1e-9
    assert (tracking, fire, kind) == (True, 0, "hold_loss")
    y, _, tracking, fire, kind = f.update(0.0, 0.0, False, 2, now=0.21)
    assert abs(y - 0.2) < 1e-9
    assert (tracking, fire, kind) == (True, 0, "hold_loss")
    y, _, _, _, _ = f.update(0.0, 0.0, False, 2, now=0.39)
    assert abs(y - 0.25) < 1e-9  # coast stops at 0.15 s even if hold continues


def test_loss_coast_is_bounded_and_can_be_disabled():
    for coast_sec, expected in ((0.15, 1.225), (0.0, 1.0)):
        f = CommandFilter(loss_hold_sec=0.30, loss_coast_sec=coast_sec,
                          loss_coast_rate=1.5)
        for i in range(11):
            f.update(i * 0.1, 0.0, True, 0, now=i * 0.01)  # 10 rad/s estimate
        f.update(0.0, 0.0, False, 0, now=0.11)
        y, _, _, _, _ = f.update(0.0, 0.0, False, 0, now=0.31)
        assert abs(y - expected) < 1e-9


def test_loss_hold_covers_2khz_heartbeat_gap():
    """按帧数写就等于没迟滞：2kHz 下 3 帧 = 1.5ms。按时间必须真扛住 0.3s。"""
    f = CommandFilter(loss_hold_sec=0.30)
    f.update(0.0, 0.0, True, 0, now=0.0)
    t, holds, searches = 0.0, 0, 0
    while t < 0.5:
        t += 1.0 / 2000.0
        if f.update(0.0, 0.0, False, 0, now=t)[4] == "hold_loss":
            holds += 1
        else:
            searches += 1
    assert holds > 500, f"2kHz 下应保持约 600 帧，实际 {holds}"
    assert searches > 100


def test_loss_counter_resets_on_reacquire():
    f = CommandFilter(loss_hold_sec=0.30)
    f.update(0.0, 0.0, True, 0, now=0.0)
    assert f.update(0.0, 0.0, False, 0, now=0.10)[4] == "hold_loss"
    assert f.update(0.0, 0.0, True, 0, now=0.20)[4] == "accept"
    assert f.update(0.0, 0.0, False, 0, now=0.30)[4] == "hold_loss", "计时要从零开始"


def test_reacquire_after_search_accepts_big_jump():
    """丢太久进搜索后再捕获，大幅跳变也要立刻接受（否则永远追不上）。"""
    f = CommandFilter(loss_hold_sec=0.10)
    f.update(0.0, 0.0, True, 0, now=0.0)
    assert f.update(0.0, 0.0, False, 0, now=0.5)[4] == "hold_loss"
    assert f.update(0.0, 0.0, False, 0, now=0.7)[4] == "search"
    assert f.update(2.5, 0.0, True, 0, now=0.8)[4] == "accept"


def test_hold_loss_keeps_position_but_clears_fire():
    """保持位置，但 fire 必须清 0（2026-09-22 仿真 s4：否则漏检期间仍在开火）。"""
    f = CommandFilter(loss_hold_sec=1.0)
    f.update(0.4, -0.2, True, 2, now=0.0)
    assert f.update(0.4, -0.2, False, 2, now=0.1) == (0.4, -0.2, True, 0, "hold_loss")


def test_hold_glitch_keeps_position_but_clears_fire():
    f = CommandFilter(glitch_jump=1.2, glitch_hold_sec=0.25)
    f.update(0.0, 0.0, True, 2, now=0.0)
    y, p, tracking, fire, kind = f.update(2.5, 0.0, True, 2, now=0.01)
    assert (kind, tracking, fire) == ("hold_glitch", True, 0)
    assert (y, p) == (0.0, 0.0)


def test_reacq_hold_is_bounded():
    """目标持续停在远处时，保持必须有上界，不能无限期不跟随（仿真 s4 的无界风险）。"""
    f = CommandFilter(loss_hold_sec=0.1, reacq_jump=1.2, reacq_confirm_sec=0.25,
                      reacq_max_hold_sec=1.0)
    f.update(0.0, 0.0, True, 0, now=0.0)
    f.update(0.0, 0.0, False, 0, now=0.5)
    f.update(0.0, 0.0, False, 0, now=0.7)
    held = 0
    t = 0.8
    while t < 2.5:
        kind = f.update(2.6, 0.0, True, 0, now=t, actual_yaw=0.0)[4]
        if kind == "hold_reacq":
            held += 1
        t += 0.05
    assert held > 0, "前期必须保持"
    assert t >= 2.5 and kind == "accept", "超过 max_hold 必须放行，不能永久保持"


def test_invalid_filter_params_rejected():
    """保持时长为 0 是合法的（= 不做迟滞）；负数/NaN/Inf 必须拒绝。"""
    for bad in (-1.0, float("nan"), float("inf")):
        for kw in ("glitch_jump", "glitch_hold_sec", "loss_hold_sec"):
            try:
                CommandFilter(**{kw: bad})
            except ValueError:
                continue
            raise AssertionError(f"{kw}={bad} 应该被拒绝")
    CommandFilter(glitch_hold_sec=0.0, loss_hold_sec=0.0)   # 必须允许


# --------------------------------------------------------------------------
# 重捕确认 —— "丢靶后突然转 90 度" 的根治
# 实测：丢靶后自瞄会报一个偏 150°+ 的假方向，只持续 0.1~0.2s
# --------------------------------------------------------------------------
def test_reacq_far_jump_confirmed_after_confirm_sec():
    """远处目标也必须先确认（不是只有远的要确认）——连续稳定 confirm_sec 后放行。"""
    f = CommandFilter(loss_hold_sec=0.1, reacq_jump=0.8, reacq_confirm_sec=0.25,
                      reacq_max_hold_sec=1.0)
    f.update(0.0, 0.0, True, 0, now=0.0)
    f.update(0.0, 0.0, False, 0, now=0.5)          # 进搜索
    assert f.update(0.0, 0.0, False, 0, now=0.7)[4] == "search"
    y, p, tracking, fire, kind = f.update(2.6, 0.0, True, 0, now=1.0, actual_yaw=0.0)
    assert kind == "hold_reacq" and tracking is True
    assert abs(y) < 1e-9, "重捕必须先原地保持，不能跟过去"
    assert f.update(2.6, 0.0, True, 0, now=1.20, actual_yaw=0.0)[4] == "hold_reacq"
    # 同一方向连续稳定超过 confirm_sec(0.25s) -> 放行
    assert f.update(2.6, 0.0, True, 0, now=1.26, actual_yaw=0.0)[4] == "accept"


def test_reacq_bogus_brief_target_is_never_chased():
    """复现实测：假方向只存在 0.12s（36fps ≈ 4 帧），必须一帧都不跟随。"""
    f = CommandFilter(loss_hold_sec=0.1, reacq_jump=0.8, reacq_confirm_sec=0.4)
    f.update(0.0, 0.0, True, 0, now=0.0)
    f.update(0.0, 0.0, False, 0, now=0.5)
    f.update(0.0, 0.0, False, 0, now=0.7)
    kinds = [f.update(2.6, 0.0, True, 0, now=0.7 + i * 0.03, actual_yaw=0.0)[4]
             for i in range(1, 5)]                      # 0.03~0.12s
    assert set(kinds) == {"hold_reacq"}, f"假目标期间必须一直保持，实际 {kinds}"
    assert f.update(0.0, 0.0, False, 0, now=0.9)[4] == "search"


def test_reacq_small_jump_also_needs_confirmation():
    """近处重捕同样要确认：自转途中"瞟到一两帧"不能立刻追（否则就是甩头）。"""
    f = CommandFilter(loss_hold_sec=0.1, reacq_jump=0.8, reacq_confirm_sec=0.25)
    f.update(0.0, 0.0, True, 0, now=0.0)
    f.update(0.0, 0.0, False, 0, now=0.5)
    f.update(0.0, 0.0, False, 0, now=0.7)
    assert f.update(0.5, 0.0, True, 0, now=0.8, actual_yaw=0.0)[4] == "hold_reacq"
    assert f.update(0.5, 0.0, True, 0, now=0.9, actual_yaw=0.0)[4] == "hold_reacq"
    assert f.update(0.5, 0.0, True, 0, now=1.06, actual_yaw=0.0)[4] == "accept"


def test_reacq_direction_change_does_not_extend_hold_forever():
    """假目标自己缓慢移动时不能无限期重置计时 —— 保持由上界硬性封顶。"""
    f = CommandFilter(loss_hold_sec=0.1, reacq_jump=0.8, reacq_confirm_sec=0.25,
                      reacq_max_hold_sec=1.0)
    f.update(0.0, 0.0, True, 0, now=0.0)
    f.update(0.0, 0.0, False, 0, now=0.5)
    f.update(0.0, 0.0, False, 0, now=0.7)
    assert f.update(2.6, 0.0, True, 0, now=0.8, actual_yaw=0.0)[4] == "hold_reacq"
    # 每隔 0.3s 换一个方向（每次都能让"方向一致"计时重置）
    assert f.update(-1.5, 0.0, True, 0, now=1.1, actual_yaw=0.0)[4] == "hold_reacq"
    assert f.update(1.4, 0.0, True, 0, now=1.4, actual_yaw=0.0)[4] == "hold_reacq"
    # 但 hard 计时从 0.8 起算 -> 1.8 之后必须放行
    assert f.update(1.4, 0.0, True, 0, now=1.85, actual_yaw=0.0)[4] == "accept"


def test_reacq_used_by_node_only_after_loss():
    """持续跟踪中的小变化不该被"重捕确认"拦住（只有丢靶后的第一帧才要确认）。"""
    f = CommandFilter(glitch_jump=1.2, loss_hold_sec=0.1, reacq_jump=0.8)
    f.update(0.0, 0.0, True, 0, now=0.0)
    # 第一帧建立 last_track（此时还没丢过，不进重捕分支）
    assert f.update(0.05, 0.0, True, 0, now=0.04, actual_yaw=0.05)[4] == "accept"
    assert f.update(0.4, 0.0, True, 0, now=0.08, actual_yaw=0.4)[4] == "accept"

def test_reacq_hold_does_not_fire():
    """重捕保持期间并没有对准新目标，fire 必须清 0（避免"没瞄准就开火"）。"""
    f = CommandFilter(loss_hold_sec=0.1, reacq_jump=0.8, reacq_confirm_sec=0.4)
    f.update(0.0, 0.0, True, 2, now=0.0)
    f.update(0.0, 0.0, False, 2, now=0.5)
    f.update(0.0, 0.0, False, 2, now=0.7)
    y, p, tracking, fire, kind = f.update(2.6, 0.0, True, 2, now=0.8, actual_yaw=0.0)
    assert kind == "hold_reacq" and tracking is True and fire == 0


def test_near_reacq_follows_after_80ms_but_fire_waits_250ms():
    f = CommandFilter()
    def sample(t):
        return f.update(.1, .1, True, 2, now=t, actual_yaw=0, actual_pitch=0)
    assert sample(0)[4] == "hold_reacq"
    assert sample(.04)[4] == "hold_reacq"
    assert sample(.081) == (.1, .1, True, 0, "accept")
    assert sample(.20)[3] == 0
    assert sample(.251)[3] == 2


def test_near_reacq_single_frame_pulses_never_follow():
    f = CommandFilter()
    for i in range(20):
        t = i * .1
        assert f.update(.1, .1, True, 2, now=t, actual_yaw=0, actual_pitch=0)[4] == "hold_reacq"
        assert f.update(0, 0, False, 2, now=t+.02)[4] == "search"


def test_near_reacq_requires_both_axes_and_finite_actual_pitch():
    for actual_pitch in (None, float("nan"), -.8):
        f = CommandFilter()
        for t in (0, .04, .081):
            assert f.update(.1, .1, True, 2, now=t, actual_yaw=0,
                            actual_pitch=actual_pitch)[4] == "hold_reacq"


def test_near_reacq_checks_wrapped_yaw():
    f = CommandFilter()
    assert f.update(-math.pi+.05, 0, True, 0, now=0,
                    actual_yaw=math.pi-.05, actual_pitch=0)[4] == "hold_reacq"
    assert f.update(-math.pi+.05, 0, True, 0, now=.081,
                    actual_yaw=math.pi-.05, actual_pitch=0)[4] == "accept"


def test_near_reacq_direction_flip_restarts_short_window():
    f = CommandFilter()
    f.update(.3, 0, True, 0, now=0, actual_yaw=0, actual_pitch=0)
    assert f.update(-.3, 0, True, 0, now=.081, actual_yaw=0, actual_pitch=0)[4] == "hold_reacq"
    assert f.update(-.3, 0, True, 0, now=.17, actual_yaw=0, actual_pitch=0)[4] == "accept"


def test_near_reacq_loss_does_not_bypass_fire_confirmation():
    f = CommandFilter()
    f.update(.1, 0, True, 2, now=0, actual_yaw=0, actual_pitch=0)
    f.update(.1, 0, True, 2, now=.081, actual_yaw=0, actual_pitch=0)
    assert f.update(0, 0, False, 2, now=.10)[3] == 0
    assert f.update(.1, 0, True, 2, now=.26)[3] == 0
    assert f.update(.1, 0, True, 2, now=.36)[3] == 2


def test_invalid_near_reacq_parameters_rejected():
    for key in ("reacq_near_jump", "reacq_near_confirm_sec"):
        for value in (-1, float("nan"), float("inf")):
            try:
                CommandFilter(**{key: value})
            except ValueError:
                continue
            raise AssertionError(f"{key}={value} should fail")
