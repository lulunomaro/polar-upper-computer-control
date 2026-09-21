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
# CommandFilter
# --------------------------------------------------------------------------
def test_first_frame_accepted():
    f = CommandFilter()
    assert f.update(0.1, 0.0, True, 2) == (0.1, 0.0, True, 2, "accept")


def test_small_change_accepted():
    f = CommandFilter(glitch_jump=1.2)
    f.update(0.0, 0.0, True, 0)
    assert f.update(0.5, 0.0, True, 0)[4] == "accept"


def test_glitch_holds_then_gives_up():
    """脏帧保持 --glitch-max-frames 帧，之后承认新目标（防止永久卡死）。"""
    f = CommandFilter(glitch_jump=1.2, glitch_max_frames=6)
    f.update(0.0, 0.0, True, 0)
    kinds = [f.update(2.5, 0.0, True, 0) for _ in range(6)]
    assert all(k[4] == "hold_glitch" for k in kinds)
    assert all(abs(k[0] - 0.0) < 1e-12 for k in kinds), "保持期必须还在发旧命令"
    assert all(k[2] is True for k in kinds), "保持期不能置 tracking=false（会退搜索）"
    assert f.update(2.5, 0.0, True, 0)[4] == "accept"


def test_glitch_counter_resets_on_normal_frame():
    f = CommandFilter(glitch_jump=1.2, glitch_max_frames=2)
    f.update(0.0, 0.0, True, 0)
    assert f.update(2.5, 0.0, True, 0)[4] == "hold_glitch"
    assert f.update(0.3, 0.0, True, 0)[4] == "accept"      # 恢复正常 -> 计数清零
    assert f.update(2.6, 0.0, True, 0)[4] == "hold_glitch"  # 重新计数
    assert f.update(2.6, 0.0, True, 0)[4] == "hold_glitch"
    assert f.update(2.6, 0.0, True, 0)[4] == "accept"


def test_jump_across_pi_branch_is_not_a_glitch():
    """±pi 附近的正常小角度变化不能被当成脏帧（wrap 后的差值判断）。"""
    f = CommandFilter(glitch_jump=1.2)
    f.update(3.10, 0.0, True, 0)
    assert f.update(-3.10, 0.0, True, 0)[4] == "accept"


def test_loss_needs_consecutive_frames():
    f = CommandFilter(loss_confirm_frames=3)
    f.update(0.2, 0.1, True, 0)
    y, p, tracking, fire, kind = f.update(0.2, 0.1, False, 0)
    assert (tracking, kind) == (True, "hold_loss")
    assert abs(y - 0.2) < 1e-12
    assert f.update(0.2, 0.1, False, 0)[4] == "hold_loss"
    y, p, tracking, fire, kind = f.update(0.2, 0.1, False, 0)
    assert (tracking, kind) == (False, "search"), "连丢满 N 帧才退搜索"


def test_loss_counter_resets_on_reacquire():
    f = CommandFilter(loss_confirm_frames=3)
    f.update(0.0, 0.0, True, 0)
    assert f.update(0.0, 0.0, False, 0)[4] == "hold_loss"
    assert f.update(0.0, 0.0, True, 0)[4] == "accept"
    assert f.update(0.0, 0.0, False, 0)[4] == "hold_loss", "计数必须重新从 0 开始"


def test_reacquire_after_search_accepts_big_jump():
    """丢目标进搜索后再捕获，即使是大幅跳变也要立刻接受（否则永远追不上）。"""
    f = CommandFilter(loss_confirm_frames=1)
    f.update(0.0, 0.0, True, 0)
    assert f.update(0.0, 0.0, False, 0)[4] == "search"
    assert f.update(2.5, 0.0, True, 0)[4] == "accept"


def test_tracking_flag_forwarded_on_hold_loss():
    f = CommandFilter(loss_confirm_frames=5)
    f.update(0.4, -0.2, True, 2)
    assert f.update(0.4, -0.2, False, 2) == (0.4, -0.2, True, 2, "hold_loss")


def test_invalid_filter_params_rejected():
    for bad in (0.0, -1.0, float("nan"), float("inf")):
        try:
            CommandFilter(glitch_jump=bad)
        except ValueError:
            continue
        raise AssertionError(f"glitch_jump={bad} 应该被拒绝")

# --------------------------------------------------------------------------
# classify_frame —— RMCS"无目标"约定 nan 方向 + control=0
# --------------------------------------------------------------------------
def test_classify_tracking_valid_direction():
    assert classify_frame(1.0, 0.0, 0.0, 1.0, 0.0) == "track"


def test_classify_no_target_is_nan_placeholder():
    """实机抓到：没锁定时 RMCS 发 [nan,nan,nan, 0,0] -> 必须翻译成 search。"""
    nan = float("nan")
    assert classify_frame(nan, nan, nan, 0.0, 0.0) == "search"


def test_classify_locked_but_nan_direction_is_dropped():
    """锁定却给脏方向：绝不能当成 (0,0,0) 去转正前方。"""
    nan = float("nan")
    assert classify_frame(nan, nan, nan, 1.0, 0.0) == "drop"
    assert classify_frame(float("inf"), 0.0, 0.0, 1.0, 0.0) == "drop"


def test_classify_direction_without_control_is_search():
    """有方向但没锁定：仍然算方向交给重捕迟滞，不是 drop。"""
    assert classify_frame(1.0, 0.0, 0.0, 0.0, 0.0) == "search"


def test_classify_degenerate_horizontal_vector():
    """水平分量为 0（靶子正上/正下方）atan2 无意义 -> drop。"""
    assert classify_frame(0.0, 0.0, 1.0, 1.0, 0.0) == "drop"
    assert classify_frame(1e-9, 0.0, 0.0, 1.0, 0.0) == "drop"


def test_classify_dirty_control_or_shoot_dropped():
    nan = float("nan")
    assert classify_frame(1.0, 0.0, 0.0, nan, 0.0) == "drop"
    assert classify_frame(1.0, 0.0, 0.0, 1.0, nan) == "drop"
    assert classify_frame(1.0, 0.0, 0.0, float("inf"), 0.0) == "drop"


def test_classify_control_threshold():
    """control 是浮点：>0.5 才算锁定。"""
    assert classify_frame(1.0, 0.0, 0.0, 0.5, 0.0) == "search"
    assert classify_frame(1.0, 0.0, 0.0, 0.51, 0.0) == "track"