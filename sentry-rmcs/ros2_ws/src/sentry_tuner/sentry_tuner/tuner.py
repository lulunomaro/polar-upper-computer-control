#!/usr/bin/env python3
# =============================================================================
#  sentry-tune —— 哨兵 PID 辨识与自动调参
#
#  用法（在 NUC 的容器里，或者从开发机 ssh 过去）：
#
#    # 看一眼有哪些环在报数据
#    ros2 topic echo /sentry/test/loop_response --once
#
#    # 阶跃响应：给底盘 0 号轮速度环一个 50 rad/s 的阶跃，记录 2 秒
#    sentry-tune step --loop chassis_wheel0 --amp 50 --duration 2.0 --out /tmp/step.csv
#
#    # 看指标（也可以对已有 CSV 重复算）
#    sentry-tune metrics /tmp/step.csv
#
#    # 方波 / 扫频
#    sentry-tune square --loop gimbal_yaw_angle --amp 0.3 --freq 0.5 --duration 6
#    sentry-tune chirp  --loop gimbal_yaw_vel  --amp 20 --f0 0.5 --f1 30 --duration 15
#
#    # 自动调参：在给定范围内搜索，最小化代价函数
#    sentry-tune autotune --loop chassis_wheel0 --node /chassis_controller \
#        --prefix wheel_vel --kp 100,200,300 --ki 0,0.01,0.05 --kd 0,0.1 \
#        --iters 12 --amp 50
#
#  安全性：
#    - 任何异常/中断都会在 finally 里把注入信号关掉（enable=false）
#    - 控制器侧还有 1 秒看门狗，tuner 失联会自动停注入
#    - 每次试验前先确认该环有数据在报，没数据直接退出
# =============================================================================
import argparse
import csv
import math
import statistics
import sys
import time
from dataclasses import dataclass, field

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter

from sentry_msgs.msg import LoopResponse, LoopSignal


# =============================================================================
#  数据记录
# =============================================================================
@dataclass
class Sample:
    t: float          # 相对时间 (s)
    setpoint: float
    feedback: float
    output: float
    error: float


class TunerNode(Node):
    def __init__(self, name='sentry_tuner'):
        super().__init__(name)
        self._samples: list[Sample] = []
        self._param_clients: dict = {}
        self._recording = False
        self._t0 = 0.0
        self._last: LoopResponse | None = None

        self._pub = self.create_publisher(LoopSignal, '/sentry/test/loop_signal', 10)
        self._sub = self.create_subscription(
            LoopResponse, '/sentry/test/loop_response', self._on_response, 1000)

    # ---- 回调 ----
    def _on_response(self, msg: LoopResponse):
        self._last = msg
        if not self._recording:
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._samples.append(Sample(
            t=t - self._t0,
            setpoint=msg.setpoint,
            feedback=msg.feedback,
            output=msg.output,
            error=msg.error,
        ))

    # ---- 注入 ----
    def inject(self, loop: str, value: float, enable: bool = True):
        m = LoopSignal()
        m.header.stamp = self.get_clock().now().to_msg()
        m.loop = loop
        m.signal = float(value)
        m.enable = enable
        self._pub.publish(m)

    def stop_injection(self):
        m = LoopSignal()
        m.header.stamp = self.get_clock().now().to_msg()
        m.loop = ''
        m.signal = 0.0
        m.enable = False
        for _ in range(5):      # 多播几次，确保收到
            self._pub.publish(m)
            self._spin(0.02)

    # ---- 等待某个环出现数据 ----
    def wait_for_loop(self, loop: str, timeout: float = 5.0) -> bool:
        t0 = time.time()
        while time.time() - t0 < timeout:
            self._spin(0.05)
            if self._last is not None and self._last.loop == loop:
                return True
        return False

    def _spin(self, duration: float):
        end = time.time() + duration
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    # ---- 跑一次测试 ----
    def run(self, loop: str, signal_fn, duration: float, settle: float = 0.3) -> list[Sample]:
        """signal_fn(t) -> 目标值。返回记录的样本。"""
        self._samples = []
        self._recording = False

        # 先静置一小会儿，记录初始状态
        self.inject(loop, signal_fn(0.0), enable=True)
        self._spin(settle)

        self._t0 = self.get_clock().now().nanoseconds * 1e-9
        self._recording = True
        t_start = time.time()
        try:
            while True:
                t = time.time() - t_start
                if t >= duration:
                    break
                self.inject(loop, signal_fn(t), enable=True)
                self._spin(0.004)
        finally:
            self._recording = False
            self.stop_injection()
        return self._samples


# =============================================================================
#  指标
# =============================================================================
@dataclass
class Metrics:
    rms_error: float = float('nan')
    max_overshoot_pct: float = float('nan')
    rise_time: float = float('nan')        # 10% -> 90%
    settling_time: float = float('nan')    # 进入 ±2% 且不再出去
    steady_error: float = float('nan')
    oscillation: float = float('nan')      # 稳态段的标准差
    samples: int = 0

    def __str__(self):
        return (f"n={self.samples}  "
                f"RMSE={self.rms_error:.3f}  "
                f"超调={self.max_overshoot_pct:.1f}%  "
                f"上升={self.rise_time * 1000:.0f}ms  "
                f"稳定={self.settling_time * 1000:.0f}ms  "
                f"静差={self.steady_error:.3f}  "
                f"振荡={self.oscillation:.3f}")


def compute_metrics(samples: list[Sample], step_at: float = 0.0) -> Metrics:
    """对一次阶跃响应算指标。step_at 是阶跃发生的相对时刻。"""
    m = Metrics()
    if len(samples) < 10:
        return m
    m.samples = len(samples)

    # 阶跃后的数据
    post = [s for s in samples if s.t >= step_at]
    if len(post) < 5:
        return m

    target = post[-1].setpoint
    start_fb = post[0].feedback
    delta = target - start_fb
    if abs(delta) < 1e-9:
        # 目标没变，只算噪声
        m.steady_error = 0.0
        m.oscillation = statistics.pstdev([s.feedback for s in post[-max(3, len(post) // 4):]])
        return m

    m.rms_error = math.sqrt(sum(s.error ** 2 for s in post) / len(post))
    m.steady_error = target - post[-1].feedback

    # 超调
    if delta > 0:
        peak = max(s.feedback for s in post)
    else:
        peak = min(s.feedback for s in post)
    m.max_overshoot_pct = max(0.0, (peak - target) / abs(delta) * 100.0)

    # 上升时间 10% -> 90%
    lo = start_fb + 0.1 * delta
    hi = start_fb + 0.9 * delta
    t_lo = t_hi = None
    for s in post:
        if t_lo is None and ((delta > 0 and s.feedback >= lo) or (delta < 0 and s.feedback <= lo)):
            t_lo = s.t
        if t_hi is None and ((delta > 0 and s.feedback >= hi) or (delta < 0 and s.feedback <= hi)):
            t_hi = s.t
            break
    if t_lo is not None and t_hi is not None:
        m.rise_time = t_hi - t_lo

    # 稳定时间：最后 20% 区间内、永远在 ±2% 内
    tol = 0.02 * abs(delta)
    tail_start = post[int(len(post) * 0.8)].t
    inside_since = None
    for s in post:
        if abs(s.feedback - target) <= tol:
            if inside_since is None:
                inside_since = s.t
        else:
            inside_since = None
    if inside_since is not None:
        m.settling_time = inside_since - post[0].t

    # 振荡：尾段标准差
    tail = [s.feedback for s in post if s.t >= tail_start]
    if len(tail) > 2:
        m.oscillation = statistics.pstdev(tail)
    return m


def load_csv(path: str) -> list[Sample]:
    out: list[Sample] = []
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            out.append(Sample(
                t=float(row['t']), setpoint=float(row['setpoint']),
                feedback=float(row['feedback']), output=float(row['output']),
                error=float(row['error'])))
    return out


def save_csv(path: str, samples: list[Sample], meta: dict | None = None):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        if meta:
            for k, v in meta.items():
                w.writerow([f'# {k}', v])
        w.writerow(['t', 'setpoint', 'feedback', 'output', 'error'])
        for s in samples:
            w.writerow([f'{s.t:.6f}', f'{s.setpoint:.6f}', f'{s.feedback:.6f}',
                        f'{s.output:.2f}', f'{s.error:.6f}'])


# =============================================================================
#  信号发生器
# =============================================================================
def make_step(amp: float, t_step: float = 0.3):
    def fn(t):
        return amp if t >= t_step else 0.0
    return fn


def make_square(amp: float, freq: float):
    period = 1.0 / freq
    def fn(t):
        return amp if (t % period) < period / 2 else -amp
    return fn


def make_chirp(amp: float, f0: float, f1: float, duration: float):
    """线性扫频。相位 = 2π(f0·t + (f1-f0)/(2T)·t²)"""
    def fn(t):
        if t >= duration:
            return 0.0
        phase = 2 * math.pi * (f0 * t + (f1 - f0) / (2 * duration) * t * t)
        return amp * math.sin(phase)
    return fn


# =============================================================================
#  自动调参
# =============================================================================
@dataclass
class Trial:
    kp: float
    ki: float
    kd: float
    cost: float
    metrics: Metrics


def cost_of(m: Metrics, w_overshoot=1.0, w_rise=1.0, w_steady=2.0, w_osc=3.0,
            target_overshoot=15.0) -> float:
    """代价函数：越小越好。"""
    if math.isnan(m.rms_error):
        return float('inf')
    c = 0.0
    c += w_rise * (m.rise_time if not math.isnan(m.rise_time) else 1.0)
    c += w_steady * abs(m.steady_error)
    c += w_osc * (m.oscillation if not math.isnan(m.oscillation) else 0.0)
    # 超调超过目标才罚
    overshoot = m.max_overshoot_pct if not math.isnan(m.max_overshoot_pct) else 0.0
    c += w_overshoot * max(0.0, overshoot - target_overshoot) / 100.0
    return c


def _wait_for_service(node: Node, cli, timeout: float) -> bool:
    """边 spin 边等服务出现。"""
    end = time.time() + timeout
    while time.time() < end:
        if cli.service_is_ready():
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return cli.service_is_ready()


def set_gains(node: Node, target_node: str, prefix: str, kp, ki, kd) -> bool:
    """给**另一个**节点设置参数。rclpy 没有现成的跨节点 API，直接调它的服务。

    注意：用 /<node>/set_parameters（非原子版）。
    Jazzy 里 set_parameters_atomically 在图上同时注册了
    SetParameters 和 SetParametersAtomically 两种类型，rclpy 的
    service_is_ready() 会因类型不匹配而永远返回 false，调不通。
    非原子版对我们够用：三个增益由控制器侧一起应用。
    """
    from rcl_interfaces.srv import SetParameters

    if not target_node.startswith('/'):
        target_node = '/' + target_node
    svc_name = f'{target_node}/set_parameters'

    cli = node._param_clients.get(svc_name)
    if cli is None:
        cli = node.create_client(SetParameters, svc_name)
        node._param_clients[svc_name] = cli

    # 注意：不要用 rclpy 自带的 Client.wait_for_service()，
    # 它内部是 time.sleep，不 spin executor，图事件收不到，
    # 服务就永远不会变成 ready。必须自己 spin。
    if not _wait_for_service(node, cli, timeout=3.0):
        print(f'  ! 找不到服务 {svc_name}（节点名写对了吗？）')
        return False

    req = SetParameters.Request()
    req.parameters = [
        Parameter(f'{prefix}_kp', value=float(kp)).to_parameter_msg(),
        Parameter(f'{prefix}_ki', value=float(ki)).to_parameter_msg(),
        Parameter(f'{prefix}_kd', value=float(kd)).to_parameter_msg(),
    ]

    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
    if not fut.done() or fut.result() is None:
        print('  ! 设置参数超时')
        return False
    res = fut.result().results
    ok = all(r.successful for r in res)
    if not ok:
        for r in res:
            if not r.successful:
                print(f'  ! 参数被拒绝: {r.reason}')
    return ok


# =============================================================================
#  CLI
# =============================================================================
def parse_list(s: str) -> list[float]:
    return [float(x) for x in s.split(',') if x.strip()]


def cmd_step(node: Node, args):
    if not node.wait_for_loop(args.loop, args.wait):
        print(f'错误：等不到 {args.loop} 的数据。检查控制器是否在跑、环名是否正确。')
        print('提示： ros2 topic echo /sentry/test/loop_response --once')
        return 1
    print(f'==> 阶跃  loop={args.loop} amp={args.amp} duration={args.duration}s')
    samples = node.run(args.loop, make_step(args.amp, args.step_at), args.duration)
    if args.out:
        save_csv(args.out, samples, {'loop': args.loop, 'type': 'step', 'amp': args.amp})
        print(f'    已保存 {len(samples)} 点到 {args.out}')
    print('    指标:', compute_metrics(samples, args.step_at))
    return 0


def cmd_square(node: Node, args):
    if not node.wait_for_loop(args.loop, args.wait):
        print(f'错误：等不到 {args.loop} 的数据。')
        return 1
    print(f'==> 方波  loop={args.loop} amp={args.amp} freq={args.freq}Hz')
    samples = node.run(args.loop, make_square(args.amp, args.freq), args.duration)
    if args.out:
        save_csv(args.out, samples, {'loop': args.loop, 'type': 'square',
                                     'amp': args.amp, 'freq': args.freq})
        print(f'    已保存 {len(samples)} 点到 {args.out}')
    print('    指标:', compute_metrics(samples))
    return 0


def cmd_chirp(node: Node, args):
    if not node.wait_for_loop(args.loop, args.wait):
        print(f'错误：等不到 {args.loop} 的数据。')
        return 1
    print(f'==> 扫频  loop={args.loop} amp={args.amp} {args.f0}->{args.f1}Hz')
    samples = node.run(args.loop,
                       make_chirp(args.amp, args.f0, args.f1, args.duration),
                       args.duration)
    if args.out:
        save_csv(args.out, samples, {'loop': args.loop, 'type': 'chirp',
                                     'amp': args.amp, 'f0': args.f0, 'f1': args.f1})
        print(f'    已保存 {len(samples)} 点到 {args.out}')
    print(f'    记录 {len(samples)} 点（用脚本做 FFT 可得频率特性）')
    return 0


def cmd_metrics(node: Node, args):
    del node   # 只需要读本地 CSV，不需要 ROS
    samples = load_csv(args.csv)
    print(f'{args.csv}: {len(samples)} 点')
    print(compute_metrics(samples, args.step_at))
    return 0


def cmd_autotune(node: Node, args):
    if not node.wait_for_loop(args.loop, args.wait):
        print(f'错误：等不到 {args.loop} 的数据。')
        return 1

    kp_list = parse_list(args.kp)
    ki_list = parse_list(args.ki)
    kd_list = parse_list(args.kd)
    total = len(kp_list) * len(ki_list) * len(kd_list)
    print(f'==> 自动调参  loop={args.loop}  node={args.node}  prefix={args.prefix}')
    print(f'    候选组合 {total} 组，最多跑 {args.iters} 次（每次 {args.duration}s）')

    trials: list[Trial] = []
    best: Trial | None = None
    count = 0

    import itertools
    combos = list(itertools.product(kp_list, ki_list, kd_list))

    # 轮转排序：让有限的试验次数尽量铺开在 kp 上，
    # 而不是只把最小 kp 的所有 ki/kd 组合试一遍。
    # 顺序：kp最小×ki最小×kd最小 -> kp次小×同组合 -> ... -> 第二轮换 kd
    by_kp: dict[float, list] = {}
    for c in combos:
        by_kp.setdefault(c[0], []).append(c)
    for k in by_kp:
        by_kp[k].sort(key=lambda c: (c[1], c[2]))
    ordered = []
    while any(by_kp.values()):
        for k in sorted(by_kp):
            if by_kp[k]:
                ordered.append(by_kp[k].pop(0))
    combos = ordered

    try:
        for kp, ki, kd in combos:
            if count >= args.iters:
                break
            count += 1
            print(f'\n[{count}/{min(args.iters, total)}] kp={kp} ki={ki} kd={kd}')
            if not set_gains(node, args.node, args.prefix, kp, ki, kd):
                continue
            node._spin(0.2)   # 让新参数生效

            samples = node.run(args.loop, make_step(args.amp, 0.2), args.duration,
                               settle=0.2)
            m = compute_metrics(samples, 0.2)
            c = cost_of(m, target_overshoot=args.target_overshoot)
            trials.append(Trial(kp, ki, kd, c, m))
            print(f'    代价={c:.4f}  {m}')

            if best is None or c < best.cost:
                best = Trial(kp, ki, kd, c, m)
                print(f'    ★ 目前最优')
    except KeyboardInterrupt:
        print('\n中断。')
    finally:
        node.stop_injection()

    if not trials:
        print('没有跑出有效结果。')
        return 1

    print('\n================ 结果 ================')
    for t in sorted(trials, key=lambda x: x.cost)[:5]:
        print(f'  kp={t.kp:<8} ki={t.ki:<8} kd={t.kd:<8} 代价={t.cost:.4f}  {t.metrics}')

    assert best is not None
    print(f'\n最优： kp={best.kp} ki={best.ki} kd={best.kd}')

    if args.apply:
        print('正在写回最优参数...')
        set_gains(node, args.node, args.prefix, best.kp, best.ki, best.kd)
        node._spin(0.2)
        print('已生效。注意：只在内存里，重启节点会回到 yaml 的值。')
        print(f'想持久化，把下面的值写进 sentry.yaml 的 {args.prefix}_* ：')
        print(f'  {args.prefix}_kp: {best.kp}')
        print(f'  {args.prefix}_ki: {best.ki}')
        print(f'  {args.prefix}_kd: {best.kd}')
    else:
        print('（加 --apply 才会写回）')
    return 0


def main():
    ap = argparse.ArgumentParser(prog='sentry-tune',
                                 description='哨兵 PID 辨识与自动调参')
    sub = ap.add_subparsers(dest='cmd', required=True)

    def add_common(p):
        p.add_argument('--loop', required=True, help='环名，如 chassis_wheel0')
        p.add_argument('--duration', type=float, default=2.0, help='记录时长 (s)')
        p.add_argument('--out', help='保存 CSV 的路径')
        p.add_argument('--wait', type=float, default=5.0, help='等数据超时 (s)')

    p = sub.add_parser('step', help='阶跃响应')
    add_common(p)
    p.add_argument('--amp', type=float, required=True, help='阶跃幅值')
    p.add_argument('--step-at', type=float, default=0.3, help='阶跃发生时刻 (s)')
    p.set_defaults(func=cmd_step)

    p = sub.add_parser('square', help='方波响应')
    add_common(p)
    p.add_argument('--amp', type=float, required=True)
    p.add_argument('--freq', type=float, default=0.5, help='频率 (Hz)')
    p.set_defaults(func=cmd_square)

    p = sub.add_parser('chirp', help='扫频')
    add_common(p)
    p.add_argument('--amp', type=float, required=True)
    p.add_argument('--f0', type=float, default=0.5)
    p.add_argument('--f1', type=float, default=30.0)
    p.set_defaults(func=cmd_chirp)

    p = sub.add_parser('metrics', help='对已有 CSV 重算指标')
    p.add_argument('csv')
    p.add_argument('--step-at', type=float, default=0.3)
    p.set_defaults(func=cmd_metrics)

    p = sub.add_parser('autotune', help='自动搜索最优增益')
    p.add_argument('--loop', required=True)
    p.add_argument('--node', required=True, help='目标节点名，如 /chassis_controller')
    p.add_argument('--prefix', required=True, help='参数前缀，如 wheel_vel')
    p.add_argument('--kp', required=True, help='逗号分隔的候选，如 100,200,300')
    p.add_argument('--ki', required=True)
    p.add_argument('--kd', required=True)
    p.add_argument('--iters', type=int, default=12, help='最多试验次数')
    p.add_argument('--amp', type=float, required=True)
    p.add_argument('--duration', type=float, default=1.5)
    p.add_argument('--target-overshoot', type=float, default=15.0, help='允许超调 %')
    p.add_argument('--wait', type=float, default=5.0)
    p.add_argument('--apply', action='store_true', help='把最优值写回')
    p.set_defaults(func=cmd_autotune)

    args = ap.parse_args()

    rclpy.init()
    node = TunerNode()
    try:
        rc = args.func(node, args)
    finally:
        try:
            node.stop_injection()
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(rc)


if __name__ == '__main__':
    main()