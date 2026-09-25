# 训练参考 == 部署参考？（2026-09-26）

目标书 §3 要求训练与部署共用同一套实现，§8 要求弹道独立且用数值迭代。`ChainVecEnv` 的 `yaw_ref/pitch_ref`
一直是**内联的闭式解**，而 harness 与部署桥把它交给共享的 `ballistic/solver.py`——两边"应当相等"此前只是
**肉眼保证**。这一轮把它变成可执行的：

## 1. 抽函数 + 钉相等（envelope 内逐位相等）

内联式子抽成 `ballistic_reference(rho, dz, bullet_speed, gravity=9.81)`，与 solver 的 `_seed_pitch` 是同一个
低角解；`configs/ballistic.yaml` 的 `drag_coefficient_per_s.nominal = 0.0`，而 solver 的注释写明
"drag == 0 时闭式解就是精确解"、`polish` 关。测试 `tests/test_reference_parity.py` 在
9 距离 × 5 高度 × 4 弹速 = 180 个几何上比对：

* **solver 接受的几何**：两者之差 `< 1e-9 rad`（逐位相等）；
* **solver 拒绝的几何**：见下。

## 2. 差异：twin 没有 solver 的包络守卫（实测 1.7% 的训练步在包络外）

solver 有三道守卫：`min_range_m = 0.30`、`max_range_m = 20`、`max_pitch_rad = 1.20`；twin 的闭式解只有
"可达性"（`disc >= 0`）。按训练分布实测（128 环境 × 200 步）：

| 距离桶 | rho < 0.30 | \|pitch\| > 1.20 | 任一 |
|---|---|---|---|
| 训练混合（near/far 0/0.25） | **1.688 %** | 0.000 % | 1.688 % |
| 贴脸 0.45 m | **5.371 %** | 0.023 % | 5.371 % |
| 近桶 | **7.891 %** | 0.000 % | 7.891 % |
| 远桶 | 0.000 % | 0.000 % | 0.000 % |

也就是说 twin 在 <0.30 m 依旧给参考、照常开火，而真机上那条几何**没有解**。

## 3. 部署侧因此会甩云台（已修，§24 fallback）

`PnpActorBridge` 原来把被拒绝的解**照原样发出**：`valid=False` 时 solver 返回的是
`yaw = atan2(...)` 但 `pitch = 0.0`，而下游只有 `deployment/autoaim_loop.py` 把 `reason` 记进日志——
没有人在意它。于是 <0.30 m 的目标会让云台被指令到**水平**。火控侧本来是安全的
（`SafetyWrapper.filter_fire` 明确把非有限 `aim_error_deg` 判为不许开火）。

修法：解无效时**保持上一条有效参考**并关闭扳机，`reason` 仍带出去（§24 的 "hold current gimbal
position + disable fire"）。测试 `tests/test_bridge_invalid_solution.py` 钉住三件事：无效解不发
`pitch=0.0`、扳机关、随后有效几何能立刻恢复。

## 4. 仍然敞着的一条（重训项）

twin 训练时在包络外照常瞄准/开火，而真机在那里 hold+禁火——**训练分布里 1.7% 的步数是机器人做不到的**。
要真正同题，得给 twin 加同一套包络守卫（<0.30 m / >20 m / |pitch|>1.20 时 hold + 禁火）。这会改变近距
区制（那正是文档里记着的"贴脸陷阱"：基座 0.10–0.32 命中率），所以属于任务变更 → 与其它项一起进重训清单。

## 复现

```powershell
$PY = .venv-isaaclab\Scripts\python.exe
$PY -m pytest -q tests/test_reference_parity.py tests/test_bridge_invalid_solution.py
# 包络外比例（见 §2 表）：monkeypatch chain_vec_env.ballistic_reference 记录 (rho, dz, pitch) 后统计
```
