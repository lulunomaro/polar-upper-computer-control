# 评估侧的命中判定把目标冻结在发射时刻（2026-09-25 第三处内容级缺陷）

## 1 发现

`simsim_mujoco/sim2sim_eval.py` 开火时调用 `simulate_shot(muzzle, yaw, pitch, bullet_speed, plates, normals)`，
而 `plates, normals` 是本控制拍**开头**取的 `ring.state(t)`。于是命中判定是「子弹有没有穿过**发射那一刻**的
矩形」，而不是「穿过**命中那一刻**的板」。20 rad/s 的环在约 0.19 s 飞行里转过约 **4 rad**（板沿环移动可达
1.3 m），所以这条判定会把「瞄着板**已经不在**的位置」判成命中。

训练侧不是这样：`ChainVecEnv._hit_test`（`gimbal_lab/envs/chain_vec_env.py:1042`）每个积分步都对**当前**板
位置做扫掠线段测试。两侧对同一个物理过程给出不同答案。

## 2 证据（`tests/test_projectile_moving_target.py`，三条）

| 情形 | 冻结快照（旧） | 移动板（新） |
|---|---|---|
| 朝**发射时刻**的板位置打（无提前量） | **命中** | **不中** |
| 朝**命中时刻**的板位置打（正确提前量） | 命中 | **命中** |

第一行就是缺陷：物理上板已转走约 4 rad，旧判定仍给分。第三条说明新判定不是「更严」，而是「问对了问题」。

## 3 修法

`evaluation/projectile.py::simulate_shot` 增加可选 `plates_fn(t) -> (plates, normals)`，逐步用**该时刻**的
装甲状态做扫掠测试；默认 `None` 保持旧行为，dry run 之类「目标在飞行期间几乎不动」的调用点不受影响。
harness 侧传入环自身的确定性状态：`plates_fn=lambda since: ring.state(t + since)`。

目标书 §15 要求评估侧与训练侧**不能共用**同一份弹道实现（twin 用半隐式欧拉 + 自己的扫掠测试，评估侧用
RK4），这条修改不违反它：独立积分器仍然独立，只是不再把目标冻结。

## 4 效果（20 rad/s，训练桶距离分位数 0.655/1.755/4.703/9.612 m，3 种子 × 6 s）

| 距离 | 移动板判定（新） |
|---|---|
| 0.655 m | 0.339 |
| 1.755 m | 0.379 |
| 4.703 m | 0.439 |
| 9.612 m | 0.317 |
| **桶权重均值** | **0.369**（旧口径 0.459，Δ = −0.090） |

（0.459 是修改前该行在 §22 表里的 MuJoCo 值，同一协议。）整表重跑后该行是 **0.353**，§22 的 11 行可对照里**只剩 `Static −0.338` 一行超预算**，其余 10 行全部落在 ±0.07 内。

## 5 顺带查清：Static 行那 −0.34 不是策略问题

用新增的 `scripts/probe_engine_gap_by_distance.py` 把 Static 行拆到距离轴上（6 种子 × 6 s）：

| 距离 | twin | twin Δ≡0 | MuJoCo | MuJoCo Δ≡0 | 引擎差 |
|---|---|---|---|---|---|
| 0.655 m | 0.596 | 0.877 | 0.943 | 1.000 | −0.347 |
| 1.755 m | 0.849 | 0.937 | 1.000 | 1.000 | −0.151 |
| 4.703 m | 0.612 | 0.651 | 0.920 | 0.920 | −0.308 |
| 9.612 m | 0.340 | 0.421 | 0.691 | 0.716 | −0.352 |

两点：①**每个距离上 twin 都更低**，所以不是「近距/远距某一个区制」的问题；②**连 Δ≡0 参考都更低**
（4.703 m：twin 0.651 对 MuJoCo 0.920）——差异落在「开火→命中」这条链上，不在策略的修正量上，这与上面
那条冻结目标的缺陷方向一致：旧评估侧本来就更宽容。另外 12 种子复测给出 Static 混距 **0.891 ± 0.02**
（3 种子版 0.881），排除抽样噪声。

## 6 仍未定量的一件事

§15 要求两侧弹道实现不同（欧拉 vs RK4），残余差值里有一部分是**设计使然**。要把它与真正的引擎差异分开，
需要同一组发射状态下逐发对照两套积分器的落点（尚未做）。本条与 `LEAD_CADENCE_20260925.md`、
`SENSOR_VISIBILITY_20260925.md` 属于同一族：**先让两侧问同一个问题，再谈差距**。

## 7 复现

```bash
PY=.venv-isaaclab/Scripts/python.exe
$PY -m pytest tests/test_projectile_moving_target.py -q
$PY scripts/probe_engine_gap_by_distance.py --spin 0
$PY simsim_mujoco/sim2sim_eval.py --policy onnx --onnx exports/actor.onnx --spins 20 \
    --seconds 6 --seeds 0 1 2 --base_lead ring_track --distances 0.655 1.755 4.703 9.612
```
