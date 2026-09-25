# 部署区制门进了 twin，两列终于同题（2026-09-26）

`configs/deployment.yaml` 的 `regime`（`static_gate_omega_rad_s: 0.5`、`gate_estimator: id`、
`gate_dwell_s: 0.2`）是**部署链上的规则**：估计转速低于门槛并持续 0.2 s，桥就丢掉学习修正、只飞解析基座。
它此前只存在于部署桥（`deployment/pnp_bridge.py`）和 MuJoCo harness（`simsim_mujoco/sim2sim_eval.py`）
里，**twin 一行都没有**。两个后果：

* 训练世界不是真机世界——策略可以为"到机器人上会被丢掉的修正"学东西；
* goal §22 的 twin 列在回答机器人不会问的问题：Static 行 twin 0.709 对 MuJoCo 0.854，差 **−0.146**，
  预算 0.15，**余量 0.004**（`evaluation/reports/sim2sim_acceptance_best_actor_gate_off.json`）。

## 做了什么

| 位置 | 改动 |
|---|---|
| `common/estimators.py` | `IdPhaseEstimator` 的批量版 `BatchedIdPhaseEstimator`（twin 要几千环境）。标量 vs 批量 parity 测试容差 1e-4；写窗口时两个 bug（`_started` 未置位、未写槽位的 0 被算进拟合——4 样本窗口读出 6.73 对 5.00）已修 |
| `gimbal_lab/envs/chain_vec_env.py` | `static_gate_omega` / `static_gate_dwell_s` / `static_gate_estimator`。语义逐条对齐桥：读**估计**速率（`id` 通道；窗口未满时退回 tracker 的 ω，正如桥退回 `_lead_state["omega"]`）、驻留够久才关、**只丢修正不丢扳机**、`prev_action` 回传的是**关后**的修正（桥就是这么组 `previous_action` 的）。默认 `None` = 什么都不分配、逐位不变 |
| `scripts/train_recurrent_ppo.py` | `--static_gate_omega/--static_gate_dwell_s/--static_gate_estimator`，写进检查点 `task` 块；训练时用它 = 在机器人真正运行的世界里训练 |
| `scripts/sim2sim_acceptance_table.py` | 同样的开关**同时**喂给两列（以前只有部署侧有这条规则，两列问的不是同一件事）；`scored_with` 记录门配置，`.md` 头部写明门开关 |

## 实测（配对：同一 seeds / 距离 / 策略，唯一变量是门）

### 1. 双引擎整表（`--mujoco_seconds 6.0`，4 距离 × 3 种子，twin 同网格）

| 场景 | twin 门关→门开 | 门效应 | MuJoCo 门关→门开 | 门效应 | 引擎差（门关→门开） |
|---|---|---|---|---|---|
| Static | 0.709 → 0.784 | **+0.076** | 0.854 → 0.899 | **+0.045** | −0.146 → **−0.114** |
| Translation | 0.059 → 0.108 | **+0.049** | 0.090 → 0.122 | **+0.031** | −0.032 → −0.013 |
| 5 rad/s spin | 0.371 → 0.368 | −0.003 | 0.347 → 0.347 | **0.000** | +0.024 → +0.022 |
| 10 rad/s spin | 0.377 → 0.379 | +0.001 | 0.355 → 0.355 | **0.000** | +0.022 → +0.023 |
| 15 rad/s spin | 0.454 → 0.453 | −0.001 | 0.400 → 0.400 | **0.000** | +0.054 → +0.053 |
| 20 rad/s spin | 0.449 → 0.447 | −0.002 | 0.432 → 0.432 | **0.000** | +0.017 → +0.015 |
| Spin + move | 0.152 → 0.145 | −0.008 | 0.227 → 0.227 | **0.000** | −0.075 → −0.083 |
| Spin reversal | 0.393 → 0.393 | +0.001 | 0.351 → 0.346 | −0.004 | +0.042 → +0.047 |
| PnP dropout 10% | 0.387 → 0.386 | −0.002 | 0.362 → 0.362 | **0.000** | +0.025 → +0.023 |
| High latency 120 ms | 0.578 → 0.582 | +0.003 | 0.437 → 0.437 | **0.000** | +0.142 → **+0.145** |
| Low bullet speed 18 m/s | 0.390 → 0.392 | +0.002 | 0.357 → 0.357 | **0.000** | +0.033 → +0.035 |
| High inertia（twin only） | 0.363 → 0.369 | +0.006 | – | – | – |

三条读法：

1. **规则字面成立**：MuJoCo 侧在 8 个自转行是**精确 0.000**，反转行 −0.004（驻留挡住了反转瞬间的过零）；
   twin 侧同向且都在 ±0.008（种子噪声量级）。
2. **两引擎的收益同向同量级**：静止/平移两个零自转行，twin +0.076/+0.049、MuJoCo +0.045/+0.031。
3. **Δ≡0 基线两列逐位不变**（脚本核对：`twin_zero_delta` 与 `mujoco_zero_delta` 全部相等）——门没碰它，
   因为它本来就不发修正。这条同时是"门只作用在修正上"的旁证。

### 2. 配对多种子（twin，3 种子逐点，`--twin-on-grid`）

| 行 | 门关（3 种子） | 门开（3 种子） | 配对差 | 均值 ± sd |
|---|---|---|---|---|
| Static | 0.714 / 0.715 / 0.696 | 0.787 / 0.794 / 0.772 | +0.073 / +0.079 / +0.076 | **+0.076 ± 0.003** |
| 20 rad/s spin | 0.453 / 0.446 / 0.447 | 0.449 / 0.448 / 0.444 | −0.004 / +0.002 / −0.003 | −0.002 ± 0.003 |

Static 的效应是种子噪声的 ~25 倍，不是"换个种子就没了"；自转行中性。

### 3. 门自己什么时候关（`scripts/probe_twin_static_gate.py`，128 环境 × 3 种子 × 200 tick）

| spin | 门关闭比例 | 首次关闭 tick | \|ω̂\| p50 | p90 | max |
|---|---|---|---|---|---|
| 0.0 | **61.0 %** | 21 | 0.138 | 0.450 | 5.49 |
| 5.0 | 2.8 % | 21 | 4.927 | 5.269 | 6.90 |
| 10.0 | 3.0 % | 21 | 9.922 | 10.265 | 11.90 |
| 20.0 | 2.8 % | 21 | 19.917 | 20.265 | 21.90 |

* 静止时**不是 100 % 关闭**：twin 自己的 PnP 噪声会把估计顶回 0.5 rad/s 之上，驻留计时重启。所以这条规则
  在 twin 里只拿回一部分静止收益，而不是全部。
* 自转行的 2.8–3.0 % 全是**冷启动**（首次关闭在 tick 21 = 0.2 s 驻留跑满），不是"对自转关门"——估计量
  一就绪，速率就在 5/10/20 rad/s 上，门立刻重开。真机节点开机时同样有这段冷启动。

### 4. 驻留挡住反转瞬间（5 rad/s + 1 次/s 反转，64 环境 × 400 tick）

| 驻留 | 门关闭比例 |
|---|---|
| 0.0 s | 5.1 % |
| 0.1 s | 1.7 % |
| 0.2 s（交付值） | 1.5 % |

剩下那 1.5 % 也是冷启动。这与 harness 侧早先的测量一致（无驻留会把反转瞬间的过零当静止，20 rad/s 行
0.458 → 0.409）。

### 5. §19 bundle（`eval_best_actor.json` / `sim2sim_report.md`，同样两列都跑门）

| 行 | twin RL（门关→门开） | twin Δ≡0 | MuJoCo RL（门关→门开） | 引擎差（门关→门开） |
|---|---|---|---|---|
| spin 0 | 0.709 → 0.784 | 0.826 | 0.729 → 0.786 | +0.021 → **+0.002** |
| spin 10 | 0.377 → 0.379 | 0.399 | 0.365 → 0.365 | −0.012 → −0.014 |
| spin 20 | 0.449 → 0.447 | 0.463 | 0.435 → 0.435 | −0.013 → −0.012 |

twin 的"动作头贡献"（策略 − 自身 Δ≡0）在静止行从 −0.117 收窄到 **−0.062**；三行均值 twin 0.472 → 0.486、
MuJoCo 0.510 → 0.529。注意 bundle 与 §22 表**协议不同**（bundle 每行 3 s、表 6 s，且各自的 MuJoCo 距离表
各自记录），所以两处的 gap 不能互相换算——只在各自的产物内做门关/门开的配对比较。

## 现在的验收状态

* §22 门禁：11 行可对照全部在 0.15 预算内；**Static 余量 0.004 → 0.036**；最紧的一行换成
  **High latency +0.145（余量 0.005）**——它比门关时（+0.142）**略差**，如实记录。
* 交付验收表已换成**门开**（部署协议）：`evaluation/reports/sim2sim_acceptance_best_actor.{json,md}`；
  门关那份保留为 `..._gate_off.{json,md}` 做 A/B 对照，两份都在 `scored_with` 与 `.md` 头部标明门配置。
  换协议的理由是**它描述机器人**（规则本来就在 `configs/deployment.yaml` 里），不是因为能让哪一行过——
  门关那份本来就是全绿（Static 余量 0.004）。
* 测试数 555 → **561**（`tests/test_estimators.py` +1 批量 parity，新增 `tests/test_twin_static_gate.py` 5 条：
  默认关且不分配状态、静止丢修正且 `gate_closed_rate` 落在实测区间、20 rad/s 不关、门开着时世界逐位不变、
  驻留让反转行的关闭率降到 1/2 以下）。

## 没解决的（如实）

**范围说明**：这条规则现在只落在**判断交付系统**的两处产物上——§19 bundle（`eval_best_actor.json` /
`sim2sim_report.md`，两列都跑门）与 §22 验收表（两列都跑门）。§23 的 OOD 扫描（`make_reports.py`）与
privileged 上限（`oracle_ceiling.py`）仍用历史世界：这两个脚本连 `--ballistic_envelope` /
`--ring_track_capture_t` / 命令通路这些开关都不接受，是分析工具而不是交付门，单独把门塞进去反而会让它们的
口径与其它保真开关不一致。要让它们也同题，得先把同一套开关补齐再一起扫。

* **Static 行的策略仍低于它自己的 Δ≡0 基座**（0.784 对 0.826，−0.042；门关时是 −0.117）。门只是把"会被丢掉的
  修正"从评分里拿掉，并没有让策略学会在静止区不添噪声。要那一项得靠重训——配方
  `docs/RETRAIN_RECIPE_20260926.md` 已加入这三个开关。
* **61 % 不能搬到真机**：那是 twin 的 PnP 噪声分布下的数（`YawNoise`/`depth_sigma`），真机 id 通道的噪声不同
  （`evaluation/reports/rate_channel_options.json`：静止 p90 ≤ 2.14 rad/s，即真机上会有更大比例的帧把门顶开）。
  真机静止时门到底关多久，需要现场数据。
* **平移也在门内**（Translation 行 MuJoCo +0.031）：规则只看转速，不看平移，字面如此。若现场认为"平移但自转慢"
  时不该丢修正，要改的是规则（加一个平移/闭环条件），不是这张表。
* High latency 行余量 0.005，是当前最紧的一行。

## 复现

```powershell
$PY = .venv-isaaclab\Scripts\python.exe
# 门开的整表（本次产物；约 26 分钟）
$PY scripts/sim2sim_acceptance_table.py --checkpoint checkpoints/best_actor.pt --onnx exports/actor.onnx `
    --base_lead ring_track --near_frac 0.0 --far_frac 0.25 --twin-on-grid --distance-mix `
    --mujoco_seconds 6.0 --mujoco_seeds 0 1 2 `
    --static_gate_omega 0.5 --static_gate_dwell_s 0.2 --gate_estimator id `
    --out evaluation/reports/sim2sim_acceptance_best_actor_gate.json
# 门关的对照（已提交为 ..._gate_off.{json,md}）：同一条命令去掉三个门参数
# 门关闭比例的探针
$PY scripts/probe_twin_static_gate.py
```
