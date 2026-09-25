# 命令通路（§11/§12/§13）：两个引擎都少了这条延迟（2026-09-26）

## 缺口

目标书 §11 要求延迟**至少分成四个通道**（vision / inference / communication / fire），§12 的 System 列表
再点一次（vision / RL inference / CAN / fire），§13 给了 `CAN delay: 0~20 ms`。而**交付臂训练用的 twin**
里只有两个：`live_dr_axes` = (…, "latency", …, "fire_delay", …)，即视觉队列 + 火力延迟；
`simsim_mujoco` 的 harness 同样把整条链按 **100 Hz 控制拍**跑。真实链条是 NUC 控制环 **19–20 Hz**
（`configs/domain_randomization.yaml` 的 `command_path.control_hz`，2026-09-23 NUC 实测）→ ROS → CAN → 固件，
也就是固件**保持**每条参考约 50 ms，另有 0–30 ms 传输。**两个引擎的命令通路都比真机快 5 倍**。

## 实现

* twin：`ChainVecCfg.command_period_s` / `cmd_latency_s`（**按环境抽**，与其它轴一致），
  `ChainVecEnv._command_path()` 做零阶保持 + 传输延迟；
* harness：`run_scenario(..., command_period_s=, cmd_latency_s=)` 同一语义，PID/门控/§18 跟踪误差都读
  **已到达的那条命令**（真机上开火门在 NUC 里，读的正是它自己发出的指令）；
* **默认 (0, 0) 是历史上那条 100 Hz 通路**，且**不消耗随机数**——这条是踩出来的：
  无条件多两次 `_scaled()` 抽样会把后面的 DR 流整体移位，Static 行 0.668 → 0.707。
  修回后同一代码路径逐位重现交付数字（twin 0.668/0.762，harness 0.902/0.854）。

## 实测代价（交付臂，开启这条轴）

twin（as-scored 协议，3 种子 × 128 环境 × 200 步）：

| 自转 | 历史 100 Hz | 50 Hz 保持 | **20 Hz 保持（实测值）** | 20 Hz + 20 ms | 20 Hz + 50 ms |
|---|---|---|---|---|---|
| 0 | 0.668 / 0.762 | 0.705 / 0.774 | **0.688 / 0.759** | 0.688 / 0.760 | 0.687 / 0.759 |
| 10 | 0.371 / 0.391 | 0.396 / 0.402 | **0.422 / 0.430** | 0.433 / 0.438 | 0.411 / 0.408 |
| 20 | 0.401 / 0.419 | 0.430 / 0.412 | **0.425 / 0.410** | 0.411 / 0.425 | 0.405 / 0.399 |

（每格 = RL / Δ≡0）harness（6 s × 3 种子 × 4 点网格，Static 行）：

| 命令通路 | baseline | ONNX |
|---|---|---|
| 历史 100 Hz | 0.902 | 0.854 |
| 20 Hz 保持 | 0.895 | **0.867** |
| 20 Hz + 20 ms | 0.891 | 0.864 |
| 50 Hz + 20 ms | 0.906 | **0.885** |

**结论（负结果，值得记）**：命令变慢在这两个引擎里都**不是性能悬崖**，交付策略甚至略有收益
（10 rad/s +0.05、harness ONNX +0.03）——慢命令把"噪声驱动的指令点"低通了一遍。所以：

* 这条轴**不是**真机风险点（与视觉延迟那 0.36 的摆动完全不同，见 `LATENCY_CURVE_20260926.md`）；
* 但它仍是**保真度缺口**：训练世界此前比真机快 5 倍，任何依赖指令抖动的结论（例如"开火门 3°
  的开放率"）都建立在错误的指令节奏上；
* 单元测试 `tests/test_command_path.py` 三条钉住：默认关且不动 RNG、20 Hz 下每 5 拍才换命令、
  传输延迟取的是更旧的那条命令。

## 仍然缺的通道

§11 的四通道里，**RL 推理延迟没有独立旋钮**：它折在视觉队列里（capture→arrival 涵盖相机+YOLO+PnP+
IPC+推理），无法单独扫。真机侧要用时间戳把它拆出来的话，需要现场采集带"曝光时间戳/推理完成时间戳"
的日志（`docs/FIELD_CAPTURE_CHECKLIST.md` 里那一项）。

## 复现

```powershell
$PY = .venv-isaaclab\Scripts\python.exe
$PY -m pytest -q tests/test_command_path.py
# twin 侧：ChainVecCfg(command_period_s=(0.05,0.05), cmd_latency_s=(0.02,0.02))，其余同 as-scored 协议
# harness 侧：
$PY simsim_mujoco/sim2sim_eval.py --policy baseline --spins 0 --seconds 6 --base_lead ring_track \
    --distances 0.655 1.755 4.703 9.612 --command_period_s 0.05 --cmd_latency_s 0.02
```
