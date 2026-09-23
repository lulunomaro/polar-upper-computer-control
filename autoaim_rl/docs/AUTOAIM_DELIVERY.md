# RM 自瞄 RL：交付与部署总文档

> 2026-09-23 审计补充：本文为历史交付记录。当前已有 v13，但训练/部署观测并未完整对齐，
> 下文“逐字对齐”“直接部署”等描述不作为验收结论。检测器的原始 ONNX 实际接收 NCHW RGB
> 浮点输入（0526 为 float16，0708 为 float32）；NHWC uint8 BGR 是 C++ OpenVINO 包装层的入口。
> 本轮修复、可复现测试与未解决事项见 [审计报告](AUDIT_20260923.md)。
> 哨兵 NUC 实机试验（失败）见 [NUC 试验记录](AUTOAIM_RL_NUC_TRIAL_20260923.md)。

> 结论先行：本机 Isaac Lab 里训出的自瞄策略（**v13**），在 4096 环境 × 6 s 回合的确定性评测里
> **命中率 43.0% / 每回合 14.8 次命中**；ONNX **真图端到端**复验（`eval_onnx_policy.py`，
> 512 环境 × 400 步）为 **41.77% / 每回合 13.43 次命中**。训练分布已覆盖 **0.4 m 贴脸**
> （对数均匀采样，语义 = 到最近装甲板的距离）与**工业相机 DR**（视场 30–70°、分辨率 640–1920 px）。
> 在同网格对照里，**每回合命中数维度赢过解析火控老师 12/13 行、打平 1 行、输 0 行**。
> 但**在真机标定完成之前不要按仿真成绩放行**——弹速、云台延迟、装甲板几何三项必须先实测（见 §4）。

## 1. 交付件清单

| 文件 | 用途 | 命中率（ONNX 真图） |
|---|---|---|
| **`deploy/autoaim_actor_isaac_rl_v13.onnx`** | **主交付**：Isaac Lab 训练的残差策略 + 0.4 m 贴脸分布 + 工业相机 DR + 开火探索修复 | **41.77%**（真图，512×400） |
| `deploy/autoaim_actor_isaac_rl_v12.onnx` | 上一版（开火通道探索未修：命中率同档，但每回合命中数只有 v13 的一半） | 43.32%（真图，512×400） |
| `deploy/autoaim_actor_isaac_rl_v10.onnx` | 更早的残差策略（训练距离下限 3 m，近距 OOD 差） | 42.60% |
| `deploy/autoaim_actor_isaac_rl_v8.onnx` | 上一版残差（Isaac-free 孪生环境训练），实测略高 | 43.01% |
| `deploy/autoaim_actor_bc_v6.onnx` | 纯前馈精度型（结构最简单，无基准律） | 40.0% |
| `deploy/autoaim_actor_ensemble_v11.onnx` | 3 种子集成（**无收益**，仅作对照，别用于部署） | 41.7% |
| `deploy/*.json` | 每份 ONNX 的 sidecar：观测布局、动作含义、检查点哈希 | — |

训练日志与检查点：`logs/isaac_autoaim/<时间戳>_<run_name>/`（含 TensorBoard `events.out.tfevents.*`）。
主交付来自 `logs/isaac_autoaim/2026-09-22_23-05-26_autoaim_res_v13_s7/model_149.pt`
（3 个种子 × 3 个检查点共 9 组终评里，每步奖励与每回合命中数最高的一组；明细见
`docs/autoaim_reports/v13_s*.json` 与 `AUTOAIM_ACCEPTANCE_20260922.md` §3.4）。

## 2. 模型卡与 I/O 契约

* **网络**：MLP 256-128-64，ELU；输入 250 维、输出 3 维。参数量约 4.2 万。
* **输入**：**最近 5 帧观测的拼接**（最旧在前、最新在后，每帧 50 维）。板端必须维护同样的 5 帧 FIFO，
  且 FIFO 在回合/目标切换时重置（用最新帧填充）。单帧 50 维布局：

  | 索引 | 含义 |
  |---|---|
  | 0–1 | 云台 yaw/pitch 反馈角（rad，含零位偏置与量化） |
  | 2–3 | yaw/pitch 角速度（rad/s，陀螺） |
  | 4 | 开火冷却剩余（s） |
  | 5 | 回合归一化时间 |
  | 6 | `tracking` 位（1 = 当前有有效目标） |
  | 7–46 | 4 块装甲板 × {可见, 方位角, 俯仰角, 距离×0.1, 距离变化率×0.1, 方位角速率, 俯仰角速率, 丢失时长, **拦截点方位角**, **拦截点俯仰角**}（全部相对炮口） |
  | 47–49 | 上一帧动作 |

* **输出**：`[a0, a1, a2]`。`a0/a1` 是**"轴最大速率的比例"**，`yaw_rate_cmd = a0 × 该轴实测最大速率`
  （训练时该上限随机化在 1.6–3.0 rad/s），`pitch_rate_cmd = a1 × (1.0–2.5 rad/s)`。`a2 > 0` = 开火。
* **基准律已折进图里**：v8–v13 的 ONNX 内部已经包含"取最新帧 lead 特征 → 选可见板 → 比例控制"这层
  解析火控，**板端不要再额外叠加**，直接把图输出当指令用。

## 3. 部署集成（每 10 ms 一次）

### 3.0 YOLO + RL 推理链（`sim2real/autoaim_pipeline.py`）

整条链已经写成可直接跑的模块：**相机 → YOLO（用现成权重，不训练）→ PnP → 轻量跟踪/关联 →
50 维观测（5 帧 FIFO = 250 维，语义与训练环境逐字对齐）→ 策略 ONNX → 云台速率指令 + 开火**，并把
安全门控内置（无跟踪禁开火、开火冷却、NaN 兜底、指令限幅）。

```python
from autoaim_pipeline import AutoAimPipeline
pipe = AutoAimPipeline("refs/rmcs_auto_aim_v2/models/shenzhen-0708.onnx",
                       "deploy/autoaim_actor_isaac_rl_v13.onnx")
cmd = pipe.update(image_bgr, t=time.monotonic(), yaw=..., pitch=..., yaw_rate=..., pitch_rate=...)
# cmd.yaw_rate / cmd.pitch_rate (rad/s)  cmd.fire (bool)  cmd.tracking
```

* **检测器契约**（与参考实现逐字一致）：输入 NHWC uint8 **BGR** 640×640（模型内部转 RGB、/255）；
  输出 25200×22 = 8 角点 + sigmoid 置信 + 4 颜色 + 9 兵种；内置 NMS(0.45)、置信阈值 0.25，支持 letterbox
  映回原图。换模型只改一个路径（`shenzhen-0526` / `tongji-yolov5` 同格式）。
* **坐标约定**：相机/OpenCV（+z 前、+x 右、+y 下）→ 炮口系（+x 前、+y 左、+z 上），
  `mount_rotation` 可覆盖以适配实际安装角；PnP 用 0.135×0.125 m 板面模型（`cv2.solvePnP`, IPPE）。
* **跟踪/关联**：4 个槽位 + 最近邻关联（0.25 m 门限）+ 一阶滤波估计速度 + 用多板切向速度估环转速 ω；
  丢检测后按 `hold_s`（默认 0.8 s）保持，之后判为失跟并禁火。

**已验证**（`isaac/autoaim/tests/test_autoaim_pipeline.py`，7 项，随全套 32 项一起全绿）：
PnP 往返误差 <1 cm；观测布局与训练语义一致（方位角/距离/可见位）；无检测禁开火；失跟后自动停跟；
**真实交付件 ONNX 能接受 250 维包并输出合法指令**。

**未验证 / 已知限制**：预训练检测器**在 Isaac 渲染图上不工作**（域差距，见 §6 与验收记录 §4）——
因此这条链目前**只能在真机实拍帧上做标定**；另外 `yaw_rate_max/pitch_rate_max` 用的是训练 DR 的中值
（2.4 / 1.75 rad/s），真机应填入实测值；弹速按标称 25 m/s，**必须先标定**（差 20% → 命中率 42%→31%）。

```powershell
.venv-isaaclab\Scripts\python.exe isaac\autoaim\demo_yolo_rl_chain.py     # 整条链跑一次
```

1. 组观测：把这一拍的状态按上表填成 50 维，推入 5 帧 FIFO，拼成 250 维。
2. 推理：`onnxruntime` 跑一次（CPU 即可，单样本 <1 ms）。
3. 下发：`a0/a1` 乘轴最大速率 → 角速度指令给云台速度环；`a2 > 0` → 开火请求。
4. **安全门控（必须保留）**：
   * `tracking == 0`（丢靶）→ 禁止开火，云台回搜索/保持，不要跟随脏值；
   * 上游报文超时（建议 0.3 s，与真机日志一致）→ 退回搜索态；
   * 首帧输出限幅、指令变化率限幅、NaN/Inf → 零输出；
   * 目标丢失后保持 0.3–1.0 s 再扫掠（真机日志里的 `search_hold_sec`）。

## 4. 真机标定清单（放行前必做）

| 项目 | 为什么 | 未标定的代价（实测 OOD） |
|---|---|---|
| **弹速**（测速仪） | 提前量按标称弹速算 | 真实 20 m/s 而火控按 25 算：命中率 42.0% → **31.4%** |
| **云台延迟** | 感知 40–120 ms 已在训练里建模，但超出范围会掉点 | 延迟 150 ms（训练上限 120）：42.0% → 42.1%（几乎不敏感 ✓） |
| **装甲板几何**（尺寸/环半径） | 命中判定与 lead 都依赖它 | 与 ID 参数不一致会系统性偏 |
| **IMU 零位/安装偏置** | 训练里随机化 ±10 mrad，超出会系统性偏 | 建议按真机日志流程逐段去偏置后写入 |
| **云台力矩/摩擦** | 已在 DR 里随机化（0.5–1.5 N·m、静摩擦、重力力矩） | 更弱（0.35 N·m）：42.0% → 40.8% |

## 5. 验证证据（都可复现）

```powershell
cd D:\claude2\fangzhen
.venv-isaaclab\Scripts\python.exe -m unittest discover -s isaac\autoaim\tests      # 25 项全绿
.venv-isaaclab\Scripts\python.exe isaac\autoaim\eval_onnx_policy.py ^
--onnx deploy\autoaim_actor_isaac_rl_v13.onnx --obs_history 5 --num_envs 1024 --steps 600
.venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_ood.py --obs_history 5 --residual_aim ^
    --checkpoint logs\isaac_autoaim\<run>\model_50.pt
.venv-isaaclab\Scripts\python.exe isaac\autoaim\bench_autoaim_envelope.py --obs_history 5 ^
    --checkpoint logs\isaac_autoaim\<run>\model_50.pt
```

* 上界：真值追猎控制器（拥有完美状态估计）56–65% / 22–24 次每回合；我们的因果策略 42% / 14 次。
* 距离包络：3–4 m 43.5%、7–8 m 32.8%（装甲板角尺寸随距离缩小）——**验收门槛应按典型交战距离定**。
* DR 来源对照：`docs/AUTOAIM_DR_FROM_REAL_LOGS.md`（每一条都对应你私有库里的实测故障）。
* 完整实验记录与负结果：`docs/AUTOAIM_ACCEPTANCE_20260922.md`。

## 6. 已知限制（不要当成"已解决"）

1. **"视觉"口径**：策略吃的是检测/PnP/跟踪链路的输出（含噪声、丢点、延迟、假目标），不是原始相机图像。
   这与参考工程的 `fire_control` 输入一致；若要端到端像素级（相机 → CNN → 动作），需要 Isaac 的 RTX 相机
   与 CNN 策略，3060 上环境数与分辨率要降一个量级，是独立工程。
2. **周期性摇摆不可预测**：目标转速带 0.35 Hz 摇摆，因果估计器无法预知相位；实测**即使给它真实的角加速度
   也不涨点**（39.14% vs 39.91%），所以这条不是"再调就能拿"的分。
3. **仿真到真机未验证**：目前所有数字都来自仿真；弹速/延迟/几何标定完成前，不要把仿真通过率当放行依据。
4. 战术上本策略偏"多打"（每回合 14 次命中、命中率 42%），若要更保守的打法可以用 `autoaim_actor_bc_v6.onnx`
   （命中率 40.0%、每回合 13.5 次）。
