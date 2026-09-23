# RL 自瞄上 NUC 实机试验记录（2026-09-23）

> **结论先行：这条 RL 链在哨兵 NUC 上跑不起来，试验失败。**
> 不是策略坏，是**工程链路的吞吐/集成方式不对**——详见 §5。
> 所有人：**在 §7 的改造完成之前，不要把它接到云台上。**

---

## 1. 结论摘要

| 项 | 结果 |
|---|---|
| 分支交付件自测（`test_autoaim_core` + `test_autoaim_pipeline`） | ✅ **22/22 全绿**（管道契约自洽） |
| 在 NUC 容器里跑通整条链（YOLO+PnP+tracker+policy） | ✅ 跑通，**检测器与策略都在 iGPU 上** |
| 控制环达到设计点 100 Hz | ❌ **只有 19~20 Hz** |
| 实机能否稳定锁定 | ❌ **不能**：`det=0` 占绝大多数，`track` 靠 0.8 s 保持在撑 |
| 实机行为 | ❌ 目标角**满世界乱扫**（`tgt_yaw` 从 −3.1 一路跑到 **+4.4 rad**） |
| 开火安全 | ✅ 本节点**永不**请求开火（`fire` 恒 0，拨弹链路从未启动） |

---

## 2. 环境

* NUC：i5-12450H（iGPU，12 线程），Ubuntu 24.04，Docker
* 容器：`aa_cam`（`polarbear/rmcs-autaim`）—— 有 OpenVINO 2025.2 + iGPU + 相机
* **没有 onnxruntime**：pip 走现场手机热点装不动（10 分钟只下到 628 KB 后停滞）
* 解决：容器自带 **OpenVINO Python 3.12**，写了 `ov_ort.py` 当 `onnxruntime.InferenceSession` 的替身

## 3. 这轮做出来的东西

### 3.1 `ov_ort.py` —— OpenVINO 后端的最小 onnxruntime 替身
只实现该链用到的 API（`InferenceSession` / `get_inputs` / `get_outputs` / `run`）。

* 检测器与策略**都编译到 `GPU`**（iGPU），失败退回 CPU
* **输入张量复用**：每帧新建 `ov.Tensor` 会让 GPU 插件反复分配/上传设备缓冲
* 注意：策略 ONNX 的 batch 维是**动态**的，`port.get_shape()` 会抛
  `to_shape was called on a dynamic shape`，必须**按实际输入形状**建张量

### 3.2 `rl_autoaim_node.py` —— 上线节点
`RTSP(回环) -> RL 链 -> /sentry/command`，两个版本：

* **v1**：控制环跟着 RTSP 帧率走（19 Hz）
* **v2**：感知搬到独立线程 + 控制环目标 100 Hz + **100 Hz 全量 CSV trace**
  + 新增「**新鲜检测门**」：只有 <0.2 s 内有新检测才允许积分角速度，否则保持角度

安全门（两版都有）：开火恒 0；速率限幅 ±1.5/±0.9 rad/s（**不用**策略里的 2.4/1.75）；
相对起始姿态行程限幅 yaw ±1.2 / pitch ±0.7 rad；NaN 兜底；
丢靶贴回当前实际角度；`/tmp/rl_aa/stop` 存在即停止发布（云台 0.3 s 超时自动进搜索）。

### 3.3 `sentry_msgs` 编进 aa_cam
自瞄容器原本只有 `rmcs_msgs`，发不了 `SentryCommand`。
把 `sentry_msgs` 源码放进 `/ws/src` 用容器自带 colcon 编了一次（~21 s）。

---

## 4. 实测数据

### 4.1 推理吞吐（容器内，与分析自瞄同时运行）

| 阶段 | 耗时 |
|---|---|
| `cv2.resize` 1440x1080 → 640x480 | 0.85 ms |
| 张量准备（canvas + /255 + transpose） | 3.25 ms |
| **OpenVINO 推理（640 模型）** | **47 ~ 67 ms** |
| 解码 + NMS（已向量化） | 0.08 ms |

**对照组**：同容器里 C++ 的检测器（同一个 640 模型）单帧推理只要 **9.4 ms**。
→ Python 这条链比 C++ 慢 **5~7 倍**，根因是**两个检测器在抢同一块 iGPU** + Python 侧开销。

### 4.2 检测置信度（离线，用实机存下的 60 帧真图）

用 `shenzhen-0708.onnx` 跑存下的真实帧，最高置信度只有 **0.258 / 0.261 / 0.278**，
而该链的阈值是 **0.25** —— **踩在阈值线上**。

同一批帧上，容器实际使用的 `shenzhen-0526.onnx` 在 0.25 阈值下检出 **0** 个。

### 4.3 一条硬伤：模型输入 dtype 不匹配

```
shenzhen-0708.onnx  input dtype = tensor(float)    ← pipeline 喂的就是 float32，OK
shenzhen-0526.onnx  input dtype = tensor(float16)  ← pipeline 只喂 float32，直接报错
```
`Unexpected input data type. Actual: (tensor(float)) , expected: (tensor(float16))`

**结论：容器正在用的那个模型（0526）根本塞不进这条链。**

---

## 5. 失败根因（"锁都不带锁"的确切解释）

日志给出的三条叠加原因：

**① RL 链自带的检测器在阈值边缘勉强触发。**
实机日志里 `det=0` 占了绝大多数，偶尔出的 1 个框置信度只有 0.26~0.38。

**② 看到的 `track=40%` 是假的。**
那是检测丢失后 `hold_s=0.8s` 的**保持**在撑，不是真锁定。

**③ 拿着冻结观测 + 不自洽的云台反馈去问策略。**
观测是冻结的、云台角度反馈又不匹配训练约定 → 策略只能持续给满速
→ 目标角满世界乱扫。这正是现场看到的「板子在前面，它直接跑过去不锁」。

**④（工程）控制环上不去 100 Hz。**
即使把检测搬到独立线程，控制环仍只有 **20 Hz** —— 卡在 **CPython 的 GIL**：
检测一次约 50 ms 且大量持有 GIL，控制线程被饿死；再叠加 iGPU 争用。

---

## 6. 试过并排除的方案

| 方案 | 结果 |
|---|---|
| 用 onnxruntime | ❌ NUC 装不上（现场网络），改用容器自带 OpenVINO ✅ |
| 复用输入张量 | ⚠️ 有改善，但淹没在 iGPU 争用里（47 → 67 ms 波动，噪声主导） |
| 检测与控制分线程 | ❌ 被 GIL 卡住，仍 20 Hz |
| 直接换容器用的 0526 模型 | ❌ 输入是 float16，pipeline 喂 float32 直接报错 |
| 提高检测阈值 | ⚠️ 只会让本来就勉强触发的框更少，方向反了 |

---

## 7. 唯一可行的集成路径（下一步）

**别让它自带 YOLO。**

容器里的 C++ 检测器已经以 ~90 fps 在算 4 块装甲板的几何（方位/俯仰/距离/速度）。
把那份几何按 100 Hz 用 ROS 话题发出来，喂给 RL 策略组 250 维观测：

```
C++ 检测器+PnP+tracker  ──100Hz 话题──▶  RL 策略(ONNX, 本机 <1ms)  ──▶  云台指令
      (只跑一次，9.4ms/帧)                   (去掉了第二个检测器)
```

这样：检测只跑一次、策略推理 <1 ms、**100 Hz 轻松达到**，
而且用的是**在你的图上真正能检出的那个模型**。

实现上二选一：
1. 在 `rmcs_auto_aim_v2` 里加一个组件，把 tracker 的 4 块板几何发成话题 → Python 侧只做策略推理；
2. 直接把策略 MLP（250→256→128→64→3，ELU）用 C++/OpenVINO 实现进现有组件。

---

## 8. 这次提交里有什么 / 没什么

**有：**
* `nuc_bringup/ov_ort.py`、`nuc_bringup/rl_autoaim_node.py`（v2，含 100 Hz trace）
* 本文件（含现场日志摘录，见 §9）

**没有（都在 NUC 上，机器已关机，容器 `/tmp` 已随重启丢失）：**
* `/tmp/rl_aa/trace.csv` —— v2 的 100 Hz CSV（跑到 1695 行时截取过）
* `/tmp/rl_aa/node.log` —— 完整节点日志
* `/tmp/rl_aa/*.npy` —— 实机存下的真实帧

下次重跑请先 `docker exec aa_cam cat /tmp/rl_aa/trace.csv > aa_trace_rl.csv`。

---

## 9. 现场日志摘录（从 NUC 实机读到的原文）

### v1：控制环跟着 RTSP 帧率（~19 Hz）
```
[INFO] [1790094069.807408832] [rl_autoaim]: RL sessions: detector=GPU policy=GPU
[INFO] [1790094071.409956015] [rl_autoaim]: RTSP opened
[INFO] [1790094081.592216250] [rl_autoaim]: frames=198 track=42.9% det=0 slots=1 yr=+1.50 pr=-0.56 tgt_yaw=+0.693  tgt_pitch=+0.111
[INFO] [1790094096.661503885] [rl_autoaim]: frames=498 track=37.8% det=0 slots=1 yr=+1.50 pr=+0.18 tgt_yaw=+0.991  tgt_pitch=+0.169
[INFO] [1790094192.137312610] [rl_autoaim]: frames=2390 track=45.3% det=0 slots=0 yr=+0.09 pr=+0.40 tgt_yaw=+3.929 tgt_pitch=+0.195
[INFO] [1790094312.812295759] [rl_autoaim]: frames=4773 track=38.5% det=0 slots=1 yr=+1.50 pr=-0.80 tgt_yaw=+4.417 tgt_pitch=+0.198
[INFO] [1790094317.825221066] [rl_autoaim]: frames=4872 track=38.3% det=0 slots=1 yr=-1.50 pr=+0.89 tgt_yaw=-1.356 tgt_pitch=+0.186
[INFO] [1790094332.888924201] [rl_autoaim]: frames=5167 track=38.3% det=0 slots=1 yr=-0.69 pr=+0.90 tgt_yaw=-3.236 tgt_pitch=+0.381
```
> `det=0` 几乎每一行；`tgt_yaw` 在 −3.2 ~ **+4.4 rad** 之间乱跑；`yr=±1.50` 反复顶到限幅。

### v2：感知独立线程 + 新鲜检测门（仍 20 Hz）
```
[INFO] [1790094526.433433096] [rl_autoaim]: ctrl=1    ( 7Hz) track= 0.0% fresh_dets= 0 det=0 slots=0 age=6307.22 yr=+0.00 pr=+0.03
[INFO] [1790094531.447081833] [rl_autoaim]: ctrl=98   (19Hz) track=95.9% fresh_dets=18 det=1 slots=1 age=   0.14 yr=-1.50 pr=+0.53
[INFO] [1790094586.739734864] [rl_autoaim]: ctrl=1199 (20Hz) track=58.1% fresh_dets=114 det=1 slots=1 age=  0.20 yr=+1.50 pr=-0.62
[INFO] [1790094606.847501656] [rl_autoaim]: ctrl=1595 (20Hz) track=54.5% fresh_dets=128 det=1 slots=1 age=  0.00 yr=+1.50 pr=-0.17
```
> 新鲜检测门生效后 `tgt_yaw` 不再跑飞，但**控制环仍只有 20 Hz**（GIL 限制）。

### 云台侧（RL 节点驱动时）
```
/sentry/command  average rate: 19.364
mode: 4 (AUTO_AIM)  aim_mode: 1 (TRACKING)  output_active: true
yaw_velocity: -1.28 rad/s
/sentry/shoot/motor_commands  Publisher count: 0        ← 红线安全
```
