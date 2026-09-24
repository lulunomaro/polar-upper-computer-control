# 下一轮重训配置单（2026-09-24 拟）

这是一份**待批**的设计文档，不是已执行的实验。所有数字都来自本会话的实测，出处逐条给出。

## 0 先分清是哪一条线（本仓库里有两条，接口不兼容）

| | **twin 线（本单针对它）** | isaac/autoaim 线 |
|---|---|---|
| ONNX | `exports/actor.onnx` | `deploy/autoaim_actor_isaac_rl_v13.onnx` |
| 输入 | `obs[·,21]` + `hidden_in[1,·,128]` | `obs[·,250]` |
| 输出 | `aim_mean[3]` + `fire_logit` + `hidden_out` | `action[3]` |
| 记忆 | GRU 逐步递推 | 无（5 帧堆叠） |
| 环境 / 训练入口 | `gimbal_lab/envs/chain_vec_env.py` / `scripts/train_recurrent_ppo.py` | `isaac/autoaim/autoaim_vec.py` / `train_autoaim_ppo.py` |
| 验收文档 | §22/§23（`FINAL_VERDICT.md`） | `docs/AUTOAIM_ACCEPTANCE_20260922.md` |

依据：目标书 §4 要求"递推 PPO + 命中点修正 + 开火"，§37 要求 `checkpoints/best_actor.pt` +
`exports/actor.onnx` —— 两者都指向 twin 线。**两条线共用"actor"这个词，训练前务必按上表的输入维度确认。**
（isaac/autoaim 线不在本单范围内；它是否有独立价值需要你另行判断。）

## 1 建议的改动（按"是否改变观测契约"分组）

### A 组：只放宽随机化，不动契约（可一次重训全带）

| # | 改动 | 实测依据 | 预期 | 风险 |
|---|---|---|---|---|
| A1 | twin 丢帧带：固定 2% → 实测 17.9%（`dropout_p_max`） | 实车归档 4671 个输出节拍里 17.9% 无可用目标，23 段、p95 107 帧（`DR_CALIBRATION_REAL_20260924.md`） | 策略在丢检下更稳；这是**唯一**由真机数据直接驱动的 DR 改动 | 丢检更多 → 训练更难，命中数可能短期下降 |
| A2 | 形状轴 `damping_ratio_range = (0.5, 1.0)` | 交付件在 zeta=1/0.8/0.6/0.4 掉 3.4/5.1/10.0%（twin）；真机过冲 25.8% 落在 zeta≈0.45（`PLANT_SHAPE_20260924.md`） | 覆盖"负载更尖"的现实；zeta≥0.6 已验证不崩 | 下界 0.5 对应指令增益 1.4，在 MuJoCo 断裂点（1.17→1.75）之内但接近；**不允许更低** |
| A3 | 平动课程加权 + 远距静止行 | 平动类命中/回合只有 0.86–2.43，比静止低 4–9 倍；远距静止行动作头 **−1.05**（`MOTION_COVERAGE_20260924.md`） | 直接打当前最弱两格 | 需同时保证静止行不退化（历史上 `--static_frac` 试过两次都变差） |

### B 组：改变观测契约，必须单独一轮

| # | 改动 | 实测依据 | 代价 |
|---|---|---|---|
| B1 | 观测加"跟踪器转速/板 ID"通道（现 21 维 → 22+） | ω 在 21 维契约里**不可观测**：真实自转 0 与 20 rad/s 下估计中位都≈0、散布 ±7 rad/s（`REGIME_SELECTOR_20260924.md`） | 观测契约版本变更 → **作废现有全部检查点/ONNX/对比基准**；需要契约兼容路径与版本号 |

**为什么必须分开**：A 组改完后，现有交付件仍是可直接对照的基准；B 组一做，基准就没了。分开才能把"放宽随机化的效果"和"多一路观测的效果"分别归因。

### C 组：纯吞吐（不改变语义的部分）

| # | 改动 | 依据 | 注意 |
|---|---|---|---|
| C1 | `--num-envs` 256 → 2048 | 256 环境下 CUDA 比 CPU 慢 1.9×；2048 起 CUDA 反超（`bench_device_throughput.py`） | 采样批量变大**会**改变每次更新的数据多样性，属语义变化，建议与 A 组同轮或单独做 A/B |

## 2 建议的顺序

1. **先确认 §0 的线路**（改错线的成本最高）。
2. **A + C1 一轮**（约 10 小时，2400 轮量级）：期望把平动/远距静止两格拉起来，同时吃下真机丢检率。
   - 若预算紧，**A1 + A2 一轮**（不动课程），把课程改动留到下一轮单独归因。
3. **B1 视结果再定**：只有当 ② 之后"自转相关的残余差距"仍是最大项时才值得付契约变更的代价。

## 3 每一改动用哪个验收工具来判定

| 改动 | 主判据 | 工具 |
|---|---|---|
| A1 丢检 | 丢检轴上的退化 + 逐回合成功率 | `scripts/eval_real_conditions.py`、`eval_checkpoint.py`（新增的 `first_hit_fraction`） |
| A2 形状 | 各 zeta 下的曲线 + 逐轴跟踪误差 | `eval_checkpoint.py --damping_ratio`、`compare_axis_response.py` |
| A3 平动/远距 | 六种运动模式 + 固定距离行 + 动作头贡献转正 | `eval_checkpoint.py --target_motion`、`sim2sim_acceptance_table.py`（含对齐后的 Translation/Spin+move 行） |
| B1 观测通道 | 自转行的 ω 可观测性 + 六种子中位数 | `screen_seed.py`、`diag_obs_channels.py` |
| 全局 | §23 OOD 全轴在预算内、§22 十二行 | `final_verdict.py` → `check_ood_budget.py` |

**验收门槛不放松**：候选必须在 twin 与 MuJoCo 两侧同时跑，且 `screen_seed.py` 至少 4/6 种子过门
（现有最佳 4/6）。单种子结论一律不采信——本项目已多次因种子方差误判。

## 4 回滚

- 交付件保持 `checkpoints/best_actor.pt`（v47_warmfire_s5）+ `exports/actor.onnx`，本轮不动。
- 新臂一律落在 `checkpoints/best_actor_vNN_*.pt`，只有通过全部门才替换交付名。
- A2 打开后若 MuJoCo 侧出现形状轴断裂（|gap| 或绝对命中率骤降），回滚只需把 `damping_ratio_range` 还原为 `(1.0, 1.0)`——该字段默认即历史行为（已验证逐位不变）。

## 5 非目标（本轮不做）

- 不做 B1 之外的契约扩张（不加真值通道、不改动作空间）。
- 不动 `isaac/autoaim/` 线。
- 不改 `configs/deployment.yaml` 的安全参数（`target_invalid_timeout_s` 等已于本会话对齐）。
- 不追"孪生分数最高的臂"：`MUJOCO_SCREEN_20260924.md` 已证明 twin 分数不能预测迁移，必须双引擎筛。