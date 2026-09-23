# 现场调参手册（RL 自瞄 · 摩擦轮偏 / 弹道偏 / 门控）

> 适用场景：**弹着点整体偏一边**（摩擦轮转速不一致、炮口/相机重新装配、换弹种），
> 或者**打得太保守/太激进**。这些是"某台车上的常数偏差"，DR 只能让策略**不依赖**
> 它，不能替你把这一台车调正——**常数必须在现场调掉**。

## 0. 一句话操作

```bash
# 看当前全部参数
python sim2real/autoaim_tuning.py --file /path/autoaim_tuning.json --show
# 改一个（节点会在一个控制周期内热加载，不用重启）
python sim2real/autoaim_tuning.py --file /path/autoaim_tuning.json --set aim_bias_yaw_deg=0.35
# 看每个旋钮的安全范围
python sim2real/autoaim_tuning.py --limits
```

节点侧：`AutoAimPipeline(..., tuning_file="/path/autoaim_tuning.json")`。
直接编辑 JSON 也一样生效（节点按文件 mtime 判断是否重读）。
**超出安全范围的值会被拒绝写入**（见 §4），所以手滑不会把云台甩飞。

## 1. 符号约定（先背下来，调反了会越调越偏）

| 约定 | 含义 |
|---|---|
| yaw 正方向 | **向左** |
| pitch 正方向 | **向上** |
| `aim_bias_yaw_deg > 0` | 瞄点整体**向左**移 → 弹着点向左移 |
| `aim_bias_pitch_deg > 0` | 瞄点整体**向上**移 → 弹着点向上移 |
| `lead_time_scale > 1` | 预计飞行时间变长 → 对旋转目标的提前量更大（打得更"前"） |
| `fire_angle_tol_deg` | 瞄点误差小于它才允许开火（越大越容易开火） |

## 2. 五分钟流程（打偏 → 调正）

**步骤 1：测基准偏差。** 对准静止靶（建议 5 m，装甲板中心），连打 10 发，量弹着群中心
相对靶心的偏移：

* `dy_mm`：正 = 偏**右**（射手视角）
* `dz_mm`：正 = 偏**上**
* `R`：靶距离（m）

**步骤 2：换算成角度并累加。**

```
aim_bias_yaw_deg    += degrees(atan(dy_mm/1000 / R))      # 偏右 → 瞄点往左补
aim_bias_pitch_deg  -= degrees(atan(dz_mm/1000 / R))      # 偏上 → 瞄点往下补
```

例：5 m 处偏右 240 mm → `atan(0.24/5) = 2.75°` → `aim_bias_yaw_deg += 2.75`。

**步骤 3：重测、迭代。** 每次改完再打 10 发，重复步骤 2，通常 2–3 轮收敛到
5 m 处 **±50 mm（≈0.6°）**以内。

**步骤 4：纵向偏差**（弹着点整体偏前/偏后，或打在旋转目标身后）：

1. 有测速仪就先量实弹初速，直接写 `bullet_speed_mps`（这是**物理量**，优先改它）。
2. 没有测速仪就改 `lead_time_scale`：打**在目标身后** → 增大（每次 +0.05）；
   打**在目标身前** → 减小。
3. 平滑靶上"落点偏低"是正常的弹道下坠，`bullet_speed_mps` 写对就会自动补偿。

**步骤 5：门控。**

* 机器人**该开火却不开** → 放宽 `fire_angle_tol_deg`（3.0 → 4.0）或 `fresh_s`。
* 机器人**一边转一边打**（空放）→ 收紧 `fire_angle_tol_deg`（3.0 → 2.0）。
* 弹速太高伤机构 → 用 `policy_rate_scale`（0.2–1.5）整体降策略动作强度，
  `max_yaw_rate` / `max_pitch_rate` 是硬限幅。

## 3. 参数一览

| 参数 | 默认 | 安全范围 | 用途 |
|---|---|---|---|
| `aim_bias_yaw_deg` | 0 | ±5 | **摩擦轮/装配偏航偏置**（最常用） |
| `aim_bias_pitch_deg` | 0 | ±5 | 俯仰偏置 |
| `bullet_speed_mps` | 25 | 10–40 | 实测初速（优先于 lead_time_scale） |
| `lead_time_scale` | 1.0 | 0.5–1.5 | 提前量微调（无测速仪时用） |
| `policy_rate_scale` | 1.0 | 0.2–1.5 | 策略动作强度缩放 |
| `fire_cooldown_s` | 0.1 | 0.02–1.0 | 射频/冷却 |
| `fire_angle_tol_deg` | 3.0 | 0.2–10 | 开火角度门限 |
| `fresh_s` | 0.2 | 0.02–1.0 | 多久没新检测就不动作 |
| `hold_s` | 0.8 | 0.1–2.0 | 丢靶后保持多久 |
| `max_yaw_rate` | 1.5 | 0.2–3.0 | 硬限速 |
| `max_pitch_rate` | 0.9 | 0.2–2.0 | 硬限速 |

## 4. 什么时候**不要**用调参，去修机构

* 需要的偏置 > 5°：那不是摩擦轮偏移，是装配/标定坏了（或相机-炮口外参错），
  继续加偏置会让有效视场变差。
* 弹着**散布**（不是整体偏移）变大：摩擦轮磨损、弹丸一致性差——调参救不了散布。
* 每次开机偏置都不一样：反馈零位/编码器零位问题，先修零位。

## 5. 与训练的关系（为什么这样设计是安全的）

* 训练里 `aim_bias` 对应的物理量已经被 DR 随机化（炮口偏移 0.06–0.20 m、光轴失配 ±0.03 rad、
  以及南理 EKF 的中心/半径/转速估计误差）——**策略学到的是"在偏置存在时仍然闭环收敛"**，
  而不是"假设偏置为零"。所以现场加偏置不会让策略失稳。
* 反过来，DR **不可能**覆盖"这一台车今天的具体偏移值"，因为它是一个常数：
  随机化只会让策略对它保持鲁棒，只有现场 trim 能让弹着点回到中心。

## 6. 验证

```bash
# 参数合法性与热加载
.venv-isaaclab\Scripts\python.exe -m unittest discover -s isaac\autoaim\tests -p "test_autoaim_tuning.py"
# 全量回归（含部署链契约）
.venv-isaaclab\Scripts\python.exe -m unittest discover -s isaac\autoaim\tests
```
