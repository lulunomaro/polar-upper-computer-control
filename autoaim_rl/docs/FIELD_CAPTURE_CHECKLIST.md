# 下一次实车采集清单（§30 标定用）

目标：采集**能标定 DR 轴**的数据。2026-09-22..24 那批 136 份 CSV 只标定出了 **7 条轴里的 1 条**
（丢检率），另外 6 条各有**结构性**原因——都是采集时便宜、事后无法补救的。

**先看工具，再看本文**：

```powershell
cd autoaim_rl
python scripts/check_capture_sufficiency.py --trial <trial_dir>
# 逐轴输出"可标定/不可标定 + 原因"，退出码 2 表示一条都标不了
```

它读来源声明 `capture.json`：默认在同目录找，也可用 `--manifest` 指定。归档那份放在
`autoaim_rl/evaluation/reports/capture_autoaim_20260924_10px_kp18_22.json`（因为本仓库把
`build_artifacts/` 设为 git-ignore），可直接当模板。

## 必须做的三件事（对应 6 条缺失轴）

| # | 要做什么 | 解锁 | 为什么非它不可 |
|---|---|---|---|
| 1 | **让发射控制节点运行**（低射速打靶即可） | 火力延迟、弹速、散布 | 归档里 `export_*.csv` 没有任何 speed/delay/impact/muzzle 列——发射节点没跑，事件根本不存在 |
| 2 | **在采集里写上"标定过的曝光时间戳"**，且与 IMU **同一主机时钟** | 视觉延迟 | 归档只有 bag 接收时间；README 明确说部分 `exposure_ns` 是接收时间占位值。单一时钟算不出延迟 |
| 3 | **记一份速度或力矩指令**（不是只有位置指令） | 电机速率增益 | 系统下发的是角度（`cmd_yaw`），把它差分当"速度指令"会被量化与抖动淹没：实测均值 0.148、标准差 2.35，纯噪声 |

## 两个已经踩过的坑（别重复）

1. **`/sentry/autoaim_out` 是 RMCS executor 心跳，不是相机**。它跑 100 Hz，所以"帧率"看起来干净漂亮
   （9.996 ms），但**不能**拿去标 `perception.update_hz`。检查器现在会拒收，除非 `capture.json` 里声明
   `frame_stream.source == "camera"`。
2. **位置指令差分 ≠ 速度指令**（同上第 3 条）。检查器会用"均值是否大于两倍标准差"直接拒收这类噪声，
   哪怕样本数有 5518 条。

## 要做成什么样才算够

- 一轮**同时**满足上面三条，加上原有的丢检/有效性标记 → 7 条轴里能标 **5 条**（丢检、帧率、延迟、
  火力延迟+弹速+散布各算一条）。
- 每轮配一份来源声明（模板见
  `autoaim_rl/evaluation/reports/capture_autoaim_20260924_10px_kp18_22.json`），
  放在未忽略的目录里并以 `--manifest` 指过去。
- 采完立刻跑一次检查器，当场判断，别等回到工位才发现少了一列。

## 已有数据能标什么（已跑）

`autoaim_20260924_10px_kp18_22`：**1/7**。唯一标定到的是
`perception.far_dropout_p` / `blur_dropout_p`：当前 `{0, 0.25, assumed}` → 实测 **`{0, 0.179}`**。
详见 `evaluation/reports/DR_CALIBRATION_REAL_20260924.md`。