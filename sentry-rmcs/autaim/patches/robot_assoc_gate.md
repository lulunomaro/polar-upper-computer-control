# 上游 rmcs_auto_aim_v2 关联门控补丁（2026-09-22）

**改的文件**：`rmcs_ws/src/rmcs_auto_aim_v2/src/module/tracker/model/robot.cpp`
**位置**：`update()` 里 "Step 1: 交叉匹配，找四角点误差和最小的完整装甲板作为锚"

## 为什么改

仿真 s3 的结论：桥侧护栏只能拦住 35.2% 的假目标 episode，要把假目标压到原值的
20~25% 才能让"甩出去"低于 1 次/分钟 —— 必须修上游关联本身。

原代码在四角点交叉匹配里**只取误差和最小者，没有任何阈值**：

```cpp
if (sum >= best_error_sum) continue;
best_error_sum = sum; ... anchor_armor = &armor;
```

任何被检测成装甲板的物体（同色背景物、别的兵种、误检）都能成为锚点，把 EKF
状态拽过去；而 `control_direction` 来自 EKF，于是**连续多帧**输出完全错误的方向
（实测偏 150°+）。检测器的 `min_confidence` 挡不住这种错：**误检的置信度可以很高，
但几何位置完全对不上**。

## 改法（几何门控）

```cpp
constexpr double kMaxCornerErrorRatio = 0.35;   // 四角点 RMS 误差 <= 板宽的 35%

const auto width2 = (armor.tr.x - armor.tl.x) * (armor.tr.x - armor.tl.x) +
                    (armor.tr.y - armor.tl.y) * (armor.tr.y - armor.tl.y);
if (!(width2 > 1.0)) continue;
const auto max_error_sum = 4.0 * kMaxCornerErrorRatio * kMaxCornerErrorRatio * width2;
...
if (!(sum <= max_error_sum)) continue;   // 误差过大 -> 不能当锚
```

含义：真实匹配的四角点误差通常是几个像素；错物体的关联误差是几十~几百像素。
以 100px 板宽为例，允许的 RMS 角点误差 = 35px，错关联（往往 >100px）会被拒绝。

## 还能继续做的（未做）

1. `tracker.cpp:349-360`：重捕时 `predict(dt)` 后直接 `correct(...)`，会复活最多
   `timeout_seconds` 的陈旧状态；应在超时后 `erase`/`reinit` 而不是 predict+correct。
2. 重捕需连续 2~3 帧确认后才允许 `correct`。
