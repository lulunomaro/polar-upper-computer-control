# nuc_bringup —— 把 RL 自瞄跑在哨兵 NUC 上的上线脚本

> ⚠️ **这套东西试验失败，不要接到云台上。** 失败原因与改造方向见
> [`../docs/AUTOAIM_RL_NUC_TRIAL_20260923.md`](../docs/AUTOAIM_RL_NUC_TRIAL_20260923.md)。

## 为什么需要这一层

`sim2real/autoaim_pipeline.py` 是照 `onnxruntime` 写的，但哨兵 NUC 的 `aa_cam` 容器里
**没有 onnxruntime**（现场网络装不动），而它本来就带 **OpenVINO 2025.2 + iGPU**。
`ov_ort.py` 用 OpenVINO 顶替了 onnxruntime 的那几个 API，检测器和策略都跑在 iGPU 上。

## 文件

| 文件 | 作用 |
|---|---|
| `ov_ort.py` | `onnxruntime.InferenceSession` 的 OpenVINO 替身（复用设备输入张量） |
| `rl_autoaim_node.py` | 上线节点：RTSP → RL 链 → `/sentry/command`，含 100 Hz CSV trace |

## 前提（NUC 上）

1. `sentry_msgs` 要在 `aa_cam` 容器里可见（自瞄容器原本只有 `rmcs_msgs`）：
   ```bash
   # 把 sentry-rmcs 的 sentry_msgs 源码放进 aa_cam 的 /ws/src 后编一次（约 21 s）
   docker exec aa_cam bash -lc 'cd /ws && source /opt/ros/jazzy/setup.bash && \
     colcon build --merge-install --packages-select sentry_msgs'
   ```
2. 把本目录的 `autoaim_rl` 放到容器的 `/tmp/rl_aa/`，并保证：
   * `/tmp/rl_aa/sim2real/autoaim_pipeline.py`
   * `/tmp/rl_aa/deploy/autoaim_actor_isaac_rl_v13.onnx`
3. **先停掉原来的自瞄桥**（否则两个发布者抢 `/sentry/command`）：
   ```bash
   docker exec sentry-rmcs bash -lc 'pkill -f autoaim_bridge.py'
   ```

## 跑

```bash
docker exec aa_cam bash -lc '
  rm -f /tmp/rl_aa/stop
  nohup bash -lc "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
    exec python3 -B -u /tmp/rl_aa/rl_autoaim_node.py" > /tmp/rl_aa/node.log 2>&1 &'
```

100 Hz trace：`/tmp/rl_aa/trace.csv`（列见节点里的 `CSV_COLUMNS`）

## 停

```bash
# 软停：停止发布 -> 云台 0.3s 超时自动进搜索
docker exec aa_cam bash -lc 'touch /tmp/rl_aa/stop'
# 硬停
docker exec aa_cam bash -lc 'pkill -f rl_autoaim_node.py'
# 彻底落闸
docker exec sentry-rmcs bash -lc 'source /opt/sentry_ws/install/setup.bash && \
  ros2 param set /gimbal_controller enable_output false && \
  ros2 param set /gimbal_controller bench_no_rc false && \
  ros2 param set /gimbal_controller bench_sw_sc -1'
```

## 改代码时的两个坑（都踩过）

1. **`.pyc` 缓存**：容器里 `docker cp` 覆盖 `.py` 后仍可能跑旧字节码
   → 用 `python3 -B`，或 `find /tmp/rl_aa -name __pycache__ -exec rm -rf {} +`。
2. **日志句柄**：旧进程不退出时 `> node.log` 不会截断，看到的是旧进程的输出
   → 重启前先 `pkill -9` 并确认进程已消失。
