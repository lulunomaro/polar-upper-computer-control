# 中心等待 pitch：源码与测试交付边界

本增量是已见缺陷后的诊断修复回归，不是 blind / heldout 结果，也不是整包部署建议。

## 生产变更身份

07 的三个生产文件严格等同于已独立审查的双侧低弧候选，未为本交付修改逻辑：

- `src/module/fire_control/center_intercept.hpp`
- `src/module/fire_control/trajectory_solution.hpp`
- `src/module/fire_control/trajectory_solution.cpp`

原生产 patch SHA-256：
`1a118b84a19b47399ca145f3d03581a073e08886b4e34b5650d7f2bf98e8f522`。

中心等待仍对预测中心给出 yaw，仅修正同一预测装甲径向竖面的 pitch。保留 0.07 m / 0.04 m 原发射窗、实测射线门、标定各加一次及原时序；失败、不可达、边界、非有限值和耗尽继续拒发。固定 ±1e-5 rad 双侧斜率检查只是保守局部低弧判据，不是全局唯一根证明。枪口 0.38 m 为测试 fixture，不能用作未知硬件默认值。

08 只增加四份测试源、更新标准与 standalone CMake 注册及文档，没有生产逻辑修改。旧 helper、其余安全测试、连续性和标准包 model-shape 注册均保留。

## 为何显式替换旧 center 入口

旧 `center_intercept_test.cpp` 原样保留。它提供独立 XYZ 前向积分 oracle 和原有契约；其 main 中的 `test_planned_front_crossing()` 刻意要求“中心高度轨迹在前板保留旧高度误差/旧时间”，正是本次修复改变的预期，不能声称在新逻辑下原样通过。

新的 `center_pitch_test.cpp` 通过 `CENTER_INTERCEPT_NO_MAIN` include 原 helper，仍执行 `test_optional_config`、`test_nonfinite_inputs`、`test_trajectory`、`test_sweep` 和 `test_future_not_arrived`。仅用 360 个上下目标、正反转/静态、不同距离/半径/枪口偏移的矫正高度与接触时间正例替代旧 planned-front 预期，另增固定 yaw 平面、冻结反例、双根/切点/pitch 边界和耗尽契约。`run_center_intercept_test_suite()` 和旧 planned-front 函数仍在源码，未伪称执行。

因此，标准包的 `test_center_intercept` 注册明确替换为 `test_center_pitch`；standalone 的 `center_intercept` 注册明确替换为 `center_pitch`。这不是静默删测试，也不把旧测试标成“预期失败”以制造通过。

## 四份新增源码及实际入口

- `center_pitch_test.cpp`：标准 `test_center_pitch` / standalone `center_pitch`，更新中心等待高度/时间契约，并保留上述旧安全契约。
- `center_pitch_measured_test.cpp`：标准 `test_center_pitch_measured` / standalone `center_pitch_measured`，交替高低板、枪口 XYZ、标定和测量联合误差矩阵。oracle 的 20 µm 数值比较裕量沿用旧套件，生产门仍为 0.07 m / 0.04 m，不能将它描述为零数值裕量证明。
- `center_pitch_regression_test.cpp`：标准 `test_center_pitch_regression_candidate --fixed` / standalone `center_pitch_regression_candidate --fixed`。仅在本候选上验证修正后的正例和旧测量 pitch 的拒发反例。源码中的 `--before` 分支只适合真正链接旧生产源码的独立基线构建；本包不注册或构建伪基线。
- `center_pitch_unchanged_test.cpp`：标准 `test_center_pitch_unchanged_candidate` / standalone `center_pitch_unchanged_candidate`，只构建完整输出导出工具，不注册为 CTest。单独运行只能生成候选行，不能证明前后相同。必须与真实独立旧源码的同输入输出比较才有差分结论。

## standalone 的 12 项 CTest

从旧 10 项保留 9 项：

1. `observation_event`
2. `tracker_observation`
3. `tracker_failed_correction`
4. `outpost_correction_contract`
5. `model_observation_contract`
6. `control_safety`
7. `degraded_alignment --expect-safe`
8. `measured_ray_gate --expect-fixed`
9. `tracker_single_observation`

旧 `center_intercept` 被 `center_pitch` 替代，再新增 `center_pitch_measured`、`center_pitch_regression_candidate --fixed`，共 12 项。另有上文 build-only 的 `center_pitch_unchanged_candidate`，总共 13 个 executable target。

标准包原 `test_tracker_single_observation`、`test_config_model_shape` 和全部其他注册原样保留。model-shape 需要已有 OpenVINO 与模型元数据；不在这个无模型 standalone 的 12 项中，也不把它的历史独立验证混入 12 项。标准包仍要求其原 ROS / ament / OpenVINO 环境，当前交付不伪称已经完整构建。

## 可复现入口

在包根目录、已安装 CMake >=3.22 / GCC14 等 C++23 编译器 / Eigen3 / OpenCV core、imgproc、calib3d、features2d、flann / yaml-cpp / POSIX threads 的 Linux 环境中：

```sh
cmake -S test/standalone_contracts -B build-contracts -DENABLE_SANITIZERS=ON
cmake --build build-contracts --parallel 1
ctest --test-dir build-contracts --output-on-failure -j1
```

这三步是实际构建验收命令。CMake 静态脚本检查不等于执行了它们。仅在共享云 CPU 资源排程批准后执行；依赖不存在时报告缺项，不下载或安装。若使用非系统已安装前缀，可显式设置 `-DCMAKE_PREFIX_PATH=/your/installed/prefix` 与运行库路径。

入口只由本包相对位置计算源码、测试和 logging-only shim 路径；不引用任何外部 `.o`、冻结 worktree 或私有构建目录。全部生产目标从源码重建，保留真实 steady_clock；没有 clock shim、模拟 actor、plant、ONNX 推理、模型下载或渲染。shim 只替代 ROS 日志、ok 与参数异常类型。

## 已保存证据与本交付验收状态分开

历史候选工作目录已保存真实旧/新 FireController 对照：相同合成输入，旧版 shoot=false、竖误差约 +0.045258865916 m，新版 shoot=true、约 +0.000001462894 m，yaw 都为 0。还有 10,368 条非目标支路/实测射线完整输出逐字节相同；独立审查另有 3,456 条相同记录。本地准备工作区的 `evidence/` 保留小型原始日志、摘要和源文件哈希，不复制大 CSV；这些原始审计材料不随最终用户补丁包整目录外发。它们是既有独立实验的保存证据，绝不冒充本新包运行或 candidate-only 基线比较。

本包的准备阶段仅作源码逐字节一致性、patch 干跑、CMake 静态注册与完整清单检查。新包干净编译、sanitizer 和 12 项执行结果须另看对应的脱敏验收摘要；未执行时不能称“12/12 通过”。父任务另行运行的诊断闭环不由这份静态交付报告宣布。

已知代价：历史配对完整 aim 的 thread CPU p95 从 519.840 µs 增到 654.170 µs，新版 36/10,240 样本超过 1 ms。共享云 CPU 测量不是实机保证；硬件外参、云台动态、曝光姿态到当前枪口姿态、ROS 全链和整机 1 kHz 均未验证。不建议整包部署。


## 对外材料范围

本地准备工作区含带绝对路径的原始验证日志、历史快照和环境辅助脚本，不可整目录原样分享。最终对外仅选择 07/08 patch、相对路径文件清单、用户说明和脱敏验收摘要；历史基线与新版执行状态仍分别标注。该材料范围不表示已经发布或上传。
