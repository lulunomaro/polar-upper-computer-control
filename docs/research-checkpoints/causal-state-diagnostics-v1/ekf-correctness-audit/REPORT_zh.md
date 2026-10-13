# EKF 实现正确性限定检查

## 结论

发现一处确定、影响量级很小的继承实现问题：协方差对称化表达式在 Eigen 中
自引用转置赋值，没有强制临时求值，不能确保得到期望的对称平均。
已给一行候选修正与最小反例；没有应用到生产或运行新的自瞄闭环。
没有证据将这个舍入量级问题认定为反转失败根因。

本轮 dt、角度 wrap、非限幅区 F 和当前完整观测 H 的有界检查未发现另一明确
实现错误。Q 按每次 predict 加固定矩阵的行为会随更新频率变化，但与原始固定版本
一致，现有配置未给“每秒连续谱密度”的契约，不能仅凭缺乘 dt 判定 bug 并改参数。

## 明确反例与最小修正

当前 RobotModel 源码第 537 行、原始南理版本第 492 行均为：

    posterior_covariance = 0.5 * (posterior_covariance + posterior_covariance.transpose());

这是原地读写存在交叉依赖的表达式。11×11 微型 Eigen 反例仅给对称位置加入几 ULP
的差异，旧写法输出两个对称元素 1.0000000000000004 与 1.0000000000000009，
留下 4.440892098500626e-16 不对称；用显式临时表达式得到相同的正确平均值：

    posterior_covariance = (0.5 * (posterior_covariance + posterior_covariance.transpose())).eval();

`PROPOSED_SYMMETRY_ONLY.patch` 仅这一行。`covariance_alias_test.cpp` 同时确认旧表达式
反例和新表达式对称，不依赖 assert，使用 -DNDEBUG 也检查。它是表达式级微型测试，
不是已经重编译整条生产 RobotModel 的回归或跟踪性能证明。

既有另三条 T2 固定输入的 covariance 原件也留下微小不对称：最大分别约
7.11e-15、1.33e-15、1.44e-15。它们是另外的既有轨迹，不套到实际 T3B 十发上。
这印证需要避免自引用求值的数值卫生问题，但不证明这些残差导致实际控制错误、
SPD 检查失败或错误命中；不能把它当自瞄已修复。

## 其余检查

- 原始副本身份：Alliance-Algorithm/rmcs_auto_aim_v2，固定 commit
  4f4340956a989b0d3ecd4fbd94b1e72a301293cd。原 RobotModel hash 与当时 SOURCE_MANIFEST
  完全匹配。只比较这个本地版本，没有声称检查最新上游。当前 T2 RobotModel 为
  4e7ac62e766f2f6b045f7cc94be8bc4c590ca1475d64519d2533a462dc1ef75e。
- 时间：使用刚获同轨输出资格的实际 T3B 记录，605 次 predict 的曝光间隔为
  0.025–0.1875 s。每次预测前 theta/omega 等于前次成功状态；预测后 theta 精确等于
  wrap(theta_before+omega_before*dt)，最大误差 0。没有发现这段轨迹的双算 dt、
  相机曝光/控制时间错用或 wrap 越界证据。底层 predict 本身没有独立拒绝所有非法 dt；
  本次已验证路径由时间门约束，不将底层缺防御直接说成已发生的逆序运行。
- F：当前与原始四个 dt 非零位置相同。用角度流形差值在正负 pi 两侧检查非限幅
  CV 状态转移，3025 个导数元素最大误差 3.86e-10。不能把标准角度归一化的数值
  跳跃当欧氏导数使用，再称为 wrap 错误。
- H：把当前 make_observation_jacobian 方法逐字提取到微型测试壳，复用原几何对象，
  用实际 OpenCV 投影做独立有限差分。覆盖 2 个装甲尺寸类别、8 灯条、6 个 theta
  （含 ±pi 附近）、3 组畸变及非零相机旋转/平移。288 个 4×11 矩阵、12672 个元素
  最大绝对误差 4.05e-7 pixel/state-unit，低于固定 1e-3 检验阈值。
  这是当前 H 的数值正确性测试，不是生产观测质量、目标关联或全部病态条件资格。
  原始 pinhole 忽略畸变是此前已修的问题，本轮没有重复修改。
- Q：代码明确每次 predict 加同一个离散 Q，dt=0 也会加。示例总时间 0.1 s，
  一次调用角速度增量方差 0.2，两次 0.05 s 调用合计 0.4，并产生传播交叉项。
  这是已证明的帧率依赖，不是已证明的单位错误。若要改成连续时间 Q，必须另定
  噪声单位和模型契约并重新验证；本轮不调数值。
- 限幅：当前 state 在饱和边界被 clamp，而 F 仍用内部 CV 导数，是近似有界 EKF。
  它并非饱和映射的精确导数；未证明导致本次反转，不擅自改变约束/协方差模型。

## 复现与范围

ALIAS_BUILD.log 保留第一次缺本地 Eigen include 路径的预处理失败。
补现有 deps include 后成功微型构建，见 ALIAS_BUILD_RETRY.log/ALIAS_RESULT.log。
完整 H 微型构建命令、提取方法/几何对象 hash 与耗时在 JACOBIAN_MANIFEST.json。
只编译了微型表达式和 H 测试壳，没有重编译整个 RobotModel，没有推理、渲染、
整局仿真或阈值扫描。

`check_dt_F_Q.py` 和 `compare_local_sources.py` 仅读已有源码/JSON，输出独占创建。
再次运行请在新私有输出目录，不覆盖旧证据。完整工作区依赖需按清单核验，本包
不含第三方库、模型、图片或可执行二进制，不宣称独立干净环境开箱复现。
本次任务到此停止，交主线程决定是否接受这一行修复并安排有限回归。
