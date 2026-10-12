# T3B 固定输入与正式构建增量

截至本检查点：算法层独审只允许原 case03 反转及 case05 升降两局受控反馈评估。尚无 T3B 新闭环成绩；正式 actor 的输入等价、外层资格与启动锁由执行验证另行完成。

## 固定图像结果

原 T2 三流，每流 baseline/isolation/candidate 各 2,501 tick，共 22,509 tick。baseline 和强制原输出 isolation 的全部 21 原生字段与原 T2 精确相同。候选只改变 2,294 次成功边界试算的 direction / robot_center / should_shoot：反转 901、升降 939、组合 454，其余 18 个可见字段精确不变。candidate/isolation 的辅助试算事件逐对象相同，全部未尝试及失败试算保持完整原输出。

实际成功 aim 事件共 7,196。辅助失败仅 7 次：5 次无积分格入射区间、2 次背面；五次求解硬上限保持。这里复用的是无 transaction 日志宏的正式 T2 RobotModel 对象，因此不声称本轮逐 state/P 日志一致。结构证据是完全相同的模型对象/输入、只预测 clone、preserve-original 响应完整相同及其余18个可见字段相同。

固定原相机/原云台姿态下，should_shoot=true tick 分别为：反转 516→339、升降456→294、组合397→360。这不是新的发射数或命中率，候选云台尚未在闭环中跟随新指向。

## 离线耗时

在同一机器、相同输入的单次顺序运行中，只包围成功 FireController::aim 计算，日志写出在计时之后。单位为微秒：

- 反转：T2均值29.352、T3B均值41.517；候选p99 130.526、最大928.328。
- 升降：T2均值29.589、T3B均值39.747；候选p99 112.600、最大589.908。
- 组合：T2均值27.914、T3B均值33.141；候选p99 96.112、最大904.241。

这是离线分布，受调度和其他进程影响；不是专用核最坏执行时间、整个 detector/control 延迟，也不是实机实时保证。完整分支分布和同tick差值在 FIXED_REPLAY_ANALYSIS.json。

## 条件轨迹的负面边界

全部原首生112发，在原枪口原点、原发射时刻、原枪口速度和原碰撞截止时刻上，只替换指向作事后分析。改变指向的反转12发中11发、升降23发中14发、组合6发中5发，最近物理装甲间隙增大。因此没有证据宣称固定原轨迹上的普遍几何改善。

这些新指向在原决策时刻多数本来不会开火；原车身碰撞截止也可能截断另一方向后续的到板过程。此分析不生成新发射/UID/碰撞，不是反事实伤害评分，也不能单独证明闭环失败。它保留了反转机会损失和高动态跟随风险，限定反馈评估必须观察而不能事后删掉。

## 正式 actor

正式 binary SHA256：8bef53f30e09a5349ce0811c55e7eb0c164b10a9d203ab065ef6d0ed135f3ca3。FORMAL_BUILD_MANIFEST.json SHA256：538797a7bccb0b15f594597d5166a2b9bee3c5cebde0a3c222e0db26893259b3。

只重编 fire_control.cpp 和 trajectory_solution.cpp；incoming_intercept.hpp 为新增头文件，trajectory_solution.hpp 仅追加只读方法声明。复用正式 T2 RobotModel 对象及原 wrapper/detector/其余对象，不称全量 clean build。无 TRACE / PRESERVE_ORIGINAL / DIAGNOSTIC 宏。原动态库相对布局必须保持。初次构建成功后清单按错误文件名寻找 robot 对象而触发 StopIteration，未写清单；失败脚本/log保留，按原 compile -o 的精确对象映射修正后重建，binary SHA保持相同。

独审：T3B_FIXED_REPLAY_REVIEW.json 及 T3B_ALGORITHM_SIGNOFF.json（后者 SHA971080d83df867f93febd8746c0514041543b6f603c400c7bae391f957068a1c）。正式 actor/outer 资格不是该算法签收的替代项。源码四文件已冻结，不依据后续成绩改写。
