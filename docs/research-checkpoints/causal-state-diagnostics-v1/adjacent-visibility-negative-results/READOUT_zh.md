# 邻板可见性恢复：固定规则失败，未采用

本候选以原 T2 的离散 Q、均值模型、观测与开火逻辑为基线。没有混入连续 Q 或 .eval 修复。设计 REV02 已预先独审。

结论：规则在要求修复的 2.34 秒例子上失败，原 T2 保留。没有性能提升资格。

- 1293 条新机制检查、原 33 helper 检查通过；三版本各原 recorded17、lifecycle90 通过。
- 固定镜像/上下反序会真正产生邻板试算，但不提交；120°合法变化结果同 T2；42 项前置比较通过。
- 原 18 条数学轨迹 6498 帧、6480 次校正，候选/隔离/独立 T2 的完整状态、P、计数、缓存、Addition 逐字节相同。34 次可恢复试算，0 次新提交。T1 四条合法反转仍在第187帧恢复。旧1406精度断言失败和2次readiness_false原样保留，不能把进程退出0称为精度通过。
- 开发03的新增纯日志 T2 与隔离各2501请求、21响应字段和原T2字节相同，检测推理0；完整state/P与既有causal事件通过预声明日志差异门。
- 2.34秒先验允许恢复。原板2校正后残差代价73.7056、运动代价247.6964，omega=5.8821，观测不一致。新邻板3校正后观测一致、omega=1.4453，但后验朝向83.2919°，仅一根灯条可见，没有通过原70°完整正面约束。它未进入合法评分池。事后只读重算的残差11.3393、运动12.7977不是可替代几何门的依据。

按预注册机制E早停。后6条隔离验证和7条候选表现轨迹均未运行；未使用未运行轨迹声称全回归通过，未修改角度门/权重/迭代规则。没有新增渲染、物理、PNG推理或硬件部署。

## 构建与失败原件

实际3个RobotModel TU，baseline18.461秒、candidate19.168秒、isolation18.995秒。第三个仅原T2完整状态/P日志，经父级明确批准；其21字段与causal原件完全一致。其余对象复用，native O2模型没有sanitizer，旧fixture/geometry部分有，不能称全栈sanitizer通过。

新micro fixture初稿使用Eigen惰性表达式引用临时对象，导致baseline种子观测为空、初始化失败，candidate未执行。保留micro_main_initial.cpp、prerequisites/micro_baseline与初次输出。修订只显式求值为Vector3d，未改场景；单独重编fixture，3个模型对象未变。旧 IMPLEMENTATION_SEAL 的 micro_main.cpp 哈希对应现 micro_main_initial.cpp，详见 SEAL_HISTORY.json；旧seal并非当前所有文件匹配的声明。

## 复现

先在本地已有授权依赖工作区复制本阶段到新的不存在目录，所有输出采用新路径，不能覆盖这些原件。build.py 记录全部命令与对象/动态库SHA；INITIAL build.py复现初稿，需要应用 MICRO_FIXTURE_REV02 与 run_prerequisites_rev02 才是修正后的fixture。源码/脚本/错误日志均封存，冻结检查 verify_frozen.py 只读不运行算法。

资格顺序：helper/micro/recorded/lifecycle → 原18motion与完整隔离比较 → replay_isolation.py。最后脚本因机制E失败正常以exit2早停。explain_failure.py 只从既有日志重建2D投影与代价，不包含GT。

GT仅用于先前问题定位或数学轨迹评价，选择器不读取GT。本阶段不声称完整物理板身份、闭环命中或部署资格。任何后续非线性分析属于另一个独立阶段。
