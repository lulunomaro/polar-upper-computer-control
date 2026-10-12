# 观测条件可见性新方案：仅前置资格，等待新真实数据核对

本阶段是独立新规则，旧70°后验规则的失败和单帧重线性化负结果仍保留。原T2预测70°/90°枚举、成熟prior入口、邻板范围、Pareto双代价/唯一赢家及完整回退均未改；只为新增恢复分支检查当前完整四角和实际后验正面半空间、原0.1m投影边界、角点顺序与非退化、原score来源、两根灯条唯一且完整接受。

没有引入GT、IEKF、连续Q、两帧加速度、火控门限或判定范围修改。候选未部署。

## 已跑

- 新helper224检查：固定正负0°至89.9°完整侧视允许，90°及背面拒绝；镜像、反序、缺角、单灯、重复对应、低置信及原深度边界覆盖。
- candidate/isolation各原recorded17、lifecycle90通过，42微轨迹边界比较通过；另外6组原始float文本完整状态/causal比较保留signed-zero等低位。
- 18条已有数学运动轨迹，每版6498帧、6480校正。候选与隔离的完整state/P/Q/R、相机、几何缓存、Addition和计数与独立原T2逐字节相同；causal仅预声明候选池计数/额外试探日志不同。
- 34帧进入恢复，36个额外试探，0次额外提交。T1四例均仍第187帧恢复，185误差与181..216 readiness完全相同。
- 原1406精度断言失败、2次readiness_false原样保留。退出0与无退化不是精度或反转性能改善。

## 未跑及停止点

用户要求优先查看最新Git真实数据。按父级最新指示，完成已封2TU/前置资格后暂停。七条原测量native表现、七条完整native隔离资格、本规则在2.34秒例子的实际native行为均未运行；不能借旧70规则或单帧解析预测这些结果，也不能宣称这一方案修复反转失准。原冻结输入/哨兵外参保持原样，没有把最新小云台参数套入本轮。

## 身份与复现

实际只编译两个RobotModel TU；其它wrapper、fire、geometry和fixture对象复用。独立T2日志模型及原输出来自上一冻结阶段，经BASELINE_FROZEN_IDENTITY_CHECK按已冻结原件SHA再核，不是新候选自称基线。

首次candidate编译成功，但构建脚本误把link最后一个参数当输出位置，链接失败。保留build_native_initial.py和错误日志，修复仅按-o参数定位，复用已编candidate.o；再编isolation。LINK_FAILURE_NOTE与两个precompile seal保留全过程。新fresh入口build_native.py正确；resume_build.py仅复用本次中断对象。

冻结配置身份为CONFIG_IDENTITY记录的YAML SHA0303337e...，脚本实际解析min_confidence0.5及score_threshold0.7、转换成原detector float值并核generated hex常量。这个新置信门限仅继承此冻结pipeline，RobotModel没有通用detector阈值接口，不能把它当通用部署配置。未来任何native replay必须逐次核同一YAML/数值身份。

CONFIG_IDENTITY.source_files曾记录补充两灯唯一对应测试之前的helper；精确旧原件在history，CONFIG_SOURCE_HISTORY说明映射。实际受测代码以HELPER_SOURCE_SEAL、IMPLEMENTATION_SEAL为准。没有覆盖旧seal或用新版假冒已封原件。

复现须选新目录/新输出路径，不覆盖已保存文件；现有脚本的大部分输出open(x)会拒绝覆盖，但进度JSON会更新。先核前置契约，再运行run_helper.py、build_native.py、run_prerequisites.py。基底依赖和已有原始fixture对象由各manifest明确引用；这不是可脱离依赖的完整发布包。

source/helper主要源码保留逐项hash；可重建.o/bin不入发布清单。大JSONL采用确定性gzip、按原始内容SHA去重，RAW_GZIP_EQUIVALENCE逐条声明原逻辑路径与可还原字节。没有删除原始本地日志。

## 仍有的边界

ULP区间只证明浮点次序/凸性可判，不证明像素定位置信或无遮挡。DTO没有遮挡标志时，伪造的相同完整四角无法从几何中神奇识别。正面半空间并非真实曲面可见性定理。旧物理板身份/04全轨迹phase资格缺口仍在。下一步需先核用户新真实数据的模型、时间/相机/轴向与可用记录，再由父级决定是否继续既定无推理对照。
