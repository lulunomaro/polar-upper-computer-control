# 协方差对称化一行实际修复候选

## 改动与身份

本独立候选只把 T2 RobotModel 中的原地平均改为显式临时求值：

    posterior_covariance = (0.5 * (posterior_covariance + posterior_covariance.transpose())).eval();

SOURCE_ONLY.patch 只有这一行。没有修改 Q、预测模型、关联策略、阈值或开火逻辑。
association_transaction.hpp 是原字节依赖，不是新改动。默认生产、已冻结演员和原分支
均未被替换。本目录用于授权私有研究分支保存，由独立审查后决定下一步。

本次对照必须准确称为“T2 RobotModel 修复，在原 T3B 其余对象组合上的数值资格”。
基线模型对象与原 T3B 使用的 T2 candidate.o 字节相同：7d92b1f9…6805d。
其余 wrapper、tracker、T3B fire/trajectory、配置、OpenVINO 模型和数值输入两边相同。
不能把它说成已经跑了整套 T2 图像回归或新的 T3B 闭环。

只新编译这个 RobotModel TU 一次，18.256 s；另两个链接复用全部现有对象。
候选对象 SHA256：187e402f2d350ec90720c32a6ea22eb1130c7dfd598f0bfda491df1653bf32b4。
全部命令、链接对象与二进制身份见 BUILD_MANIFEST.json。

## 实际资格结果

- 基线与候选各运行现有完整 90 项 RobotModel lifecycle，均通过。
- 原舍入微型反例再次通过：旧表达式留下 4.44e-16 不对称，显式临时结果对称。
- 复用刚捕获并验证过的实际 T3B case03 的 900 帧测量数据与 2501 原请求，两边
  各一次完整纯数值回放。新检测调用均为 0，没有渲染和物理运行。
  原 PNG 仅由既有 wrapper 解码取尺寸，未执行检测推理。
- 数值基线与对应原图演员，除了提前声明的 runner_identity、detector_executed、
  inference_calls 三个协议字段，其余 18 字段逐位、类型和值完全一致。
  没有挪用更早的 combined 轨迹。
- 基线与候选的全部 21 字段都做了比较，包括浮点 IEEE 位模式/十六进制表示。
  2254/2501 条响应的 direction 和 robot_center 出现数值差异。
  最大单分量差分别为 1.7431302395953807e-7 和 1.0695725753961938e-6 m。
  不把累计到此量级的差异简单抹成“零差异”。
- 2389 次 tracking 输出与全部 409 个 should_shoot=true 建议逐次不变；
  2092 个 false→false、409 个 true→true，没有开火布尔翻转。
  这是固定请求下的建议，不是 409 发实际弹丸，也不是新的命中数。
- 结构化诊断事件两边各 3289 条，2815 对含浮点差异；所有已记录离散选择/非数值
  字段不变。完整诊断叶级差异保留，没有仅挑选低风险字段展示。
- 所有输入 hash 不变。基线/候选运行耗时约 12.71/12.42 s，只作执行记录，
  不把这两次离线耗时用于吞吐或实时性能结论。

这修复了一个确定的 Eigen 求值问题，尚无新的跟踪准确率、反转击杀或闭环性能资格。
舍入问题仍不能认定为 T3B 反转退化根因。没有据此启用历史可信门或其他新算法。

## 证据与复现

CONTRACT.md、PRECOMPILE_SEAL.json、PRE_REPLAY_SEAL.json 均在对应执行前保存。
UNIT_RESULT.json、RESULT.json 是完整结果。ALL_NATIVE_DIFFERENCES.jsonl 与
ALL_DIAGNOSTIC_DIFFERENCES.jsonl 保留所有差异；每条浮点变化记录原值、新值和 hex。
压缩副本用于小型私有 Git/附件交付，原文仍留原工作区。SOURCE_FREEZE.json 同时记录
压缩与原文身份，可用 verify_frozen.py 只读检查，不需要重跑模型。

`build_candidate.py` / `run_units.py` / `replay_compare.py` 是本地历史复现脚本。
需要清单里的原工作区对象、配置、原测量和原 PNG，并非自包含的便携发行包。
输出均应在不存在的新目录，不能通过清空或覆盖本证据目录重跑。
运行完整模型前先核依赖；本包不含第三方库、模型、图片或二进制。
只在当前授权私有资料范围使用测量/自身传感器数据，不发布到公共仓库。

生命周期夹具/几何对象带原有局部 ASan/UBSan，候选模型对象未做 sanitizer 编译，
不能声称全链 sanitizer 资格。下一步仅为独立审查与阶段保存，停止在本修复范围。
