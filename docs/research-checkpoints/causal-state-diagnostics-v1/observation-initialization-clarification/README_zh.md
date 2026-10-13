# 初始化计数口径更正

旧评价文件 accepted_initializations=1 仅统计外显 model_initialization，漏掉同 instance 内部成功重初始化。不能将其说成“没有额外重初始化”。

原候选在控制时间8.53s的第209次实际commit明确为reinit_zero_accepted_corrections：basis变2，update_count=0，omega从−1.6685532664变0，theta从−0.0237824392变3.0130517753。这是滤波器生命周期真实不连续，不只是规约改名。

其他同reason的试探未提交，必须与这次实际提交分开。原tracking输出位仍逐项等于T2，可同时成立；它不能证明内部模型未重建，也不能据此声称已真实脱锁。

本更正不改原SOURCE_FREEZE、评价、原始日志或预注册失败结论。当前仍是晋级证据不足。后续跨basis评价必须保留重置瞬态和模型身份不确定，不能每次用GT重新对齐抹去跳变。
