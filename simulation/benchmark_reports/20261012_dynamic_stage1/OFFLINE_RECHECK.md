# 离线重算与跨机复现

## 原始记录的离线复查

此流程恢复已保存证据并重算报告，不重新仿真。取得 `EVIDENCE_ARCHIVES.json` 所列六个 pair 的日志 ZIP 和全部 PNG 分卷，保留原文件名，放入 `downloaded_archives/`。无需为了离线复查下载旧源码 ZIP。使用 Python 3.10+：

```sh
python restore_dynamic_evidence.py --index EVIDENCE_ARCHIVES.json \
  --archives ./downloaded_archives \
  --case dynamic_stage1_01_constant_3.5m_s131071 \
  --case dynamic_stage1_02_sine_nonreversing_3.5m_s131071 \
  --case dynamic_stage1_03_sine_reversing_3.5m_s131071 \
  --case dynamic_stage1_04_alternating_plate_heights_3.5m_s131071 \
  --case dynamic_stage1_05_whole_target_vertical_sine_3.5m_s131071 \
  --case dynamic_stage1_06_combined_3.5m_s131071 \
  --output ./restored_evidence
```

输出必须是不存在的新目录。恢复器逐 ZIP 和成员核对 SHA256、原始字节、两源 case/summary/PNG 绑定与稀疏 frame_id 集合。具体边界见 `RESTORE_EVIDENCE.md`。它不解码图片、不改 actor 中历史 image.path。

在独立的只读记录上下文中准备原历史锁和计划，复制最终终态记录：

```sh
mkdir -p record_only_context/runtime/registration record_only_context/registration
cp restored_evidence/archived_identity/dynamic_stage1_01_constant_3.5m_s131071/identity/runtime/registration/EXECUTION_LOCK.json record_only_context/runtime/registration/
cp DYNAMIC_STAGE1_PLAN.json record_only_context/registration/
cp TERMINAL_PROGRESS.json restored_evidence/formal_results/PROGRESS.json
python summarize_dynamic_stage1.py --stage ./record_only_context \
  --results ./restored_evidence/formal_results --out ./RECHECKED_RESULTS.json
python -c 'import json; assert json.load(open("RESULTS.json")) == json.load(open("RECHECKED_RESULTS.json")); print("All registered result fields match")'
```

`record_only_context` 只用于查验历史数据，不能用于新闭环运行。此聚合器核原始事件文件哈希、审计通过状态、终态记录、源/场景/锁绑定和删失语义；不重新执行独立 UID 裁判推导。该推导及原始 PNG 解码检查属于已发布动态入口的完整审计，需恢复其公开说明列出的外部依赖。不能把聚合一致性当成物理模型或相机真实性证明。

## 测试入口

只依赖标准库的恢复器测试：

```sh
python -m unittest -v test_restore_dynamic_evidence
```

聚合器反例测试依赖完整已有 stage 和其 pair1 证据；可显式设置位置，测试只改临时副本：

```sh
DYNAMIC_STAGE=/path/to/complete/autoaim-dynamic-benchmark-stage1 python -m unittest -v test_summary_completeness
DYNAMIC_STAGE=/path/to/complete/autoaim-dynamic-benchmark-stage1 python check_censor_boundary.py
```

其中删失边界脚本还需完整 stage 的 `runtime/benchmark/scoring.py` 和 `SOURCE_SNAPSHOT.json`。仅聚合器测试可给 `DYNAMIC_STAGE` 使用上面的 `record_only_context`，前提是另外把已恢复的 `formal_results` 复制到该上下文对应路径。不能仅靠几份结果 JSON 运行这些归档完整性测试。

## 重新构建和闭环运行

完整构建/运行步骤以源码 commit `42524b971b3f89ab4554c961cf4cf96a066d0ac4` 的 `simulation/dynamic_armor_stage1/README.md`、`EXTERNAL_FILES.json` 和冻结入口为准。报告仅是增量，克隆报告不等于取得完整基础源码、权重与已授权素材。按档名/SHA 获取基础源码归档，官方模型及依赖获取方式在其构建/bootstrap 入口中。先使用 fresh 输出、准备基础版本，再生成本机 source snapshot、完成四次 native 资格与本机 execution lock，最后运行已注册六个 pair。

原机器的历史锁、二进制 SHA 及绝对路径只证明原运行身份，不能冒充新机已完成资格。已有结果不能直接当作可跳过资格的缓存。同机两次重复已通过精确功能事件比对；尚未进行跨硬件重跑。跨硬件推理/光栅化的数值差异可能进一步改变闭环轨迹，必须保留实际偏差、重新审计，并预先明确允许的数值容差和统计验收，不能保证逐位或逐发相同。

## 本次实际离线验收

已在全新输出目录恢复六对共 10,812 张原始 PNG 和完整事件归档，然后严格按上面的历史记录上下文步骤重新聚合。所有结果字段及 RESULTS.json 的完整字节 SHA256 均相同，见 OFFLINE_RECHECK_RESULT.json。恢复器 34 项标准库单测通过，另真实 pair1 加四次 native 资格恢复验证了 2,809 文件、2,670 PNG 的原始字节。此处验收不重新运行模型或仿真，也不替代跨硬件验证。
