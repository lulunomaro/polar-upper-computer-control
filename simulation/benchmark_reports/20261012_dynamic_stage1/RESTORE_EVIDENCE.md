# 动态阶段 1：原始证据离线恢复器

`restore_dynamic_evidence.py` 只使用 Python 3.10+ 标准库。它把已保存的原始记录和输入 PNG 恢复到一个全新目录，供离线审计和后续输入回放使用。它不联网、不下载、不安装依赖、不执行归档内代码，也不调用 native、模型、渲染器或重新仿真。

## 输入与信任边界

需要用户自己取得的本地 ZIP，以及从独立可信报告取得的 ZIP 文件名/SHA-256 索引。公开索引格式：

```json
{
  "access": "请自行取得报告列出的归档，保存到本地目录",
  "archives": [
    {"file_name": "report-listed-archive.zip", "sha256": "64位小写十六进制SHA256"}
  ]
}
```

索引也兼容打包阶段的数组格式 `[{"filename": "…zip", "sha256": "…"}]`，但其中的 `local_path`、下载地址和其他字段均不会用于定位或取文件。只在 `--archives` 指定目录的直接子文件中查找，不递归搜索。一个文件名同时出现在两个目录会被拒绝。索引允许中文等安全 Unicode ZIP 文件名；仍拒绝路径分隔符、控制字符、Windows 保留名称及 Unicode 规范化/大小写碰撞。ZIP 内成员路径继续使用更严格的可移植路径限制。

SHA-256 校验只能证明字节与外部期望值一致。如果攻击者同时替换归档和期望索引，哈希本身不能证明来源真实性。请从可信报告取得索引，并保持它与待检查 ZIP 独立。

## 常用命令

先验证一个完整正式 pair，不产生恢复目录：

```sh
python restore_dynamic_evidence.py \
  --index EVIDENCE_ARCHIVES.json \
  --archives ./downloaded_archives \
  --case dynamic_stage1_01_constant_3.5m_s131071 \
  --verify-only
```

恢复同一个 pair 和完整 native qualification 四重复组：

```sh
python restore_dynamic_evidence.py \
  --index EVIDENCE_ARCHIVES.json \
  --archives ./formal_archives ./qualification_archives \
  --case dynamic_stage1_01_constant_3.5m_s131071 \
  --qualification \
  --output ./restored_evidence
```

- `--case` 必须是各源 `case.json` 一致声明的精确 `pair_id`，不是 ZIP 名或私有目录名。可重复选择多个已完整归档的 pair。
- 单独 `--qualification` 恢复完整四重复组；不会把 qualification 当作正式 pair。
- `--index` 可重复。索引中的文件名必须唯一。
- `--output` 必须不存在，父目录必须已存在且路径祖先不能是符号链接。已有空目录也会被拒绝。
- `--verify-only` 与 `--output` 互斥。成功退出码为 0，验证错误为 2。
- 无须下载索引中所有其他组。未下载文件列入结果中的 `indexed_archives_not_present`；被选组只要少了日志或任意 PNG，都会失败。
- 不属于所选动态证据的 ZIP 不会被恢复或执行。没有受支持 `MANIFEST.kind` 的旧源码 ZIP 会明确列为忽略项；不会通过文件名猜测它是动态记录。损坏的本地 ZIP、歧义 JSON 或结构不安全的动态归档会导致失败，即使该文件最终不被选择。

## 恢复目录

```text
restored_evidence/
  formal_results/
    runs/<pair_id>/dynamic_baseline_40f7/...
    runs/<pair_id>/dynamic_combined_079a/...
    <pair_id>_baseline_40f7_audit.json
    <pair_id>_combined_079a_audit.json
  native_qualification/
    baseline_40f7_repeat1/...
    baseline_40f7_repeat2/...
    combined_079a_repeat1/...
    combined_079a_repeat2/...
    <repeat>_audit.json
    case.json
    baseline_40f7_exact_repeat.json
    combined_079a_exact_repeat.json
    PROGRESS.json
  archived_identity/
    <pair_id或native_qualification>/
      identity/...
      registration/...
      manifests/<归档SHA256>.MANIFEST.json
  RESTORE_REPORT.json
```

每个 episode 下的 `input_frames/` 是原始送入图像的 PNG。身份、执行锁和注册材料按组隔离，只作为历史证据保留；不会被放到新机器的生效执行锁位置，也不会冒充新机器重新完成资格验证。

`RESTORE_REPORT.json` 记录每个选定归档的外部期望 SHA、每个恢复文件的源成员名/目标相对路径/SHA、case/summary 绑定、每组 PNG 数、忽略项，以及验证范围。失败时清理本次临时恢复目录，不覆盖已有输出；中断或异常退出后的残留临时目录不得当作成功结果。请勿在恢复过程中让其他程序修改输入 ZIP、输出路径或其祖先目录。

## 具体检查

- 所选 ZIP 的完整外部 SHA-256、ZIP CRC、所有原始成员字节的声明 SHA-256。
- `MANIFEST.json` 与归档成员严格一一对应；拒绝额外未声明成员、缺失成员、重复 JSON 键、重复 ZIP 成员、大小写碰撞及文件/目录重叠。
- 拒绝路径穿越、绝对路径、反斜杠、Windows 盘符或保留名称、符号链接及其他非普通文件成员、加密条目、非预期压缩类型；有单文件/总大小及 actor 解压上限。
- 正式组恰好两种源；native qualification 恰好四个重复。各源 case 一致、summary 状态 completed、case/pair/variant 一致、对应审计属于该 case 和 episode。
- 每份 PNG manifest 必须绑定所选原始日志 ZIP 的完整 SHA、正确 episode、case SHA 和 summary 文件 SHA。
- PNG 文件名必须是 `input_frames/NNNNNN.png`，跨分卷不能重号。
- 从 `actor.request.frame != null` 取得唯一 `frame_id` 集合，与 PNG 文件名集合精确比较。正式每源 901 张，native 每重复 217 张；编号是稀疏 capture ID，绝不要求从 0 连续编号。

## 保留原始语义，明确验证边界

所有归档原始文件保持原字节，包括 gzip 文件和 actor 里的 `image.path`。记录中的历史绝对路径不会被改写，也不作为恢复目的地使用。

这不是“另一台电脑已重新跑出相同结果”的证明。脚本不解码 PNG，因此不会单独证明 PNG 解码后的 BGR 与 actor 的原始 BGR SHA 相同。应由原仓库的离线 validator 检查图像解码与记录语义，并由既有输入回放入口根据 `frame_id` 读取新目录下的 PNG；不要为了回放改动原 actor 文件。获取冻结源代码/权重、构建依赖、新机执行锁和重新仿真仍由原有复现入口负责。

## 测试

```sh
python -m unittest -v test_restore_dynamic_evidence
```

合成测试覆盖正常正式/qualification 恢复、原字节等同、稀疏编号、只读验证，以及路径、重复成员、符号链接、哈希、绑定、漏图/多图/重号、旧源码混合索引和已有输出等拒绝情形。合成 PNG 字节无需能解码，特意用于验证“只恢复字节”的职责边界。

可选真实归档集成测试会只恢复一次到临时目录，对每个输出文件再次核对 SHA，然后清理临时目录：

```sh
python test_real_archives.py \
  --index EVIDENCE_ARCHIVES.json \
  --archives ./formal_archives ./qualification_archives \
  --case dynamic_stage1_01_constant_3.5m_s131071 \
  --qualification
```

本次真实 pair 1 加 native 四重复组通过：2,809 个原文件，252,739,393 字节，2,670 张输入 PNG（2×901 + 4×217）。这表示归档恢复及输出字节一致检查通过，未重新运行模型或仿真。
