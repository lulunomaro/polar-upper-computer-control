# 两个已知案例的 2×2 源码消融

完成预先登记的四次新增闭环运行，复用四个已锁定端点；没有更换场景、种子或阈值。每个格子只有一次确定性模拟，属于开发诊断。结果说明修复在这两个合成案例上的影响，不提供总体优胜、统计显著性或实机结论。

## 因子和身份

- baseline / M0G0：40f7af130d076bcabab98613bd66745f81c7f643。
- muzzle_only / M1G0：baseline 加完整 muzzle-origin-and-convergence 补丁。
- guarded_only / M0G1：baseline 加完整 guarded_tracking 补丁；不是孤立 Jacobian 修改。
- combined / M1G1：079a7fe29966fe467630f0c4ab8c3ed075edaad9。该提交额外的原生曝光修复不在 headless 的29个编译单元中。
- 源库：[polar-upper-computer-control](https://github.com/lulunomaro/polar-upper-computer-control)。两个新增变体各仅3个生产文件改变，文件及补丁 SHA 在注册表中。

所有格子沿用 portable-rmcs-distance-dr-timing-v4 公共成像、15°装甲、80/36/100Hz调度、40ms普通开火电平延迟与同一参考参数。新入口仅接纳两个新增 variant ID；源配置、模型、坐标、命中规则不变。闭环动作改变后续拍摄视角，所以不同源不可能具有逐像素相同的整段输入；这里固定的是环境、扰动和种子。

## 全部结果

评分发射窗为 [2,22) 秒，仿真结算到25.01秒。首杀评分耗时 = 绝对死亡时间 - 2秒。三联数依次为发射/装甲物理接触/有效扣血命中。首生命采用死亡前发射的 UID 队列并跟踪最终结算，可能包含死亡后才接触的在途弹；完整窗还包含死亡和复活无敌期间的发射。

|案例|源码格|首杀评分秒|首杀绝对秒|首生命三联数|完整窗三联数|跟踪比例|
|---|---|---:|---:|---:|---:|---:|
|2.5m/p4pi/1729|baseline|5.080283|7.080283|29/20/15|70/51/15|0.9885|
|2.5m/p4pi/1729|muzzle_only|6.580273|8.580273|40/17/15|68/32/15|0.9265|
|2.5m/p4pi/1729|guarded_only|9.702491|11.702491|48/22/15|60/33/15|0.9880|
|2.5m/p4pi/1729|combined|7.202612|9.202612|35/20/15|62/38/15|0.9785|
|5m/p2pi/8191|baseline|6.514184|8.514184|24/16/15|61/42/15|0.6695|
|5m/p2pi/8191|muzzle_only|15.513804|17.513804|36/17/15|38/19/15|0.5540|
|5m/p2pi/8191|guarded_only|8.014750|10.014750|32/16/15|58/34/15|0.6680|
|5m/p2pi/8191|combined|15.513834|17.513834|27/18/15|29/19/15|0.5925|

跟踪比例的分母是全部2000个评分控制tick，包含目标死亡/复活/无敌时间，不是只在目标存活时的覆盖率。是否观察到首杀逐格记录于JSON的event字段；如出现删失，restricted_time=20秒仅用于限制时间比较，不能当作观察到的击毁。

## 固定案例因子差值

Y 为首杀评分耗时，正数表示更慢。M|G0=Y10-Y00；G|M0=Y01-Y00；M|G1=Y11-Y01；G|M1=Y11-Y10；interaction=Y11-Y10-Y01+Y00。

- nominal_2.5m_p4pi_none_s1729: M|G0=+1.499990s, G|M0=+4.622209s, M|G1=-2.499879s, G|M1=+0.622339s, interaction=-3.999869s.
- nominal_5m_p2pi_none_s8191: M|G0=+8.999621s, G|M0=+1.500567s, M|G1=+7.499083s, G|M1=+0.000029s, interaction=-1.500537s.

补丁间存在闭环交互，单项差值不能直接相加解释合并结果。修复的数学/安全回归测试通过，不等于这两个合成案例的首杀收益；此消融也不能证明某补丁在真实硬件上应被回退。感知域偏差仍未通过资格，不能用当前成绩挑选参数、追分或推广到全部距离/转速/DR。

## 审计与局限

四个新增运行均保留原始901帧、2501个控制响应、720次评分推理机会及全UID事件；对八个格子独立重算首生命/完整窗/HP/首杀，和汇总一致。公共静态场景XML每案例四格逐字节相同。参考端点在运行前已经按12类文件锁定；所有新源/运行资产见结果和注册文件。

原注册 case.variant_order 留有早期 upstream 标签，实际消融严格使用注册 execution_order 的 muzzle_only/guarded_only；没有在此新增南理上游运行。diagnostic summary 的 execution_lock_sha256 为空，真实绑定通过执行桥、源锁、资产哈希与预后检查实现，不能只凭summary称完整身份锁。

这些是未做真实相机光度、曝光、K/D分辨率及真实RAW匹配的合成输入。官方CAD/贴纸新环境未混入此版本。参考参数为40ms/120°/预瞄开启，实际部署YAML是0ms/60°/关闭；不是完整部署复刻。源码阻力/数值弹道与plant无阻力亦有登记模型误差。原历史v3原始runner/UID证据缺失，不能借此重现或恢复旧领先结论。此前六对结果及逐版本报告另存，不被本消融覆盖。

## 复核和复现入口

本报告提供聚合、原注册与只读重算脚本，不含完整 portable runner、模型、二进制、图片或CAD。archive_index仅给所需档名和SHA；须向档案持有人取得对应原始源和日志。完整原生构建/官方固定依赖获取入口在源档案中。报告单独 git clone 不能启动完整闭环。另一台物理电脑尚未实际执行，跨硬件数值/像素容差与统计复现仍须另行检验。

已保存日志可在任意具有Python标准库的主机重算。把四新增run恢复到 A/runs/CASE/VARIANT，注册/COMPLETED/执行桥恢复到A；旧1729端点恢复到 B/runs/formal 和 N/runs/formal，旧8191端点恢复到 P/runs。运行：

    python3 reproduce/analyze_factorial_ablation.py A --baseline-root B --combined-root N --regression-results P --out NEW_ANALYSIS

脚本会逐参考文件SHA验证并独立审计UID，不改输入、不覆盖既有分析。单episode审计：

    python3 reproduce/independent_auditors/verify_uid_lifecycle_evidence_v3.py EPISODE_DIR

该审计限定nominal17mm/40ms/无补给回血，超范围不表示真实场景必错。实际40ms/枪口pose核验脚本需要NumPy：

    python3 reproduce/verify_fire_transport_saved.py EPISODE_DIR

新主机完整闭环应从固定源重建、在干净输出目录重新做资格并登记自己的运行锁，不能复用旧机器二进制哈希冒充身份一致。原执行器绑定原冻结锁；本报告没有静默放宽这些锁来声称已跨机验证。
