# 官方 AM02 几何源码检查点

本目录保存官方固定版本的下载校验、STEP 本地处理、事实性尺寸计算和可视形状适配器。它是独立源码检查点，不包含完整相机、自瞄或比赛评测环境。生产算法、控制器和发射逻辑均不在此目录中修改。

## 官方输入及许可边界

- 官方资料中心小装甲：[AM02](https://bbs.robomaster.com/wiki/20204847/811816)，附件名 AM02 2019.STEP。
- 官方产品页：[装甲模块](https://www.robomaster.com/zh-CN/products/components/detail/2600)，附件名 AM02 2020.STEP。
- 本版本固定 AM02 文件为 5,476,473 字节，SHA256 `dcc2141c6a2928493f9f95ba00eb103ccd15354433f81b03dbba9f58e92e7e49`。两种文件名在本版本使用同一内容。
- `official_current_sources.json` 保存官方直链、大小和校验值；同时列出 AM12、A/B 支撑架的独立输入。AM12 的轴向与实体编号不同，不能套用 AM02 处理脚本。本版本也不能代表 AM03。
- CAD、派生 OBJ、官方贴纸、照片、PDF、模型和运行产物均不在此源码目录中分发。需在本机从官方来源获取，许可由官方来源约束；下载失败或哈希变化即停止，不自动改用其他来源。

## 独立单元测试

在本目录执行，仅需 Python 3 标准库，不下载外部资产：

```sh
python3 -m unittest discover -s tests -v
python3 -m py_compile source/*.py tests/*.py
```

测试验证事实性尺寸记录、八块装甲可视替换的 XML 契约、裁判碰撞体及旧 paint 标签保持、拒绝重复替换。测试创建的 OBJ 只是临时路径占位，不是 CAD 加载、MuJoCo 渲染或实际接触验证。

## 官方资产恢复与几何处理

除 Python 3 外，STEP 处理需用户另行安装 CadQuery 及其 OpenCascade/OCP 依赖。`requirements-geometry.txt` 固定本阶段使用的 CadQuery 2.7.0 与 cadquery-ocp 7.8.1.1.post1；对应解释器为 Python 3.12。它不是完整传递依赖锁，不承诺其他平台无需环境配置。本目录不自动安装软件或绑定相机设备。

```sh
python3 source/fetch_official.py
python3 source/measure_semantic_geometry.py
python3 source/export_private_meshes.py
```

下载器仅接受清单中的固定大小和 SHA256；已存在但内容不同的缓存拒绝覆盖。尺寸脚本再次核验 AM02 SHA256。导出脚本读取同一缓存，将 CAD 毫米单位转换为米，并采用 `x=(X-Xfront)/1000, y=-(Z-Zcenter)/1000, z=(Y-Ycenter)/1000`。运行会在本地生成 `private_downloads/`、`private_meshes/`、尺寸及 mesh 清单；这些派生资产不要提交。使用不同 CadQuery/OCP 版本时应重新核对实体编号、测量值和三角化差异，本目录未声明跨版本逐字节一致。

## 形状适配器的输入契约

`source/am02_official_shape.py` 提供 `patch_xml(xml, private_mesh_dir)`。调用者需自行提供符合下列约定的 MuJoCo XML，以及上一步导出的 16 个 OBJ：

- 八个名称含 `__visual_` 并以 `front/left/back/right` 结尾的装甲 body。
- 每个 body 有一个名称含 `__armor_` 的既存裁判碰撞 geom，以及 64 个使用 `_paint` 材质的既存 paint geom。
- 既存 `_led`、`_matte`、`_metal` 材质由调用者定义。

适配器只替换其他可视 geom，保留既存碰撞体、paint、body 位姿；新 mesh geom 质量为零且不参与碰撞。形状输出仍依赖调用者的场景与物理配置。本目录不提供该场景、历史渲染或外部 benchmark 构建，不承诺克隆后直接运行完整评测。

## 限制

CAD 尺寸与表面颜色不等同于检测模型的四角标注、发光边界、透射率或相机曝光标定。不能用本目录尺寸直接替换原生 135×56 mm PnP 关键点。沿用的材料与发光参数未经实物光度标定，旧单盒裁判碰撞体也不是 CAD 的凹形接触面；这项源码检查点不提供命中率或 sim2real 资格结论。

`config/shape_registration.json` 保留原形状研究约定，但相应 holdout/比较脚本和历史结果没有纳入本最小目录。需要这些外部研究依赖时应单独恢复和验证，不能把这里的单元测试替代为完整评测验收。
