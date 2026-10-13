# 官方 2025 字形的最小机械孔注册源码

本目录保存官方固定版本贴纸的本地下载、轮廓准备、字形网格导出及可视 XML 适配器。它使用给定的四孔机械坐标，不根据检测或命中结果调整字形，不代表所有赛季或实际供货贴纸版本。

## 输入和发布边界

官方来源为 [RoboMaster 2025 装甲贴纸](https://bbs.robomaster.com/article/372035)。下载脚本内固定官方 HTTPS 直链、154355 字节 ZIP 及以下 SHA256：

- ZIP：`59a31a28dff4d2a55be95d640e7d6ae8e31ef4e6ae63e0af3d267e8f265bfe35`
- 数字 3 JPG：`912789d32ba8435d40780c903ddeffaf705feb9b78074c34622b9eb4a5669c60`
- 哨兵 JPG：`1e7ec4a2bac31a297f804f3c76deaf8fe49787f46eb9e6de8f340a20ef08c25f`

仓库不分发 ZIP、图片、轮廓点集、网格或运行结果。素材仅在使用者本地从官方来源恢复；下载失败、文件改变或无访问权时停止，不替换来源。发布时没有再次承诺官方直链的未来可用性。

## 独立测试

仅需普通 Python 3 标准库，在本目录运行：

```sh
python3 -m unittest discover -s tests -v
python3 -m py_compile source/*.py tests/*.py
```

三个测试检查参考参数语义、八块装甲的角色/材质映射、拒绝重复替换和敏感性摘要标签。适配器测试使用临时占位 OBJ，不验证真实三角网格、MuJoCo 渲染或检测质量。

## 本地生成顺序

轮廓阶段需要另行准备 OpenCV/NumPy；网格阶段需要 CadQuery/OpenCascade。普通系统 Python 不一定提供这些包，本目录不自动安装。本阶段使用 Python 3.12.14 的两个解释器环境：轮廓为 OpenCV-headless 4.10.0.84/NumPy 2.2.6；网格为 CadQuery 2.7.0/cadquery-ocp 7.8.1.1.post1/NumPy 2.3.5。具体版本分别见 `requirements-outlines.txt` 和 `requirements-mesh.txt`；它们不构成完整传递依赖锁，也不保证跨平台网格逐字节一致。

按下列顺序使用相应的 Python 解释器运行：

```sh
python3 source/fetch_official_decals.py
python-with-opencv source/prepare_private_outlines.py
python-with-cadquery source/export_private_glyph.py
```

后两个命令中的解释器名称只是占位，需替换为本机实际环境。不要使用 `python -O` 或设置 `PYTHONOPTIMIZE`：源码的完整性条件使用 `assert`。下载器校验 ZIP 和两张 JPG；轮廓脚本只记录图片哈希，不单独实施预期 JPG 哈希校验，因此不能跳过下载器后随意替换输入。

运行会产生 `private_assets/`、`private_outlines/`、`private_glyph/`；这些目录已忽略，禁止提交其中的官方素材或派生资产。轮廓脚本也会重算 `config/alignments.json`，应保留并比较差异，而不是把任何新环境输出当作同一固定身份。

## 固定参数与可复现范围

- `config/screw_axes.json` 是固定的四孔机械参考输入。本四脚本版本不从 CAD 重新求螺钉轴；CAD 的恢复和 AM02 形状工具在相邻 `official_armor_geometry` 目录，不能把这两个流程等同于完整机械计量。
- `config/alignments.json` 记录图片四孔到机械坐标的仿射拟合，以及轮廓处理约定。孔拟合残差不等于制造精度、印刷误差或安装公差。
- `config/pixel_registration_sensitivity.json` 只保留冻结敏感性参考摘要。本目录不含其 256 组合重算脚本；单测仅检查组合数和非置信区间标记，不能称为敏感性计算已独立复现。

## 场景适配契约

`source/official_glyphs.py` 的 `patch_xml(xml, private_glyph_dir)` 要求调用者先应用官方 AM02 形状，并提供 `blue_infantry`、`red_sentry` 各四个侧面的八个 body。每块需保留原 64 个使用 `_paint` 材质的 paint geom；新字形沿用该材质，质量为零且不参与碰撞。适配器只检查这些结构条件，不代表形状、接触或光学条件已获得资格。

本目录没有完整场景、外部 benchmark、检测模型或闭环入口；最小素材生成链不需要这些依赖，场景集成则必须单独验证。20 微米浮雕与沿用的 paint 材质均不是实測反射率、发光参数或相机标定。不得据此宣称检测/命中性能改善或完成 sim2real 校准。
