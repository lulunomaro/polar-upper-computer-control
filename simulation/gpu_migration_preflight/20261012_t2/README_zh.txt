GPU迁移前置检查与短资格准备

状态
本包仅准备用户在已取得安全访问权限的远端手动运行的脚本。助手没有连接SSH、使用聊天密码、租机、安装软件或运行付费实例。远端未验证，脚本不构成GPU资格或成绩。当前CPU六局报告和所有原件保持冻结。

先分开两件事
1. 当前真实actor是OpenVINO C++，配置明确 infer_device: CPU。第一阶段建议只验证NVIDIA EGL渲染，保留原CPU推理、源码、模型、阈值及相机，减少同时改变的因素。
2. onnxruntime的CUDAExecutionProvider存在，不代表该C++ actor已经用GPU推理。OpenVINO标准GPU设备文档描述的是Intel GPU。若改用ONNX Runtime/CUDA或另一个后端，属于新的实现变化，必须独立核预处理、输出、NMS、时序及原图响应，不能静默替代原actor。

需要先具备
- Linux x86_64与可加载已冻结native actor的C++ ABI、glibc、OpenCV、yaml-cpp、OpenVINO/TBB运行库；不同宿主不保证现有二进制能启动。若必须重编，保留源码身份并重新冻结编译器、全部输入/对象/库和新binary，不能沿用旧binary SHA。
- 用户已有平台环境中的 nvidia-smi、驱动、可用显存；不要求脚本代装CUDA，不自动下载或安装任何包。
- 正确的Python环境以及MuJoCo、NumPy、Pillow、OpenCV、PyOpenGL；EGL能创建真实offscreen上下文。实际GL_VENDOR/GL_RENDERER必须证明所用GPU；仅nvidia-smi成功或CUDA provider出现还不够。
- 现有冻结fixture/runtime、配置、模型及actor由用户安全传入远端。路径可以换到新的独立目录，但内容和实际解析库必须重新核对；CPU的旧Python/依赖锁不可伪装成远端锁。
- 两份基准材料：原资格的217张PNG/actor请求及输出，以及原case03固定PNG接口资格数据。保留其原始hash，不对图像重采样或改变相机来凑等价。

第一步 用户在远端运行能力诊断
python3 diagnose_environment.py --output gpu_probe.json --actor-binary HEADLESS/build/rmcs_t2_candidate --model HEADLESS/models/shenzhen-0526.onnx --egl-smoke

HEADLESS是用户实际解包的headless_rebuild目录。本脚本只查本机版本、GPU摘要、可用providers、已知文件SHA和可信actor的ldd；可选渲染一个320×240简单球体，不运行自瞄评分。默认不会打印环境变量、主机登录信息或任何凭据。ldd会包含本机库路径，分享诊断前可遮去用户名；不要附密码、密钥或令牌。球体图hash只用于能力记录，不证明比赛图像等价。退出成功也不代表全部依赖通过，必须读各子检查的error/returncode。

第二步 先做固定输入推理与单case像素检查
- 首先在原PNG和原own-state请求上重放同一个真实actor，按既有18功能字段/21原生字段边界比较。保留diag/envelope差异的明确白名单，不改变数值误差容限来追求通过。
- 单case渲染核1440×1080、BGR原始byte hash、相机内外参、帧号/曝光/控制时钟、模型与纹理、实际几何和视锥。GPU驱动与Mesa/llvmpipe可能产生不同像素；记录原始逐像素差异，而不是默认按同环境处理。
- 本包没有实现或声称完成固定PNG重放和逐像素等价审查；需复用已保存的原资格入口与原始数据。若像素或推理不同，保留差异并停在资格层。

第三步 新平台短原生资格入口
在上述能力/固定输入检查通过、远端源和真实库路径已重新记录后，用户可运行：
MUJOCO_GL=egl EGL_PLATFORM=surfaceless python3 -I -B run_short_qualification.py --preflight gpu_probe.json --runtime-root RUNTIME --spec RUNTIME/configs/t2_trusted_prior_spec.json --output NEW_OUTPUT/t2_repeat1

RUNTIME是新独立目录中的原冻结runtime，不得包含复制来的CPU EXECUTION_LOCK.json；保留原CPU目录不动。本入口只运行完全相同的6.01秒资格case，核87个fixture/runtime文件及actor/配置/模型hash，保存217张原PNG和601tick。原spec仅迁移文件路径，不改内容资产/火控/相机；此前CPU执行锁不在远端自动继承。先独审repeat1原件，之后以不同新输出目录执行repeat2；失败原件保留，不能覆盖重试。本入口有意只标“原始短局完成”，不自动宣告资格，更没有正式六局评分功能。

还必须完成的独审
以下是尚未完成的人工前置检查，程序没有自动替代它们：固定PNG对照签收、新环境全部实际库解析锁，以及spec除迁移路径外逐字段不变的核验。预检JSON是普通本地记录，不是签名能力凭证。本包不自包含跨机资格；诊断脚本可单独查能力，短局入口需要另行准备冻结原件并完成这些检查。
- 两次short：原始PNG解码hash、实际几何、外层episode/control_time_ns/should_control、完整UID、40ms火控队列及8类功能流复比；无未来GT作为actor输入。
- 前后绑定新环境的Python、全部source/object/native libraries、deps/models实际resolved路径、GPU/driver/EGL版本及模型/config/actor身份。
- 原晚到死亡验证器边界仍未修复。若触发，只在原局修审计；不改分、不换seed、不重跑换结果。
- 不把GPU候选分数与旧CPU的079a分数拼作同环境对照。像素或后端变了，应为GPU建立独立实验层；未来评分前在同一GPU平台上对079a与T2一起预登记/资格，完整保留旧CPU结果和全部不利结果。

本包自测范围
在本包解压目录运行CPU自测：python3 -I -B test_preflight.py。必须保留-I与-B，不使用-O；该命令只跑10项本地负向/单元测试，不运行EGL或短原生局。
只在现有CPU工作区做脚本语法、无渲染能力诊断和否定输入测试；没有远端运行、NVIDIA EGL实测、GPU推理、跨机等价验证或新评分。

官方参考
MuJoCo Python：https://mujoco.readthedocs.io/en/stable/python.html
NVIDIA设备诊断：https://docs.nvidia.com/deploy/nvidia-smi/index.html
ONNX Runtime CUDA及版本依赖：https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html
OpenVINO GPU设备：https://docs.openvino.ai/2025/openvino-workflow/running-inference/inference-devices-and-modes/gpu-device.html
