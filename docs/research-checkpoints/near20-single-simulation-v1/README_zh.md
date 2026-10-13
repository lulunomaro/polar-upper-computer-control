# 小装甲板镜头20cm：有限仿真分级定位

## 已得到的结果

使用当前已保存的1440×1080、K/D、135mm×56mm光学尺寸及生产同字节的PnP/tracker源码，独立single模式测试。

7幅原始MuJoCo相机图中，居中20cm、30cm没有检出2D装甲；50cm检出1个，PnP和single当帧接受。3幅中心图再用只增加stderr诊断的检测对象复核，所有原输出逐字相同。最高原始sigmoid置信度分别为0.0414623、0.2697101、0.7718435；原初筛0.5之前已经拒绝前两幅，NMS结果分别0/0/1。未降低任何门限。

这定位了本合成场景的首个断点：检测器低置信度，尚未进入PnP/跟踪。20cm居中图两灯条/四端点完整，板身外缘部分近画面边缘；不能说整个实体外壳完全入镜。相同场景的理想四角输入原PnP和single可接受，因此没有发现20cm距离本身被PnP或single硬拒绝的门。50cm成功出目标不代表位姿精确，其估计光学Z约0.52284m，实际灯芯参考平面0.4955m；合成检测角点仍有误差。

## 距离和相机定义

真实渲染7例均从镜头光心量到实体板面，法向距离20/30/50cm。板面local X=.0015m；灯芯轴平面local X=.006m，凸出4.5mm，因此正面20cm时灯芯参考平面为19.55cm。旋转样例保持镜头至板面的法向距离20cm，并另外记录板中心坐标；不是把云台translation当距离。

MuJoCo相机理想投影后应用固定Brown畸变，近裁面10mm，全部中心装甲光学点远于近裁面。模型输入为640×640，不是416：原图等比例缩成640×480置于左上，底部160px补黑；不裁掉全图。20/30/50cm灯条宽度在模型输入约524/348/208px。该结果支持调查大目标尺度和外观域差，但未读取训练集，不能把训练尺度不足当成已证实事实。

K/D确实来自所核生产配置；其与当前物理相机的分辨率、ROI及新镜头的标定对应仍未验证。理想相机未模拟失焦、实际曝光或运动模糊。数字3是已有合成近似字形，光度没有真机校准。本结果不能直接证明用户真机是同一原因。

## 独立边界和PnP反例

15个精确几何案例逐案独立原生进程，包括从7幅实际XML变换投影的理想灯条端点，及同图相机姿态/偏移。

- 正面板面20cm，10px边带的中心横移许可约[-11.756,+15.941]mm；完整入图许可约[-12.908,+17.088]mm。左右不对称来自cx偏心。两个边带内外之间的解析中点均被原生rejected_margin拒绝，±20mm被rejected_clipped拒绝。
- 同一完整4角，假设相机Odom俯仰±60°时原PnP无解输出；居中板真实俯仰60°同样可出现2D接受、PnP拒绝。原代码即使fixed_normal_pitch=false也仍执行普通板Odom pitch约+15°、偏差不超过40°的剪枝。这些是明确的假设反例，不是测得用户相机姿态。
- 最初20案是连续进程、板中心光学Z定义的探索；其中一些拒绝帧的tracking暂时true是历史目标仍在时间窗，不能称该帧观测有效。其原件完整保留。最终精确15案独立进程避免缓存混淆；原completed_result_observed_now、target_age、accepted3d均保留。

## 运行范围和身份

仅新编译1个诊断wrapper TU（9.32s），及1个纯检测日志TU（7.40s），其他原对象复用。wrapper固定single，提供显式人工角点诊断入口、原始2D/3D日志；不改算法参数/开火判断。人工角点路径全部inference_calls=0；真实7图各推理一次，3中心图只读诊断各重复一次，总10次CPU推理。没有使用multi邻板候选、没有物理发射或实机运行。

production 079a源码的tracker/PnP/observation_guard由独审核与复用source逐字相同；对象和模型及完整链接命令在BUILD_MANIFEST、DETECTOR_TRACE_BUILD、FINAL_ANALYSIS中封hash。CPU替代生产GPU，离线wrapper替代ROS调度，因此不宣称NUC完整运行身份相同。

## 证据和复现

- frames/ 保留7幅未改原图、XML、请求、原始响应和stderr
- Near20_30_50_compare.png 仅缩放副本并在图外加标签；原图不加框、不改像素
- RENDER_DETECTION_RESULT / DETECTOR_TRACE_RESULT：真实图像各级结果
- EXACT_GEOMETRY_RESULT / FINAL_ANALYSIS：精确原生几何和边带反例
- GEOMETRY_RESULT：最初20案，保留距离定义与缓存差异
- WRAPPER.patch / DETECTOR_TRACE.patch：全部新增代码差异

所有脚本为阶段复现入口，依赖既有已冻结benchmark源/对象/模型和Python环境。不要在已记录目录重跑覆盖：复制脚本到新的同级目录，按prepare.py、build.py、geometry.py、render_detect.py、build_detector_trace.py、run_trace.py、exact_geometry.py、final_analysis.py执行。原脚本有部分write_text，必须使用新输出目录。没有新下载/安装依赖。

下一步优先读取用户已放在Git的同场实拍和运行日志，检查是否同为detector低置信、边界过滤或PnP缺失，再决定最小修复；当前不降低门限掩盖低置信，也不推断焦距。
