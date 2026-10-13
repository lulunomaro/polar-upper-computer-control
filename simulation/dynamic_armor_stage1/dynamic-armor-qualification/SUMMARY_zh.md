# 动态装甲场景资格结果

结论：6种预注册机制的解析运动和真实 MuJoCo 几何/速度资格通过，保留两项既有近似限制。尚未执行12轮旧/新源码对局，也没有算法得分或优劣结论。

## 已完成

- 15项单元测试：转角为角速度积分、正反向/过零连续、周期相位、导数单位、永久板号、高低交替、整体升降、重置、零振幅等价、真实视觉/碰撞body同步、40ms发射链、UID结算、地面不扣血、原自有状态观测边界。
- 两次完整CPU物理资格，每次6×25.01秒，每case50,021个状态端点。两次6份scene XML和6份实际轨迹压缩记录均逐字节相同。
- 最大实际位置/旋转/速度残差3.11×10⁻¹⁵。两个过零机制各出现17次速度符号变化。
- 120个仅用于裁判资格的真值注入接触测试，覆盖正/反向速度峰值和过零高加速度。与独立离散端点计算相比，最大碰撞时间差3.82×10⁻¹²秒、法向相对速度差9.88×10⁻¹³m/s。
- 全XML变更边界检查：撤销新增z关节及预注册装甲高度偏移后，完整XML与基线相同，没有改灯条、材质、数字、模型、碰撞板尺寸或自有云台参数。
- 当前整合runner的静态检查：actor的frame/packet字段构造与冻结v4相同；动态真值只写环境日志。此检查不代替正式运行请求日志审计。

## 数值与几何限制

所有case的物理装甲box/车体最小径向间隙12.375mm。升降case最低车体/地面间隙20mm。

原v4非碰撞后盖视觉mesh有约3.722mm车体重叠，每块后盖4个顶点在车体内。该mesh接触mask为0，物理装甲box无此穿透。原形状被保留并披露，未为识别效果修饰。

保留的碰撞器用每0.5ms端点之间的插值轨迹与弦速度。120个局部正常入射样本对连续解析轨迹最大差25.72ns和0.00310742m/s。预先由幅频、半径、接触杠杆和步长推导的case速度误差界最大0.00925795m/s，适用弹丸瞬时速度模长≤250m/s。正式对局应单独标记离裁判12m/s阈值不超过该界的事件；不能保证近阈值或擦边情况与连续理想模型完全一致。失败的初始测试和修改理由均保留。

## 协议边界

全部6case，包括恒速对照，都采用同一种外生运动夹具。目标x/y和云台关节锁0，yaw/z依解析运动；整个目标死亡/复活期间仍连续运动，自有红方机器人动力学、原裁判资格和HP规则不变。它不是原v4力矩servo或真实悬挂/底盘模型，不能和旧协议成绩直接混合排名。

固定3.5m、seed131071和事前登记相位/幅频，仅覆盖6种机制。没有多seed稳定性、其它距离、实机安全或实时性结论。

## 可复现材料

- 源码与入口：dynamic_revision/、qualify_dynamic.py、qualify_contacts.py、verify_geometry_inheritance.py、derive_velocity_bounds.py、audit_actor_boundary.py、tests/
- 最终物理资格：evidence/full-duration-attempt02/qualification.json
- 最终接触资格：evidence/contact-oracles-attempt03/contact_oracles.json
- 分项速度误差界：evidence/contact_velocity_error_bounds_final.json
- 原始失败与变化身份：evidence/*attempt01*、CHANGELOG.json、history/
- 精确重跑：evidence/repeat_geometry_and_trajectory_identity.json

运行方法和完整限制见README.md。
