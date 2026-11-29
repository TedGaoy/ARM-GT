# zongzhuang_1 URDF 重力模型

历史记录：2026-11-15 已将工程数值模型更新为用户确认的新装配 zongzhuang_2；本文件下文仅保留旧版来源及检查结论。当前来源、标定缺口和验证见 [重装对齐记录](REASSEMBLY_ALIGNMENT_2026-11-15.md)，不要将旧方向或质量用于新版。

日期：2026-10-30。结论：导出文件数值/结构检查通过，可用于 URDF 坐标系中的静态重力计算；尚未确认实物质量完整性、安装姿态和电机映射，不能视为实机补偿验收。

## 来源与独立检查

原始来源：`C:/Users/gmy20/Desktop/urdf导出1/ROS2/zongzhuang_1/urdf/zongzhuang_1.urdf`。

原件只读保留，数值源归档至 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Models/zongzhuang_1.urdf`。SHA256：`f8c037560f589a106d700ea7a25f7a5fb031b125dd0b287f92b47b9a43cb78ed`。ROS1 与 ROS2 URDF 字节一致。归档文件只用于数值追溯，未复制网格，因此不是独立可展示的 ROS 包。

- 独立解析：7 个唯一 link、6 个唯一 continuous joint，单根无分叉串联链，父子关系 base_link→link_1→…→link_6，无 mimic。
- 全部质量正且有限；质心、关节平移/旋转、单位轴有限。
- 七个惯性张量通过正定检验；`trace(I)/2 * identity - I` 正定，满足主惯性矩三角不等式。
- ROS2 的 23 个校验清单文件 SHA256 全通过。
- 14 个 STL 引用存在且二进制长度/面片数匹配，顶点有限，质心在对应网格包围盒内。未验证网格水密性、真实密度或实物尺寸。
- 导出器 ROS2 报告 PASS；MuJoCo 报告 WARN（无 mesh manifest 行），不影响本次基于 ROS2 的数值导入。未把导出器报告视为实机证明。

## 模型约定

`T_parent_child(q) = Trans(xyz) * Rz(yaw)*Ry(pitch)*Rx(roll) * Rot(axis,q)`。严格保留原始 RPY 数值 `1.5708`，不替换为精确 π/2。J1–J3 局部轴为 +Z，J4–J6 为 −Z，负轴只在模型中应用一次；这不是电机反馈方向或力矩方向。

重力后端使用每段质量与 link 坐标系质心：

`tau_load[j] = sum_i>=j dot(axis_world[j], cross(com_world[i]-joint_world[j], mass[i]*gravity))`

`tau_comp = -tau_load = dU/dq`。输入为 URDF 关节弧度，输出为与其共轭的关节 N·m。惯性张量已校验并保留在归档 URDF 中，但静态重力不需要它，本轮不实现惯性/科氏/摩擦补偿。

| Link | 质量 kg |
| --- | ---: |
| base_link（固定，不计入运动关节重力） | 1.126293830 |
| link_1 | 0.287411550 |
| link_2 | 0.241975617 |
| link_3 | 0.186441405 |
| link_4 | 0.159486473 |
| link_5 | 0.162069596 |
| link_6 | 0.021360000 |
| 运动部分合计 | 1.058744641 |

`DrModelConfig_BuildForBaseGravity()` 接受明确传入的 base_link 坐标系重力向量，构造纯计算模型；内部 world 即选为 URDF base，不代表基座实物安装姿态已知。它不修改全局 Runtime、Adapter 或机械配置。

固件默认仍调用 `DrModelConfig_Get()`，其 `configured=0`、重力向量为 0，因此保持 NOT_READY。2 ms 任务没有调用重力计算或新 builder。位置/速度/力矩输出硬门继续关闭。

## 尚不能直接采用的内容

1. 六关节均为 continuous，不能据此认为机械臂可无限转动；URDF 的 effort=1、velocity=1 未经确认，不导入生产限值。
2. 导出 CSV 表明 link_1～link_5 设置 `SW inertia override=True`，质量均非实测。需要项目所有者确认覆盖来源与电机、转子/外壳归属、传动件、线缆、工具/负载是否完整且没有重复计入。
3. 实物 base_link 轴朝向、重力在 base_link 下的分量尚未知。
4. CAN ID 与 URDF joint 对应、软件零位、角度符号/偏置、力矩符号/比例仍未知。将 URDF 重力直接当作 native 电机力矩会有风险。

## 验证与产物

- `python Tools/import_urdf_gravity.py --check --export-package <原始 ROS2 包目录>`：独立来源/惯性/网格校验通过，生成文件一致性通过。仅使用 Python 标准库。
- Host fresh，MSVC 19.41 `/W4 /WX`，1/1 CTest 通过。97 组姿态 × 6 轴，涵盖三种重力方向；独立双精度势能中心差分（h=1e-5 rad）对 C 单精度计算的最大绝对误差 `3.57627869e-7 N·m`，阈值 2e-5 N·m。覆盖 2π 周期、load/comp 符号、默认 NOT_READY、非法旋转/NaN 拒绝和模型初始化校验。
- 固件 `build/Debug` fresh 并 clean 后 57 步全量构建，零错误零警告。GNU GCC 13.3.1，Cortex-M3/Thumb/soft，64 KiB Flash / 20 KiB RAM。
- text=46,180 B，data=96 B，bss=14,424 B；链接 Flash=46,280 B（70.62%），RAM=14,520 B（70.90%）。包含用户此前 USART2 等变更，本轮不把全部占用变化归于模型。
- 交付 ELF：`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/build/Debug/Seif_Ctrl.elf`。SHA256：`A89E07A145420C2453F34092128A63011A39213AFA2BF32EFBB4703F8CDCF504`。
- 未烧录/未发送运动命令/未执行实机补偿。未提交 Git，保留所有既有工作区修改。

新增文件完整路径：

- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Models/zongzhuang_1.urdf`
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/import_urdf_gravity.py`
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Config/Arm/DrEmpower/dr_model_urdf_data.inc`
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_urdf_gravity_cases.inc`
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_urdf_gravity_test.c`
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/URDF_GRAVITY_MODEL_2026-10-30.md`

实际调整：复用既有纯 C 后端与参数结构；通过离线生成旋转矩阵避免固件 XML 解析；将 CAD 几何就绪与实物安装就绪分离；补强旋转正交/行列式、偏置有限性和初始化校验。既有 dr_model_config.{c,h}、dr_gravity_backend.c、dr_arm_model.c 与 Host 配置/入口已更新；未新增运行任务。
