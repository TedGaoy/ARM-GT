# 重装后的模型对齐与姿态采集

当前交付已更新为真实重力补偿 SC2 gravity1；本文件作为前一阶段的历史记录保留，不能将其“输出 OFF/尚未接入”描述当作新固件行为。操作与当前状态见 [补偿交付记录](GRAVITY_ACTIVE_2026-11-15.md)。

当前状态补记：J2 待机目标已按用户要求改为 163°，原参考零角读数及待机采集值仍保留。四轴位置方向已依据试动视频推断并用于只计算观察，力矩方向和比例未实测；模型安装采用已确认 -Z 重力。固定入口为 SC2 model163，具体状态以 [模型观察记录](MODEL_OBSERVER_2026-11-15.md) 为准。

以下为对齐、采集和早期回位交付的历史记录。

当前回位为两组连续插值：J2/J3 → 等 400 ms → J1/J4/J5/J6，最高 25°/s，不使用速度静稳门槛。用户将 J6 待机目标改为 -108°，其余目标保留；原始采集记录未改。下文 -104.658° 是 J6 历史采集值，不是当前命令目标。当前控制顺序、固件指纹和试机方法以 [联动插值记录](STANDBY_J23_INTERPOLATION_2026-11-15.md) 为准。

日期：2026-11-15。参考姿态及新待机目标已采集，当前固定交付已恢复自动回待机。模型关节/力矩方向和安装重力尚未标定，重力补偿、柔顺拖动未启用；新装配的实机回位仍待用户试机。

## 历史交付：新待机目标与自动回位试机

用户按采集指引提供待机姿态日志。前部拼接、末尾截断的内容未参与统计；42 组完整连续快照有效，seq=4601–6651，设备时间 9204–13304 ms，间隔 100 ms，六轴 on/valid/set=3F。最大反馈年龄 2 ms，最大角度范围 0.010°，各轴最大速度反馈不超过 0.17 rpm。日志提供的是用户认可的实物待机姿态，不代表对应 URDF 角度或模型方向已知。

| 关节 | 新待机原生角度 ° | 相对下电参考读数变化 ° |
|---|---:|---:|
| J1 | 167.653 | +0.128 |
| J2 | 159.332 | +55.899 |
| J3 | 103.599 | -60.767 |
| J4 | 73.038 | -3.346 |
| J5 | 61.746 | -5.304 |
| J6 | -104.658 | -172.628 |

上表变化仅为两份原生读数相减，不作为关节模型方向或标定结果。新目标已写入 Config/Arm/DrEmpower/standby_pose.json，valid_for_current_assembly=true。旧文件连同失效标记归档，未丢弃旧采集来源。只读采集摘要仍保持候选默认标记；经本次数据核查后选用的新目标以活动 standby_pose.json 为准，其效力仅涵盖原生位置回位，不授权力矩控制。

新增存档完整路径：

- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/standby_feedback_2026-11-15.log
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/standby_capture_2026-11-15.json
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/standby_pose_2026-11-09_history.json

原始待机日志 SHA256：CA60018AC7107DB44BE19E4232453FF4F3E6872D51F82F72FFFFF8A3F5BECC33。

固定交付项目配置已从 CAPTURE 改回 STANDBY；原 CLion control、MinGW Makefiles、烧录路径保持。启动至少 3 s 后自动按 J2 → J1 → J3 → J4 → J5 → J6 回位，J2 后等 400 ms；15°/s、最终每轴 5°、60 ms 反馈窗口、0.5 rpm 静稳容差、6 s 分段超时、360 s 单轴超时均保留。J6 自身阶段开始时选择最近等效目标，J1–J5 不折返。已在 5° 内的轴按现有保持逻辑锁定其位置。

软件验证：

- Host MSVC /W4 /WX，5/5 通过；现有回位/保持/故障测试已使用新的活动待机目标。新增测试读取本次参考记录，模拟从参考姿态回待机，同时给 J6 叠加 720°，验证它回到相应圈数的等效目标并进入六轴保持。该测试是软件模拟，不是实机通过。
- fixed fresh + clean 全量构建零错误零警告，故意传入 OFF 仍被项目固定为 ON；核对编译命令中的六个新角度、15°/s、Cortex-M3 / STM32F103xB，以及最终 ELF 的回位、定位、停止和 USART2 符号。重力控制器没有链接进活动固件。
- 唯一 ELF：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf。
- GNU size text=53,836 B、data=96 B、bss=14,896 B；链接 Flash=53,936/65,536 B，RAM=14,992/20,480 B。
- SHA256：6D8A5FEE265E98218B5F2D580F877A167FD06FA7AF51C2B30C1DED5BC76908AA。

用户下一步：用原 control 烧录；下电摆到已确认的新参考姿态，再上电，提供从 SC2 standby / STBY_WAIT 到 STBY_HOLD 的日志。如中止，保留首次 STBY_ABORT 附近数据。Agent 未烧录、复位或发送运动命令；本次新目标的上板回位、保持和 J6 转向仍未实测。

以下为采集过程及历史交付证据。

## 2026-11-15 实机参考姿态采集补记

用户报告已烧录并按新参考图摆好，提供串口日志。可观察到 SC2 capture / DISABLED；不能仅凭该标识认定板上固件 SHA256 与 ELF 相同。日志前部有截断/拼接，未使用这些内容；后部 20 组连续完整六轴快照用于中位数统计，seq=14301–15251，设备时间 28604–30504 ms，相邻采样间隔 100 ms。六轴在线、有效、setup 掩码均为 3F，反馈年龄最大 1 ms，无需重采本次参考姿态。

| 关节 | 参考原生角度 ° | 样本范围 ° |
|---|---:|---:|
| J1 | 167.525 | 167.524–167.526 |
| J2 | 103.433 | 103.431–103.434 |
| J3 | 164.366 | 164.365–164.367 |
| J4 | 76.384 | 76.383–76.386 |
| J5 | 67.050 | 67.050–67.050 |
| J6 | 67.970 | 67.966–67.973 |

原始日志与参考记录已保存：

- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/reference_feedback_2026-11-15.log
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/reference_pose_2026-11-15.json

记录关联 zongzhuang_2 的模型零角度参考，保持原生多圈角度。用户手工摆放对应关系已记录，尚未测量关节正方向、力矩方向及基座重力，因此 model_alignment_confirmed=false、approved_for_motion=false。它不是新待机目标，也没有写入电机零位或启用运动。下一步保持采集固件，将实物摆到用户认可的待机姿态，采集另一段完整六轴日志。无需重新烧录；单轴模型方向确认仍待后续安排。

## 已确认的事实和行为

- 用户确认新版 URDF 与重装后的物理连接一致，质量包含全部运动部件和末端安装物。
- CAN ID 从底座至末端为 1–6；J1–J3 为 PDA-03，J4–J6 为 PDA-01。
- 用户认可由模型还原的六轴全零外形作为新的下电摆放姿态和模型标定参考。参考图为 C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Models/zongzhuang_2_zero_pose.png。它包含四个模型坐标视图；渲染视角不表示电机正方向或已测得的重力向量。
- 参考图的末端把手朝向与原下电截图不同，按新参考图摆放；这不是要求修改电机零位。用户认可的是新的摆放姿态，不表示已经完成实物摆放和编码器采集。
- 新待机目标需要单独采集；Config/Arm/DrEmpower/standby_pose.json 旧数值保留作历史，valid_for_current_assembly=false。开启自动回位的固件配置会拒绝这个无效记录，Host 测试仍可将历史数值用作算法测试样本。
- 用户已授权 J6 到等效待机朝向时转动最少；J1–J5 继续使用采集的原生绝对目标，不做 360° 折返。

## 模型来源与检查

工程输入：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Models/zongzhuang_2.urdf。
用户提供完整包：C:/Users/gmy20/Downloads/urdf1/urdf1/ROS1/zongzhuang_1。
包中的模型文件为 urdf/zongzhuang_2.urdf，SHA256 为 268ED139710D97E143AD0259E243C3438491EDE043D763F693CC5710E19CC286，与工程输入逐字节一致。该次导出选择 ROS1；包中 ROS2 等其他目录不是本次来源。

- 23 项校验和通过，14 个 STL 引用存在，三角面长度、顶点有限性和质心包围盒检查通过。
- 七个 link、六个 continuous joint，串联关系完整；质量为正，惯性张量正定并满足主惯性矩三角不等式。运动部分质量为 1.115588137 kg。数学检查不代替实物质量测量；质量完整性依据用户确认。
- J1 保留原始近似单位轴 [-0.000020663999840670193, 0.00012244999905584907, 0.99999999228949832]；J2–J6 为局部 +Z。不能把这些值直接当作电机方向。
- 导入工具已改为通用轴角旋转，生成新版数值参数及 97 组双精度势能差分参考。生产 C 后端回归最大绝对误差 3.57627869e-7 N·m，阈值 2e-5 N·m。
- 模型 configured 仍为 0，安装重力、编码器偏置和力矩映射未配置。固件没有运行重力补偿或柔顺拖动。

复核命令：

```text
python Tools/import_urdf_gravity.py --check --export-package C:/Users/gmy20/Downloads/urdf1/urdf1/ROS1/zongzhuang_1
python Tools/inspect_urdf_pose.py --output build/_agent_artifacts/zero_pose.json
./Tools/render_urdf_zero_pose.ps1 -Package C:/Users/gmy20/Downloads/urdf1/urdf1/ROS1/zongzhuang_1 -Transforms build/_agent_artifacts/zero_pose.json -Output C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Models/zongzhuang_2_zero_pose.png
```

## J6 多圈规则

轮到 J6 时，根据当时有效反馈，在已采集的待机角度加减 360° 的等效目标中选择转角绝对值最小者，并只选一次。精确相差 180° 时固定选原生角增加方向；浮点表示在半圈两侧时按实际表示值选较短方向。后续分段、保持、误差和日志均使用选定的原生目标，不反复折返反馈或追着反馈换圈。没有修改电机零位、圈数或持久配置。

例如目标 100°、当前 820°，J6 可直接视为朝向到位；当前 810° 时选 820°，移动 +10°。J1–J5 不采用此规则。现有数值有效性和编码范围筛查保留。该逻辑已在生产规划器与执行器 Host 测试中验证，当前交付采集固件不执行它。

## 最少现场步骤

1. 使用原 CLion control 烧录固定 ELF。采集版输出 SC2 capture、mode=DISABLED，不会在等待 3 s 后自动回位；CAN 仅设置并接收周期反馈，不发送运动、停止、改零点或持久保存指令。
2. 将实物按参考图摆好，包括底座上方结构的朝向及末端把手朝向。告诉 Agent 已摆好、调试串口号。若仍为原 COM7，无需重复配置串口。
3. Agent 只读取约 6 s USART2 反馈并生成 reference 候选记录。参考图定义模型六轴角为零，但在记录实际读数及方向前不标为已标定。随后合并安排单轴方向采集和新待机目标采集。

Agent 接收方式：

```text
./Tools/read_pose_feedback.ps1 -Port COM7 -Seconds 6 -Output C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/build/_agent_artifacts/reference_feedback.log
python Tools/capture_arm_pose.py --input build/_agent_artifacts/reference_feedback.log --kind reference --output build/_agent_artifacts/reference_pose_candidate.json
```

采集工具不发送串口数据，保持 DTR/RTS 关闭；不烧录、不复位、不自动写入活动配置。解析器只接受 capture 配置的六轴有效完整快照，反馈年龄上限沿用 60 ms，原生多圈角度不折返。生成每轴中位数、范围、速度与反馈年龄，保留候选属性，避免把手动运动中的读数说成已确认目标。不会混合重复序号、重启或乱序日志。

## 软件验证与固定交付

- MSVC 19.41 /W4 /WX，5/5 CTest，通过生产只观测配置、生产采集配置、回位规划、回位执行器及 Python 模型/采集工具测试。J6 覆盖正负多圈、半圈、只选一次、保持当前圈数，J1–J5 保留绝对角行为。
- fixed control 仍使用原 MinGW Makefiles 与 CLion CMake，fresh + clean 全量构建零错误零警告。即使传入旧 ON 缓存，项目的 CAPTURE 交付配置也强制关闭自动回位。
- ELF：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf。Cortex-M3 / Thumb-2 / soft-float；USART2 符号存在，回位执行器、定位发送、停止发送和重力控制器符号不存在。
- GNU size text=47,496 B、data=96 B、bss=14,752 B；链接 Flash=47,596/65,536 B，RAM=14,848/20,480 B。SHA256：EBD1481A2BF0CFBD8BB3FBA686744449028ECB3459BBC03E5379F630F980211B。
- 以上为交付构建时的软件证据；用户随后报告烧录并提供参考姿态串口数据，详见本文件的实机采集补记。Agent 未烧录或发出运动命令，运行时间与栈余量尚未实测。新版回位和模型方向仍待现场闭环。未提交/推送 Git，未修改参考工程或下载的模型包。

## 本轮新增文件完整路径

- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Config/App/self_ctrl_delivery.cmake：固定入口的项目内交付配置。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/inspect_urdf_pose.py：显式模型姿态的变换导出。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/render_urdf_zero_pose.ps1：使用对应网格还原零角外形。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/capture_arm_pose.py：只读采集日志的候选姿态汇总。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/read_pose_feedback.ps1：无发送的串口接收工具。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/test_pose_tools.py：模型和采集工具离线测试。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Models/zongzhuang_2_zero_pose.png：用户已认可的参考图。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/REASSEMBLY_ALIGNMENT_2026-11-15.md：本记录。
