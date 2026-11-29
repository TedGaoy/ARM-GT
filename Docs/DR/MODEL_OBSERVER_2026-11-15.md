# model163：J2 待机目标与重力模型观察

当前交付已更新为真实重力补偿 SC2 gravity1；本文件作为前一阶段的历史记录保留，不能将其“输出 OFF/尚未接入”描述当作新固件行为。操作与当前状态见 [补偿交付记录](GRAVITY_ACTIVE_2026-11-15.md)。

日期：2026-11-15。当前固定 control 选择 MODEL，串口标识 SC2 model163。本版已获得一次上板回位保持与模型观察数据，J2 新目标、观察耗时和遥测栈余量见文末实机补记。重力实际输出、力矩方向/比例验证、阻尼拖动、推拉触发及停稳后的模式交接仍未完成，不能将本版称为补偿或拖动验收版。

## 实际行为及操作

1. 使用原 CLion control 烧录，目标 Seif_Ctrl，路径不改。Agent 未代烧录、复位或发送串口控制命令。
2. 正常回位到保持后等待约 10 秒，告诉 Agent 已完成；原 COM7 持续接收工具仍在运行，本次只读核查确认进程和端口存在。不需要重复上传方向视频，也不需要复制串口文本。
3. Agent 核对 SC2 model163、J2 实际角度、MODEL 行及首次异常。此时继续由电机位置环保持，不能靠直接手掰来检验拖动。

两组回位仍为 J2/J3 → 400 ms → J1/J4/J5/J6，上电至少 3 s、25°/s、15°/s²、3° 到位连续 100 ms、反馈窗口 60 ms。速度静稳门槛及速度反馈超限中止保持关闭。J6 限位查询、无回显兼容和可达等效选路保留。新 J2 命令目标为 163°；JSON 中保留历史采集值 159.332° 及原 min/max，min/max 是采样范围，不是新目标或机械限位。其余目标为 J1=167.653°、J3=103.599°、J4=73.038°、J5=61.746°、J6=-108°。

固定入口关闭了四轴试动。CAN 仲裁重试策略本轮未更改，也未为此另行安排试机；另一轮 J1 发送超时仍是历史已观察问题，不因成功一轮而宣称消失。

## 已有视频与方向证据

原视频 4989bc4c1568cf09c1a7feb51f6cef6d.mp4 时长约 57.74 s。已结合成功一轮日志，对照 J1/J4/J5/J6 OUT/BACK 的图像变化与 zongzhuang_2 的关节轴；J2/J3 沿用用户选 A 的记录。位置/速度方向采用：

| 关节 | 原生读数增加对应的模型方向 | 参考原生角度 ° |
|---|---:|---:|
| J1 | +1 | 167.525 |
| J2 | +1 | 103.433 |
| J3 | +1 | 164.366 |
| J4 | -1 | 76.384 |
| J5 | +1 | 67.050 |
| J6 | -1 | 67.970 |

J1 观察整臂绕基座转向；J4 和 J6 观察手柄相对上游结构的滚转；J5 观察末端相对前臂的抬升。位置符号是视频动作对照的推断，用于只计算观察，不等于精确零位、力矩方向/增益或实际补偿验证。参考记录保留 model_alignment_confirmed=false、approved_for_motion=false 及全部未确认的 torque_directions。手工参考姿态的误差没有被包装成精密标定。

原生角度保留多圈，模型角度为 direction × (native - reference) × π/180，不在反馈层折返，也不把新待机角当模型零位。配置由参考 JSON 在配置时生成，检查六轴、符号和对应 URDF SHA256；不重复手填零位。机械 ready 掩码 3F 仅表示位置转换数据可用，torque_ready 仍为 0。当前模型安装重力采用用户已确认的 base_link -Z，大小为名义 9.81 m/s²。

成功一轮从启动到 DONE（约 55.8 s）的原始片段与各保持端点摘要已存档到 Calibration/direction_trial_2026-11-15.log 和 .json；它对应旧 J2=159.332，不验证本版 J2=163。另一轮失败不混入成功片段。视频绝对路径、SHA256 和对照时间保存在 reference_pose_2026-11-15.json。

## 模型调度、日志和资源测量

DrArmTask 仍每 2 ms 独占反馈消费和位置命令；TelemetryTask 每 100 ms 读取快照，只在 STBY_HOLD 下执行只计算模型观察，然后格式化和发送 USART2 日志。observer 模块没有 MotorService/BSP 发送调用，Host 单独链接它时也不需要实现电机发送函数。原生反馈 → 位置坐标转换 → 已有生产重力模型这一链已接通，力矩输出没有接通。

低优先级任务的模型计算可以被控制任务抢占。计算依据该次快照；运行前会把快照滞后时间加到反馈年龄中，超过原 60 ms 窗口时明确标为 STALE。模型或映射错误返回明确状态，不把全零结果当成功。观察不改变运动判定，不在控制循环打印、分配内存或等待模型计算。

每秒一个 MODEL 包替代六轴行；原每秒 J6_RANGE 包保留，不增加 768 B/100 ms 上限。字段：

- result：0 等待保持、1 有效、2 反馈过期、3 映射未配置、4 非法数值/配置、5 模型未就绪或计算失败。
- pos：位置转换掩码；torque_ready=0、output=OFF 明确表示没有力矩输出。
- q_mrad：模型关节角，毫弧度；compensation_mNm：模型坐标中的预测补偿力矩，毫牛米。它不是原生力矩命令，不能未经方向转换直接下发。
- timing、us、max_us：DWT 周期计数测得的本次/最大经过时间；包含被高优先级任务抢占的时间。计数器未工作时 timing=0，不能将其当作 0 us。
- stack_free_B：遥测任务历史栈余量。TelemetryTask 在 MODEL 下为 2560 B，DrArmTask 保持 1024 B。必须看实机 high-water，不能用静态估算代替。

编译器静态报告：TelemetryTask_Run=464 B、observe_model=104 B、observer=40 B、模型接口=48 B、后端=560 B，其直接辅助函数最大 80 B，主计算调用路径约 1296 B；尚不包含库函数内部、异常栈或完整动态最坏情况。初始化直接使用模型的既有静态副本，没有在主栈上再复制一份模型。当前 100 ms 是观察采样周期，不是已经测定的正式补偿更新周期。

## 控制器修复与验证

独立重力控制器现在以 enable 电平等待 ready，不再丢失先使能后就绪的请求。运行中 ready 失效或取消使能，从最后实际请求输出的快照渐出；不继续读取不可用模型目标。退出计时结束后仍遵守 slew，直到各轴请求确实为零才进入 ZERO_CONFIRM。等待调用方确认零帧发送完成后才释放所有权；请求零不是电机实测零。退出期间重新使能也先完成退出，再正常渐入。NaN/Inf、配置错误及 estop 锁存 FAULTED，由所有者负责停止/显式重置；普通渐出与故障不是同一种退出语义。

该控制器尚未绑定活动固件输出，控制器测试通过不等于模式交接已经实现。已有通用 SendTorque/SetRunMode 仍禁用。厂商 [set_torque 实现](https://github.com/DrRobotTech/drempower-wiki/blob/master/4-%E5%BA%93%E5%87%BD%E6%95%B0/python/DrEmpower_can.py) 和工程内 240627 协议确认直接力矩使用 0x1D、float32 N·m、直接输入模式 1；这仅解决编码来源，不是本臂力矩方向或比例的实测证明。本轮没有修改电机持久配置或额外添加摩擦补偿、积分、推拉门槛。

MSVC /W4 /WX fresh 27/27 CTest 通过：
- 控制器覆盖先 enable 后 ready、ready 丢失、快速渐出与慢 slew、滤波开/关、等待零确认、退出再进入、符号/限幅、非法及溢出数值。
- observer 调用实际坐标转换与生产模型，97 姿态逐一对比独立势能差分参考，覆盖负方向、多圈、失去模型、过期/非法输入和遥测预算。
- 原回位、限位读取、无回显、停止/首因、CAN、采集工具等回归通过。J2 新目标参与本次生产规划器/执行器回归。

固定 MODEL 和临时常规 STANDBY、OFF、CAPTURE、DIRECTION 五配置 fresh clean 均零错误零警告。临时四配置顺序复用 build/_agent_firmware。总临时验证目录约 140.3 MB，小于 2 GiB。未修改参考工程，未 stage/commit/push。

## 唯一交付与剩余工作

C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf
- 保留 MinGW Makefiles、Cortex-M3 / Thumb-2 / soft-float。
- GNU size：text=65,116 B、data=96 B、bss=16,416 B。
- 链接 Flash=65,216/65,536 B，RAM=16,512/20,480 B。Flash 仅余 320 B；后续接入实际补偿前必须处理代码体积，不能假定当前还能直接容纳完整输出/拖动代码。
- SHA256：9A31A09C4C04F6EA3877FC2151E645CFF9C1A3B36741BBF7655DD855B147A58C。

已直接读取 ELF 可加载数据确认 J2=163、六轴目标、25°/s、360000 ms、六轴参考/符号、重力向量和两个栈大小；核对 observer/位置发送符号存在、活动重力控制器与通用力矩/模式输出符号不存在。证据位于 build/_agent_artifacts/model163_*，verify_model163.py 可重复核查。

下一步先读取本版上板数据，检查 J2 保持角、模型预测量级及 F103 时间/栈，再设计最少的原生力矩方向/比例验证。随后才启用实际重力输出与阻尼、位置/力矩交接、主动推拉检测及停稳保持。控制器及模型软件测试不能替代这些实机工作；本次不宣称完整控制链路或柔顺拖动已完成。

本阶段正式新增文件完整路径：
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake/self_ctrl_model_alignment.cmake
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Modules/ArmModel/DrEmpower/dr_model_observer.c
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Modules/ArmModel/DrEmpower/dr_model_observer.h
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_gravity_controller_test.c
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_model_observer_test.c
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/direction_trial_2026-11-15.log
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/direction_trial_2026-11-15.json
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/MODEL_OBSERVER_2026-11-15.md



## 2026-11-15 实机补记：回位、J2=163 与只计算观察通过一轮

用户报告已完成烧录及等待。Agent 只读取原接收日志，未发送串口/CAN 控制命令、复位或再次烧录。最新运行观察到 SC2 model163；并未回读板上 Flash 校验和，不能仅凭串口标识宣称物理固件字节校验通过。

正式归档窗口为设备 1508～119908 ms；更早一段约 3 s 启动片段在再次开始后中断，未混入本轮统计，不从这段信息猜测复位原因。最新一轮最早 0～1508 ms 没有收全，因此不宣称记录了全部冷启动。已完整观察 STBY_WAIT → 3008 ms J23 → 7108 ms J23_WAIT → 7508 ms J1456 → 16608 ms STBY_HOLD，未见中止。其后保持至本次存档结束。

- J2 保持中位数 163.000°，范围 162.998°～163.002°，828 组完整六轴保持样本；最大反馈年龄 2 ms。其他轴也保持各自目标，J6 为 -108° 附近。
- CAN 4412 次入队/发送完成，失败、忙、总线错误、仲裁丢失、丢包和 UART 错误均为 0；该结论仅涵盖本轮记录，不撤销其他轮次的历史仲裁超时。
- 回位后共有 103 组有效 MODEL 记录：result=1、pos=3F、values_ok=1、timing=1、torque_ready=0、output=OFF。回位前 result=0 为预期等待状态。
- DWT 经过时间 4905～5031 us，中位数 4984 us，日志累计最大 5031 us；包含高优先级任务抢占，不能把它当作隔离计算 WCET，也不能据此宣称已测过 20 ms 补偿更新。
- TelemetryTask 配置 2560 B，历史栈余量最低 1144 B，观察期没有继续下降；本次未测量 DrArmTask 自身 high-water。控制 miss 始终为 0。当前 100 ms 低优先级观察没有观察到控制漏周期，不等于所有负载的实时性已验收。

| 关节 | 模型预测补偿 N·m（模型坐标，日志精度） | 位置保持下原生力矩反馈中位数 N·m |
|---|---:|---:|
| J1 | 0.000 | -0.240 |
| J2 | 0.136 | 0.160 |
| J3 | -0.529 | -0.360 |
| J4 | 0.006 | 0.060 |
| J5 | 0.091 | 0.360 |
| J6 | 0.000 | -0.060 |

两列坐标含义不同，且位置保持反馈包含摩擦、偏置及负载估计等影响，不能由单一姿态的差值或比值标定力矩增益，也不能据此宣称模型补偿正确。尤其 J5 预测约 0.091 N·m、原生反馈中位数约 0.36 N·m，差异需要在后续方向/比例和实际输出试验中核查，暂不凭该数据添加摩擦补偿或修改模型质量。

本轮可以确认的是：J2 新目标有效、两组回位及保持完成、真实 MCU 上只计算模型链路可运行、当前观察任务的时间和栈有了数据。下一步实际输出前仍需力矩方向/比例验证、代码体积处理及位置/力矩模式交接；重力实际补偿与柔顺拖动仍未启用。当前实现的观测经过时间超过 2 ms，后续保持较低优先级独立更新，若优化计算或改变周期需重新实测，不能把整个模型直接塞入现有 2 ms 运动循环。

新增数据完整路径：
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/model163_trial_2026-11-15.log
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/model163_trial_2026-11-15.json

本轮仅新增实机数据与同步说明，固件及交付 SHA256 未变，无需因存档重新构建或烧录。
