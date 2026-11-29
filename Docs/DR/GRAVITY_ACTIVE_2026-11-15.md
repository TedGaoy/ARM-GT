# gravity1：集成重力补偿试机版

日期：2026-11-15。用户要求合并软件检验，直接推进实际补偿。固定 control 为 GRAVITY，标识 SC2 gravity1。本版已接通真实 0x1D 力矩输出，仍由用户烧录；软件通过不代表实机托举、方向/增益或拖动效果已通过。

## 操作和实际行为

使用原 CLion control、目标 Seif_Ctrl，烧录路径不改。上电仍先正常两组回位，J2=163°、J6=-108°；回位后保持约 2 s，再以约 1.5 s 渐入重力补偿，进入 GC_ACTIVE。发送忙时进度冻结，因此时间是正常总线情况下的近似值。

进入 GC_ACTIVE 后可以轻推观察是否有托举感、是否减轻自重及是否漂移，告诉 Agent 效果即可；串口日志直接读取，不要求复制，也不重复方向视频采集。当前是持续重力补偿加小阻尼，未实现主动推拉触发和停稳自动位置锁定，不能把“持续补偿”称为抓握检测。后两项仍保留在完整目标中。

本版不新增按键或串口命令。生产 Request 接口已实现并经 Host 验证，留给后续模式输入；未接用户输入入口，不能要求用户向现有只接收日志工具输入不存在的退出命令。数据失效与恢复路径已接入实际循环，见下文。Agent 未烧录、复位、发送控制命令或更改电机持久配置。

## 控制链路与交接

CAN ISR 接收环 → DrArmTask 每 2 ms 消费/反馈快照 → 低优先级 TelemetryTask 每 20 ms 独立模型计算/发布目标 → DrArmTask 读取带原始采样时间的缓存 → 重力控制器与阻尼 → 关节/原生力矩转换 → MotorService 全六轴校验 → 三批双帧提交 → bxCAN。

TelemetryTask 的模型计算不依赖日志缓冲是否空闲；格式化和 USART2 发送仍每 100 ms。模型不在 2 ms 高优先级循环计算。此前 F103 的 4.905～5.031 ms 数据用于选择独立 20 ms 更新；本版应用优化后的实际耗时与栈需随本次补偿日志确认，不能用桌面时间冒充实测。

首次进入过程：
1. STBY_HOLD、全部反馈和模型缓存可用、旧发送完成后连续保持 2 s，交出回位执行器所有权；此后不再运行旧回位输出，不会把手动移到的新位置拉回旧待机点。
2. 捕获当前原生位置，用 0x1B 保持位置，同时将模型力矩前馈渐入；不会先切纯力矩再从零慢慢托住。
3. 最后一组位置前馈完成发送后，以同一个请求力矩向量提交第一组 0x1D 直接力矩命令，全部六轴 CAN 完成后进入 GC_ACTIVE。0x1B 的 0.01 N·m 量化与 0x1D 的 float32 之间最多有一个量化步的差别，不插入归零、复位或第二次渐入。
4. 活动期间按最新模型重力减去速度阻尼，目标先限幅、滤波、再限变化率。每个六轴采样冻结，按 J2/J3、J1/J4、J5/J6 三个双帧批次发送，上一批未完成时不推进下一批；每个新采样至少间隔 20 ms，不追赶时间。总线上帧仍串行，不宣称六轴同时执行。

DrArmTask 是唯一电机命令提交者。位置、力矩、退出和停止均经 MotorService。TelemetryTask 只发布模型缓存和发日志，不向电机输出。没有新增运动任务、动态内存、阻塞打印或无界重试。

## 方向、单位与试机参数

沿用视频/用户确认的位置符号 +/+/+/-/+/- 及原参考偏置，不改零位。厂家协议和 [官方 SDK](https://github.com/DrRobotTech/drempower-wiki/blob/master/4-%E5%BA%93%E5%87%BD%E6%95%B0/python/DrEmpower_can.py) 说明原生反馈是输出轴 deg/rpm/N·m；力矩直接命令为 0x1D、float32 N·m，直接输入模式 1 的值来自 [官方枚举](https://github.com/DrRobotTech/drempower-wiki/blob/master/4-%E5%BA%93%E5%87%BD%E6%95%B0/python/interface_enums.py)。

按功率坐标关系，q_model=direction×(native-reference)，tau_native=direction×tau_model。本版命令符号由这个关系构造，没有套用 MC02_Test 方向表，没有再次乘减速比，没有用单姿态反馈拟合比例。参考 JSON 中独立实测 torque_directions 仍为空、empirically_calibrated=false；torque_ready=1 仅表示试机协议/坐标转换可用，不是物理标定通过。原生反馈与模型预测仍分别记录。

全部参数集中于 Config/Arm/DrEmpower/dr_gravity_trial_config.h 和 dr_gravity_control_user_config.c，均为首次集成试机算法候选，不是电机额定/已标定连续能力：
- 模型重力比例 1.0，基座重力仍为名义 (0,0,-9.81) m/s²。
- 各轴软件力矩上限 N·m：0.4 / 2.5 / 1.5 / 0.4 / 0.4 / 0.25。
- 各轴变化率 N·m/s：1 / 2 / 2 / 0.5 / 0.5 / 0.5。
- 各轴阻尼 N·m/(rad/s)：0.08 / 0.20 / 0.15 / 0.03 / 0.03 / 0.02；滤波 5 Hz。
- 渐入 1500 ms，渐出 1000 ms，模型缓存年龄容限 100 ms，六轴发送沿用原 6000 ms 等待。
- 回位仍为 25°/s、15°/s²、3° 到位、60 ms 反馈窗口；原速度中止和静稳门槛保持关闭。没有给补偿另加反馈速度/加速度中止门槛。

## 退出、异常与恢复

请求关闭或反馈/模型暂不可用时，先取消旧在途请求，保留取消/失败统计，不算作一轮成功。反馈可用则先捕获当前位置，以当前力矩切回位置前馈，再渐出至零前馈并保持；退出后的目标是当时的位置，不是待机目标。

反馈不可用时，不伪造当前位置：从上一请求力矩渐出，允许在缺反馈时继续发送减小力矩的命令；六轴零请求完成 CAN 后等待真实反馈，再捕获位置保持。反馈/模型恢复、请求仍开启时，保持 2 s 后重新平滑进入。退出过程中重新开启不会跳过零发送确认。请求关闭则保持，不自动再次开启。

非法数值、ID/配置错误、Bus-Off 或确定发送失败锁存 GC_FAULT，先取消旧请求，再通过服务层对六轴逐个发 EStop，分别记录完成和失败。忙不消耗停止尝试；最多三次、50 ms 间隔，沿用既有策略。故障原因、关节、字段、时间和值不被之后恢复覆盖；不盲目清错误或重启运动。EStop/零力矩的 CAN 完成都不等于物理停止或实测零力矩。此前 CAN 仲裁处理策略未在本轮改写，不宣称其他轮次的历史仲裁超时已经消失。

## 日志

状态：GC_PRELOAD、GC_ACTIVE、GC_EXIT、GC_HOLD、GC_FAULT。GC_PRELOAD 同时涵盖位置预载和六轴切换尚未全部发送完成的阶段。

GC 诊断包在活动时每秒前 200 ms 替代六轴行，故障时优先输出；其余包保留原生角度、速度与反馈力矩，预算仍为 768 B/100 ms：
- can_torque：已完成 CAN 发送的 0x1D 轴掩码，不是驱动模式回读；pending/sent 表示本采样提交与完成状态。
- cycles=requested/completed：请求六轴采样与整轮 CAN 完成次数，失败/取消不冒充完成。
- native_mNm：最后冻结的原生力矩请求；model_mNm：模型坐标重力预测，二者不同。
- clamp/rate：限幅与变化率轴掩码；exit 为普通退出原因，fault 为锁存首因。
- fault/exit 原因编号：0 无，1 请求，2 反馈，3 模型，4 非法数值，5 发送，6 Bus-Off，7 配置。
- field：1 角度 deg，2 速度 rpm，3 原生反馈 N·m，4 模型目标 N·m；fv_milli 是该字段的千分单位，fv_ok=0 可能是触发数据本身 NaN/Inf，不可把打印的零当作有效触发值。
- age_ms、timing/us/max_us 为模型源数据年龄及 DWT 测量；stack_B 为控制/遥测任务各自历史栈余量。控制栈查询每 100 ms，不改变控制判定。
- stop_can/stop_fail 为停止命令 CAN 发送结果，不是实测停住标志。

## 验证、资源和交付

MSVC /W4 /WX：Debug 47/47、Release 优化构建 47/47 CTest 通过。新增集成测试直接调用生产 runtime、控制器、坐标转换、模型、服务、驱动与协议：
- 预载后切入 0x1D，逐轴请求值在量化差内连续；共享 J2/J3 批次、双邮箱部分完成、冻结整组、忙时不推进。
- 退出捕获当前位置、零发送完成后保持、渐入中提前退出、失去反馈后等待真反馈、模型延迟/恢复、退出再进入和时钟回绕。
- 阻尼增量与各轴原生速度的乘积为负，包含负坐标符号；整组六轴预校验，非法后轴不得让前轴先发送。
- 非法模型/原生数值、错误 ID、确定发送失败/超时、Bus-Off、取消旧请求、首次原因及忙时停止不耗尽尝试；编码和最大计数日志预算。
- 原回位、限位/无回显、模型 97 姿态势能差分、采集/日志工具等回归保留。

GRAVITY、MODEL、STANDBY、OFF、CAPTURE、DIRECTION 六配置 fresh clean 均零错误零警告，复用单一临时固件目录。固定入口故意传入旧 OFF/观察缓存，实际仍由 GRAVITY 项目配置强制正确功能。应用源追加 -Os，保留 Debug -g3、原 MinGW Makefiles 和 HAL/RTOS 对象库原选项，不使用 fast-math；代码体积问题已解决。位置回位编译常数、数学和故障检查保持。

实际 ELF 已直接核对 Cortex-M3 / Thumb-2 / soft-float、SC2 gravity1、活动 runtime/控制器/0x1D/位置前馈符号、六轴待机目标及映射、1.0 比例、限幅/变化率/滤波/渐入渐出/阻尼数据。OFF/CAPTURE 无运动发送符号，其他非重力配置无活动 runtime/0x1D 符号。详细证据为 build/_agent_artifacts/gravity1_*。

唯一文件：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf。
GNU size：text=58,484 B、data=96 B、bss=17,416 B；链接 Flash=58,584/65,536 B、RAM=17,512/20,480 B。
SHA256：FD484D6B51C69471799A368E2697B47C6D26E160CAA8DDD048B97EA303673359。

控制栈 1536 B、遥测栈 2560 B；静态编译报告 DrArmTask_Run=528 B、runtime Update=128 B、TelemetryTask_Run=1104 B、模型后端=520 B。这些不是整条动态调用链或实测 high-water，当前优化版实际时间/栈及补偿效果统一留给同一次试机检查。未修改参考工程，未 stage/commit/push，未代烧录。

新增正式文件：
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Tasks/Application/DrEmpower/Component/dr_gravity_runtime.c
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Tasks/Application/DrEmpower/Component/dr_gravity_runtime.h
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Config/Arm/DrEmpower/dr_gravity_trial_config.h
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_gravity_runtime_test.c
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/GRAVITY_ACTIVE_2026-11-15.md

