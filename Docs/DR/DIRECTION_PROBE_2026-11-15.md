# 一次性方向采集固件

当前交付已更新为真实重力补偿 SC2 gravity1；本文件作为前一阶段的历史记录保留，不能将其“输出 OFF/尚未接入”描述当作新固件行为。操作与当前状态见 [补偿交付记录](GRAVITY_ACTIVE_2026-11-15.md)。

当前状态补记：视频已收到，成功一轮已达到 DONE，并归档到 Calibration/direction_trial_2026-11-15.*。位置符号已用于只计算模型观察；不等于力矩方向确认。固定 control 现为 MODEL / SC2 model163、J2=163°，不再执行本文件描述的四轴试动。当前操作见 [模型观察记录](MODEL_OBSERVER_2026-11-15.md)。

以下保留方向采集交付时的历史说明。

日期：2026-11-15。当前固定 control 为 SC2 directionQ，用户已同意继续剩余 J1/J4/J5/J6 方向采集。基于已完成一轮实机回位的 standbyQ，保留限位查询、无回显兼容、CAN 仲裁处理和中止取消旧命令；不是恢复此前卡在 HOME 的旧 direction 固件。

用户已选姿态对照 A，J2/J3 原生到模型的位置方向均为 +1，其余四轴仍未确认。本版只做原生位置方向观察，不启用重力补偿、力矩模式或柔顺拖动，不改电机零点或永久配置。

## 实际动作

1. 启动核实 J6 限位：短暂停周期流、读取六属性、恢复并观察新反馈，沿用 standbyQ 实机通过的链路。上电至少 3 s 且反馈/查询条件满足后，执行 J2/J3 → 等 400 ms → J1/J4/J5/J6 两组回位。
2. 六轴进入 STBY_HOLD 并保持 2 s，捕获当时实际保持角为本轮基准。J6 保留原生读数，不重置圈数或电机零点。
3. 按 J1、J4、J5、J6 顺序，每轴执行：基准角 +10° → 到位保持 2 s → 返回基准 → 到位保持 2 s。其余轴保持基准，J2/J3 不重复试动。每个阶段复用原插值、阶段间隔及位置确认，四轴第二组仍用同一轨迹时间分批发点。
4. 每次上电仅一轮，最后 dir=DONE、六轴保持，不再重复。故障保留首因并停止活动组，不继续下一轴或自动返回。

回位及试动沿用最高 25°/s、15°/s²、3° 最终误差、100 ms 最终位置确认、10 ms 插值周期；速度静稳门槛和速度反馈中止仍关闭。10° 与 2 s 是观察参数，不是校准结果，集中在 Config/Arm/DrEmpower/dr_standby_limits.h 的 DR_DIRECTION_STEP_DEG / DR_DIRECTION_HOLD_MS。

实际读到的 J6 有效范围为 −179°～179°，待机 −108°。本次预计 J6 为 −108° → −98° → −108°，处于已知有效范围；运行时仍以本次启动读取的范围为准。其他三轴没有在本阶段读取其限位值，不能套用 J6 范围作为它们的事实。本版观察中的原生正向不等于 URDF 正向，须由视频与模型核对后才能填入映射。

## 用户操作

1. 先开始拍摄，再使用原 CLion control 烧录，目标 Seif_Ctrl，路径不改。当前固件烧录后会自动回位并试动。
2. 斜侧方固定视角，把底座、上臂、前臂和末端手柄全部拍入画面。一直记录到 J6 返回后停止，约一分钟，具体取决于初始回位距离。
3. 将完整视频发给 Agent；USART2 持续日志由 Agent 直接读取，无需复制粘贴。不要求用户手动判断电机正反或重新测量已确认的 J2/J3。

串口标识为 SC2 directionQ。dir 为 HOME、J1_OUT/J1_BACK、J4_OUT/J4_BACK、J5_OUT/J5_BACK、J6_OUT/J6_BACK、DONE。dir 表示计划阶段，不等于已执行；需结合六轴反馈与视频。每秒的 J6_RANGE/CAN_HW 诊断保留，可核对无回显计数和限位，其他正常包保留六轴行。USART2 115200/8N1，无流控；USART1 不变。

## 验证与交付

Host MSVC /W4 /WX fresh，25/25 CTest 通过。除原八阶段、2 s 边界、实际保持角捕获、多圈、单轮结束不重复、故障中止/首因/停止/日志预算外，新增完整实机条件回归：配置限位 −179°～179°、临时限位关闭、六项无回显；从会触发旧 252° 选路的 72.001° 回到 −108°，再完成四轴八段试动并返回、J6 全程命令在范围内、J2/J3 不重复运动、参数查询不重做，最终保持不再发点。

新增完整流程最初超过旧 Host 8192 帧追踪容量，已将仅桌面追踪扩到 16384，未修改固件缓冲或运动逻辑。测试未通过不作为实机故障结论。本阶段生产控制算法未更改，仅选择 DIRECTION 和把采集标识区分为 directionQ。

固定入口 DIRECTION 及 scratch 常规 STANDBY、OFF、CAPTURE 四配置 fresh clean 均零错误零警告，复用一个 scratch 构建目录。固定目录故意传入 OFF，实际仍由交付配置强制 ON 且 SELF_CTRL_DIRECTION_PROBE=1。保留原 MinGW Makefiles；直接核对 ELF 可加载段六轴待机角、25°/s、360000 ms、两组掩码 06/39、采集槽位 0/3/4/5、六查询键，核对采集/位置点/停止/USART2 和 Cortex-M3/Thumb/soft-float；无活动重力控制器或旧分段定位输出。OFF/CAPTURE 无运动输出符号。

唯一 ELF：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf。
GNU size：text=63,008 B、data=96 B、bss=15,352 B；链接 Flash=63,108/65,536 B、RAM=15,448/20,480 B。
SHA256：5A15194E43E0E6ED0AD202064B9770CA18F93A68719341E8DC7E3E403CD33FA2。
证据：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/build/_agent_artifacts/directionQ_*，含 Host、各配置构建日志、ELF 符号及验证 JSON。

本阶段实际修改：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Config/App/self_ctrl_delivery.cmake、C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Telemetry/dr_telemetry_format.c、C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_standby_executor_test.c、C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/CMakeLists.txt，另同步现有说明。无新增正式控制模块或文档文件。参考工程、模型、待机目标、方向标定记录均未修改，未提交/推送 Git。

## 实机状态

standbyQ 的一次实机回位与保持通过记录仍保留在 [查询修复记录](STANDBY_QUERY_REPLY_FIX_2026-11-15.md) 和 Calibration/standbyQ_trial_2026-11-15.*。该结果只验证基础回位，不代表本版方向试动已通过。Agent 未代用户烧录、复位或发送串口控制命令；四轴试动效果和位置方向仍待用户这一轮视频与实际日志确认。

历史采集版 direction 的 SHA256 为 6CF5E72D6AB43D8A6B853BB668B63CBE961BF274DA0179B82F4E064061F841CE，当时在 HOME 阶段未完成采集；不得作为当前验证产物或方向标定依据。
