# 构建与验证

## 当前交付：2026-11-24 teach3 循环DMA接收

USART2_RX改为256 B循环DMA，处理回卷/溢出和错误后任务内恢复，PA3弱上拉及IOC同步；保留原补偿参数、重传与A实测到位门控。固定ELF SHA256 `A53DC353F3FABC9780CC4AB034212F5902924CCBE2C22970B43C5130711F0ACF`，Flash65068 B、RAM18616 B。Host Debug/Release各75/75、PC63/63，七配置fresh clean零警告零错误。未代烧录/复位/回放，实际传输及停发现象待验证；后续旧teach2日志中的CAN发送故障另行记录，原故障语义保留。[本轮证据](../DR/TEACH_RX_DMA_2026-11-24.md)。下方为历史记录。

## 当前交付：2026-11-24 teach2 回放修复

新增首帧确认、未确认帧缓存/重传、幂等握手和START重试；返回A后等待实测到位再放行A→B，增加RX/CRC/序号计数和PC下发日志。保留当前用户补偿参数与旧示教文件。固定原ELF SHA256 `228ED2CCCCFA01C9300C2D9A541053F0D7F3F61CE11C9BD3053398D47B512BF4`，Flash63676 B、RAM18536 B。七配置fresh clean零警告零错误；Host Debug/Release各74/74、PC63/63，含丢帧/CRC与实测起点门控测试。未代烧录或实际回放。详见 [本轮使用与验证](../DR/TEACH_REPLAY_FIX_2026-11-24.md)。下方为历史交付。

## 当前交付：2026-11-24 teach1 示教与实机回放

固定 control 保持 GRAVITY，增加同 USART2 双向轨迹协议、接收端全量示教录制、保形三次插值、五次起点过渡、缓冲位置回放及停止/恢复拖动。模型在实机回放时仍随实测反馈；用户当前重力增益与阻尼未修改。原唯一 ELF：`cmake-build-debug/Seif_Ctrl.elf`。Flash63360 B、RAM18520 B；SHA256 `ADB047BDB8346A995E62697EED21D3EE300883136752D43E4E82831F2A786675`。固定 MinGW Debug fresh clean 零错误零警告，其他六配置同样通过；Host Debug/Release各73/73、PC60/60。未代烧录、未执行串口控制或实机回放。详见 [使用方法、模式和验证](../DR/TEACH_REPLAY_2026-11-24.md)。

以下为历史交付，其中“当前”指记录时点。

## 当前交付：2026-11-16 static1 集中静态采样

固定control已切STATIC_CALIBRATION：原限位/回位后，七姿态双向接近，14个窗口各等1 s采3 s，结束待机位置保持；全程力矩前馈0，不进入纯力矩补偿。新增J2/J3/J5驱动参数只读核查、同快照CAL数据、界面进度和离线候选分析，不自动应用拟合。Host Debug/Release各69/69、PC47/47，七配置fresh clean零错误零警告。ELF SHA256：A9C2DEA1B90EF7FA8A97C6B9F2CD4DC0FB454F78471D74CA1E5D673962CB25A7；Flash57264 B、RAM17528 B。未代烧录，实际采样/栈余量待用户本版日志。详见[采样交付与操作](../DR/GRAVITY_STATIC_COLLECTION_2026-11-16.md)。

以下为历史交付，其中“当前”指记录时点。

## 当前交付：2026-11-16 J1/J2 待机中心限位

J1/J2 驱动两层范围在启动时按需迁移并读回为待机±180°，保留电机内部零点与临时限位开关；不保存电机 Flash，每次固件启动重新应用。界面增加待机相对角和真实 LIMITS 确认。用户已确认重开软件后 J4/J6 方向正常，本轮不再翻转方向、不改补偿增益。Host Debug/Release 各62/62，PC43/43，六配置fresh clean零错误零警告。固定 GRAVITY ELF SHA256：6E80610CC14537AF9AD7F005A023AF72EF07AEC884410718C89EB1459511C613；Flash60780 B、RAM17704 B。未代烧录或写实物，限位实际生效及新栈余量待本版观察。详见[本轮交付](../DR/J12_STANDBY_CENTERED_LIMITS_2026-11-16.md)。

以下为历史交付，其中“当前”指记录时点。

## 当前交付：2026-11-16 J4/J6 方向修正

按用户现场观察，将共享映射中的 J4/J6 从 −1 修正为 +1，固件位置/速度及共轭力矩变换与 PC 显示一致。用户明确暂缓 J1/J2 零点和限位。固定 control 仍为 GRAVITY；六配置 fresh clean 零错误零警告，Host Debug/Release 各47/47，PC37/37。固定 ELF SHA256：6AC4714678B3E416E0DB06269F79C4B1D472601329B387B00188267D77278C80；Flash58904 B、RAM17512 B。未代烧录。最新实机日志及用户反馈确认 J3 自行顶起、J5 下坠，方向修正不足以解决二者幅值失配，未猜测调整增益。详见[本轮诊断](../DR/GRAVITY_DIRECTION_DIAGNOSIS_2026-11-16.md)。

以下为历史交付，其中“当前”指记录时点。

## 当前交付：2026-11-16 实物跟随与遥测时序修复

GRAVITY 固定入口新增 P3 轻量真实角度流，详细 SC2 诊断改为 200 ms；PC 兼容 goal、独立线程接收并以最新值渲染，增加频率/FPS/延迟指标。保留用户新待机目标及原电机控制、重力和故障语义。Host Debug/Release 各47/47、PC36/36通过；六配置fresh clean零错误零警告。固定ELF SHA256：5A273ACED0EB6A1B32E33B43CB46765D548854029E31C1C032453BBE379321A8；Flash58904 B、RAM17512 B。未代烧录，现场时序与补偿效果待新一轮观察。详见[本轮修复与重新开始步骤](C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/MUJOCO_STREAM_REPAIR_2026-11-16.md)。

以下为历史交付，其中“当前”指记录时点。

## 当前交付：2026-11-15 gravity1，真实重力补偿试机

按用户要求合并软件检验，固定 control 已切 GRAVITY，SC2 gravity1。保留 J2=163° 和原两组回位/宽松判定；回位保持 2 s，位置保持中渐入模型力矩约 1.5 s，再切真实 0x1D 补偿并持续加小阻尼。模型低优先级独立 20 ms 更新，DrArmTask 唯一发送；普通数据失效按当前位置保持/恢复处理，故障保留首因并停止六轴。命令符号按协议输出轴与已有位置映射构造，不是实测增益标定。主动推拉触发、停稳自动位置锁定尚未接入。Debug 与优化 Release 各 47/47 测试，六配置 fresh clean 零错误零警告。应用 -Os 保留 Debug 符号与原 MinGW Makefiles；Flash=58,584 B、RAM=17,512 B。唯一 cmake-build-debug/Seif_Ctrl.elf SHA256：FD484D6B51C69471799A368E2697B47C6D26E160CAA8DDD048B97EA303673359。实际符号、常数和架构已核对，未代烧录；实际效果、时间与栈由这一版试机统一检查。详见 [实际重力补偿交付](../DR/GRAVITY_ACTIVE_2026-11-15.md)。

以下均为历史记录，其中“当前”指各次记录时点。

本次实机补记：用户已烧录 model163。一轮日志确认 16.608 s 进入六轴保持，J2=163.000°（162.998～163.002°）；103 组有效模型样本，经过时间 4905～5031 us，遥测栈最低剩余 1144 B，控制 miss=0，CAN 4412/4412 完成且本轮失败/仲裁丢失均 0。仍为位置保持、力矩输出 OFF，不代表实际补偿/拖动验证通过。原始片段及统计已归档到 Docs/DR/Calibration/model163_trial_2026-11-15.*，具体见模型观察专项记录末尾。

## 当前交付：2026-11-15 model163，J2=163° 与模型观察

固定 control 为 MODEL，SC2 model163。J2 新目标 163°，原两组回位与宽松判定保留，四轴试动关闭。方向视频与成功一轮日志已对照，位置方向 +/+/+/-/+/- 用于只计算观察；力矩方向仍未验证。保持后 TelemetryTask 每 100 ms 计算模型，记录预测力矩、DWT 时间与栈余量；实际力矩输出和拖动尚未接通。独立重力控制器已修复 enable/ready、ready 丢失与渐出连续性。Host /W4 /WX fresh 27/27，MODEL/STANDBY/OFF/CAPTURE/DIRECTION fresh clean 零错误零警告，原 MinGW Makefiles 保留。text=65,116 B、data=96 B、bss=16,416 B，链接 Flash=65,216 B、RAM=16,512 B；SHA256：9A31A09C4C04F6EA3877FC2151E645CFF9C1A3B36741BBF7655DD855B147A58C。已直接检查 ELF 参数与符号，未代烧录。下一步原 control 烧录、回位保持约 10 秒，日志由 Agent 读取。详见 [模型观察与本轮验证](../DR/MODEL_OBSERVER_2026-11-15.md)。

以下为历史交付；其中“当前”均指各次记录时点。

## 当前交付：2026-11-15 directionQ 剩余四轴方向采集

用户同意继续方向采集，固定 control 选择 DIRECTION，标识 SC2 directionQ。保留 standbyQ 已通过回位的限位/无回显/发送修复，回位保持 2 s 后按 J1/J4/J5/J6 正向 +10° 并返回、端点 2 s，一轮结束保持；J2/J3 不重复试动，仍不启用重力或力矩输出。Host /W4 /WX 25/25，新增实际 −179°～179° 与无回显的完整回位加八段试动验证。固定及常规 STANDBY/OFF/CAPTURE fresh clean 均零错误零警告。text=63,008 B、data=96 B、bss=15,352 B；链接 Flash=63,108 B、RAM=15,448 B。SHA256：5A15194E43E0E6ED0AD202064B9770CA18F93A68719341E8DC7E3E403CD33FA2。原 MinGW Makefiles 和唯一 cmake-build-debug/Seif_Ctrl.elf 保留，已直接核对实际 ELF 功能及参数；未代用户烧录。当前操作及验证见 [方向采集说明](../DR/DIRECTION_PROBE_2026-11-15.md)。

以下为历史交付；standbyQ 实机回位记录保留，不等于当前四轴采集已验证。

## 当前交付：2026-11-15 启动查询无回显兼容与诊断节拍修复

固定 control 为 SC2 standbyQ。上版实机六轴反馈齐全且 CAN 15/15 成功，但启动读取未放行；已修复厂商无键/类型回显格式的兼容缺失，并用启动阶段暂时暂停 J6 周期反馈、读取后恢复与新反馈确认隔离共享 0x1E。遥测不再用 seq%10 定时，改按时间窗口，补测实际采样节拍。原两组回位、25°/s、3° 和已关闭的速度静稳门槛保持。Host 24/24，全部受影响配置 fresh clean 零错误零警告。text=62,228 B、data=96 B、bss=15,320 B，链接 Flash=62,328 B、RAM=15,416 B。SHA256：93AF95578C899C9B7D2A219560EE69C0BE9B1D478D3AF4D2E3C94BF8E41C52D9。唯一 ELF 及 MinGW Makefiles 入口不变；新固件未代用户烧录。细节及未完成实机验证见 [查询兼容修复](../DR/STANDBY_QUERY_REPLY_FIX_2026-11-15.md)。

本次实机补记：用户已烧录并报告正常，日志完整观察 STBY_WAIT → J23 → 400 ms 等待 → J1456 → STBY_HOLD。实际 J6 配置限位为 −179°～179°、临时限位关闭，无回显回复 6 项全部读取完成，最终 −108° 到位；CAN 仲裁 2 次已处理，发送失败/总线错误均 0。当前版保留为已验证一轮回位的基线，不代表全部冷启动或重力/拖动验收。原始截取与 JSON 在 Docs/DR/Calibration/standbyQ_trial_2026-11-15.*；详见专项记录末尾。本次只更新文档和实机数据，固件指纹不变。

以下为历史交付，standbyR 已被替代。

## 当前交付：2026-11-15 回位限位选路与发送修复

固定 control 已恢复 STANDBY，标识 SC2 standbyR，方向采集暂停。启动前只读核实 J6 配置/运行时角度限位，仅在有效范围中选择 -108° 的最近等效目标；CAN 区分 ALST/TERR，只有确定未发出的仲裁失败允许在原 6 s 内重新提交，中止取消旧命令。保留两组同步、25°/s、3° 到位和已关闭的速度静稳门槛。18/18 Host /W4 /WX，固定入口及独立 ON/OFF/CAPTURE/DIRECTION fresh clean 均零错误零警告。text=61,376 B、data=96 B、bss=15,264 B，链接 Flash=61,476 B、RAM=15,360 B。SHA256：298A4A8814F95BB23C22B223EA3DDA758C480FCC19D421FCAB0EFBAB793BF2E5。已直接核对 ELF 架构、可加载目标与功能符号，原 MinGW Makefiles 保留。唯一文件仍为 cmake-build-debug/Seif_Ctrl.elf。未代用户烧录，新版实际限位与震动改善待用户试机，不宣称已闭环。证据、日志解释和最少操作见 [本轮修复记录](../DR/STANDBY_RANGE_TX_FIX_2026-11-15.md)。

以下为历史交付，原方向采集不再是当前固定功能。

## 当前交付：2026-11-15 一次性方向采集

固定 control 为 SC2 direction。先执行原两组回位，再在实际保持姿态基础上，逐个测试 J1/J4/J5/J6 原生正向 +10° 并返回，每个端点观察 2 s，完成一轮后保持；J2/J3 不再测试，重力/力矩模式仍未启用。Host /W4 /WX 9/9 通过，DIRECTION 固定入口 fresh + clean、常规 STANDBY、OFF 和姿态采集四配置均零错误零警告。text=58,840 B、data=96 B、bss=15,136 B，链接 Flash=58,940 B、RAM=15,232 B。SHA256：6CF5E72D6AB43D8A6B853BB668B63CBE961BF274DA0179B82F4E064061F841CE。原 MinGW Makefiles 和唯一 cmake-build-debug/Seif_Ctrl.elf 保留。Agent 未烧录或实机验证，下一步仅需用户用原 control 烧录并拍摄一次完整动作，日志自动读取。详见 [方向采集说明](../DR/DIRECTION_PROBE_2026-11-15.md)。

以下普通回位交付为历史版本；串口记录工具仍适用于当前固件。

持续串口记录工具已加入，使用及文件位置见 [串口记录说明](SERIAL_LOGGER.md)。这是 PC 侧接收工具，不修改下述交付固件；Windows Host CTest 8/8 通过，增加的 serial_logger 包含五项场景，验证实时文件增长、原始字节、停止、重复启动及历史文件保留。COM7 已实际接收并持续落盘；采集开始时设备已在 STBY_HOLD，不视为本次已记录或验证完整回位。

## 当前交付：2026-11-15 两组回位与 J6 -108°

固定 control 为 SC2 standby2g：启动、到位、保持取消速度静稳门槛；J2/J3 完成后等 400 ms，J1/J4/J5/J6 同组连续插值，指令最高 25°/s、加速度 15°/s²，实际运动组最终位置误差 3° 内持续 100 ms。J6 目标改为 -108°，第二组开始时一次选择最近等效原生角。Host /W4 /WX 7/7，覆盖新轴序、上电速度波动、四轴共享采样、批次忙/失败、四轴停止、首因、多圈和保持。固定 fresh + clean、OFF 和姿态采集配置构建均零错误零警告。保留原 MinGW Makefiles，直接核对 ELF 可加载段中的两组掩码 06/39、六轴目标与 25°/s。text=58,044 B、data=96 B、bss=15,104 B；链接 Flash=58,144 B，RAM=15,200 B。SHA256：2447145068679104D897BF6F5757C314192EABCFEC4FC7670807189F2DB9E24F。未代用户烧录或实机验证。唯一交付仍为 cmake-build-debug/Seif_Ctrl.elf，细节及试机方法见 [联动插值记录](../DR/STANDBY_J23_INTERPOLATION_2026-11-15.md)。

以下为历史交付。

## 当前交付：2026-11-15 关闭速度反馈超限中止

固定 control 已更新为 SC2 standby23ns，DR_STANDBY_SPEED_ABORT_ENABLED=0。最新实机事件是 4198 ms、J3 -5.46 rpm（32.76°/s）触发旧 32.5°/s 条件；当前不再因有限速度反馈超限中止，指令最高 25°/s、加速度 15°/s²、最终误差 3°、静稳 0.65 rpm 等保留。Host /W4 /WX 7/7 通过，含最新事件放行、非法数值及可选开启速度中止开关回归。固定入口 fresh + clean、OFF 观察和姿态采集配置构建均零错误零警告。固定入口保留原 MinGW Makefiles，核对新标识、目标、架构和生产运动符号。text=58,016 B、data=96 B、bss=15,104 B，链接 Flash=58,116 B、RAM=15,200 B。SHA256：CE492978EDAC8A249A2453B583C4B0DCB4677BC3E8518DD7EF652C5C6A71E9B3。尚未烧录或验证本版实机效果。参数位置及试机方法见 [联动插值记录](../DR/STANDBY_J23_INTERPOLATION_2026-11-15.md)。

以下为历史交付。

## 当前交付：2026-11-15 30% 反馈余量与 3° 到位

固定 control 已更新为 SC2 standby23i30：轨迹仍为 25°/s、15°/s²，速度反馈允许到 32.5°/s，静稳确认允许到 0.65 rpm，最终误差 3°。不新增实测加速度或起点角度门槛。Host /W4 /WX 六组通过，验证上一版 31.2°/s 事件不再因 SPEED 中止、±5° 参考姿态偏差及 3° 到位边界。fixed fresh + clean 零错误零警告，保留原 MinGW Makefiles；text=58,068 B、data=96 B、bss=15,104 B，链接 Flash=58,168 B、RAM=15,200 B。SHA256：FAF9807E3262989AF783E2A56275D7D62A5B70148276C4FDCCAC1CE06019D81F。尚未代用户烧录或验证实机效果。详见 [联动插值记录](../DR/STANDBY_J23_INTERPOLATION_2026-11-15.md)。

以下为历史交付。

## 最新交付：2026-11-15 J2/J3 联动连续插值

用户反馈旧版单轴次序会卡住、逐段运动停顿明显。当前改为 J2/J3 同进度连续插值，两轴到位后等 400 ms，再执行 J1/J4/J5/J6；轨迹速度上限 25°/s，沿用 15°/s² 加速度，10 ms 位置点更新，不再逐 6° 停稳。首行标识 SC2 standby23i。Host /W4 /WX 六组回归通过；固定入口的构建、资源、指纹和试机步骤见 [联动插值记录](../DR/STANDBY_J23_INTERPOLATION_2026-11-15.md)。实际流畅性和联动路径尚待实机验证。

最终固定 ELF：text=58,048 B、data=96 B、bss=15,104 B；链接 Flash=58,148 B，RAM=15,200 B。SHA256：B5196FBDFA61EFFA719D335086146F771D14AE670C073E2BDB41E0AC5FBB4091。fresh 全量构建零错误零警告，保留原 MinGW Makefiles，核对新目标、25°/s 与插值符号。未烧录。

以下为历史交付。

## 最新交付：2026-11-15 新待机目标与自动回位

本次待机日志 42 组完整样本有效；六轴新目标已写入活动 standby_pose.json，旧目标归档。固定 control 已恢复 STANDBY，J6 最近等效目标规则生效；其余回位参数保留。Host /W4 /WX 5/5 通过，包括本次参考角度到新待机角度的模拟回归。fixed fresh + clean 零错误零警告，保持原 MinGW Makefiles。text=53,836 B、data=96 B、bss=14,896 B；链接 Flash=53,936 B、RAM=14,992 B。SHA256：6D8A5FEE265E98218B5F2D580F877A167FD06FA7AF51C2B30C1DED5BC76908AA。未代用户烧录或验证实机回位。详情和新增数据文件见 [重装对齐记录](../DR/REASSEMBLY_ALIGNMENT_2026-11-15.md)。

以下为历史交付。

## 当前交付：2026-11-15 重装后只读采集

实机数据补记：用户已提供 SC2 capture 参考姿态日志，20 组完整样本有效，参考原生角度已存档；新待机目标及模型方向仍待采集。固件未修改，无需因本次数据存档重新构建或烧录。

固定 CLion control 使用原 MinGW Makefiles，在项目内选择 CAPTURE；原位置 Seif_Ctrl.elf 已生成，不自动回位，串口标识 SC2 capture / DISABLED。旧待机目标已标记失效，不可用于新装配；参考姿态已采集，新待机目标尚待采集。新版模型来源、五组离线测试、固件资源与 SHA256、参考图及采集步骤见 [重装对齐记录](../DR/REASSEMBLY_ALIGNMENT_2026-11-15.md)。本次 fixed fresh + clean 全量构建零错误零警告，Host 5/5 通过；SHA256 为 EBD1481A2BF0CFBD8BB3FBA686744449028ECB3459BBC03E5379F630F980211B。用户已提供采集版实机日志，实际运动和模型方向尚未验证。

以下为历史交付。

## 当前交付：2026-11-10 回位、六轴位置保持和 CAN 诊断

唯一烧录入口：CLion 原有 `control`，目标 `Seif_Ctrl`，固定文件 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf`。本轮无新增工程文件，未修改 CLion/OpenOCD 配置。固定入口的 CMake 配置仍强制启用自动回位；独立构建默认只观测。

- 上电后至少等待 3 s 和六轴有效静稳反馈，再按 J2 → J1 → J3 → J4 → J5 → J6 回位，J2 后等待 0.4 s。指令速度 15°/s，单段最大 6°；每轴最终 5° 内完成。回位参数不收紧：速度反馈中止阈值 30°/s、反馈窗口 60 ms、静稳/分段速度容差 0.5 rpm、分段误差 1°、单段超时 6 s、单轴超时 360 s。
- 已移动轴保留最近的位置指令；原本在容差内的轴使用当时角度建立保持。保持期间短时无反馈则等待条件恢复，不重发目标。若回位中止，向活动轴尽力发停止指令；确认 CAN 发送后不重复发送。停机效果仍需实机观测。
- USART2 115200/8N1，无流控。正常顺序为 `STBY_WAIT` → `STBY_RETURN`（J2 后 `STBY_J2_WAIT`）→ `STBY_HOLD_WAIT`（如需补发保持或等待反馈）→ `STBY_HOLD`。首行 `SC2 standby` 识别本版。掩码 `on/valid/set/bad/hold` 按 J1 至 J6 对应位 0 至 5；`cmd` 为最近排队的轴号/毫度目标。六轴行 `mdeg/mrpm/mNm/age` 为原生毫度、千分之一 rpm、毫牛米及反馈年龄 ms。
- CAN 统计 `req/q/ok/fail/busy/err/pend/drop` 分别为提交到 BSP 的请求、入队、总线传输完成、总线传输失败、邮箱忙、提交错误、在途标记和 RX 环丢帧数。中止包包含首因、时间、关节、反馈和目标，及单独更新的 `stop/stop_tries`；`CAN_OK` 是 CAN 已发送，不是驱动已停。
- Host MSVC 19.41，`/W4 /WX`，3/3 CTest。测试生产回位规划、执行器、协议、服务与遥测代码，覆盖回位次序与宽松门限、持位、短时反馈恢复、共享 ID 已知回应过滤、延迟、停止、总线发送失败与首因保留。独立 OFF 构建零错误零警告且无运动发送符号。
- 固定入口：保留原 MinGW Makefiles 与 CLion CMake，fresh + clean 全量构建，零错误零警告；故意传入 OFF，固定目录仍启用待机。ARM Cortex-M3/Thumb，核对回位/停止符号、USART2 及 SC2 状态。 GNU size text=53,152 B、data=96 B、bss=14,896 B；链接 Flash=53,252/65,536 B，RAM=14,992/20,480 B。SHA256：`7D265CF81A9680E2C03D4174284BC7ED332477574FA772E9F7441201C1FAEFBF`。
- 实机未烧录、未测动作或串口。试机时直接用原 `control` 烧录，查看 USART2 从 `SC2 standby` 到 `STBY_HOLD` 的日志；如顺序、保持或停机异常，提供相应一段日志，优先保留首次 `STBY_ABORT`。
- 重力补偿和柔顺拖动留待新版 URDF。记录后续方案：试验用力矩变化识别主动推拉，不将它视为静态抓握信号。

以下交付及指纹均为历史记录。

## 当前交付：2026-11-09 放宽回位判定并记录首次中止

用户授权将速度、反馈新鲜度及相关回位判定放宽到原来 2 倍，优先观察实机效果。当前交付仍为 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf`，直接使用 CLion `control`。后文旧构建指纹仅为历史记录。

| 判定 | 原值 | 当前值 |
|---|---:|---:|
| 速度反馈中止阈值（绝对值） | 15°/s | 30°/s（5 rpm） |
| 反馈在线有效窗口 | 30 ms | 60 ms（仅自动回位配置，基础版仍 30 ms） |
| 上电静稳/分段到位速度容差 | 0.25 rpm | 0.5 rpm |
| 分段到位误差 | 0.5° | 1° |
| 单段等待超时 | 3 s | 6 s |
| 单轴等待超时 | 180 s | 360 s |

命令速度仍为 15°/s，加速字段仍为 2.5 rpm/s，每段命令不超过 6°。分段反馈行程筛查随到位误差余量从 6.5° 变为 7°。启动 3 s、静稳持续 100 ms、J2 后 400 ms、J2→J1→J3→J4→J5→J6、最终每轴 5° 内到位不变。未改变编码器数值范围、零点或运行模式。

串口正常继续输出 SC1 + 六轴反馈；中止后输出 SC1 当前状态 + `STBY_ABORT reason=...` 首次故障记录，替代六轴实时行，保持 768 B/100 ms 预算。`joint` 为触发轴（0 表示整组），`active` 为当时尚未完成的运动段轴。`at_ms`、`age_ms`、`angle_mdeg`、`speed_mrpm`、`target_mdeg`、online/valid/setup 掩码和 `send_result` 锁存直到重启，恢复后的数据不会覆盖它。`target_mdeg` 是触发轴当时的段目标，无活动段则为最终待机目标；`values_ok=0` 时数值不可用于分析。`send_result` 对应服务层枚举，4=TX_FAILED。2 ms 控制循环仅记录结构体，格式化和串口输出仍在遥测任务。

原因：SPEED=速度反馈越线；FEEDBACK=反馈/在线/setup 条件缺失；SEGMENT_TIMEOUT/AXIS_TIMEOUT=分段/单轴超时；SEGMENT_TRAVEL=本段反馈行程越线；DRIFT=已完成轴离开最终 5° 范围；SEND=发送接口拒绝或失败；BUS_OFF=总线故障；ID/NONFINITE/ENCODER=反馈数据异常；CONFIG/STOP/STEP/PATH=配置、停止请求、内部步骤或路径准入异常。

验证：固定目录 fresh + clean 全量构建和独立 OFF scratch 构建均零错误零警告；Host MSVC `/W4 /WX` fresh 构建，3/3 CTest 通过。覆盖 5 rpm 与 60 ms 边界、新旧门限间放行、超界原因/轴/时间/速度锁存、恢复不覆盖、6 s 超时、放宽后到位、发送失败、总线故障、非法数值和日志长度；回位顺序与命令速度编码测试保留。OFF ELF 无回位执行器和定位/停止发送符号；ON ELF 包含对应符号、诊断格式字符串、60 ms 编译配置。

固定交付 GNU size：text=51,368 B、data=96 B、bss=14,568 B；链接 Flash=51,468/65,536 B，RAM=14,664/20,480 B。SHA256：`0D134242EC1AF0D0035A37A016FAB83FC6D1F886CCF4B8467707C8BC6EA84CCE`。临时目录约 31 MiB。未烧录或执行实机运动，实际回位效果待用户测试。

本轮无新增文件。修改：`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Modules/ArmControl/DrEmpower/dr_standby_return.c`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Modules/ArmControl/DrEmpower/dr_standby_return.h`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Config/Arm/DrEmpower/dr_runtime_user_config.h`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Tasks/Application/DrEmpower/Component/dr_standby_executor.c`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Tasks/Application/DrEmpower/Component/dr_arm_diagnostics_snapshot.h`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Telemetry/dr_telemetry_format.c`，以及 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_standby_return_test.c`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_standby_executor_test.c`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/self_ctrl_host_tests.c`。

## 固定交付：CLion `control`

唯一用户烧录入口为 CLion 原有 `control`，目标 `Seif_Ctrl`，产物 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf`。不修改用户的运行/烧录配置。CMake 在该构建目录固定选择当前交付功能 `SELF_CTRL_STANDBY_RETURN=ON`，已有 OFF 缓存和重新配置均不会改成基础版。其他构建目录仍可用于独立回归，默认 OFF；`build/Debug` 不作交付。

2026-11-09 验证：用 CLion 自带 CMake、原 `MinGW Makefiles` 生成器与 `arm-none-eabi-gcc` 在固定目录 fresh 全量构建，故意输入 OFF，最终缓存仍为 ON。零错误零警告；核对 ELF 的 Cortex-M3/Thumb、`DrStandbyExecutor_Update`、单轴定位/停止符号和四种 `STBY_*` 状态字符串。GNU size text=49,728 B、data=96 B、bss=14,504 B；链接 Flash=49,828 B、RAM=14,600 B。SHA256：`5BF9F1F1AAADC35CE5976AB8404ADD9DE34CA516536D986F0D497653A8E26CC5`。独立 scratch 基础版无回位执行/发送符号，Host 3/3 通过；未代用户烧录或做实机运动验证。

## 2026-11-09 自动回待机试机版

以下为固定入口修正前的历史记录。原构建产物 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/build/Debug/Seif_Ctrl.elf` 使用 `cmake --fresh --preset Debug -DSELF_CTRL_STANDBY_RETURN=ON` 显式开启。两种配置分别全量编译，零错误、零警告；ON 59 步、OFF 58 步。Host fresh `/W4 /WX`，3/3 CTest 通过。ARM ELF 验证为 Cortex-M3/Thumb；ON 包含执行器、0x1A 编码和 0x08/order=6 编码，OFF 无执行器或运动发送符号。

- ON：GNU size text=49,716 B、data=96 B、bss=14,504 B；链接 Flash=49,816 B、RAM=14,600 B。SHA256 `F776A80AB0EA6D27FDBEDAE1F5813BA8B8FBC702DEBA074F504A3206B86232B2`。
- 上电等待至少 3 s 且六轴反馈齐全并静稳后自动执行，J2 → J1 → J3 → J4 → J5 → J6。每轴 5° 内完成，J2 完成额外等 400 ms。六轴使用现有待机绝对角，不做 360° 折返、不改变编码器零点、无重力补偿。
- `0x1A` 速度字段 2.5 rpm（15°/s），以 1 s 升至上限的命令斜率计算加速字段 2.5 rpm/s。单轴单次目标差 ≤6°；每段需反馈误差 ≤0.5°、速度绝对值 ≤0.25 rpm 连续 100 ms。已有抱持/到位保持由驱动执行。单段 3 s 未完成、单轴 180 s 未完成、超速/掉线/绝对角越界或发送异常中止，不自动重试运动。向尚未完成段的轴最多发三次单播急停；发帧并不等于驱动确认停机。8000° 只沿用编码器数值筛查线，不是实测机械限位。
- Host 模拟 CAN 验证数据手册向量、分段、先后顺序、停稳/等待、拒绝超限目标、掉线后急停和不恢复动作。实机限速、停止与保持效果未验证；未烧录。
- 新增文件：`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Tasks/Application/DrEmpower/Component/dr_standby_executor.c`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/App/Tasks/Application/DrEmpower/Component/dr_standby_executor.h`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Config/Arm/DrEmpower/dr_standby_limits.h`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake/self_ctrl_standby_pose.cmake`、`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/dr_standby_executor_test.c`。

## 2026-11-08 USART2 调试版

- `TelemetryTask` 的非阻塞发送、完成回调与错误回调统一绑定 USART2；USART1 保留给对外通信。CubeMX 固化 USART2 为 115200，现有 PA2 TX / PA3 RX、8N1、无流控与中断配置保留。
- Debug fresh + clean 全量构建 57 步，零错误零警告；现有 Host 回归 1/1 通过。GNU size：text=46,164 B，data=96 B，bss=14,424 B；链接 Flash=46,264 B，RAM=14,520 B。
- 交付 `build/Debug/Seif_Ctrl.elf`，SHA256：`EF82EB5323F235D4033CC7A50FFFCD61290FD9EA3CF1F0BFE31AE2078A5BFDB3`。
- 静态核对：发送与回调绑定 `huart2`，USART2 IRQ 分派到同一句柄；`SELF_CTRL_ENABLE_ACTIVE_MOTION=0`，仍为 `DISABLED`，反馈 setup 策略不变。
- 烧录前 COM7 只接收约 8 秒、0 字节；未烧录或发送串口命令，此结果不代表新固件的 USART2 验收。烧录后需通过 COM7 只读确认 `SC1 ... mode=DISABLED` 与六轴反馈。

## CMake 根因与修复

旧 `cmake-build-debug/CMakeConfigureLog.yaml` 显示 ARM 链接器收到 Windows 的 `--out-implib`、`--major-image-version` 和系统库，缓存未设置 `CMAKE_TOOLCHAIN_FILE`。根因是交叉工具链没有在第一次 `project()` 前生效。

根 `CMakeLists.txt` 现在在 `project()` 前提供项目相对工具链兜底，同时保留显式工具链优先级；工程只启用 C/ASM。`CMakePresets.json` 的 Debug/Release preset 也指向同一工具链。

## 独立构建（非用户烧录入口）

```text
cmake --fresh --preset Debug
cmake --build --preset Debug --target Seif_Ctrl
```

Agent 临时验证使用 `build/_agent_firmware`。用户烧录仍使用上述固定 `control` 入口。

## Host

在 Visual Studio x64 开发环境中：

```text
cmake --fresh -S Tests/Host -B build/_agent_host -G Ninja -DCMAKE_BUILD_TYPE=Debug -DCMAKE_C_COMPILER=cl
cmake --build build/_agent_host
ctest --test-dir build/_agent_host --output-on-failure
```

测试以 `/W4 /WX` 编译，覆盖协议、RX 环、setup、0x1E 属性回应/周期反馈消歧、毫秒计数回绕、六轴服务、运动硬门、Adapter、合成重力模型、控制器和遥测边界。

## RAM 预算口径

- 链接器 `data+bss` 已包含 64 槽 CAN 环、768 B UART 缓冲、六轴对象、快照和两条静态业务任务栈；不得再重复计入静态任务栈。
- FreeRTOS heap 为 3072 B，包含在 `.bss`；静态业务任务不从该 heap 分配。
- 链接脚本另预留主异常栈 0x400（1024 B）与 newlib heap 0x200（512 B），均反映在链接 RAM 使用量中。
- 链接通过不等于实测栈余量；首次硬件验证需读取 high-water mark。

未执行：烧录、CAN/USART 实机通信、2 ms 最坏执行时间、运行栈余量和机械测试。

## 2026-10-11 最终软件验证

- 固件 Debug fresh 全量 57 步，零错误零警告；命令行包含 `-mcpu=cortex-m3 -mthumb -mfloat-abi=soft`、`STM32F103xB` 和 `ARM_CM3`。
- GNU size：text=37,884 B，data=96 B，bss=14,352 B；链接内存报告 Flash=37,984/65,536 B，RAM=14,448/20,480 B。
- RAM 剩余 6,032 B。RAM 使用已包含 data、bss、3072 B FreeRTOS heap、1024 B DrArmTask 静态栈、1536 B TelemetryTask 静态栈、1028 B CAN 环、768 B UART 缓冲、静态任务 TCB，以及链接脚本 1540 B heap/异常栈保留区。
- Host：MSVC 19.41，`/W4 /WX`，1/1 ctest PASS（测试程序内部覆盖所有列出的子项）。
- ELF SHA256：`A97646F7B302F91FBA1F04978D8B275CAB2B6142AB21D77780267F5308953952`。任何源码或工具链变更后必须重算。
