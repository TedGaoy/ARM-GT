# teach3：实机回放接收链路修复

## 本次证据

用户报告teach2仍失败，并确认持续供电但串口自行停止。`Logs/Serial/viewer_20261124_200606_253276.log` 回报的固件确为teach2/v2，会话一直为sid0/state0；CRC拒绝及UART错误增加，没有进入轨迹回放。对应`.tx.jsonl`含BEGIN会话59419的20次下发入队记录，每帧38字节且离线CRC正确。最终设备时间31630 ms后停止反馈。20:08另一次连接接收0字节。

这证明有输入未被有效解析为命令，但不能只凭接收计数确定物理传输每一处的损失，也不能以日志停发断言CPU已经HardFault。本轮尝试不halt、不reset的只读调试连接，调试器在CMSIS-DAP CMD_INFO阶段失败，未读取到故障寄存器；没有声称已确定停机的唯一原因。

后续 `viewer_20261124_201047_376181.log` 仍为旧teach2，设备27630 ms进入GC_FAULT，reason5为CAN发送失败，此时尚无BEGIN下发；该问题发生在轨迹执行之前，单独记录。原故障锁存和停止语义保留，本轮没有把发送失败改成成功。

## 软件改动

- USART2_RX改为DMA1_Channel6、256字节循环DMA。数据在CPU处理CAN或遥测时仍进入内存，取消每字节完成后再调用Receive_IT的反复启停。DrArmTask依旧独占读取，TelemetryTask依旧独占正常发送。
- DMA TC回调只累计回卷数，不重启接收；控制任务结合CNDTR和待处理TC标志计算累计写入位置，覆盖中断暂屏蔽和计数器回卷边界。读写距离超过容量时明确累计丢失字节数，不把满环当作空环。
- UART/DMA错误回调只标记恢复请求；在控制任务中等接收状态READY后重新启动DMA，失败下一周期再试。不会从UART错误中断递归重新挂接接收，也不会因RX错误释放正在发送的TX缓冲。
- PA3增加输入弱上拉以保持UART空闲高电平；波特率115200、PA2/PA3、原连接串口、CAN配置均不变。DMA初始化与IRQ在对应USER CODE中加入，Seif_Ctrl.ioc同步DMA和PA3参数。
- 保留teach2的确认重传、保形插值、B→A五次接入、A实测到位后才放行A→B。TR回报版本为v3、固件teach3，新上位机会提示升级旧接收实现。
- HAL DMA驱动编译使用-Os并保留Debug符号，使新增DMA代码满足F103C8真实64 KiB容量；没有修改CLion生成器、control按钮、烧录路径或全体HAL优化策略。
- 保留当前用户增益 `[1,0.53,0.72,4.4,4,1]` 与阻尼 `[0.08,0.15,0.10,0.05,0.05,0.10]`，原示教文件未改。

## 验证与交付

新增 `Tests/Host/bsp_uart_dma_test.c` 调用生产BSP，模拟HAL/DMA寄存器与回调，验证连续7600字节且仅启动一次接收、回卷、TC待处理中断、计数器零值瞬间、缓冲溢出、错误后延迟恢复、恢复失败重试以及RX错误不释放活动TX。它验证生产代码边界，不代表已经在实物UART上验收。

Host MSVC /W4 /WX Debug/Release各75/75，上位机63/63。固定GRAVITY及其他STATIC_CALIBRATION/MODEL/STANDBY/OFF/CAPTURE/DIRECTION共七配置fresh clean零错误零警告。实际ELF核对了Cortex-M3/Thumb/soft-float、teach3/v3、HAL_UART_Receive_DMA、DMA1_Channel6_IRQHandler及当前参数。证据：`build/_agent_artifacts/mujoco_viewer/teach3_firmware_verification.json` 和同目录teach3前缀日志。

- 唯一ELF：`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/cmake-build-debug/Seif_Ctrl.elf`。
- SHA256：`A53DC353F3FABC9780CC4AB034212F5902924CCBE2C22970B43C5130711F0ACF`。
- size：text64968、data96、bss18520 B；链接器Flash65068/65536 B、RAM18616/20480 B。
- 原MinGW Makefiles / Debug入口不变，未stage、commit或push。未烧录、复位、发送串口控制命令或执行实机回放。

## 下一次操作

完全退出旧窗口，用项目 `Tools/start_arm_viewer.cmd` 重开并连接COM7，再用CLion原control烧录当前固定ELF。等到GC_ACTIVE后选择现有 `teach_20261124_194547_687375.jsonl`，0.5×点击实机回放，无需重录。期望顺序为返回A、等待实测到位、A→B、保持。若出现GC_FAULT或又停止反馈，保留窗口和最新收发日志，不用重复重录；这一轮需要验证新的实际传输及持续反馈表现，不能把离线测试当作实机已通过。
