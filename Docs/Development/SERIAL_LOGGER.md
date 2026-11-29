# 持续串口日志

本工具只接收 USART2 调试数据，默认 COM7、115200/8N1、无流控，DTR/RTS 均关闭。不发送串口命令，不烧录、复位或改电机配置，不改变固件。

参考过只读工程 MC02_Test/tools/serial_logger.py 的持续采集方式；本工程使用 Windows 自带 PowerShell/.NET，无需安装 Python 或 pyserial，不带入参考工程的协议解析、控制或机械参数。原有短时姿态采集工具 read_pose_feedback.ps1 保留。

## 使用

1. 在 VOFA 中断开 COM7，避免同一串口被占用。
2. 双击 C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/start_serial_log.cmd。
3. 看到“正在记录 COM7”后再进行试机。记录不设默认时长，不需要每次点击保存。
4. 完成后在记录窗口按 Q，或双击 C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/stop_serial_log.cmd。应先停止记录，再关闭窗口。

若 Agent 已在后台启动记录，无需再双击启动；同一 COM7 的重复启动会提示已在运行，保留当前记录。停止按钮同样适用于后台记录。

串口被占用、USB 设备断开或文件写入失败会报告错误，已落盘内容保留。不自行抢占其他软件或自动重连；解决原因后重新启动记录。

## 保存位置与 Agent 读取

- 日志目录：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Logs/Serial/。
- 原始文件：serial_年月日_时分秒_毫秒_进程号.log，文件名时间为北京时间。每次启动新文件，不覆盖旧记录。
- 最新索引：C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Logs/Serial/latest.json。
- 状态字段包括 state（starting/recording/stopped/completed/error）、raw_log 完整路径、端口、进程号、累计字节数、最近数据时间和错误信息。时间字段明确为 UTC。
- 每次收到字节块立即写入并刷新，按字节原样保留，不增加 PC 时间前缀、不拆行、不丢弃半行或乱码。文件允许并发读取；最新索引约每秒更新，使用完整文件替换，避免读到半份 JSON。
- 原始日志和最新索引是运行数据，已加入 Git 忽略。停止记录不会删除日志。

用户不必上传或复制数据；在本工作区中，Agent 可直接读索引，再读对应原始文件：

```powershell
$record = Get-Content -Raw Logs/Serial/latest.json | ConvertFrom-Json
$record | Format-List
Get-Content -LiteralPath $record.raw_log -Tail 80
```

读取前应核对 state、updated_utc、last_receive_utc 和累计字节数，不能把 stopped/error 或没有新数据的旧文件当作新试机。MCU 多次重启会保留在同一记录文件内，可按设备 ms/seq 回退分段；要分开保存不同试机，可停止后重新启动记录。

记录进程可独立持续运行；Agent 在排查工作中或用户说“看最新日志”时读取文件。这不是一项对话结束后仍会自动唤醒 Agent、逐条分析数据的后台任务。

## 命令行

默认持续记录：

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File Tools/serial_logger.ps1 -Port COM7
```

可选 -Seconds 30 限时记录；默认 0 表示持续运行。可用 -OutputDirectory 指定独立输出目录。-Stop 向该端口、该输出目录的记录进程发出停止请求。

## 验证

Tests/Host/test_serial_logger.py 对生产脚本做离线字节流测试，不打开真实串口：包括边收边读、停止保留、不覆盖旧文件、重复启动保护、任意字节/半行保留、来源错误状态与关闭后重新启动。它作为 Windows Host CTest 的 serial_logger 测试运行；-InputFile 仅是离线验证入口，不会发送或伪造实机反馈。

真实串口能否收到数据以本次运行状态和原始日志为准，离线测试不替代实机采集，也不代表回位已验证通过。

2026-11-15 实际采集补记：已由 Agent 启动 COM7 后台接收，latest.json 状态为 recording，原始文件累计字节数持续增长。首批可用数据为 SC2 standby2g / STBY_HOLD，on/valid/set/hold=3F、J6 约 -108°，CAN req/q/ok=4290、fail=0；这是当前运行的保持快照，本次采集未覆盖启动及回位过程，不可替代此前失败的分析。Host CTest 8/8 通过，其中串口工具包含五项离线场景。原固件 ELF SHA256 仍为 2447145068679104D897BF6F5757C314192EABCFEC4FC7670807189F2DB9E24F，无需为记录工具重新构建或烧录。

## 本轮新增文件

- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/serial_logger.ps1：持续接收、原始文件与最新状态索引。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/start_serial_log.cmd：双击启动 COM7 记录。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/stop_serial_log.cmd：双击请求停止并保留文件。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Host/test_serial_logger.py：离线验证生产采集脚本。
- C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Development/SERIAL_LOGGER.md：本使用说明。

Logs/Serial/ 内的原始日志和 latest.json 由运行自动产生，不属于源码或固件交付文件。
