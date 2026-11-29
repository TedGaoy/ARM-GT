# 接收方 Agent：机械臂上位机一键部署

本包适用于 Windows 10/11 x64。用户已要求你安装并启动这个包。请直接完成下面的部署和自检，不要求用户先安装 Python、CLion、Visual Studio、CMake 或单独下载 MuJoCo。

## 任务边界

这是独立 Qt 界面，使用 MuJoCo 渲染真实机械臂的六轴反馈。实际硬件为 PDA-03 ×3 / PDA-01 ×3。软件只接收串口，不发送电机命令。本包不含控制固件，不烧录、不复位、不修改电机配置。安装和自检不打开任何串口。

## 自动完成

1. 如果用户给你的是 ZIP，完整解压到当前用户可写、固定保存的目录，例如 `$env:LOCALAPPDATA\ArmViewer`。不要在 ZIP 预览窗口中直接运行。支持中文和空格路径；建议根目录不要过长。不放到需要管理员写权限的 Program Files。
2. 在解压后的 **ArmViewer 根目录**执行：

   ```powershell
   powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\install.ps1 -NoLaunch
   ```

   脚本使用包内 Runtime/python.exe；校验文件及依赖，实际加载 URDF、网格、映射、待机参数，验证 SC2/P3 解码，启动一次历史回放渲染并自动退出，然后创建当前用户桌面快捷方式。已有安装可重复执行。如果不希望建立桌面快捷方式，加 `-NoShortcut`。
3. 检查 `Logs/Setup/self_check.json`：`ok` 必须为 `true`，并且包含 `checks.render`。打开 `Logs/Setup/render_check.png`，确认模型可见，不能只根据进程存在宣称成功。
4. 执行 `START.cmd`，或执行 `powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\launch.ps1`。向用户报告安装位置、启动入口和自检结论。

直接双击 INSTALL.cmd 也能完成相同步骤，并在成功后打开正式窗口。START.cmd 是后续启动入口。

## 失败时怎样处理

- 文件缺失或哈希不符：报告具体文件，重新从原 ZIP 完整解压。不要关闭校验或拿全零数据冒充通过。用户有意改过 JSON/源码时，校验失败是预期结果，先说明差异；不要自动覆盖其标定参数。
- 依赖损坏且无法重新解压：本包带有 pip。先保留已修改的 JSON，再使用包内 Python 修复精确版本：

  ```powershell
  .\Runtime\python.exe -m pip install --disable-pip-version-check --only-binary=:all: --force-reinstall -r .\requirements-lock.txt
  ```

  这一步才需要联网。不要默认升级到最新版，不用系统 Python。重新安装后的二进制可能与发行文件哈希不同；报告这次修复，重新运行 `doctor.py --render` 做功能验证，而不能声称原包完整性校验已经通过。
- 导入失败/缺 DLL：先确认完整解压且杀毒软件未隔离文件，查看 Logs/Setup。随包已有 Python 与 Qt 所需的运行库；不要随意从 DLL 下载网站补文件。确实缺系统组件时，使用官方渠道并说明具体缺项。
- OpenGL、Qt 平台插件或黑屏：查看 `render_stderr.log`；先用本地桌面和电脑厂商的显卡驱动验证，区分远程桌面与正常桌面。不要把模型计算通过写成图形显示通过。
- 串口列表为空：窗口本身仍应能启动和回放。插入实际 USB 转串口后读取设备管理器硬件 ID，再按设备厂商安装对应驱动；无法预先为未知转接器自动选驱动。不要猜成 USB-CAN 或达妙驱动。
- 没有实时数据：先让用户确认目标串口并释放 VOFA 等占用软件；软件需 115200/8N1、SC2 六轴详细日志或 P3 六轴姿态文本，不是任意 VOFA 浮点帧都能显示。不要自动发送测试指令或烧录固件。

## 配置说明

- `Docs/DR/Calibration/reference_pose_2026-11-15.json`：原生角 → 模型角的参考零点和方向；修改前保留原文件，只有实物依据明确时才调整，改后重启。
- `Config/Arm/DrEmpower/standby_pose.json`：待机预览和 J1/J2 的待机相对角显示，不改变电机内部零点或限位。
- `Docs/Models/zongzhuang_2.urdf`、`Tools/Mujoco/assets/meshes`：本机械臂模型；不是 Breeze 演示臂。换 URDF 必须同步映射指纹及实际装配依据。
- 串口号由用户在窗口中选择，不强制 COM7。`Logs/Serial` 保存本机新收到的日志。
- `Docs/DR/Calibration/gravity1_trial_2026-11-16.log` 是旧试机示例，只用于回放；不代表现在连接了实物。
- 界面的 MuJoCo 静态重力、驱动反馈力矩、固件请求和固件重力是不同数据列。用户在 STM32 中调好的补偿系数不由这个上位机设置。

部署完成的判定：本机自检成功、截图模型可见、正常窗口能启动。实时跟随验收需连接兼容数据源，不能用历史回放替代。向用户如实分别说明。
