# Windows 上位机转发包交付记录（2026-11-19）

本阶段按用户要求，把当前机械臂上位机整理为可交给无开发环境电脑使用的独立压缩包，并提供接收方 Agent 自动部署说明。目标为用户确认的 Windows 10/11 x64。未修改、构建或烧录 STM32 固件，未打开实物串口，未调整用户当前的重力补偿参数。

## 交付入口

- `Releases/ArmViewer_Windows_x64_2026-11-19.zip`：完整解压后根目录为 ArmViewer。
- `Releases/上位机转发与安装说明.md`：可单独转发的中文使用文档，同内容在压缩包 README_中文.md。
- `Releases/ArmViewer_Windows_x64_2026-11-19.sha256`：最终压缩包校验值。
- 包内 `AGENT_SETUP.md`：接收方 Agent 的部署、自检、修复及边界说明。
- 包内 `INSTALL.cmd`：自检、创建当前用户桌面快捷方式并启动。`-NoLaunch` 和 `-NoShortcut` 可供自动验证使用。
- 包内 `START.cmd`：日常启动；不自动连接串口。

包内带 Python 3.11.9 x64 embeddable、当前已使用的 MuJoCo 3.11.0 / PySide6 6.10.1 和全部锁定依赖。无需接收方安装系统 Python、MuJoCo 桌面目录、编译器或 IDE；首次自检和日常运行不需要联网。保留 pip 供联网修复使用。包中没有未知型号 USB 驱动，需按实际设备硬件 ID 安装。

Python 官方 ZIP 的 SHA256：`009d6bf7e3b2ddca3d784fa09f90fe54336d5b60f0e0f305c37f400bf83cfd3b`；解出的 python.exe Authenticode 签名 Valid，签名者 Python Software Foundation。依赖版本和原始许可文件保留在包内，来源、精确版本、许可路径见 RELEASE_INFO.json 和 THIRD_PARTY_NOTICES.md。

## 带走的数据和边界

程序源码、原 URDF、七个原 STL、当前参考零点/方向、待机 JSON 和一份 2026-11-16 历史回放一起打包。J1/J2 待机显示、J4/J6 当前方向、J5 待机目标 64.05°均保留。配置中的本机绝对路径仅在分发副本内替换为来源附件名；没有改动角度、质量、质心、方向和指纹，原文件不变。

不包含工作区 Git、IDE 配置、当前串口接收日志、个人目录或 MCU 固件。历史示例是用户此前提供的 gravity1 记录，101 个完整姿态，解码拒绝为 0；不能表示当前连接或当前补偿效果。

实时接口仍为 115200/8N1、无流控的 SC2/P3 文本；普通 VOFA 自定义数据不能自动视为兼容。当前机械臂为 PDA 电机，不安装参考臂的达妙/USB-CAN 控制软件。上位机只读接收，没有电机输出按钮。

## 为可移植性完成的修复

迁移到中文及空格目录后，实测原 MuJoCo 原生网格文件加载报错。`Tools/Mujoco/model.py` 改为 Python 读取原始 STL 字节，以 ASCII 文件名交给 MuJoCo 内存资源接口；XML 结构、原始网格和动力学参数不变。新增测试实际从中文/空格目录加载七个网格，并比对关节数、网格数和各连杆质量。

正式启动器使用随包 pythonw.exe，显示正常的 Qt 主窗口并保存启动输出，避免隐藏控制台的启动参数连带隐藏 Qt 首个窗口。控制台诊断模式仍使用 python.exe。桌面快捷方式指向包内 START.cmd，不修改系统 PATH 或系统 Python。

分发脚本及文档模板在 `Tools/Mujoco/Distribution/`。`build_package.py` 从当前验证环境的分发元数据复制模块、动态库与许可证；拒绝覆盖已有打包目录和 ZIP；生成逐文件 SHA256 清单，并排除 Logs 和字节码。临时验证在 `build/_agent_artifacts/mujoco_distribution/`，单份解压包约 790.4 MiB；未复制第二套完整解压环境。

## 验证与局限

- PC 原有测试和新增中文路径测试共 **50/50**；97 个 MuJoCo 对生产 C 的重力用例最大绝对差 `3.59785525e-07 Nm`。
- 分发测试 **3/3**：检出同大小内容篡改、缺失及越界清单；路径脱敏不改变计算参数；ZIP 排除本机 Logs/字节码并保留中文文件名。
- 实际把分发目录移动至中文/空格路径，去掉开发工具 PATH，并设置无效外部 PYTHONHOME/PYTHONPATH 后，包内安装自检通过。
- 包内解释器验证全部锁定依赖、9195 个发行文件、六轴 URDF 与原指纹、SC2 历史日志和 P3 解码；没有实例化或打开串口。
- 实际回放渲染截图已检查，主体模型可见，渲染区域 972×832，MSAA 8。正常启动入口的窗口标题为 `Self_Ctrl · 机械臂实物跟随 | MuJoCo`，可见窗口、回放和正常关闭通过；测试快捷方式可创建。
- 最终 ZIP 用流式解压逐文件核对 SHA256、长度和文件集合，不以打包目录校验替代成品检查；完整结果和最终指纹见下节。

这是在制作电脑上的独立运行环境、重定位和图形验收，没有声称已在另一台全新 Windows 实机验收。接收方的显卡/OpenGL、USB 驱动以及实际实时数据连接仍需在其电脑验证；安装脚本会生成本机自检截图和报告。当前 stage 的自检日志只作制作证据，未塞入 ZIP，防止旧成功记录被当成对方电脑的新验证。

`git diff --check` 通过，输出仅有仓库原有 CRLF 转换提示。自检与打包无控制代码变更，无需重建固件。未 stage、commit 或 push。

## 成品指纹

- ZIP：`301878393` 字节（约 287.9 MiB）。
- SHA256：`c7258121a837b6af6f6ea5cf1fbdb65e8464e6c39229323e44eb8b75a1fa3ee0`。
- 流式解压核对：**9196/9196 文件通过**（9195 个清单文件及 manifest.json 自身）；无本机运行日志及固件文件。
- 制作证据：`build/_agent_artifacts/mujoco_distribution/archive_verification.json`；最终独立运行报告与截图在同目录中文重定位 stage 下的 `Logs/Setup/`。这些制作日志未收入 ZIP。
- 三个规定临时目录合计约 1757.4 MiB，小于 2 GiB。
