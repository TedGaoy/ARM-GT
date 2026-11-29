# MuJoCo 实物跟随界面：第一阶段交付

> 本文为初版界面记录。2026-11-16 后续接收线程、P3 遥测、实时监测及最新交付见 [跟随时序修复](C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/MUJOCO_STREAM_REPAIR_2026-11-16.md)。

日期：2026-11-16。用户确认第一阶段为实物到仿真的单向姿态跟随、日志回放和重力矩对照；当前实物仍为 PDA-03×3、PDA-01×3。提供的达妙与 USB-CAN 信息属于开源参考，未套用到本工程。

## 1. 交付与使用

启动入口：[start_arm_viewer.cmd](C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/start_arm_viewer.cmd)。
简明说明：[README.md](C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/README.md)。

默认入口为“实时串口 · 只接收”。用户点击连接后，以 115200/8N1、无流控打开所选端口，QSerialPort 使用 ReadOnly，不存在 write 或实物控制接口；设置 DTR/RTS 为 false。启动界面本身不自动打开端口。已有记录工具占用时，提示改用日志跟随或先停原工具，不强行抢占端口。

按用户后续要求调整为 MuJoCo 式主体布局：中央模型占满主要高度，右侧六轴数据竖排，曲线默认折叠；Tab 或“只看模型”隐藏/恢复两侧面板。连接/过期状态在中央底部保留。渲染按统一比例缩放，避免窗口宽高变化拉伸模型。

侧栏交互更新：模型区常驻“左侧栏”“右侧栏”独立开关，可单独收起或恢复任一侧，不改变另一侧；腾出的空间自动分配给模型。Tab/“只看模型”在任意一侧展开时收起两侧，在两侧均收起时恢复两侧，按钮选中状态与实际可见性同步。

显示清晰度更新：移除原 1280×720 上限及未计入 DPI 的放大，按 Qt 屏幕像素密度渲染；极大窗口按同一比例限制在单边 4096、总计 8294400 像素以内。帧缓冲按当前实际尺寸分配，开启 8 倍多重采样，底座 base_link 的所有外形设为白色。此次实际截图检查为逻辑 972×832、屏幕比例 1.5、渲染 1458×1248，实际 MSAA=8，采样渲染耗时约 31.9 ms。外观调整未修改 URDF 数值、坐标映射或固件。

鼠标交互修复：原实现仍传入旧版 mjv_moveCamera 的 scene 参数，而安装的 3.11.0 Python API 只接收 model/action/dx/dy/camera，导致拖动和滚轮事件调用失败。现按实际接口修正，支持左键旋转、右键平移、Shift＋右键水平平移、中键拖动与滚轮/触控板缩放，并处理按键释放、焦点和右键菜单。滚轮向上拉近、向下拉远。操作只改变相机，不更改关节反馈或模型姿态。

直接串口模式自动按原始字节记录到项目 Logs/Serial 下的 viewer 日志，独立索引 viewer_latest.json，不覆盖原工具索引。共享日志模式读取现有 latest.json 或用户选择的日志，识别新文件、替换和缩短，按增量读取；从旧文件读出的姿态不会冒充新收到的实时反馈。

“回放最近试机数据”使用本次用户原始日志。暂停、倍率、进度定位沿用同一解析和坐标映射。模型参考、待机预览明确标识为预览，且会断开当前数据跟随；它们不表示当前实物反馈。

## 2. 实物与显示如何对齐

```text
实际电机反馈
  → 当前 STM32 SC2 文本日志
  → PC 只读串口接收（或同一接收日志的增量读取）
  → 完整六轴快照
  → 按当前工程参考角、方向和单位转换
  → 写入 MuJoCo joint_1…joint_6 的 qpos
  → mj_forward 更新空间姿态
  → 同一桌面界面渲染与数据对照
```

显示模型没有执行器，不调用 mj_step，不通过重力自由下落或独立控制器自行运动。有效实测快照是实时模式下唯一姿态来源。没有新快照时保持最后姿态，超过 1 s 显示“数据已过期”；这是 PC 状态提示，不改变固件控制门限。

解析任意串口字节分块，只接受同一个 SC2 头包内的完整六轴，检查 ID、在线/有效/设置标志、数值编码范围与反馈年龄。坏包、缺轴、重复轴、不完整行不会拼到下一包或产生假姿态。当前反馈年龄 60 ms 与 GRAVITY 工程一致。设备重启清除旧姿态/诊断缓存；32 位毫秒回绕正常处理。

映射读取现有参考 JSON，不另建方向表：

```text
q_model = direction × (native_deg − reference_deg) × π/180
direction = [+1, +1, +1, −1, +1, −1]
reference_deg = [167.525, 103.433, 164.366, 76.384, 67.050, 67.970]
tau_native = direction × tau_model
```

参考记录与 URDF 的 SHA256 必须一致，否则明确拒绝加载。精密实物对齐标定仍未通过，不因能显示或与固件映射一致而改写该状态。

## 3. 模型、外形与安装

唯一数值模型沿用工程 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/Models/zongzhuang_2.urdf`，指纹：

`268ed139710d97e143ad0259e243c3438491ede043d763f693cc5710e19cc286`

找到本地 `C:/Users/gmy20/Downloads/urdf1/urdf1/ROS1/zongzhuang_1` 导出包，其中 URDF 与当前工程逐字节一致。复制该包七个 visual STL（约 35.1 MB）到工具自身 assets，不修改原导出包。各网格指纹和来源记录在：

`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/assets/source.json`

运行时仅适配网格路径、外观颜色和唯一 visual 名称；保持原 URDF 的关节轴、父子变换、质量、质心和惯量。为姿态显示移除重复 collision 外形并关闭接触；不拿这个显示场景声称已完成接触动力学仿真。基座固定，重力读取参考记录 `(0,0,-9.81) m/s²`。

`D:/mujoco/include/mujoco/mujoco.h` 的版本为 3.11.0；独立 Python 环境使用同版本官方绑定，其自带引擎库，无需改写 D:/mujoco。GUI 为 PySide6 6.10.1；MuJoCo 原生渲染后绘制到同一桌面窗口，鼠标可旋转、平移和缩放。

## 4. 重力与力矩怎样对照

在当前显示角度处，另一个 MuJoCo data 实例令 qvel、qacc 为零，计算 qfrc_bias，得到抵消重力所需的静态广义力。该数据独立于显示状态，不混入运动中的科氏项；不把 qfrc_bias 反号当作补偿。

表格/曲线中的四种力矩统一显示为电机原生方向：

| 数据 | 来源 |
| --- | --- |
| 电机反馈 | 完整六轴行中的 mNm |
| MuJoCo 重力 | 在显示姿态处独立计算，再转换原生方向 |
| 力矩请求 | GC native_mNm，包含固件阻尼和平滑等处理 |
| 固件重力 | GC model_mNm，转换到原生方向后显示 |

当前固件专项 GC 包不同时包含六轴角度，且模型使用更早的源快照。界面分别标出显示姿态时间、请求诊断时间和固件模型源时间；不将旧姿态与新诊断假装对齐。实时界面可帮助发现姿态/方向问题，但不能仅用不同采样时刻的表格差值判断计算错误、摩擦或实际补偿缺口。

有效六轴日志通常约每 120 ms 一包，GC 包替换期间会更久。模型按已收到的真实快照更新，不伪造 50 Hz 姿态，不声称等于固件 50 Hz 力矩控制速率。本阶段未改固件日志格式或频率。

## 5. 参考项目的使用边界

阅读了用户提供的 [Breeze-Robot](https://github.com/Dear-xnf/Breeze-Robot) 及其 [arm_display.py](https://github.com/Dear-xnf/Breeze-Robot/blob/master/src/arm_mujoco_sim/arm_mujoco_sim/arm_display.py)。该项目通过 ROS 关节状态驱动 MuJoCo 显示，依赖其 ROS/Linux 环境；本工程用 Windows 串口 SC2 数据实现相同的实物反馈跟随目标。未复制该项目源码、机械参数、电机协议、方向/零位和驱动配置。Gitee 页面本次未成功读取，未把它写成已经核查。

MuJoCo 的加载与可视化接口依据[官方 Python 文档](https://mujoco.readthedocs.io/en/stable/python.html)及[模型文档](https://mujoco.readthedocs.io/en/stable/modeling.html)。安装依赖固定主要版本，实际完整环境版本存于验证产物。

## 6. 本阶段验证

测试入口：`C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/validate.ps1`。

当前结果：**29/29 Python 集成测试通过**（初版 23 项，鼠标修复新增 6 项）；Host 参考桥以 MSVC /W4 /WX 构建，零错误零警告。参考桥直接调用生产 dr_gravity_backend、dr_joint_adapter、机械配置与现有 CMake 映射生成函数，未另写一套 C 公式替代被测实现。

- MuJoCo 与生产 C 重力后端在现有 97 组姿态/重力方向上对照，最大绝对误差 **3.59785525e−7 N·m**，门限 2e−5 N·m。
- 参考姿态与 50 组原生角：PC 坐标转换与生产 adapter 一致，包含负方向轴。
- 六个关节按名称定位；质量、质心保留；七个外形网格指纹匹配。
- 单字节及不同分块、截断前缀、缺轴、重复/错误 ID、无效标志、非有限/超范围字段、坏行长度均覆盖。
- 日志轮换、截短、毫秒回绕、重启、旧日志不冒充实时、GC 与姿态不同采样时间覆盖。
- 测试实际桌面 serial_ready 路径及 ReadOnly 打开方式、原始字节落盘、坏反馈/断流冻结、回放前后定位和预览退出。
- 用户本次日志完整解码为 101 个有效六轴姿态和 25 个 GC 包，截断前缀保留，不作为完整反馈使用。
- 同一桌面界面已实际启动、渲染完整网格并截图检查；未将界面显示测试写成串口硬件验收。
- 鼠标测试通过 Qt 事件分发调用实际 QWidget 处理路径，验证旋转角、平移目标和缩放距离确实改变，释放后不误转动，并检查关节姿态不变。额外在可见窗口顺序旋转、平移、滚轮拉近后实际渲染并保存前后截图，数值记录为 mouse_smoke.json。

**尚未验证：** COM7 现场端到端实时接收、用户逐轴动作与屏幕的物理一致性、精密零位/模型参数/实际力矩标定。本阶段没有打开实物端口、烧录、复位、发送控制命令或改动固件；接收路径软件测试使用模拟字节源。

固件 ELF 重新核对仍为：

`FD484D6B51C69471799A368E2697B47C6D26E160CAA8DDD048B97EA303673359`

临时验证、截图、环境版本和 Host 库集中在 `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/build/_agent_artifacts/mujoco_viewer`；运行环境及 Host 构建在规定 build/_agent_host 下。临时目录合计小于 2 GiB。未修改 MC02_Test，未 stage、commit 或 push。

## 7. 新增文件职责

- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/start_arm_viewer.cmd`：用户双击入口。
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/run.ps1`、requirements.txt：独立环境和启动。
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/app.py`：串口只读接收、完整桌面界面、原始记录、回放和状态提示。
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/telemetry.py`：流解析、时间、增量日志和回放数据。
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/model.py`：现有参考映射、URDF 外观适配、MuJoCo 模型与静态重力。
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tools/Mujoco/assets/`：用户原模型七个网格及来源指纹。
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Tests/Mujoco/`：只在 PC 测试中使用的生产 C 参考桥和测试；不进入固件、不参与界面运行。
- `C:/Users/gmy20/Desktop/stm32prj/Self_Ctrl/Docs/DR/Calibration/gravity1_trial_2026-11-16.log`、同名 JSON：用户本次实机日志副本与来源，用于内置回放。
