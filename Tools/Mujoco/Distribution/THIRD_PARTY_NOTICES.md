# 来源和第三方许可

本包自有程序源码在 Tools/Mujoco，模型及映射保持项目当前版本。第三方模块以独立目录/动态库形式分发，可依其许可证替换；没有将 Qt 静态链接到封闭可执行程序中。

- Python 3.11.9 Windows x64 embeddable：Python Software Foundation 官方包，来源 https://www.python.org/ftp/python/3.11.9/python-3.11.9-embed-amd64.zip 。许可证在 Runtime/LICENSE.txt。官方说明：https://docs.python.org/3.11/using/windows.html#the-embeddable-package 。该运行时只用于本应用，不作为系统 Python 安装。
- MuJoCo 3.11.0：Google DeepMind，Apache-2.0，轮子及其依赖许可保留在 Runtime/Lib/site-packages/mujoco* 的许可证/元数据内。官方项目：https://github.com/google-deepmind/mujoco 。Python 包自带引擎，无需另装桌面 MuJoCo：https://pypi.org/project/mujoco/3.11.0/ 。
- PySide6 / Qt 6.10.1、shiboken6：Qt Project，适用许可见原始 dist-info/licenses 和各组件文件；可用 LGPLv3/GPL 或商业许可因组件而异。原 wheel 中的许可文件全部随包保留。官方来源 https://pypi.org/project/PySide6/6.10.1/ ，对应源代码及源码获取入口 https://code.qt.io/cgit/pyside/pyside-setup.git/ 与 https://download.qt.io/archive/qt/6.10/6.10.1/submodules/ 。库保持动态加载与可替换，不限制许可证允许的调试及修改行为。
- NumPy、PyOpenGL、glfw、absl-py、etils、fsspec、typing_extensions、zipp、pip、setuptools：各自许可证及版权保留在对应包和 *.dist-info 中，完整包版本见 RELEASE_INFO.json；不以本说明替代原许可证。
- Microsoft C/C++ 运行库：仅附原 Python/Qt 分发包内自带的文件，保留原包许可与元数据；没有从系统目录提取其他 DLL。
- 机械臂 URDF/STL：本项目用户提供的装配模型，来源和网格指纹见 Tools/Mujoco/assets/source.json。未替换为 Breeze/Damiao 的动力学参数。原电脑的绝对路径在转发副本中改为附件名，计算参数不变。未向本包引入额外模型公共授权。

全部第三方分发元数据和许可证位置列在 RELEASE_INFO.json。使用或进一步分发时保留这些文件。本包不声明对外部模型或第三方组件拥有超出其许可的权利。
