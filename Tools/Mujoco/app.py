"""Measured-pose mirror with explicit teach recording and hardware playback."""
from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import deque
import math
import json
from pathlib import Path
import sys
import time

import mujoco
import numpy as np
from PySide6 import QtCore as C, QtGui as G, QtWidgets as W
from PySide6.QtSerialPort import QSerialPort, QSerialPortInfo

from model import ArmModel, ROOT, COLORS, standby_angles
from telemetry import Decoder, LogTail, Replay, device_restarted, elapsed_ms, read_packets
from receiver import SerialLink
from teach import Trajectory

PALETTE = ["#50d8cb", "#ffcc7a", "#b69bff", "#73b8ff"]
STYLE = """
QMainWindow,QWidget { background:#101722; color:#dce5f2; font-family:'Microsoft YaHei UI'; font-size:12px; }
QLabel#title { font-size:23px; font-weight:700; color:#f3f7ff; }
QLabel#subtitle { color:#93a5bd; }
QLabel#status { color:#50d8cb; background:#1a2b36; border-radius:7px; padding:12px; }
QLabel#warning { color:#ffcc7a; background:#302a20; padding:10px; border-radius:6px; }
QGroupBox { border:1px solid #2a374b; border-radius:8px; margin-top:12px; padding-top:15px; font-weight:600; }
QGroupBox::title { subcontrol-origin:margin; left:12px; padding:0 5px; }
QPushButton { background:#25364c; border:1px solid #344a66; border-radius:5px; padding:8px 11px; }
QPushButton:hover { background:#334d6b; }
QPushButton:checked { background:#244d59; border-color:#3a8b91; }
QPushButton:disabled { color:#63748c; background:#1a2534; }
QPushButton#primary { background:#177e7c; border-color:#289b94; color:white; font-weight:600; }
QComboBox,QLineEdit { border:1px solid #34465e; background:#1a2638; padding:7px; border-radius:4px; }
QComboBox QAbstractItemView { background:#1a2638; selection-background-color:#31506c; }
QTableWidget { background:#151f2e; gridline-color:#2a374b; border:1px solid #2a374b; border-radius:6px; }
QHeaderView::section { background:#202e42; border:0; padding:8px 4px; color:#a9bdd6; }
QTableWidget::item { padding:5px; }
QSlider::groove:horizontal { height:5px; background:#2a3b52; border-radius:2px; }
QSlider::handle:horizontal { width:13px; margin:-5px 0; background:#50d8cb; border-radius:6px; }
QToolTip { color:#e4edfa; background:#25364c; border:1px solid #4c6688; }
"""


class ArmView(W.QWidget):
    def __init__(self, arm):
        super().__init__()
        self.arm = arm
        self.renderer = None
        self.scene = None
        self._image = None
        self._dirty = True
        self._frame_pending = False
        self._last_render = 0.
        self.frames = deque(maxlen=120)
        self.pose_received_at = None
        self.last_render_delay_ms = None
        self.option = mujoco.MjvOption()
        self.option.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = False
        self.camera = mujoco.MjvCamera()
        self.axes = True
        self.com = False
        self.last_mouse = None
        self.setFocusPolicy(C.Qt.StrongFocus)
        self.setCursor(C.Qt.OpenHandCursor)
        self.setToolTip("左键拖动旋转；右键拖动平移；滚轮或中键拖动缩放。Shift＋右键切换水平平移。")
        self.home()
        self.setMinimumSize(600, 330)

    def home(self):
        self.camera.lookat[:] = [-.045, 0, .08]
        self.camera.distance = .66
        self.camera.azimuth = 125
        self.camera.elevation = -22
        self.request_frame()

    def request_frame(self):
        self._dirty = True
        if self._frame_pending:
            return
        self._frame_pending = True
        delay = max(0, math.ceil((1 / 60 - (time.monotonic() - self._last_render)) * 1000))
        C.QTimer.singleShot(delay, self._update_frame)

    def _update_frame(self):
        self._frame_pending = False
        self.update()

    def paintEvent(self, event):
        started = time.perf_counter()
        # Qt widget dimensions are logical pixels. Render at the actual screen
        # pixel density so a 150%/200% display does not enlarge a low-res image.
        physical_width = max(1, self.width()) * self.devicePixelRatioF()
        physical_height = max(1, self.height()) * self.devicePixelRatioF()
        scale = min(1., 4096 / physical_width, 4096 / physical_height,
                    math.sqrt(8_294_400 / (physical_width * physical_height)))
        width = max(1, round(physical_width * scale))
        height = max(1, round(physical_height * scale))
        resized = self.renderer is None or self.renderer.width != width or self.renderer.height != height
        if self._image is not None and not resized and (not self._dirty or time.monotonic() - self._last_render < 1 / 60):
            painter = G.QPainter(self)
            painter.setRenderHint(G.QPainter.SmoothPixmapTransform)
            painter.drawImage(self.rect(), self._image)
            if self._dirty:
                self.request_frame()
            return
        if self.renderer is None or self.renderer.width != width or self.renderer.height != height:
            if self.renderer is not None:
                self.renderer.close()
            self.arm.model.vis.global_.offwidth = width
            self.arm.model.vis.global_.offheight = height
            self.renderer = mujoco.Renderer(self.arm.model, height, width, max_geom=256)
        self.renderer.update_scene(self.arm.data, camera=self.camera, scene_option=self.option)
        self.scene = self.renderer.scene
        m, d = self.arm.model, self.arm.data
        # Room grid is visualization geometry, never added mass or collision.
        g = self.scene.geoms[self.scene.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_PLANE,
                           np.array([.7, .7, .01]), np.array([0., 0., -.065]),
                           np.eye(3).ravel(), np.array([.16, .21, .28, 1.]))
        self.scene.ngeom += 1
        if self.axes:
            for i, joint in enumerate(self.arm.joints):
                g = self.scene.geoms[self.scene.ngeom]
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3),
                                   np.zeros(3), np.eye(3).ravel(), np.array(COLORS[i + 1]))
                start = d.xanchor[joint]
                mujoco.mjv_connector(g, mujoco.mjtGeom.mjGEOM_ARROW, .003,
                                     start, start + .047 * d.xaxis[joint])
                g.label = f"J{i + 1}"
                self.scene.ngeom += 1
        if self.com:
            for i in range(1, 7):
                g = self.scene.geoms[self.scene.ngeom]
                pos = d.xipos[m.body(f"link_{i}").id]
                mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([.005] * 3),
                                   pos, np.eye(3).ravel(), np.array([1., .8, .3, 1.]))
                self.scene.ngeom += 1
        rgb = self.renderer.render()
        image = G.QImage(rgb.data, width, height, int(rgb.strides[0]), G.QImage.Format_RGB888).copy()
        self._image = image
        self._dirty = False
        self._last_render = time.monotonic()
        self.frames.append(self._last_render)
        if self.pose_received_at is not None:
            self.last_render_delay_ms = max(0., (self._last_render - self.pose_received_at) * 1000)
        painter = G.QPainter(self)
        painter.setRenderHint(G.QPainter.SmoothPixmapTransform)
        painter.drawImage(self.rect(), image)
        self.render_ms = (time.perf_counter() - started) * 1000

    def mousePressEvent(self, event):
        if event.button() not in (C.Qt.LeftButton, C.Qt.RightButton, C.Qt.MiddleButton):
            event.ignore()
            return
        self.last_mouse = event.position()
        self.setFocus(C.Qt.MouseFocusReason)
        self.setCursor(C.Qt.ClosedHandCursor)
        event.accept()

    def mouseMoveEvent(self, event):
        buttons = event.buttons()
        if self.last_mouse is None or not buttons & (C.Qt.LeftButton | C.Qt.RightButton | C.Qt.MiddleButton):
            event.ignore()
            return
        delta = event.position() - self.last_mouse
        self.last_mouse = event.position()
        shift = bool(event.modifiers() & C.Qt.ShiftModifier)
        if buttons & C.Qt.RightButton:
            action = mujoco.mjtMouse.mjMOUSE_MOVE_H if shift else mujoco.mjtMouse.mjMOUSE_MOVE_V
        elif buttons & C.Qt.LeftButton:
            action = mujoco.mjtMouse.mjMOUSE_ROTATE_H if shift else mujoco.mjtMouse.mjMOUSE_ROTATE_V
        else:
            action = mujoco.mjtMouse.mjMOUSE_ZOOM
        # MuJoCo 3.11 takes model/action/dx/dy/camera; no scene argument.
        mujoco.mjv_moveCamera(self.arm.model, action, delta.x() / max(1, self.height()),
                             delta.y() / max(1, self.height()), self.camera)
        event.accept()
        self.request_frame()

    def mouseReleaseEvent(self, event):
        if event.buttons() == C.Qt.NoButton:
            self.last_mouse = None
            self.setCursor(C.Qt.OpenHandCursor)
        else:
            self.last_mouse = event.position()
        event.accept()

    def contextMenuEvent(self, event):
        event.accept()  # Right drag belongs to the camera, not a context menu.

    def focusOutEvent(self, event):
        self.last_mouse = None
        self.setCursor(C.Qt.OpenHandCursor)
        super().focusOutEvent(event)

    def wheelEvent(self, event):
        steps = event.angleDelta().y() / 120
        if steps == 0:
            steps = event.pixelDelta().y() / 40
        mujoco.mjv_moveCamera(self.arm.model, mujoco.mjtMouse.mjMOUSE_ZOOM, 0,
                             .05 * steps, self.camera)
        event.accept()
        self.request_frame()

    def close_gl(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None


class TorquePlot(W.QWidget):
    def __init__(self):
        super().__init__()
        self.series = [[deque(maxlen=1500) for _ in range(6)] for _ in range(4)]
        self.joint = 2
        self.setMinimumHeight(140)

    def clear(self):
        for group in self.series:
            for row in group:
                row.clear()
        self.update()

    def add(self, series, timestamp, values):
        for i, value in enumerate(values):
            self.series[series][i].append((timestamp, value))

    def paintEvent(self, event):
        painter = G.QPainter(self)
        painter.setRenderHint(G.QPainter.Antialiasing)
        painter.fillRect(self.rect(), G.QColor("#151f2e"))
        rect = C.QRectF(65, 28, self.width() - 90, self.height() - 52)
        selected = [list(group[self.joint]) for group in self.series]
        end = max((row[-1][0] for row in selected if row), default=1)
        start = max(0, end - 15)
        rows = [[(t, v) for t, v in row if t >= start] for row in selected]
        limit = max(.12, max((abs(v) for row in rows for _, v in row), default=.12) * 1.15)
        painter.setPen(G.QColor("#627994"))
        for f in (-1, 0, 1):
            y = rect.center().y() - f * rect.height() / 2
            painter.drawText(3, int(y + 5), f"{f * limit:+.2f}")
            painter.setPen(G.QColor("#29394f"))
            painter.drawLine(C.QPointF(rect.left(), y), C.QPointF(rect.right(), y))
            painter.setPen(G.QColor("#627994"))
        painter.drawText(8, 17, "N·m")
        for i, row in enumerate(rows):
            path = G.QPainterPath()
            for n, (t, value) in enumerate(row):
                x = rect.left() + (t - start) / max(1, end - start) * rect.width()
                y = rect.center().y() - value / limit * rect.height() / 2
                if n:
                    path.lineTo(x, y)
                else:
                    path.moveTo(x, y)
            painter.setPen(G.QPen(G.QColor(PALETTE[i]), 1.8))
            painter.drawPath(path)
        painter.setPen(G.QColor("#93a5bd"))
        painter.drawText(int(rect.left()), self.height() - 5, f"{start:.1f} s")
        painter.drawText(int(rect.right() - 65), self.height() - 5, f"{end:.1f} s")


class JointPanel(W.QWidget):
    """Six compact vertical cards; preserve one update interface for live/replay."""
    def __init__(self):
        super().__init__()
        self.cells = []
        layout = W.QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(7)
        for i in range(6):
            card = W.QFrame()
            card.setStyleSheet("QFrame {background:#182536; border-radius:6px;}")
            box = W.QVBoxLayout(card)
            box.setContentsMargins(10, 7, 10, 7)
            box.setSpacing(4)
            header = W.QHBoxLayout()
            name = W.QLabel(f"J{i + 1}")
            color = G.QColor.fromRgbF(*COLORS[i + 1]).name()
            name.setStyleSheet(f"font-size:16px; font-weight:700; color:{color};")
            header.addWidget(name)
            header.addStretch()
            header.addWidget(W.QLabel("待机 °" if i < 2 else "原生 °"))
            angle = W.QLabel("—")
            angle.setStyleSheet("font-size:17px; font-weight:600;")
            relative = W.QLabel("—")
            relative.setStyleSheet("font-size:17px; font-weight:600;")
            relative.setToolTip("原生反馈角减去待机目标角；不折返到 ±180°，不改变模型零位或电机零点。")
            header.addWidget(relative if i < 2 else angle)
            box.addLayout(header)
            values = [name, angle] + [W.QLabel("—") for _ in range(6)] + [relative]
            grid = W.QGridLayout()
            grid.setHorizontalSpacing(7)
            grid.setVerticalSpacing(3)
            fields = (("模型 °", 2), ("速度 rpm", 3),
                                               ("反馈 N·m", 4), ("重力 N·m", 5),
                                               ("请求 N·m", 6), ("固件 N·m", 7))
            if i < 2:
                fields = (("原生 °", 1),) + fields
            for n, (label, col) in enumerate(fields):
                text = W.QLabel(label)
                text.setStyleSheet("color:#93a5bd; font-size:10px;")
                grid.addWidget(text, n // 2, (n % 2) * 2)
                values[col].setAlignment(C.Qt.AlignRight)
                values[col].setMinimumWidth(48)
                grid.addWidget(values[col], n // 2, (n % 2) * 2 + 1)
            box.addLayout(grid)
            layout.addWidget(card)
            self.cells.append(values)

    def item(self, row, column):
        return self.cells[row][column]


class Window(W.QMainWindow):
    def __init__(self, arm):
        super().__init__()
        self.arm = arm
        self.standby_zero = standby_angles()
        self.setWindowTitle("Self_Ctrl · 机械臂实物跟随 | MuJoCo")
        screen = W.QApplication.primaryScreen().availableGeometry()
        self.resize(min(1560, int(screen.width() * .94)), min(960, int(screen.height() * .94)))
        self.decoder = Decoder()
        self.serial = SerialLink()
        self.link_epoch = 0
        self.last_link_pose = self.last_link_full = self.last_link_gc = self.last_link_limits = self.last_link_info = None
        self.last_panel_ms = 0.
        self.last_status_ms = 0.
        self.last_metrics_ms = 0.
        self.tail = None
        self.tail_generation = 0
        self.raw_log = None
        self.raw_path = None
        self.record_error = ""
        self.last_index = 0.
        self.replay = None
        self.playing = False
        self.position = 0.
        self.index = -1
        self.last_tick = time.monotonic()
        self.received_at = None
        self.pose = None
        self.gc = None
        self.limits = None
        self.cal_packet = None
        self.previous = None
        self.base_ms = None
        self.clock_s = 0.
        self.total_bytes = 0
        self.valid_count = 0
        self.last_error = ""
        self.native_gravity = None
        self.preview_label = None
        self.build_ui()
        self.preview("standby")
        self.timer = C.QTimer(self)
        self.timer.setTimerType(C.Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(20)

    def build_ui(self):
        root = W.QWidget()
        self.setCentralWidget(root)
        outer = W.QHBoxLayout(root)
        outer.setContentsMargins(12, 12, 12, 10)
        outer.setSpacing(12)
        sidebar = W.QWidget()
        self.sidebar = sidebar
        sidebar.setFixedWidth(230)
        left = W.QVBoxLayout(sidebar)
        left.setContentsMargins(0, 0, 0, 0)
        title = W.QLabel("机械臂 · 实物跟随")
        title.setObjectName("title")
        title.setStyleSheet("font-size:18px;")
        left.addWidget(title)
        sub = W.QLabel("Self_Ctrl  /  MuJoCo 3.11\nPDA 六轴 · 实测跟随 / 轨迹回放")
        sub.setObjectName("subtitle")
        left.addWidget(sub)
        source = W.QGroupBox("数据来源")
        box = W.QVBoxLayout(source)
        self.source = W.QComboBox()
        self.source.addItems(["实时串口 · 示教 / 跟随", "跟随现有接收日志", "日志回放"])
        self.source.currentIndexChanged.connect(self.source_changed)
        box.addWidget(self.source)
        ports = W.QHBoxLayout()
        self.port = W.QComboBox()
        self.port.setEditable(True)
        ports.addWidget(self.port, 1)
        refresh = W.QPushButton("刷新")
        refresh.clicked.connect(self.refresh_ports)
        ports.addWidget(refresh)
        box.addLayout(ports)
        self.refresh_ports()
        self.connect_button = W.QPushButton("连接串口  ·  115200")
        self.connect_button.setObjectName("primary")
        self.connect_button.clicked.connect(self.connect_source)
        box.addWidget(self.connect_button)
        self.path_label = W.QLabel("实时显示实物角度；点击实机回放后执行已录轨迹。")
        self.path_label.setWordWrap(True)
        self.path_label.setObjectName("subtitle")
        box.addWidget(self.path_label)
        self.open_button = W.QPushButton("选择日志文件…")
        self.open_button.clicked.connect(self.choose_file)
        box.addWidget(self.open_button)
        example = W.QPushButton("回放最近试机数据")
        example.clicked.connect(lambda: self.load_replay(ROOT / "Docs/DR/Calibration/gravity1_trial_2026-11-16.log"))
        box.addWidget(example)
        left.addWidget(source)

        replay_box = W.QGroupBox("回放控制")
        rb = W.QVBoxLayout(replay_box)
        controls = W.QHBoxLayout()
        self.play_button = W.QPushButton("播放")
        self.play_button.clicked.connect(self.toggle_play)
        controls.addWidget(self.play_button)
        self.speed = W.QComboBox()
        self.speed.addItems(["0.25×", "0.5×", "1×", "2×"])
        self.speed.setCurrentIndex(2)
        controls.addWidget(self.speed)
        rb.addLayout(controls)
        self.slider = W.QSlider(C.Qt.Horizontal)
        self.slider.setRange(0, 1)
        self.slider.sliderMoved.connect(self.seek)
        self.slider.sliderPressed.connect(self.pause)
        rb.addWidget(self.slider)
        self.time_label = W.QLabel("0.00 / 0.00 s")
        rb.addWidget(self.time_label)
        left.addWidget(replay_box)
        teach_box=W.QGroupBox('拖动示教 / 实机回放')
        teach_layout=W.QVBoxLayout(teach_box)
        self.teach_path=None
        for label,op in [('开始示教','record'),('结束示教','end'),('选择示教轨迹…','choose'),
                         ('模型预览','preview'),('实机回放 · 模型跟随实测','play'),
                         ('停止回放 · 保持','stop'),('继续示教 · 恢复拖动','drag')]:
            button=W.QPushButton(label);button.clicked.connect(lambda checked=False,x=op:self.teach_action(x))
            teach_layout.addWidget(button)
        self.teach_speed=W.QComboBox();self.teach_speed.addItems(['0.25×','0.5×','1×','2×']);self.teach_speed.setCurrentIndex(2)
        teach_layout.addWidget(self.teach_speed)
        self.teach_label=W.QLabel('尚未选择轨迹');self.teach_label.setWordWrap(True);teach_layout.addWidget(self.teach_label)
        left.addWidget(teach_box)
        alignment = W.QGroupBox("姿态对齐检查")
        ab = W.QVBoxLayout(alignment)
        for label, name in (("查看模型参考姿态", "reference"), ("查看待机姿态", "standby")):
            button = W.QPushButton(label)
            button.clicked.connect(lambda checked=False, n=name: self.preview(n))
            ab.addWidget(button)
        note = W.QLabel("使用当前工程的参考角与方向。\n参考映射尚未完成精密标定。\n姿态预览不会改变实物。")
        note.setWordWrap(True)
        note.setObjectName("subtitle")
        ab.addWidget(note)
        left.addWidget(alignment)
        self.status = W.QLabel("未连接")
        self.status.setObjectName("status")
        self.status.setWordWrap(True)
        left.addWidget(self.status)
        left.addStretch()
        self.details = W.QLabel("接收 0 字节 · 有效姿态 0 帧")
        self.details.setWordWrap(True)
        self.details.setObjectName("subtitle")
        left.addWidget(self.details)
        scroll=W.QScrollArea();scroll.setWidgetResizable(True);scroll.setFrameShape(W.QFrame.NoFrame)
        sidebar.setFixedWidth(230);scroll.setFixedWidth(250);scroll.setWidget(sidebar)
        self.sidebar=scroll
        outer.addWidget(scroll)

        right = W.QVBoxLayout()
        self.caption = W.QLabel("等待实物关节数据")
        self.caption.setStyleSheet("font-size:15px; font-weight:600;")
        self.caption.setWordWrap(True)
        right.addWidget(self.caption)
        self.warning = W.QLabel("显示依据实物反馈；模型不自行推进动力学。")
        self.warning.setObjectName("warning")
        self.warning.setWordWrap(True)
        toolbar = W.QHBoxLayout()
        self.view = ArmView(self.arm)
        self.view_container = self.view
        self.view_container.setMinimumSize(440, 440)
        for name, az, el in (("默认视角", 125, -22), ("正视", 90, -5), ("侧视", 0, -5), ("俯视", 90, -89)):
            button = W.QPushButton(name)
            button.clicked.connect(lambda checked=False, a=az, e=el: self.camera(a, e))
            toolbar.addWidget(button)
        toolbar.addStretch()
        axes = W.QCheckBox("关节轴")
        axes.setChecked(True)
        axes.toggled.connect(lambda value: self.set_visual("axes", value))
        toolbar.addWidget(axes)
        com = W.QCheckBox("质心")
        com.toggled.connect(lambda value: self.set_visual("com", value))
        toolbar.addWidget(com)
        self.left_sidebar_button = W.QPushButton("左侧栏")
        self.left_sidebar_button.setCheckable(True)
        self.left_sidebar_button.setChecked(True)
        self.left_sidebar_button.setToolTip("独立展开／收起左侧连接与回放控制")
        self.left_sidebar_button.toggled.connect(lambda visible: self.set_sidebars(left=visible))
        toolbar.addWidget(self.left_sidebar_button)
        self.right_sidebar_button = W.QPushButton("右侧栏")
        self.right_sidebar_button.setCheckable(True)
        self.right_sidebar_button.setChecked(True)
        self.right_sidebar_button.setToolTip("独立展开／收起右侧关节数据")
        self.right_sidebar_button.toggled.connect(lambda visible: self.set_sidebars(right=visible))
        toolbar.addWidget(self.right_sidebar_button)
        self.focus_button = W.QPushButton("只看模型 · Tab")
        self.focus_button.clicked.connect(self.toggle_focus)
        toolbar.addWidget(self.focus_button)
        self.focus_shortcut = G.QShortcut(G.QKeySequence("Tab"), self)
        self.focus_shortcut.activated.connect(self.toggle_focus)
        right.addLayout(toolbar)
        right.addWidget(self.view_container, 1)
        self.view_status = W.QLabel("未连接实物")
        self.view_status.setWordWrap(True)
        self.view_status.setObjectName("subtitle")
        right.addWidget(self.view_status)
        outer.addLayout(right, 1)

        self.data_sidebar = W.QScrollArea()
        self.data_sidebar.setFixedWidth(310)
        self.data_sidebar.setWidgetResizable(True)
        self.data_sidebar.setFrameShape(W.QFrame.NoFrame)
        data_widget = W.QWidget()
        data = W.QVBoxLayout(data_widget)
        data.setContentsMargins(0, 0, 5, 0)
        heading = W.QLabel("关节反馈与力矩")
        heading.setStyleSheet("font-size:16px; font-weight:600;")
        data.addWidget(heading)
        self.table = JointPanel()
        self.table.setToolTip("所有力矩列统一为电机原生方向。MuJoCo 在显示姿态处计算静态重力；请求包含阻尼等处理。各量并非同一时刻采样。")
        data.addWidget(self.table)
        self.limit_label = W.QLabel("J1/J2 待机为显示零点；驱动限位尚无读回确认。")
        self.limit_label.setWordWrap(True)
        self.limit_label.setObjectName("subtitle")
        data.addWidget(self.limit_label)
        self.sample_label = W.QLabel("尚无实物采样；预览值不是反馈。")
        self.sample_label.setWordWrap(True)
        self.sample_label.setObjectName("subtitle")
        data.addWidget(self.sample_label)
        data.addWidget(self.warning)
        chart_toggle = W.QPushButton("展开力矩曲线")
        chart_toggle.setCheckable(True)
        data.addWidget(chart_toggle)
        chart_widget = W.QWidget()
        chart_layout = W.QVBoxLayout(chart_widget)
        chart_layout.setContentsMargins(0, 0, 0, 0)
        chart_toggle.toggled.connect(chart_widget.setVisible)
        chart_widget.hide()
        chart_bar = W.QHBoxLayout()
        joint = W.QComboBox()
        joint.addItems([f"J{i}" for i in range(1, 7)])
        joint.setCurrentIndex(2)
        joint.currentIndexChanged.connect(self.set_plot_joint)
        chart_bar.addWidget(joint)
        chart_bar.addWidget(W.QLabel("最近 15 s · 原生方向"))
        chart_layout.addLayout(chart_bar)
        legend = W.QGridLayout()
        for i, name in enumerate(("MuJoCo 重力", "电机反馈", "力矩请求", "固件重力")):
            label = W.QLabel("● " + name)
            label.setStyleSheet(f"color:{PALETTE[i]}")
            legend.addWidget(label, i // 2, i % 2)
        chart_layout.addLayout(legend)
        self.plot = TorquePlot()
        chart_layout.addWidget(self.plot)
        data.addWidget(chart_widget)
        data.addStretch()
        self.data_sidebar.setWidget(data_widget)
        outer.addWidget(self.data_sidebar)
        self.source_changed()

    def toggle_focus(self):
        visible = self.sidebar.isHidden() and self.data_sidebar.isHidden()
        self.set_sidebars(left=visible, right=visible)

    def set_sidebars(self, left=None, right=None):
        if left is not None:
            self.sidebar.setVisible(left)
        if right is not None:
            self.data_sidebar.setVisible(right)
        with C.QSignalBlocker(self.left_sidebar_button), C.QSignalBlocker(self.right_sidebar_button):
            self.left_sidebar_button.setChecked(not self.sidebar.isHidden())
            self.right_sidebar_button.setChecked(not self.data_sidebar.isHidden())
        model_only = self.sidebar.isHidden() and self.data_sidebar.isHidden()
        self.focus_button.setText("恢复侧栏 · Tab" if model_only else "只看模型 · Tab")

    def refresh_ports(self):
        selected = self.port.currentText() or "COM7"
        self.port.clear()
        names = sorted({p.portName() for p in QSerialPortInfo.availablePorts()} | {"COM7"})
        self.port.addItems(names)
        self.port.setCurrentText(selected)

    def camera(self, azimuth, elevation):
        self.view.home()
        self.view.camera.azimuth, self.view.camera.elevation = azimuth, elevation
        self.view.request_frame()

    def set_visual(self, field, value):
        setattr(self.view, field, value)
        self.view.request_frame()

    def set_plot_joint(self, index):
        self.plot.joint = index
        self.plot.update()

    def pause(self):
        self.playing = False
        self.play_button.setText("播放")

    def stop_source(self):
        self.serial.close()
        self.tail = None
        self.pause()
        self.connect_button.setText("连接串口  ·  115200")

    def teach_mapping(self):
        a=self.arm.alignment
        return {'urdf_sha256':a.sha256,'zero_deg':a.zero.tolist(),'directions':a.direction.tolist()}

    def teach_action(self,op):
        try:
            if op=='choose':
                path,_=W.QFileDialog.getOpenFileName(self,'选择示教轨迹',str(ROOT/'Trajectories'),'示教轨迹 (*.jsonl)')
                if path:self.teach_path=path;self.teach_label.setText(Path(path).name)
                return
            if op=='preview':
                if not self.teach_path:raise ValueError('请先录制或选择示教轨迹')
                self.load_replay(Path(self.teach_path));self.toggle_play();return
            if self.source.currentIndex()!=0:raise ValueError('实机操作需要连接实时串口；模型预览不需要连接')
            values={}
            if op=='record':
                from datetime import datetime
                self.teach_path=str(ROOT/'Trajectories'/datetime.now().strftime('teach_%Y%m%d_%H%M%S_%f.jsonl'))
                values={'path':self.teach_path,'mapping':self.teach_mapping()}
            if op=='play':
                if not self.teach_path:raise ValueError('请先录制或选择示教轨迹')
                values={'path':self.teach_path,'mapping':self.teach_mapping(),
                        'speed':[.25,.5,1.,2.][self.teach_speed.currentIndex()]}
            self.serial.command(op,**values)
        except (ValueError,OSError) as error:W.QMessageBox.warning(self,'示教 / 回放',str(error))

    def reset_data(self):
        self.decoder = Decoder()
        self.pose = self.gc = self.limits = self.previous = None
        self.cal_packet = None
        self.limit_label.setText("J1/J2 待机为显示零点；驱动限位尚无读回确认。")
        self.full_feedback_ms = None
        self.base_ms = None
        self.clock_s = 0.
        self.received_at = None
        self.native_gravity = None
        self.total_bytes = self.valid_count = 0
        self.last_error = ""
        self.record_error = ""
        self.preview_label = None
        self.plot.clear()
        for i in range(6):
            for j in range(1, 9):
                self.table.item(i, j).setText("—")

    def source_changed(self, index=None):
        self.stop_source()
        self.reset_data()
        self.replay = None
        index = self.source.currentIndex()
        self.port.setEnabled(index == 0)
        self.connect_button.setEnabled(index != 2)
        self.connect_button.setText("连接串口  ·  115200" if index == 0 else "跟随最新接收日志")
        self.open_button.setEnabled(index != 0)
        self.play_button.setEnabled(index == 2)
        self.slider.setEnabled(index == 2)
        self.status.setText("未连接 · 模型停在最后显示姿态")
        self.caption.setText(self.source.currentText() + " · 等待关节反馈")
        self.sample_label.setText("数据源已切换；收到完整六轴数据后更新。")

    def connect_source(self):
        if self.serial.isOpen() or self.tail is not None:
            self.stop_source()
            return
        self.reset_data()
        if self.source.currentIndex() == 1:
            indices = [ROOT / 'Logs/Serial/viewer_latest.json', ROOT / 'Logs/Serial/latest.json']
            def modified(index):
                try:
                    record = json.loads(index.read_text(encoding='utf-8-sig'))
                    return Path(record['raw_log']).stat().st_mtime
                except (OSError, ValueError, KeyError, TypeError):
                    return -1.
            self.tail = LogTail(max(indices, key=modified))
            self.path_label.setText(str(self.tail.index))
            self.connect_button.setText("停止跟随日志")
            self.status.setText("等待接收日志更新…")
            return
        self.serial.start(self.port.currentText().strip(), ROOT, control=True)
        self.connect_button.setText("断开串口")
        self.status.setText("正在打开串口…")
        self.path_label.setText(f"{self.port.currentText()} · 115200 / 8N1 · 示教双向通信")

    def consume_serial(self):
        box = self.serial.box.snapshot()
        if box['trajectory_path']:self.teach_path=box['trajectory_path']
        self.teach_label.setText(box['teach']+('\n'+Path(self.teach_path).name if self.teach_path else ''))
        if box["epoch"] != self.link_epoch:
            self.reset_data()
            self.link_epoch = box["epoch"]
            self.last_link_pose = self.last_link_full = self.last_link_gc = self.last_link_limits = self.last_link_info = None
        # Full rows keep velocity/torque at their original sample time. Newer
        # compact angle samples then own the displayed pose; no stale backlog.
        candidates = []
        for key, attr in (("full", "last_link_full"), ("gc", "last_link_gc"), ("limits", "last_link_limits"), ("info", "last_link_info"), ("pose", "last_link_pose")):
            packet = box[key]
            if packet is not None and packet is not getattr(self, attr):
                candidates.append(packet)
                setattr(self, attr, packet)
        candidates = list({id(p): p for p in candidates}.values())
        if box["header"] is not None:
            latest = box["header"].ms
            candidates.sort(key=lambda p: -elapsed_ms(latest, p.ms))
        for packet in candidates:
            self.accept(packet)
        self.total_bytes, self.valid_count = box["bytes"], box["poses"]
        self.received_at = box["pose_at"]
        self.view.pose_received_at = box["pose_at"]
        self.last_error = box["error"]
        self.record_error = box["record_error"]
        return box

    def choose_file(self):
        path, _ = W.QFileDialog.getOpenFileName(self, "选择 SC2 日志", str(ROOT / "Logs/Serial"),
                                               "日志 (*.log *.txt);;所有文件 (*)")
        if not path:
            return
        if self.source.currentIndex() == 1:
            self.stop_source()
            self.reset_data()
            self.tail = LogTail(path)
            self.path_label.setText(path)
            self.connect_button.setText("停止跟随日志")
        else:
            self.load_replay(Path(path))

    def load_replay(self, path):
        try:
            if path.suffix=='.jsonl':packets,rejected=Trajectory(path).replay_packets(),0
            else:packets, rejected = read_packets(path)
            replay = Replay(packets)
        except (OSError, ValueError) as error:
            W.QMessageBox.warning(self, "无法回放", str(error))
            return
        self.source.setCurrentIndex(2)
        self.stop_source()
        self.reset_data()
        self.replay = replay
        self.position = 0.
        self.index = -1
        self.slider.setRange(0, max(1, replay.duration))
        self.path_label.setText(str(path))
        self.total_bytes = path.stat().st_size
        self.last_error = f"忽略 {rejected} 个不完整/损坏包" if rejected else ""
        self.seek(0)

    def toggle_play(self):
        if self.replay is None:
            return
        if self.position >= self.replay.duration:
            self.seek(0)
        self.playing = not self.playing
        self.play_button.setText("暂停" if self.playing else "播放")
        self.last_tick = time.monotonic()

    def seek(self, position):
        if self.replay is None:
            return
        self.position = float(position)
        target = bisect_right(self.replay.times, position) - 1
        if target < self.index or target - self.index > 200:
            saved_bytes = self.total_bytes
            self.reset_data()
            self.total_bytes = saved_bytes
            first = max(0, bisect_right(self.replay.times, max(0, position - 15000)) - 1)
            # Seed a complete preceding pose and the preceding GC diagnostic,
            # retaining their real timestamps, before building the visible tail.
            seed = set()
            for kind in ("pose", "gc"):
                for i in range(first - 1, -1, -1):
                    p = self.replay.packets[i]
                    if p.kind == kind and (kind != "pose" or p.usable):
                        seed.add(i)
                        break
            for i in sorted(seed):
                self.accept(self.replay.packets[i])
            self.index = first - 1
        for i in range(self.index + 1, target + 1):
            self.accept(self.replay.packets[i])
        self.index = target
        self.slider.setValue(int(position))
        self.time_label.setText(f"{position / 1000:.2f} / {self.replay.duration / 1000:.2f} s")

    def preview(self, name):
        self.stop_source()
        self.reset_data()
        self.replay = None
        self.index = -1
        if name == "reference":
            angles = self.arm.alignment.zero
            label = "模型参考姿态 · 六轴模型角为零"
        else:
            self.standby_zero = standby_angles()
            angles = self.standby_zero
            label = "待机姿态预览 · 不是实物反馈"
        q = self.arm.show_native(angles)
        gravity = self.arm.alignment.to_native(self.arm.gravity(q))
        for i in range(6):
            for col, value in ((1, angles[i]), (2, math.degrees(q[i])), (5, gravity[i])):
                self.table.item(i, col).setText(f"{value:.3f}")
            if i < 2:
                self.table.item(i, 8).setText(f"{angles[i] - self.standby_zero[i]:.3f}")
        self.caption.setText(label)
        self.preview_label = label
        self.warning.setText("预览模式：模型按记录姿态显示，尚未验证与当前实物一致。")
        self.sample_label.setText("预览值不作为反馈；连接后由实际完整六轴数据更新。")
        self.view.request_frame()

    def accept(self, p):
        if self.previous is not None and device_restarted(p, self.previous):
            saved_bytes = self.total_bytes
            self.reset_data()
            self.total_bytes = saved_bytes
        if self.previous is not None:
            self.clock_s += elapsed_ms(p.ms, self.previous.ms) / 1000
        self.previous = p
        if p.cal:
            self.cal_packet=p
        if p.kind in ("pose", "fast"):
            if not p.usable:
                self.last_error = "收到无效/离线/过期关节包，保留最后有效姿态。"
                self.received_at = None
                return
            self.last_error = ""
            if p.kind == "pose":
                self.full_feedback_ms = p.ms
            self.pose = p
            self.valid_count += 1
            self.received_at = time.monotonic()
            q = self.arm.show_native(p.values("angle_deg"))
            self.native_gravity = self.arm.alignment.to_native(self.arm.gravity(q))
            if p.kind == "pose" or time.monotonic() - self.last_panel_ms >= .1:
                angles = p.values("angle_deg")
                for i in range(6):
                    for col, value in ((1, angles[i]), (2, math.degrees(q[i])), (5, self.native_gravity[i])):
                        self.table.item(i, col).setText(f"{value:.3f}")
                    if i < 2:
                        self.table.item(i, 8).setText(f"{angles[i] - self.standby_zero[i]:.3f}")
                    if p.kind == "pose":
                        self.table.item(i, 3).setText(f"{p.joints[i + 1].speed_rpm:.3f}")
                        self.table.item(i, 4).setText(f"{p.joints[i + 1].torque_nm:.3f}")
                    if p.cal:
                        model=p.cal_model_native()
                        self.table.item(i,7).setText(f'{model[i]:.3f}' if model is not None else '—')
                self.last_panel_ms = time.monotonic()
            self.plot.add(0, self.clock_s, self.native_gravity)
            if p.kind == "pose":
                self.plot.add(1, self.clock_s, p.values("torque_nm"))
            self.view.request_frame()
        elif p.kind == "limits":
            self.limits = p
            messages = []
            for i, row in enumerate(p.limits):
                state, phase, error, cfg, run, writes, lo, hi = row
                if state == 1:
                    low, high = lo / 1000 - self.standby_zero[i], hi / 1000 - self.standby_zero[i]
                    messages.append(f"J{i + 1} 限位已读回 {low:.1f}°～{high:.1f}°（待机坐标）")
                elif state == 2:
                    messages.append(f"J{i + 1} 限位配置失败：原因 {error}，阶段 {phase}")
                else:
                    messages.append(f"J{i + 1} 限位正在配置：阶段 {phase}")
            self.limit_label.setText("\n".join(messages) + f"\n限位采样：{p.ms / 1000:.3f} s")
        elif p.kind == "gc":
            self.gc = p
            command = p.vector("native_mNm")
            model = self.arm.alignment.to_native(p.vector("model_mNm"))
            model_valid = p.gc.get("model_result") == "1"
            for i in range(6):
                self.table.item(i, 6).setText(f"{command[i]:.3f}")
                self.table.item(i, 7).setText(f"{model[i]:.3f}" if model_valid else "—")
            self.plot.add(2, self.clock_s, command)
            if model_valid:
                self.plot.add(3, self.clock_s - int(p.gc.get("age_ms", "0")) / 1000, model)
        prefix = "日志回放" if self.replay is not None else "实物反馈跟随"
        self.caption.setText(f"{prefix}  ·  {p.firmware} / {p.mode}  ·  设备 {p.ms / 1000:.3f} s")
        if self.pose is not None:
            age = elapsed_ms(p.ms, self.pose.ms)
            details = f"显示姿态采样：{self.pose.ms / 1000:.3f} s（距此包 {age} ms）"
            if self.gc is not None:
                ga = elapsed_ms(p.ms, self.gc.ms)
                source = (self.gc.ms - int(self.gc.gc.get("age_ms", "0"))) & 0xFFFFFFFF
                details += f"；请求采样：{self.gc.ms / 1000:.3f} s（距此包 {ga} ms）；固件模型源：{source / 1000:.3f} s"
            elif self.cal_packet is not None:
                details += f"；固件静态模型采样：{self.cal_packet.ms / 1000:.3f} s；力矩前馈为零"
            else:
                details += "；尚无 GC 请求/模型记录，相关列留空"
            if self.full_feedback_ms is not None:
                details += f"；速度/反馈力矩采样：{self.full_feedback_ms / 1000:.3f} s"
            self.sample_label.setText(details)
        self.warning.setText("MuJoCo 重力在当前显示姿态计算；固件模型与请求来自各自日志采样。不同时间值不能直接当作模型误差。")
        if self.gc is not None and self.gc.vector('gain') is not None:
            gains=self.gc.vector('gain')
            self.warning.setText(f'重力项试验倍率：J2×{gains[1]:g}，J3×{gains[2]:g}，J5×{gains[4]:g}。模型列保留原始重力；请求另含阻尼、渐入和限幅。')
        if self.cal_packet is not None:
            calibration=self.cal_packet.cal
            names=('初始待机','接近准备','到达采样姿态','等待稳定','正在采样','返回待机','采样完成','采样中止')
            phase=int(calibration['s'])
            direction='原生角增大方向接近' if calibration['d']=='1' else '原生角减小方向接近'
            self.caption.setText(f"{'回放 · ' if self.replay is not None else ''}静态重力采样 · {int(calibration['n'])}/14 已完成 · 姿态 {int(calibration['p'])+1}/7 · {names[phase]}")
            self.warning.setText(f'{direction}；位置模式、重力前馈为零。完成后保持待机。请勿手动推拉采样中的机械臂。')
            if phase==6:
                self.warning.setText('采样已完成并返回待机保持；当前不会自动切入重力补偿。可通知我分析本次日志。')
            if p.mode=='STBY_ABORT':
                self.caption.setText('静态采样已中止 · 不继续后续姿态')
                self.warning.setText('请保留本轮日志并通知我分析；当前不再采样或自动切换到重力补偿。')
        self.plot.update()

    def tick(self):
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now
        link_box = self.consume_serial() if self.serial.isOpen() or self.serial.box.snapshot()["error"] else None
        if self.replay is not None:
            if self.playing:
                factor = [.25, .5, 1., 2.][self.speed.currentIndex()]
                self.seek(min(self.replay.duration, self.position + dt * 1000 * factor))
                if self.position >= self.replay.duration:
                    self.pause()
            self.status.setText("日志回放 · " + ("播放中" if self.playing else "已暂停"))
        elif self.tail is not None:
            try:
                packets = self.tail.poll()
                if self.tail_generation != self.tail.generation:
                    self.reset_data()
                    self.tail_generation = self.tail.generation
                for p in packets:
                    self.accept(p)
                if any(p.usable for p in packets) and self.tail.modified is not None:
                    self.received_at = now - max(0, time.time() - self.tail.modified)
                self.total_bytes = self.tail.offset
            except (OSError, ValueError) as error:
                self.last_error = f"等待读取接收日志：{error}"
        if self.replay is None:
            if self.last_error:
                self.status.setText(self.last_error)
            elif self.previous is not None and self.previous.mode == 'STBY_ABORT':
                self.status.setText('位置流程已中止 · 请保留日志\n当前不继续采样')
            elif self.previous is not None and self.previous.mode == "GC_FAULT":
                reason = self.gc.gc.get("fault", "?") if self.gc is not None else "?"
                self.status.setText(f"已收到数据 · 控制器 GC_FAULT（{reason}）\n" +
                                    ("姿态来自最新实测反馈" if self.received_at is not None else "当前日志没有有效六轴角度"))
            elif self.preview_label:
                self.status.setText("姿态预览 · 未连接实物")
            elif self.received_at is not None and (self.serial.isOpen() or self.tail is not None):
                age = now - self.received_at
                self.status.setText(f"{'正在跟随实物' if age < 1 else '数据已过期 · 姿态冻结'}\n最后有效姿态距今 {age:.2f} s")
            elif self.serial.isOpen() or self.tail is not None:
                self.status.setText("等待完整有效六轴数据\n尚不能确认实时姿态")
            else:
                self.status.setText("未连接 · 保留最后显示姿态")
        rejected = (link_box['rejected'] if link_box is not None else self.decoder.rejected) if self.tail is None else self.tail.decoder.rejected
        self.details.setText(f"接收 {self.total_bytes:,} 字节 · 有效姿态 {self.valid_count}\n丢弃不完整/损坏包 {rejected}" +
                             (f"\n{self.record_error}" if self.record_error else ""))
        if now - self.last_status_ms >= .1:
            frames = [t for t in self.view.frames if now - t <= 2]
            fps = (len(frames) - 1) / (frames[-1] - frames[0]) if len(frames) > 1 else 0.
            arrivals = [t for t in link_box['arrivals'] if now - t <= 2] if link_box is not None else []
            hz = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 and arrivals[-1] > arrivals[0] else 0.
            delay = max(0., (now - self.received_at) * 1000) if self.received_at is not None else None
            metrics = f"姿态 {hz:.1f} Hz · 渲染 {fps:.1f} FPS · 收后经过 {delay:.0f} ms" if delay is not None else f"渲染 {fps:.1f} FPS"
            self.view_status.setText(self.status.text().replace("\n", " · ") + "  |  " + metrics)
            self.last_status_ms = now
            if link_box is not None and link_box['raw_path'] is not None and now - self.last_metrics_ms >= 1:
                report = {'pose_hz': hz, 'render_fps': fps, 'last_render_ms': getattr(self.view, 'render_ms', None),
                          'last_receive_to_render_ms': self.view.last_render_delay_ms,
                          'since_pose_receive_ms': delay, 'received_bytes': self.total_bytes,
                          'decoded_poses': self.valid_count, 'rejected': rejected,
                          'recent_source_gaps_ms': list(link_box['gaps']),
                          'device_ms': self.pose.ms if self.pose is not None else None,
                          'mode': self.previous.mode if self.previous is not None else None,
                          'raw_log': str(link_box['raw_path'])}
                try:
                    (link_box['raw_path'].parent / 'viewer_metrics.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
                except OSError:
                    pass
                self.last_metrics_ms = now

    def closeEvent(self, event):
        self.timer.stop()
        self.stop_source()
        self.view.close_gl()
        event.accept()


def main():
    parser = argparse.ArgumentParser(description="Self_Ctrl 示教与实物姿态跟随")
    parser.add_argument("--replay", type=Path)
    parser.add_argument("--screenshot", type=Path, help="验收用：保存窗口截图并退出")
    parser.add_argument("--seek", type=int, default=0, help="回放偏移毫秒")
    args = parser.parse_args()
    fmt = G.QSurfaceFormat()
    fmt.setVersion(2, 1)
    fmt.setProfile(G.QSurfaceFormat.CompatibilityProfile)
    fmt.setDepthBufferSize(24)
    fmt.setSamples(4)
    G.QSurfaceFormat.setDefaultFormat(fmt)
    app = W.QApplication(sys.argv)
    app.setStyle("Fusion")
    app.setStyleSheet(STYLE)
    try:
        window = Window(ArmModel())
    except Exception as error:
        W.QMessageBox.critical(None, "模型加载失败", str(error))
        raise
    if args.replay:
        window.load_replay(args.replay)
        window.seek(args.seek)
    window.show()
    if args.screenshot:
        def capture():
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            shot = window.grab()
            if not shot.save(str(args.screenshot)):
                raise RuntimeError("截图保存失败")
            renderer = window.view.renderer
            info = {"logical_size": [window.view.width(), window.view.height()],
                    "device_pixel_ratio": window.view.devicePixelRatioF(),
                    "render_pixels": [renderer.width, renderer.height],
                    "msaa_samples": renderer._mjr_context.offSamples,
                    "last_render_ms": window.view.render_ms}
            args.screenshot.with_suffix(".render.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
            window.close()
        C.QTimer.singleShot(1800, capture)
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
