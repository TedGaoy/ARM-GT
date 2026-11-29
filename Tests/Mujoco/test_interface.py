"""Exercise the actual desktop receive path without opening any COM port."""
from pathlib import Path
import sys
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools/Mujoco"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
from PySide6 import QtCore as C, QtGui as G, QtWidgets as W
import app as viewer
from model import ArmModel
from test_viewer import pose, gc, limits, calibration
from telemetry import Decoder


class InterfaceTests(unittest.TestCase):
    def test_gravity_trial_gains_visible_without_rescaling_raw_model(self):
        raw=gc().replace(b'GC model_mNm=-1,-2,-3,-4,-5,-6',
            b'GC model_mNm=-1,-2,-3,-4,-5,-6 gain=1000,530,720,1000,3400,1000')
        self.window.accept(Decoder().feed(raw)[0])
        self.assertIn('J2×0.53',self.window.warning.text())
        self.assertIn('J5×3.4',self.window.warning.text())
        self.assertEqual(self.window.table.item(4,7).text(),'-0.005')
    def test_calibration_progress_and_model_comparison_without_torque_request(self):
        packet=Decoder().feed(calibration())[0]
        self.window.accept(packet)
        self.assertIn('2/14 已完成',self.window.caption.text())
        self.assertIn('正在采样',self.window.caption.text())
        self.assertIn('重力前馈为零',self.window.warning.text())
        self.assertEqual(self.window.table.item(2,7).text(),'-0.500')
        self.assertEqual(self.window.table.item(2,6).text(),'—')
        fast=Decoder().feed(b'P3 seq=4300 ms=8600 mode=STBY_HOLD on=3F valid=3F set=3F age=2 mdeg=1000,2000,3000,4000,5000,6000\n')[0]
        self.window.accept(fast)
        self.assertIn('正在采样',self.window.caption.text())
        fast.mode='STBY_ABORT'
        self.window.accept(fast)
        self.assertIn('已中止',self.window.caption.text())
        self.assertNotIn('正在采样',self.window.caption.text())
    @classmethod
    def setUpClass(cls):
        cls.application = W.QApplication.instance() or W.QApplication([])
        cls.arm = ArmModel()

    def setUp(self):
        self.window = viewer.Window(self.arm)
        self.window.timer.stop()

    def tearDown(self):
        self.window.close()

    def test_default_does_not_open_hardware(self):
        self.assertFalse(self.window.serial.isOpen())
        self.assertIsNone(self.window.raw_log)
        self.assertIsNone(self.window.pose)

    def test_standby_zero_is_display_only_and_crosses_native_180(self):
        self.window.preview('standby')
        for i in range(2):
            self.assertEqual(self.window.table.item(i,8).text(),'0.000')
        raw=b'P3 seq=300 ms=600 mode=GC_ACTIVE on=3F valid=3F set=3F age=2 mdeg=181000,181000,104799,76384,67050,-108000\n'
        self.window.accept(Decoder().feed(raw)[0])
        self.assertEqual(self.window.table.item(0,1).text(),'181.000')
        self.assertEqual(self.window.table.item(0,8).text(),'13.347')
        self.assertEqual(self.window.table.item(1,8).text(),'18.000')
        np.testing.assert_allclose(self.arm.data.qpos[self.arm.qadr],
            self.arm.alignment.to_model([181,181,104.799,76.384,67.05,-108]))

    def test_limits_receive_keeps_pose_and_marks_actual_readback(self):
        self.window.serial.box.publish(Decoder().feed(pose()+limits()),1000,0)
        self.window.consume_serial()
        self.assertEqual(self.window.pose.ms,100)
        self.assertEqual(self.window.limits.ms,440)
        self.assertIn('J1 限位已读回 -180.0°～180.0°',self.window.limit_label.text())
        self.assertIn('J2 限位已读回 -180.0°～180.0°',self.window.limit_label.text())
        self.window.reset_data()
        self.assertIsNone(self.window.limits)
        self.assertIn('尚无读回确认',self.window.limit_label.text())

    def test_limits_failure_not_displayed_as_applied(self):
        packet=Decoder().feed(limits().replace(b'1/6/0/1/0/54',b'2/6/7/1/0/54'))[0]
        self.window.accept(packet)
        self.assertIn('配置失败：原因 7',self.window.limit_label.text())
        self.assertNotIn('已读回',self.window.limit_label.text())

    def test_real_receive_method_chunks_readonly_and_recording(self):
        from receiver import Worker
        serial = Mock()
        serial.portName.return_value = "TEST_NOT_A_COM_PORT"
        serial.open.return_value = True
        with tempfile.TemporaryDirectory() as directory:
            worker = Worker("TEST_NOT_A_COM_PORT", directory, self.window.serial.box, lambda: serial)
            worker.start()
            serial.open.assert_called_once_with(C.QIODevice.ReadOnly)
            stream = pose()
            serial.readAll.return_value = stream[:-4]
            worker.receive()
            self.window.consume_serial()
            self.assertIsNone(self.window.pose)
            serial.readAll.return_value = stream[-4:]
            worker.receive()
            self.window.consume_serial()
            np.testing.assert_allclose(self.arm.data.qpos[self.arm.qadr],
                                       self.arm.alignment.to_model([1, 2, 3, 4, 5, 6]))
            self.assertEqual(worker.box.raw_path.read_bytes(), stream)
            serial.write.assert_not_called()
            worker.stop()
            self.window.stop_source()

    def test_gc_keeps_pose_and_distinct_source_time(self):
        packets = Decoder().feed(pose() + gc())
        self.window.accept(packets[0])
        q = self.arm.data.qpos.copy()
        self.window.accept(packets[1])
        np.testing.assert_array_equal(self.arm.data.qpos, q)
        self.assertEqual(self.window.pose.ms, 100)
        self.assertEqual(self.window.gc.ms, 220)
        self.assertIn("0.196", self.window.sample_label.text())

    def test_invalid_feedback_preserves_last_pose(self):
        good = Decoder().feed(pose())[0]
        self.window.accept(good)
        q = self.arm.data.qpos.copy()
        bad = Decoder().feed(pose(220, invalid=("valid=3F", "valid=3E")))[0]
        self.window.accept(bad)
        np.testing.assert_array_equal(self.arm.data.qpos, q)
        self.assertEqual(self.window.pose.ms, 100)
        self.assertIsNone(self.window.received_at)

    def test_expired_stream_freezes_and_reports(self):
        self.window.preview_label = None
        self.window.serial.box.state = "recording"
        self.window.serial.box.publish(Decoder().feed(pose()), len(pose()), 0)
        self.window.consume_serial()
        self.window.serial.box.pose_at = time.monotonic() - 2
        q = self.arm.data.qpos.copy()
        self.window.tick()
        self.assertIn("过期", self.window.status.text())
        np.testing.assert_array_equal(self.arm.data.qpos, q)

    def test_replay_seek_back_and_preview_detaches_replay(self):
        self.window.load_replay(ROOT / "Docs/DR/Calibration/gravity1_trial_2026-11-16.log")
        self.window.seek(12000)
        self.window.seek(1200)
        self.assertEqual(self.window.previous.ms, 30851)
        self.window.preview("reference")
        self.assertIsNone(self.window.replay)
        self.assertIsNone(self.window.pose)
        np.testing.assert_allclose(self.arm.data.qpos[self.arm.qadr], 0, atol=1e-12)

    def test_old_shared_log_is_not_shown_as_live(self):
        import os
        from telemetry import LogTail
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "old.log"
            path.write_bytes(pose())
            old = time.time() - 10
            os.utime(path, (old, old))
            self.window.preview_label = None
            self.window.tail = LogTail(path)
            self.window.tick()
            self.assertIsNotNone(self.window.pose)
            self.assertIn("过期", self.window.status.text())

    def camera_state(self):
        camera = self.window.view.camera
        return np.array([camera.azimuth, camera.elevation, camera.distance, *camera.lookat])

    def drag_camera(self, button, modifiers=C.Qt.NoModifier):
        view = self.window.view
        start, end = C.QPointF(100, 100), C.QPointF(165, 142)
        for kind, position, changed, held in (
                (C.QEvent.MouseButtonPress, start, button, button),
                (C.QEvent.MouseMove, end, C.Qt.NoButton, button),
                (C.QEvent.MouseButtonRelease, end, button, C.Qt.NoButton)):
            event = G.QMouseEvent(kind, position, position, changed, held, modifiers)
            self.application.sendEvent(view, event)

    def test_left_drag_rotates_camera_without_moving_arm(self):
        before, pose_before = self.camera_state(), self.arm.data.qpos.copy()
        self.drag_camera(C.Qt.LeftButton)
        after = self.camera_state()
        self.assertFalse(np.allclose(before[:2], after[:2]))
        np.testing.assert_array_equal(before[2:], after[2:])
        np.testing.assert_array_equal(pose_before, self.arm.data.qpos)
        self.assertIsNone(self.window.view.last_mouse)

    def test_right_drag_pans_camera(self):
        before = self.camera_state()
        self.drag_camera(C.Qt.RightButton)
        after = self.camera_state()
        self.assertFalse(np.allclose(before[3:], after[3:]))
        np.testing.assert_array_equal(before[:3], after[:3])

    def test_shift_changes_pan_plane_and_allows_rotation(self):
        self.window.view.home()
        self.drag_camera(C.Qt.RightButton)
        self.assertNotEqual(self.camera_state()[5], .08)
        self.window.view.home()
        self.drag_camera(C.Qt.RightButton, C.Qt.ShiftModifier)
        shifted = self.camera_state()
        self.assertEqual(shifted[5], .08)
        self.assertFalse(np.allclose(shifted[3:5], [-.045, 0]))
        self.window.view.home()
        before = self.camera_state()
        self.drag_camera(C.Qt.LeftButton, C.Qt.ShiftModifier)
        self.assertFalse(np.allclose(before[:2], self.camera_state()[:2]))

    def test_middle_drag_zooms_camera(self):
        before = self.camera_state()
        self.drag_camera(C.Qt.MiddleButton)
        after = self.camera_state()
        self.assertNotEqual(before[2], after[2])
        np.testing.assert_array_equal(before[[0, 1, 3, 4, 5]], after[[0, 1, 3, 4, 5]])

    def wheel_camera(self, angle_y=0, pixel_y=0):
        event = G.QWheelEvent(C.QPointF(100, 100), C.QPointF(100, 100),
                              C.QPoint(0, pixel_y), C.QPoint(0, angle_y),
                              C.Qt.NoButton, C.Qt.NoModifier, C.Qt.NoScrollPhase, False)
        self.application.sendEvent(self.window.view, event)

    def test_wheel_and_touchpad_zoom_without_render_scene(self):
        self.assertIsNone(self.window.view.scene)
        before = self.window.view.camera.distance
        self.wheel_camera(angle_y=120)
        zoomed = self.window.view.camera.distance
        self.assertLess(zoomed, before)
        self.wheel_camera(angle_y=-120)
        self.assertGreater(self.window.view.camera.distance, zoomed)
        before = self.window.view.camera.distance
        self.wheel_camera(pixel_y=40)
        self.assertLess(self.window.view.camera.distance, before)

    def test_mouse_movement_after_release_does_not_rotate(self):
        self.drag_camera(C.Qt.LeftButton)
        before = self.camera_state()
        event = G.QMouseEvent(C.QEvent.MouseMove, C.QPointF(300, 300), C.QPointF(300, 300),
                              C.Qt.NoButton, C.Qt.NoButton, C.Qt.NoModifier)
        self.application.sendEvent(self.window.view, event)
        np.testing.assert_array_equal(before, self.camera_state())


if __name__ == "__main__":
    unittest.main(verbosity=2)
