from pathlib import Path
import sys
import tempfile
import threading
import time
import unittest
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'Tools/Mujoco'))
from PySide6 import QtCore as C, QtWidgets as W
from PySide6.QtSerialPort import QSerialPort
from receiver import Mailbox, Worker
from telemetry import Decoder
from test_viewer import pose, gc


def fast(ms=100, seq=50):
    return (f'P3 seq={seq} ms={ms} mode=GC_ACTIVE on=3F valid=3F set=3F age=2 '
            'mdeg=1000,2000,3000,4000,5000,6000\r\n').encode()


class ReceiveTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = W.QApplication.instance() or W.QApplication([])

    def test_goal_and_fast_stream_compatibility(self):
        stream = pose().replace(b'age=1\n', b'age=1 goal=12345\n') + fast(120, 60)
        decoder = Decoder();output = []
        for byte in stream:
            output.extend(decoder.feed(bytes([byte])))
        self.assertEqual(len(output), 2)
        self.assertTrue(all(p.usable for p in output))
        self.assertEqual(output[-1].kind, 'fast')
        self.assertEqual(output[-1].values('angle_deg'), (1, 2, 3, 4, 5, 6))
        self.assertEqual(output[-1].joints, {})  # no invented velocity/torque

    def test_corrupt_header_cannot_mix_pose_times(self):
        stream = pose().split(b'J4')[0] + b'SC2 gravity1 seq=20 ms=40 mode=GC_ACTIVE setSC2 broken\n' + pose(200)
        output = Decoder().feed(stream)
        self.assertEqual([p.ms for p in output], [200])

    def test_mailbox_keeps_latest_without_queue(self):
        box = Mailbox();decoder = Decoder()
        for i in range(1000):
            box.publish(decoder.feed(fast(100 + 20 * i, 50 + 10 * i)), 100, 0)
        snapshot = box.snapshot()
        self.assertEqual(snapshot['poses'], 1000)
        self.assertEqual(snapshot['pose'].ms, 20080)
        self.assertLessEqual(len(snapshot['arrivals']), 200)
        self.assertLessEqual(len(snapshot['gaps']), 200)
        self.assertEqual(set(snapshot['gaps']), {20})

    def test_reset_clears_old_full_pose_and_diagnostics(self):
        decoder=Decoder();box=Mailbox()
        box.publish(decoder.feed(pose(1000) + gc(1120)), 100, 0)
        box.publish(decoder.feed(fast(20, 10)), 100, 0)
        snapshot = box.snapshot()
        self.assertEqual(snapshot['epoch'], 1)
        self.assertIsNone(snapshot['full'])
        self.assertIsNone(snapshot['gc'])

    def test_fast_invalid_angles_rejected(self):
        for data in (fast().replace(b'1000,2000', b'nan,2000'),
                     fast().replace(b',6000', b''), fast().replace(b'age=2', b'age=99999999999')):
            self.assertEqual(Decoder().feed(data), [])

    def test_worker_receives_while_ui_thread_is_busy(self):
        ready = threading.Event();holder = {}
        class FakePort(C.QObject):
            readyRead = C.Signal()
            errorOccurred = C.Signal(QSerialPort.SerialPortError)
            def __init__(self):
                super().__init__();self.data=bytearray();self.lock=threading.Lock()
                holder['port']=self
            def setPortName(self, value): pass
            setBaudRate=setDataBits=setParity=setStopBits=setFlowControl=setDataTerminalReady=setRequestToSend=setPortName
            def open(self, mode):
                holder['mode']=mode;ready.set();return True
            def readAll(self):
                with self.lock:
                    value=bytes(self.data);self.data.clear();return value
            def close(self): pass
        box=Mailbox()
        with tempfile.TemporaryDirectory() as directory:
            thread=C.QThread();worker=Worker('TEST',directory,box,FakePort)
            worker.moveToThread(thread);thread.started.connect(worker.start)
            thread.finished.connect(worker.deleteLater);thread.start()
            try:
                self.assertTrue(ready.wait(2))
                def produce():
                    for i in range(20):
                        port=holder['port']
                        with port.lock: port.data.extend(fast(100+20*i,50+10*i))
                        port.readyRead.emit()
                        time.sleep(.005)
                producer=threading.Thread(target=produce);producer.start()
                # No GUI processEvents during this block, as with a long paint.
                time.sleep(.25);producer.join()
                self.assertEqual(box.snapshot()['poses'],20)
                self.assertEqual(holder['mode'],C.QIODevice.ReadOnly)
                self.assertEqual(box.snapshot()['pose'].ms,480)
            finally:
                C.QMetaObject.invokeMethod(worker,'stop',C.Qt.BlockingQueuedConnection)
                thread.quit();thread.wait()


if __name__=='__main__': unittest.main(verbosity=2)
