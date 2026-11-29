from pathlib import Path
import json
import sys
import tempfile
import time
import unittest
from unittest.mock import patch
from PySide6 import QtCore as C,QtWidgets as W
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'Tools/Mujoco'))
from receiver import Worker,Mailbox
from teach import Recorder,Trajectory
from telemetry import Decoder

def pose(ms=100):
    return (f'P3 seq={ms//2} ms={ms} mode=GC_ACTIVE on=3F valid=3F set=3F age=2 '
            'mdeg=1000,2000,3000,4000,5000,6000\n').encode()

class TeachWorkerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.app=W.QApplication.instance() or W.QApplication([])

    def test_recorder_keeps_every_pose_before_latest_only_mailbox(self):
        class Serial:
            def readAll(self):return b''.join(pose(100+i*20) for i in range(100))
        with tempfile.TemporaryDirectory() as directory:
            box=Mailbox();worker=Worker('FAKE',directory,box);worker.serial=Serial()
            worker.recorder=Recorder(Path(directory)/'record.jsonl',{})
            worker.receive();worker.recorder.close();worker.recorder=None
            t=Trajectory(Path(directory)/'record.jsonl')
            self.assertEqual(len(t.t),100);self.assertEqual(box.snapshot()['pose'].ms,2080)
            self.assertEqual(t.t[-1],1980)

    def test_real_play_is_rejected_before_bidirectional_firmware_response(self):
        box=Mailbox();worker=Worker('FAKE',ROOT,box,control=True)
        worker.command(json.dumps({'op':'play','path':'unused','mapping':{},'speed':1}))
        self.assertIsNone(worker.sender);self.assertIn('teach3',box.teach)

    def test_stop_and_drag_use_same_serial_worker_and_current_session(self):
        class Serial:
            def __init__(self):self.sent=[]
            def write(self,data):self.sent.append(data);return len(data)
        worker=Worker('FAKE',ROOT,Mailbox(),control=True);worker.serial=Serial()
        worker.tr_status={'sid':123};worker.tr_at=time.monotonic()
        worker.command(json.dumps({'op':'stop'}));worker.command(json.dumps({'op':'drag'}))
        self.assertEqual([b[2] for b in worker.serial.sent],[4,5])
        self.assertEqual([int.from_bytes(b[4:6],'little') for b in worker.serial.sent],[123,123])

    def test_ending_recording_leaves_gravity_mode_and_no_control_write(self):
        box=Mailbox();box.publish(Decoder().feed(pose()),100,0)
        worker=Worker('FAKE',ROOT,box)
        with tempfile.TemporaryDirectory() as directory:
            worker.command(json.dumps({'op':'record','path':str(Path(directory)/'r.jsonl'),'mapping':{}}))
            self.assertIsNotNone(worker.recorder)
            worker.recorder.feed(Decoder().feed(pose(120)+pose(140)))
            worker.command(json.dumps({'op':'end'}))
            self.assertIsNone(worker.recorder);self.assertEqual(Trajectory(box.trajectory_path).t[-1],20)
        self.assertEqual(box.snapshot()['pose'].mode,'GC_ACTIVE')

    def test_real_button_does_not_load_commanded_angles_into_display(self):
        sys.path.insert(0,str(ROOT/'Tests/Mujoco'))
        import app
        from model import ArmModel
        window=app.Window(ArmModel());window.timer.stop()
        try:
            before=window.arm.data.qpos.copy();window.teach_path='file.jsonl'
            with patch.object(window.serial,'command') as command:
                window.teach_action('play')
                self.assertEqual(command.call_args.args,('play',))
                self.assertIsNone(window.replay)
                self.assertTrue((before==window.arm.data.qpos).all())
        finally:window.close()

if __name__=='__main__':unittest.main()
