from pathlib import Path
import ctypes
import json
import sys
import tempfile
import unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'Tools/Mujoco'))
from teach import Recorder,Trajectory,Sender,frame
from telemetry import Decoder


class TeachTests(unittest.TestCase):
    def drive_lossy(self,t,drop=None,corrupt_index=None,gate_delay=0):
        dll=ctypes.CDLL(str(ROOT/'build/_agent_artifacts/mujoco_viewer/teach_reference.dll'));dll.TR_Reset()
        dll.TR_Status.argtypes=[ctypes.POINTER(ctypes.c_uint)]
        dll.TR_Step.argtypes=[ctypes.c_uint,ctypes.c_uint,ctypes.POINTER(ctypes.c_float)]
        clock=[0.];dropped=[];corrupted=[];sent=[]
        def write(data):
            op,index=data[2],int.from_bytes(data[6:8],'little');sent.append((op,index))
            if drop and (op,index)==drop and not dropped:dropped.append((op,index));return
            if op==2 and index==corrupt_index and not corrupted:
                b=bytearray(data);b[20]^=1;data=bytes(b);corrupted.append(index)
            for byte in data:dll.TR_Byte(byte)
        sender=Sender(t,1,write,clock=lambda:clock[0]);q=(ctypes.c_float*6)();current=tuple(t.q[-1]);gate_start=None
        outputs=[];waits=[];first=None
        for now in range(2,50000,2):
            clock[0]=now/1000
            if dll.TR_Step(now,1,q):
                current=tuple(q);outputs.append(current)
                if first is None:first=current
            if now%40==0:
                raw=(ctypes.c_uint*6)();dll.TR_Status(raw)
                sender.status(dict(zip(('sid','state','ack','free','ms','err'),raw)),current)
                if raw[1]==6:
                    if gate_start is None:gate_start=now
                    waits.append(raw[4]);self.assertEqual(raw[4],sender.lead_ms)
                    if now-gate_start>=gate_delay:dll.TR_Release(now)
            sender.tick()
            if sender.done:break
        self.assertTrue(sender.done,sender.phase)
        np.testing.assert_allclose(first,t.q[-1],atol=.0011)
        np.testing.assert_allclose(outputs[-1],t.q[-1],atol=.0011)
        self.assertTrue(waits)
        return sender,sent,waits

    def test_missing_begin_first_point_middle_point_and_start_retry(self):
        for lost in [(1,0),(2,0),(2,17),(3,0)]:
            with self.subTest(lost=lost),tempfile.TemporaryDirectory() as directory:
                t=self.create(directory,(0,2,4,8,12),[100,200,300,400,500])
                sender,sent,_=self.drive_lossy(t,drop=lost)
                self.assertGreaterEqual(sent.count(lost),2)

    def test_crc_recovery_and_gate_does_not_advance_without_arrival(self):
        with tempfile.TemporaryDirectory() as directory:
            t=self.create(directory,(0,4,8,12,16))
            sender,sent,waits=self.drive_lossy(t,corrupt_index=17,gate_delay=800)
            self.assertGreaterEqual(sent.count((2,17)),2)
            self.assertGreaterEqual(len(waits),20)

    def test_old_session_reports_are_not_misreported_as_whole_serial_loss(self):
        with tempfile.TemporaryDirectory() as directory:
            t=self.create(directory);clock=[0.];sent=[]
            sender=Sender(t,1,sent.append,clock=lambda:clock[0])
            for i in range(1,20):
                clock[0]=i*.25
                sender.status({'sid':0,'state':0,'ack':65535,'free':12,'ms':0,'err':0},(0,)*6)
                sender.tick()
            self.assertGreater(len(sent),2)
            clock[0]=5.1
            with self.assertRaisesRegex(ValueError,'新回放会话未获确认'):sender.tick()
    def create(self,directory,values=(0,1,2,1,0),times=None):
        path=Path(directory)/'轨迹.jsonl';r=Recorder(path,{'zero':[0]*6})
        times=times or [100+100*i for i in range(len(values))]
        for i,(v,t) in enumerate(zip(values,times)):
            packet=(f'P3 seq={i} ms={t} mode=GC_ACTIVE on=3F valid=3F set=3F age=2 '
                    f'mdeg={",".join([str(v*1000)]*6)}\n').encode()
            r.feed(Decoder().feed(packet))
        r.close();return Trajectory(path)

    def test_interpolation_has_no_overshoot_and_preserves_knots(self):
        with tempfile.TemporaryDirectory() as directory:
            t=self.create(directory)
            for ms,q in zip(t.t,t.q):np.testing.assert_allclose(t.at(ms),q)
            for i in range(len(t.t)-1):
                for ms in np.linspace(t.t[i],t.t[i+1],25):
                    self.assertTrue(np.all(t.at(ms)>=min(t.q[i,0],t.q[i+1,0])-1e-9))
                    self.assertTrue(np.all(t.at(ms)<=max(t.q[i,0],t.q[i+1,0])+1e-9))
            for ms in t.t[1:-1]:
                left=(t.at(ms)-t.at(ms-.001))/.001
                right=(t.at(ms+.001)-t.at(ms))/.001
                np.testing.assert_allclose(left,right,atol=1e-6)

    def test_raw_recording_all_samples_and_gap_or_incomplete_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            trajectory=self.create(directory,tuple(range(1000)),[100+20*i for i in range(1000)])
            self.assertEqual(len(trajectory.t),1000)
            raw=trajectory.path.read_text();trajectory.path.write_text(raw.rsplit('\n',2)[0]+'\n')
            with self.assertRaises(ValueError):Trajectory(trajectory.path)
        with tempfile.TemporaryDirectory() as directory:
            t=self.create(directory,(0,1,2),[100,120,1000])
            with self.assertRaises(ValueError):list(t.points())

    def test_quintic_approach_and_20ms_speed_scaling(self):
        with tempfile.TemporaryDirectory() as directory:
            t=self.create(directory)
            points=list(t.points(.5,[60]*6))
            self.assertEqual(points[0][1],(60.,)*6)
            self.assertEqual(points[-1][1],(0.,)*6)
            self.assertTrue(points[-1][2]);self.assertEqual(len({p[0] for p in points}),len(points))
            lead=[p for p in points if p[0]<points[-1][0]-800]
            self.assertLessEqual(max(abs(a[1][0]-b[1][0])/.02 for a,b in zip(lead,lead[1:])),25.01)
            self.assertTrue(all(b[0]-a[0]==20 for a,b in zip(points,points[1:])))

    def test_python_sender_streams_through_production_c_parser_and_scheduler(self):
        dll=ctypes.CDLL(str(ROOT/'build/_agent_artifacts/mujoco_viewer/teach_reference.dll'))
        dll.TR_Reset();dll.TR_Status.argtypes=[ctypes.POINTER(ctypes.c_uint)]
        dll.TR_Step.argtypes=[ctypes.c_uint,ctypes.c_uint,ctypes.POINTER(ctypes.c_float)]
        def write(data):
            self.assertEqual(len(data),38)
            for byte in data:dll.TR_Byte(byte)
        with tempfile.TemporaryDirectory() as directory:
            t=self.create(directory,tuple(range(20)),[100+20*i for i in range(20)])
            sender=Sender(t,1,write);q=(ctypes.c_float*6)();current=(0,)*6;executed=[]
            for now in range(2,10000,2):
                if dll.TR_Step(now,1,q):current=tuple(q);executed.append(current)
                if now%20==0:
                    raw=(ctypes.c_uint*6)();dll.TR_Status(raw)
                    sender.status(dict(zip(('sid','state','ack','free','ms','err'),raw)),current)
                    if raw[1]==6:dll.TR_Release(now)
                if sender.done:break
            self.assertTrue(sender.done,sender.phase)
            np.testing.assert_allclose(executed[-1],(19,)*6,atol=1e-4)
            self.assertGreater(len(executed),50)
            for a,b in zip(executed,executed[1:]):self.assertLess(max(abs(x-y) for x,y in zip(a,b)),2)

    def test_bad_crc_and_old_session_cannot_move_c_engine(self):
        dll=ctypes.CDLL(str(ROOT/'build/_agent_artifacts/mujoco_viewer/teach_reference.dll'));dll.TR_Reset()
        data=bytearray(frame(1,21));data[20]^=1
        self.assertEqual(sum(dll.TR_Byte(x) for x in data),0)
        for x in frame(1,21):dll.TR_Byte(x)
        for x in frame(4,22):self.assertEqual(dll.TR_Byte(x),0)
        raw=(ctypes.c_uint*6)();dll.TR_Status(raw);self.assertEqual(raw[1],1)


if __name__=='__main__':unittest.main()
