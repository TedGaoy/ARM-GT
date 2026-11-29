"""PC integration tests, including production C vs independent MuJoCo gravity."""
from pathlib import Path
import ctypes
import hashlib
import json
import math
import re
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools/Mujoco"))
import numpy as np
import mujoco
from model import Alignment, ArmModel, REFERENCE, URDF, ASSETS, load_model
from telemetry import Decoder, LogTail, Replay, device_restarted, read_packets


def pose(ms=100, seq=50, invalid=None):
    text = f"SC2 gravity1 seq={seq} ms={ms} mode=GC_ACTIVE on=3F valid=3F set=3F bad=00\n"
    text += "CAN req=6 q=6 ok=6 fail=0\n"
    for i in range(1, 7):
        text += f"J{i} id={i} on=1 v=1 mdeg={i * 1000} mrpm=-100 mNm=50 age=1\n"
    if invalid:
        text = text.replace(*invalid)
    return text.encode()


def gc(ms=220):
    return (f"SC2 gravity1 seq=100 ms={ms} mode=GC_ACTIVE on=3F valid=3F set=3F\n"
            "GC state=3 req=1 can_torque=3F\n"
            "GC native_mNm=1,2,3,4,5,6\n"
            "GC model_mNm=-1,-2,-3,-4,-5,-6\n"
            "GC model_result=1 age_ms=24 timing=1 us=3900 max_us=4200 stack_B=564/688\n").encode()


def limits(ms=440):
    return (f"SC2 gravity1 seq=200 ms={ms} mode=GC_ACTIVE on=3F valid=3F set=3F\n"
            "CAN req=20 q=20 ok=20 fail=0\n"
            "LIMITS j1=1/6/0/1/0/54/-12347/347653 j2=1/6/0/1/0/54/-17000/343000\n").encode()


def calibration(ms=8400):
    rows=pose(ms).replace(b'SC2 gravity1',b'SC2 static1').replace(b'mode=GC_ACTIVE',b'mode=STBY_HOLD')
    header,rest=rows.split(b'\n',1)
    return header+b'\nCAL p=2 d=-1 s=4 w=3 done=2 n=2 target=173000,104799,67050 model=1 sign=3F g=0,100,-500,6,92,0 us=4000 stack=500/900 fail=0\n'+rest


class StreamTests(unittest.TestCase):
    def test_gravity_gain_metadata_and_legacy_compatibility(self):
        modern=gc().replace(b'GC model_mNm=-1,-2,-3,-4,-5,-6',
            b'GC model_mNm=-1,-2,-3,-4,-5,-6 gain=1000,530,720,1000,3400,1000')
        p=Decoder().feed(modern)[0]
        self.assertEqual(p.vector('gain'),(1,.53,.72,1,3.4,1))
        self.assertIsNone(Decoder().feed(gc())[0].vector('gain'))
        self.assertEqual(Decoder().feed(modern.replace(b'gain=1000',b'gain=nan')),[])
    def test_calibration_metadata_stays_with_its_six_axis_snapshot(self):
        decoder=Decoder();packets=[]
        for byte in calibration():packets.extend(decoder.feed(bytes([byte])))
        self.assertEqual(len(packets),1)
        self.assertTrue(packets[0].usable)
        self.assertEqual(packets[0].cal['s'],'4')
        self.assertEqual(packets[0].cal_model_native(),(0,.1,-.5,.006,.092,0))
        invalid=calibration().replace(b'sign=3F',b'sign=37')
        self.assertEqual(Decoder().feed(invalid)[0].cal_model_native()[3],-.006)

    def test_bad_calibration_metadata_does_not_produce_usable_sample(self):
        for a,b in ((b'p=2',b'p=7'),(b'd=-1',b'd=0'),(b'w=3',b'w=1'),
                    (b'g=0,100',b'g=nan,100'),(b'sign=3F',b'sign=FF')):
            self.assertFalse(any(p.usable for p in Decoder().feed(calibration().replace(a,b))))
    def test_limits_are_a_distinct_complete_packet_with_no_pose(self):
        decoder = Decoder()
        packets = []
        for byte in pose() + limits() + pose(660):
            packets.extend(decoder.feed(bytes([byte])))
        self.assertEqual([p.kind for p in packets], ["pose", "limits", "pose"])
        self.assertFalse(packets[1].usable)
        self.assertEqual(packets[1].limits[0], (1, 6, 0, 1, 0, 54, -12347, 347653))
        self.assertEqual(decoder.rejected, 0)

    def test_limits_malformed_or_falsely_successful_rejected(self):
        for old, new in ((b"1/6/0/1/0/54", b"1/6/7/1/0/54"),
                         (b"1/6/0/1/0/54", b"1/6/0/0/0/54"),
                         (b"1/6/0/1/0/54", b"1/2/0/1/0/54"),
                         (b"-12347/347653", b"400000/347653"),
                         (b"-12347", b"nan"), (b"-12347", b"9999999999")):
            decoder = Decoder()
            self.assertEqual(decoder.feed(limits().replace(old, new)), [])
            self.assertEqual(decoder.rejected, 1)
    def test_every_byte_fragment(self):
        stream = b"truncated prefix\r\n" + pose() + gc() + pose(340, 170)
        for chunk in (1, 2, 7, 13, 29, 4096):
            decoder = Decoder()
            packets = []
            for i in range(0, len(stream), chunk):
                packets.extend(decoder.feed(stream[i:i + chunk]))
            self.assertEqual([p.kind for p in packets], ["pose", "gc", "pose"])
            self.assertTrue(packets[0].usable)
            self.assertEqual(packets[0].values("angle_deg"), (1, 2, 3, 4, 5, 6))
            self.assertFalse(packets[1].usable)
            self.assertEqual(packets[1].vector("native_mNm"), (.001, .002, .003, .004, .005, .006))

    def test_partial_does_not_merge_across_headers(self):
        decoder = Decoder()
        partial = pose().split(b"J5")[0]
        output = decoder.feed(partial + pose(200))
        self.assertEqual(len(output), 1)
        self.assertEqual(output[0].ms, 200)
        self.assertEqual(decoder.rejected, 1)

    def test_invalid_id_and_duplicate_not_usable(self):
        for replacement in (("J4 id=4", "J4 id=5"), ("J4 id=4", "J3 id=3")):
            result = Decoder().feed(pose(invalid=replacement))
            self.assertFalse(any(p.usable for p in result))

    def test_invalid_online_freshness_nan(self):
        for replacement in (("J4 id=4 on=1", "J4 id=4 on=0"),
                            ("age=1", "age=61"), ("mdeg=4000", "mdeg=nan"),
                            ("valid=3F", "valid=3E")):
            self.assertFalse(any(p.usable for p in Decoder().feed(pose(invalid=replacement))))

    def test_gc_nonfinite_and_invalid_age_rejected(self):
        for data in (gc().replace(b"=1,2,3", b"=nan,2,3"),
                     gc().replace(b"age_ms=24", b"age_ms=nan")):
            decoder = Decoder()
            self.assertEqual(decoder.feed(data), [])
            self.assertEqual(decoder.rejected, 1)

    def test_no_newline_no_fabricated_sample(self):
        decoder = Decoder()
        self.assertEqual(decoder.feed(pose()[:-1]), [])
        self.assertEqual(len(decoder.feed(b"\n")), 1)

    def test_bounded_partial_line(self):
        decoder = Decoder()
        decoder.feed(b"x" * 9000)
        self.assertEqual(decoder.buffer, b"")
        self.assertEqual(len(decoder.feed(pose())), 1)

    def test_oversized_and_out_of_encoding_range(self):
        for value in ("9" * 5000, "9999999999"):
            data = pose(invalid=("mdeg=4000", "mdeg=" + value))
            decoder = Decoder()
            self.assertFalse(any(p.usable for p in decoder.feed(data)))
            self.assertTrue(decoder.feed(pose(220))[0].usable)

    def test_wrap_and_device_restart(self):
        packets = Decoder().feed(pose(0xFFFFFFF0) + pose(20) + pose(5))
        self.assertFalse(device_restarted(packets[1], packets[0]))
        self.assertTrue(device_restarted(packets[2], packets[1]))
        self.assertEqual(Replay(packets).times, [0, 36, 156])

    def test_tail_chunks_rotation_and_truncation(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            log, index = base / "one.log", base / "latest.json"
            log.write_bytes(pose()[:-4])
            index.write_text(json.dumps({"raw_log": str(log)}))
            tail = LogTail(index)
            self.assertEqual(tail.poll(), [])
            with log.open("ab") as output:
                output.write(pose()[-4:])
            self.assertEqual(len(tail.poll()), 1)
            other = base / "two.log"
            other.write_bytes(pose(220))
            index.write_text(json.dumps({"raw_log": str(other)}))
            self.assertEqual(tail.poll()[0].ms, 220)
            other.write_bytes(b"prefix\n")
            self.assertEqual(tail.poll(), [])
            with other.open("ab") as output:
                output.write(pose(340))
            self.assertEqual(tail.poll()[0].ms, 340)


class ModelTests(unittest.TestCase):
    def test_unicode_and_space_mesh_directory_uses_memory_assets(self):
        directory = ROOT / 'build/_agent_artifacts/mujoco_viewer'
        directory.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix='中文 空格-', dir=directory) as temp:
            meshes = Path(temp)
            for source in ASSETS.glob('*.STL'):
                shutil.copyfile(source, meshes / source.name)
            loaded = load_model(URDF, meshes)
            self.assertEqual(loaded.nq, 6)
            self.assertEqual(loaded.nmesh, self.arm.model.nmesh)
            np.testing.assert_array_equal(loaded.body_mass, self.arm.model.body_mass)

    @classmethod
    def setUpClass(cls):
        cls.arm = ArmModel()
        dll = ROOT / "build/_agent_artifacts/mujoco_viewer/gravity_reference.dll"
        cls.bridge = ctypes.CDLL(str(dll))
        cls.arr6 = ctypes.c_float * 6
        cls.arr3 = ctypes.c_float * 3
        cls.bridge.SC_Gravity.argtypes = [ctypes.POINTER(ctypes.c_float)] * 3
        cls.bridge.SC_Gravity.restype = ctypes.c_int
        cls.bridge.SC_Map.argtypes = [ctypes.POINTER(ctypes.c_float)] * 3
        cls.bridge.SC_Map.restype = ctypes.c_int

    def test_joint_names_masses_and_com_preserved(self):
        import xml.etree.ElementTree as ET
        robot = ET.parse(URDF).getroot()
        self.assertEqual(self.arm.model.nq, 6)
        self.assertEqual(self.arm.model.nu, 0)
        for link in robot.findall("link"):
            body = self.arm.model.body(link.get("name"))
            self.assertAlmostEqual(body.mass[0], float(link.find("inertial/mass").get("value")))
            expected = list(map(float, link.find("inertial/origin").get("xyz").split()))
            np.testing.assert_allclose(body.ipos, expected, atol=1e-12)

    def test_production_mapping_matches_pc(self):
        random = np.random.default_rng(163)
        for native in [self.arm.alignment.zero, *random.uniform(-360, 360, (50, 6))]:
            q, signs = self.arr6(), self.arr6()
            self.assertEqual(self.bridge.SC_Map(self.arr6(*native), q, signs), 0)
            np.testing.assert_allclose(q, self.arm.alignment.to_model(native), atol=2e-6, rtol=1e-6)
            np.testing.assert_array_equal(signs, self.arm.alignment.direction)

    def test_97_production_gravity_cases_against_mujoco(self):
        cases = (ROOT / "Tests/Host/dr_urdf_gravity_cases.inc").read_text()
        maximum = 0.
        count = 0
        original_g = self.arm.model.opt.gravity.copy()
        try:
            for line in cases.splitlines():
                if not line.strip().startswith("{{"):
                    continue
                values = [float(x) for x in re.findall(r"([-+\d.eE]+)f", line)]
                q, g, expected = values[:6], values[6:9], values[9:]
                self.arm.model.opt.gravity[:] = g
                result = self.arr6()
                self.assertEqual(self.bridge.SC_Gravity(self.arr6(*q), self.arr3(*g), result), 0)
                independent = self.arm.gravity(q)
                maximum = max(maximum, float(np.max(np.abs(independent - result))))
                np.testing.assert_allclose(independent, result, atol=2e-5, rtol=0)
                np.testing.assert_allclose(independent, expected, atol=2e-5, rtol=0)
                count += 1
        finally:
            self.arm.model.opt.gravity[:] = original_g
        self.assertEqual(count, 97)
        print(f"\nMuJoCo vs production C: {count} poses, max {maximum:.9g} Nm")

    def test_current_reference_and_nonfinite(self):
        np.testing.assert_array_equal(self.arm.alignment.to_model(self.arm.alignment.zero), np.zeros(6))
        for value in ([1, 2], [math.nan] * 6, [math.inf] * 6):
            with self.assertRaises(ValueError):
                self.arm.show_native(value)

    def test_live_observed_j4_j6_direction_and_conjugate_torque(self):
        alignment = self.arm.alignment
        native = alignment.zero.copy()
        native[[3, 5]] += 10.0
        q, signs = self.arr6(), self.arr6()
        self.assertEqual(self.bridge.SC_Map(self.arr6(*native), q, signs), 0)
        expected = np.zeros(6)
        expected[[3, 5]] = np.deg2rad(10.0)
        np.testing.assert_allclose(q, expected, atol=2e-6, rtol=0)
        np.testing.assert_allclose(alignment.to_model(native), expected, atol=1e-12, rtol=0)
        # The shared transform must preserve virtual work for every axis.
        dq_native = np.array([.1, -.2, .3, -.4, .5, -.6])
        tau_model = np.array([.7, -.8, .9, -1., 1.1, -1.2])
        self.assertAlmostEqual(float(alignment.to_native(tau_model) @ dq_native),
                               float(tau_model @ (np.asarray(signs) * dq_native)), places=6)

    def test_production_fast_pose_roundtrip_even_in_fault(self):
        self.bridge.SC_Pose.argtypes=[ctypes.POINTER(ctypes.c_float),ctypes.c_char_p,ctypes.c_size_t]
        self.bridge.SC_Pose.restype=ctypes.c_size_t
        native=[167.653,163,104.799,76.384,67.05,-108]
        output=ctypes.create_string_buffer(256)
        length=self.bridge.SC_Pose(self.arr6(*native),output,len(output))
        self.assertGreater(length,0)
        self.assertLess(length,200)
        packet=Decoder().feed(output.raw[:length])[0]
        self.assertTrue(packet.usable)
        self.assertEqual(packet.mode,'GC_FAULT')
        np.testing.assert_allclose(packet.values('angle_deg'),native,atol=.00051,rtol=0)

    def test_production_limit_status_roundtrip(self):
        arr2 = ctypes.c_float * 2
        self.bridge.SC_Limits.argtypes=[ctypes.POINTER(ctypes.c_float),ctypes.POINTER(ctypes.c_float),ctypes.c_char_p,ctypes.c_size_t]
        self.bridge.SC_Limits.restype=ctypes.c_size_t
        output=ctypes.create_string_buffer(768)
        lo, hi=arr2(-12.347,-17), arr2(347.653,343)
        length=self.bridge.SC_Limits(lo,hi,output,len(output))
        self.assertGreater(length,0)
        decoder=Decoder();packets=decoder.feed(output.raw[:length])
        self.assertEqual(decoder.rejected,0)
        self.assertEqual(packets[0].kind,'limits')
        self.assertEqual(packets[0].limits[0][-2:],(-12347,347653))
        self.assertEqual(self.bridge.SC_Limits(arr2(math.nan,-17),hi,output,len(output)),0)
        self.assertEqual(self.bridge.SC_Limits(lo,hi,output,40),0)

    def test_production_static_frame_and_readonly_info(self):
        dll=ctypes.CDLL(str(ROOT/'build/_agent_artifacts/mujoco_viewer/static_reference.dll'))
        dll.SC_Static.argtypes=[ctypes.c_char_p,ctypes.c_size_t,ctypes.c_uint32]
        dll.SC_Static.restype=ctypes.c_size_t
        buffer=ctypes.create_string_buffer(768)
        n=dll.SC_Static(buffer,len(buffer),0)
        self.assertGreater(n,0);self.assertLess(n,768)
        packet=Decoder().feed(buffer.raw[:n])[0]
        self.assertEqual(packet.firmware,'static1');self.assertTrue(packet.usable)
        self.assertEqual(packet.cal['p'],'2')
        np.testing.assert_allclose(packet.cal_model_native(),(0,.1,-.5,.006,.092,0),atol=1e-12)
        n=dll.SC_Static(buffer,len(buffer),1)
        packet=Decoder().feed(buffer.raw[:n])[0]
        self.assertEqual(packet.kind,'info');self.assertEqual(set(packet.info),{2,3,5})
        self.assertTrue(math.isinf(packet.info[2]['values'][3]))
        self.assertFalse(packet.usable)

    def test_hash_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            record = json.loads(REFERENCE.read_text())
            record["urdf_sha256"] = "0" * 64
            path = Path(directory) / "bad.json"
            path.write_text(json.dumps(record))
            with self.assertRaises(ValueError):
                Alignment(path)

    def test_mesh_manifest(self):
        manifest = json.loads((ROOT / "Tools/Mujoco/assets/source.json").read_text())
        self.assertEqual(len(manifest["meshes"]), 7)
        self.assertEqual(manifest["urdf_sha256"], hashlib.sha256(URDF.read_bytes()).hexdigest())
        for name, record in manifest["meshes"].items():
            data = (ROOT / "Tools/Mujoco/assets/meshes" / name).read_bytes()
            self.assertEqual(hashlib.sha256(data).hexdigest(), record["sha256"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
