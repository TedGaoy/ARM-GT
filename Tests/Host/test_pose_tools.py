import importlib.util
import math
from pathlib import Path
import sys
import unittest

TOOLS = Path(__file__).resolve().parents[2]/"Tools"
sys.path.insert(0, str(TOOLS))
import capture_arm_pose as capture
import import_urdf_gravity as model
from inspect_urdf_pose import inspect


def frame(seq=1, ms=100, profile="capture", age=2):
    text = f"SC2 {profile} seq={seq} ms={ms} mode=DISABLED on=3F valid=3F set=3F bad=00\n"
    for i in range(1, 7):
        text += f"J{i} id={i} on=1 v=1 mdeg={i*1000-110000} mrpm=0 mNm=12 age={age}\n"
    return text


class PoseToolsTest(unittest.TestCase):
    def test_capture_uses_unwrapped_angles(self):
        log = "".join(frame(i, i*100) for i in range(1, 6))
        result = capture.summarize(log, "reference")
        self.assertEqual(result["complete_samples"], 5)
        self.assertEqual(result["joints"][5]["native_angle_deg"], -104.0)
        self.assertFalse(result["approved_for_motion"])
        multi = log.replace("mdeg=-104000", "mdeg=1336000")
        self.assertEqual(capture.summarize(multi, "reference")["joints"][5]["native_angle_deg"], 1336.0)

    def test_reject_other_profile_bad_age_partial_duplicate(self):
        self.assertEqual(capture.parse_snapshots(frame(profile="standby")), [])
        self.assertEqual(capture.parse_snapshots(frame(age=61)), [])
        self.assertEqual(capture.parse_snapshots(frame().split("J6")[0]), [])
        self.assertEqual(capture.parse_snapshots(frame().replace("J6 id=6", "J6 id=5")), [])
        self.assertEqual(len(capture.parse_snapshots(frame(age=60))), 1)
        self.assertEqual(len(capture.parse_snapshots("partial\n"+frame())), 1)
        with self.assertRaises(ValueError):
            capture.summarize(frame()*5, "standby")
        with self.assertRaises(ValueError):
            capture.summarize(frame(), "reference")
        with self.assertRaises(ValueError):
            capture.summarize("".join(frame(i, i*100) for i in (1, 2, 3, 4, 0)), "reference")

    def test_arbitrary_axis_reference(self):
        axis = [1.0, 0.0, 0.0]
        chain = [([0, 0, 0], model.rpy([0, 0, 0]), axis, 1.0, [0, 1, 0])]
        for q in (0, 0.3, -1.7):
            h = 1e-5
            difference = (model.potential(chain, [q+h], [0, 0, -9.81]) -
                          model.potential(chain, [q-h], [0, 0, -9.81]))/(2*h)
            self.assertAlmostEqual(difference, 9.81*math.cos(q), places=7)
        rotation = model.axis_rotation([1/math.sqrt(3)]*3, 0.72)
        self.assertAlmostEqual(model.det(rotation), 1.0, places=12)

    def test_zero_pose_and_new_model(self):
        source = model.ROOT/"Docs/Models/zongzhuang_2.urdf"
        result = inspect(source, [0]*6)
        self.assertEqual(len(result["links"]), 7)
        self.assertAlmostEqual(result["joints"][2]["origin_m"][0], -0.1492)
        self.assertFalse(result["hardware_alignment_confirmed"])
        chain, _ = model.load(source)
        self.assertNotEqual(chain[0][2][0], 0.0)
        self.assertEqual(chain[5][2], [0.0, 0.0, 1.0])


if __name__ == "__main__":
    unittest.main()
