"""Regression tests for the independent inert-workcell sweep."""

from dataclasses import replace
import math
from pathlib import Path
import sys
import unittest

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools/Mujoco"))
from inert_carry import PATH_STEP, Workcell, carry_frames


class InertCarryTests(unittest.TestCase):
    def setUp(self):
        self.cell = Workcell()
        self.gap_mm = 280
        self.frames = list(carry_frames(self.gap_mm))
        self.cell.set_gap(self.gap_mm)

    def frame_at_end(self, stage):
        return next(frame for frame in reversed(self.frames) if frame.stage == stage)

    def geom_distance(self, first, second):
        model = self.cell.model
        return mujoco.mj_geomDistance(
            model, self.cell.data, model.geom(first).id, model.geom(second).id, 0.01, None
        )

    def test_sweep_pass_and_reach_failure(self):
        passed = self.cell.evaluate(self.gap_mm)
        self.assertTrue(passed.passed, passed.reason)
        self.assertEqual(passed.stage, "完成")
        self.assertGreater(passed.extension_mm, 0)

        boundary = self.cell.evaluate(318)
        self.assertTrue(boundary.passed, boundary.reason)
        self.assertLess(boundary.extension_mm, 1)

        failed = self.cell.evaluate(319)
        self.assertFalse(failed.passed)
        self.assertEqual(failed.stage, "双手对准")
        self.assertIn("腕点超出臂展", failed.reason)
        self.assertIsNone(failed.extension_mm)

    def test_pad_tips_face_block_from_its_sides(self):
        transfer = [frame for frame in self.frames if frame.stage == "搬向托架"]
        for frame in (self.frame_at_end("双手对准"), transfer[len(transfer) // 2],
                      self.frame_at_end("下降放置")):
            with self.subTest(stage=frame.stage):
                self.cell.pose(frame)
                block_position = self.cell.data.geom("block").xpos
                half_width = self.cell.model.geom("block").size[1]
                np.testing.assert_allclose(block_position, frame.center, atol=1e-9, rtol=0)
                for name, side in (("left", 1), ("right", -1)):
                    tip = self.cell.data.site(f"{name}_tip")
                    np.testing.assert_allclose(
                        tip.xpos - block_position, (0, side * half_width, 0), atol=1e-9, rtol=0
                    )
                    rotation = tip.xmat.reshape(3, 3)
                    np.testing.assert_allclose(rotation[:, 0], (0, -side, 0), atol=1e-9, rtol=0)
                    np.testing.assert_allclose(rotation[:, 2], (0, 0, 1), atol=1e-9, rtol=0)
                    self.assertAlmostEqual(self.geom_distance(f"{name}_pad", "block"), 0)

    def test_path_samples_cover_motion_and_hand_spread(self):
        stages = list(dict.fromkeys(frame.stage for frame in self.frames))
        self.assertEqual(stages, ["预接近", "双手对准", "抬离桌面", "搬向托架", "下降放置", "松手撤离"])
        for previous, current in zip(self.frames, self.frames[1:]):
            self.assertLessEqual(math.dist(previous.center, current.center), PATH_STEP + 1e-12)
            self.assertLessEqual(abs(previous.spread - current.spread), PATH_STEP + 1e-12)
        self.assertGreater(self.frames[0].spread, 0)
        self.assertGreater(self.frames[-1].spread, 0)

    def test_geometry_rejects_penetration_and_accepts_surface_touch(self):
        failed = self.cell.evaluate(240)
        self.assertFalse(failed.passed)
        self.assertEqual(failed.stage, "工位布置")
        self.assertIn("table / stand", failed.reason)

        self.cell.set_gap(self.gap_mm)
        for stage, support in (("双手对准", "table"), ("下降放置", "stand")):
            with self.subTest(support=support):
                frame = self.frame_at_end(stage)
                self.cell.pose(frame)
                self.assertAlmostEqual(self.geom_distance("block", support), 0)
                self.assertEqual(self.cell.collision(self.cell.pairs), "")

                x, y, z = frame.center
                self.cell.pose(replace(frame, center=(x, y, z - 0.005)))
                self.assertLess(self.geom_distance("block", support), 0)
                self.assertIn(f"block / {support}", self.cell.collision(self.cell.pairs))


if __name__ == "__main__":
    unittest.main()
