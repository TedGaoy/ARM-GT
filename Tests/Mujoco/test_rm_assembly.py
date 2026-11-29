"""Test the offline assembly math without requiring the external CAD exports."""

import math
from pathlib import Path
import sys
import unittest

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Tools/Mujoco"))
from rm_assembly import POSITION_STEP, ROTATION_STEP, Pose, interpolate
from rm_assembly_clearance import _inside_mesh, _transverse_intersection, _watertight
from rm_assembly_ik import ORIENTATION_TOLERANCE, POSITION_TOLERANCE, ArmIK


def rotation_distance(first, second):
    trace = np.trace(first.T @ second)
    return math.acos(float(np.clip((trace - 1) / 2, -1, 1)))


class ArmFitTests(unittest.TestCase):
    def setUp(self):
        origins = ("0 0 0", "0 0 .12", ".23 0 0", ".19 0 0", "0 0 0", "0 0 0")
        axes = ("0 0 1", "0 1 0", "0 1 0", "1 0 0", "0 1 0", "0 0 1")
        bodies = "".join(
            f'<body pos="{origin}"><joint name="j{i}" axis="{axis}"/>'
            '<geom size=".02" mass=".1"/>'
            for i, (origin, axis) in enumerate(zip(origins, axes))
        )
        xml = ("<mujoco><worldbody>" + bodies + '<site name="tool" pos=".07 0 0"/>'
               + "</body>" * len(origins) + "</worldbody></mujoco>")
        model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(model)
        self.arm = ArmIK(model, "tool", tuple(f"j{i}" for i in range(len(origins))))
        self.original = np.array((.3, -.4, .15, -.3, .2, -.1))
        self.goal = np.array((.8, -.63, 1.20, .4, .42, -.6))

    def target(self, q):
        self.arm.apply(self.data, q)
        site = self.data.site("tool")
        return site.xpos.copy(), site.xmat.reshape(3, 3).copy()

    def test_fit_full_pose_and_restore_input_state(self):
        point, desired = self.target(self.goal)
        initial_point, initial_rotation = self.target(self.original)
        result = self.arm.solve(self.data, point, rotation=desired)
        self.assertTrue(result.converged, result)
        np.testing.assert_array_equal(self.data.qpos, self.original)
        np.testing.assert_allclose(self.data.site("tool").xpos, initial_point, atol=1e-12)
        np.testing.assert_allclose(self.data.site("tool").xmat.reshape(3, 3),
                                   initial_rotation, atol=1e-12)
        actual_point, actual = self.target(result.q)
        self.assertLessEqual(np.linalg.norm(point - actual_point), POSITION_TOLERANCE)
        self.assertLessEqual(rotation_distance(actual, desired), ORIENTATION_TOLERANCE)

    def test_fit_axis_and_position(self):
        point, desired = self.target(self.goal)
        self.target(self.original)
        fits = self.arm.solutions(self.data, point, axis=desired[:, 2], seed_count=10)
        self.assertGreater(len(fits), 1)
        np.testing.assert_array_equal(self.data.qpos, self.original)
        for fit in fits:
            actual_point, actual = self.target(fit.q)
            self.assertLessEqual(np.linalg.norm(point - actual_point), POSITION_TOLERANCE)
            self.assertGreaterEqual(actual[:, 2] @ desired[:, 2], math.cos(ORIENTATION_TOLERANCE))

    def test_continuation_across_pi_preserves_nearby_joint_representative(self):
        previous = self.goal.copy()
        previous[0] = math.pi - .015
        goal = previous.copy()
        goal[0] += .04
        point, desired = self.target(goal)
        self.target(previous)
        result = self.arm.solve(self.data, point, rotation=desired, seed=previous)
        self.assertTrue(result.converged, result)
        self.assertGreater(result.q[0], math.pi)
        self.assertLess(np.max(np.abs(result.q - previous)), .08)


class PoseInterpolationTests(unittest.TestCase):
    def test_distance_and_short_rotation_increments_are_bounded(self):
        angle = math.radians(38)
        start = Pose(np.zeros(3), np.array((1., 0., 0., 0.)))
        # Negation represents the same endpoint rotation and exercises the shortest arc.
        end = Pose(np.array((.031, -.024, .016)),
                   -np.array((math.cos(angle / 2), 0., 0., math.sin(angle / 2))))
        sequence = [start, *interpolate(start, end)]
        expected_steps = math.ceil(max(np.linalg.norm(end.xyz - start.xyz) / POSITION_STEP,
                                       angle / ROTATION_STEP))
        self.assertEqual(len(sequence) - 1, expected_steps)
        self.assertIs(sequence[-1], end)
        swept_angle = 0.0
        for first, second in zip(sequence, sequence[1:]):
            self.assertLessEqual(np.linalg.norm(second.xyz - first.xyz), POSITION_STEP + 1e-12)
            self.assertAlmostEqual(np.linalg.norm(second.quat), 1.)
            cosine = min(1., abs(float(first.quat @ second.quat)))
            angular_change = 2 * math.acos(cosine)
            self.assertLessEqual(angular_change, ROTATION_STEP + 1e-12)
            swept_angle += angular_change
        self.assertAlmostEqual(swept_angle, angle)


class CavityMeshTests(unittest.TestCase):
    def test_transverse_crossing_and_tangent_contact(self):
        surface = np.array([[(0., 0., 0.), (1., 0., 0.), (0., 1., 0.)]])
        crossing = np.array([[(-.3, .3, -.3), (.7, .3, .3), (.7, .3, -.3)]])
        tangent = crossing + np.array((0., 0., .3))
        self.assertTrue(_transverse_intersection(surface, crossing))
        self.assertFalse(_transverse_intersection(surface, tangent))
        self.assertFalse(_transverse_intersection(surface, crossing + np.array((1., 0., 0.))))

    def test_containment_uses_closed_surface(self):
        vertices = np.array(((0., 0., 0.), (1., 0., 0.), (0., 1., 0.), (0., 0., 1.)))
        faces = np.array(((0, 1, 2), (0, 2, 3), (0, 3, 1), (1, 3, 2)))
        self.assertTrue(_watertight(faces))
        self.assertFalse(_watertight(faces[:-1]))
        self.assertTrue(_inside_mesh(np.array([[.1, .2, .3]]), vertices[faces]))
        self.assertFalse(_inside_mesh(np.array([[.7, .7, .7]]), vertices[faces]))


if __name__ == "__main__":
    unittest.main()
