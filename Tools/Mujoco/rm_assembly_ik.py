"""Kinematic tool-frame fitting for the offline RoboMaster assembly viewer."""

from dataclasses import dataclass, replace
import math

import mujoco
import numpy as np


POSITION_TOLERANCE = 0.0005  # m
ORIENTATION_TOLERANCE = math.radians(0.4)
ORIENTATION_WEIGHT = 0.16  # m per rad in the damped least-squares objective


@dataclass(frozen=True)
class IKSolution:
    q: np.ndarray
    position_error: float
    orientation_error: float
    iterations: int
    converged: bool


def angular_difference(angles, reference):
    """Per-hinge angle difference using the nearest 2π representatives."""
    return (np.asarray(angles) - np.asarray(reference) + np.pi) % (2 * np.pi) - np.pi


def _axis_error(current, target):
    cross = np.cross(current, target)
    sine = float(np.linalg.norm(cross))
    cosine = float(np.dot(current, target))
    if sine > 1e-11:
        return cross * (math.atan2(sine, cosine) / sine)
    if cosine >= 0:
        return cross

    # Antiparallel axes have multiple equally short corrections. Pick a
    # well-conditioned tangent without imposing a twist constraint.
    reference = np.eye(3)[np.argmin(np.abs(current))]
    tangent = np.cross(current, reference)
    return tangent * (np.pi / np.linalg.norm(tangent))


def _rotation_error(current, target):
    change = np.ascontiguousarray((target @ current.T).reshape(9))
    quat = np.empty(4)
    vector = np.empty(3)
    mujoco.mju_mat2Quat(quat, change)
    if quat[0] < 0:
        quat *= -1
    mujoco.mju_quat2Vel(vector, quat, 1.0)
    return vector


class ArmIK:
    """Fit one six-hinge arm while holding all other joints fixed."""

    def __init__(self, model, site_name, joint_names):
        self.model = model
        self.site_id = model.site(site_name).id
        joints = np.array([model.joint(name).id for name in joint_names], dtype=int)
        if (len(joints) != 6 or len(set(joints)) != 6
                or np.any(model.jnt_type[joints] != mujoco.mjtJoint.mjJNT_HINGE)):
            raise ValueError("IK requires exactly six distinct hinge joints per arm.")
        self.qpos_ids = model.jnt_qposadr[joints].copy()
        self.dof_ids = model.jnt_dofadr[joints].copy()
        self._identity = np.eye(len(joints))

    def apply(self, data, q):
        data.qpos[self.qpos_ids] = q
        mujoco.mj_kinematics(self.model, data)
        mujoco.mj_comPos(self.model, data)

    def _error(self, data, position, rotation, axis):
        current = data.site_xmat[self.site_id].reshape(3, 3)
        offset = position - data.site_xpos[self.site_id]
        if rotation is None:
            angle = _axis_error(current[:, 2], axis)
        else:
            angle = _rotation_error(current, rotation)
        return offset, angle, current[:, 2]

    def solve(self, data, position, *, rotation=None, axis=None, seed=None, max_iterations=55):
        """Fit a world position and either a rotation matrix or the site's +Z axis.

        The returned joint vector is represented near the seed angles. The
        caller's incoming joint values and kinematics are restored on return.
        """
        position = np.array(position, dtype=float, copy=True)
        if position.shape != (3,) or not np.all(np.isfinite(position)):
            raise ValueError("Expected a finite three-dimensional position.")
        if (rotation is None) == (axis is None):
            raise ValueError("Specify either a rotation matrix or a +Z target axis.")
        if rotation is not None:
            rotation = np.array(rotation, dtype=float, copy=True)
            if (rotation.shape != (3, 3) or not np.all(np.isfinite(rotation))
                    or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
                    or np.linalg.det(rotation) <= 0):
                raise ValueError("Expected a proper three-dimensional rotation matrix.")
        else:
            axis = np.asarray(axis, dtype=float)
            length = float(np.linalg.norm(axis))
            if axis.shape != (3,) or not math.isfinite(length) or length < 1e-12:
                raise ValueError("Expected a finite, nonzero +Z target axis.")
            axis = axis / length

        original = data.qpos[self.qpos_ids].copy()
        start = original if seed is None else np.array(seed, dtype=float, copy=True)
        if start.shape != (6,) or not np.all(np.isfinite(start)):
            raise ValueError("Expected six finite seed angles.")
        if max_iterations < 0:
            raise ValueError("Expected a nonnegative iteration limit.")

        try:
            return self._iterate(data, position, rotation, axis, start, max_iterations)
        finally:
            self.apply(data, original)

    def _iterate(self, data, position, rotation, axis, start, max_iterations):
        q = start.copy()
        jp = np.empty((3, self.model.nv))
        jr = np.empty_like(jp)
        self.apply(data, q)
        offset, angle, tool_axis = self._error(data, position, rotation, axis)
        damping = 0.001
        for iteration in range(max_iterations + 1):
            position_error = float(np.linalg.norm(offset))
            orientation_error = float(np.linalg.norm(angle))
            converged = (position_error <= POSITION_TOLERANCE
                         and orientation_error <= ORIENTATION_TOLERANCE)
            if converged or iteration == max_iterations:
                break

            mujoco.mj_jacSite(self.model, data, jp, jr, self.site_id)
            linear = jp[:, self.dof_ids]
            angular = jr[:, self.dof_ids]
            if rotation is None:
                angular -= np.outer(tool_axis, tool_axis @ angular)
            jacobian = np.vstack((linear, ORIENTATION_WEIGHT * angular))
            residual = np.concatenate((offset, ORIENTATION_WEIGHT * angle))
            score = float(residual @ residual)
            normal = jacobian.T @ jacobian
            gradient = jacobian.T @ residual
            step = np.linalg.solve(normal + damping**2 * self._identity, gradient)
            peak = float(np.max(np.abs(step)))
            if peak < 1e-10:
                break
            step *= min(1.0, 0.6 / peak)

            accepted = False
            for fraction in (1.0, 0.5, 0.25, 0.125):
                candidate = q + fraction * step
                self.apply(data, candidate)
                new_offset, new_angle, new_axis = self._error(data, position, rotation, axis)
                new_score = float(new_offset @ new_offset + ORIENTATION_WEIGHT**2 * (new_angle @ new_angle))
                if new_score < score:
                    q = candidate
                    offset, angle, tool_axis = new_offset, new_angle, new_axis
                    damping = max(0.0001, damping * 0.55)
                    accepted = True
                    break
            if not accepted:
                self.apply(data, q)
                damping *= 8
                if damping > 1:
                    break

        return IKSolution(start + angular_difference(q, start), position_error,
                          orientation_error, iteration, converged)

    def solutions(self, data, position, *, rotation=None, axis=None, seeds=(),
                  seed_count=16, max_solutions=8, random_seed=0):
        """Find distinct converged solutions from supplied and reproducible seeds."""
        if seed_count < 0 or max_solutions < 1:
            raise ValueError("Expected nonnegative seeds and at least one requested solution.")
        reference = data.qpos[self.qpos_ids].copy()
        generator = np.random.default_rng(random_seed)
        candidates = [*seeds, reference, *generator.uniform(-np.pi, np.pi, (seed_count, 6))]
        results = []
        for initial in candidates:
            nearest = reference + angular_difference(initial, reference)
            result = self.solve(data, position, rotation=rotation, axis=axis, seed=nearest)
            if result.converged and all(
                    np.max(np.abs(angular_difference(result.q, other.q))) > 0.15
                    for other in results):
                nearest_solution = reference + angular_difference(result.q, reference)
                results.append(replace(result, q=nearest_solution))
                if len(results) == max_solutions:
                    break
        return results
