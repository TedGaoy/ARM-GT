"""Collision diagnostics for the RoboMaster offline CAD assembly scene."""

from dataclasses import dataclass
from itertools import combinations, product
import math

import mujoco
import numpy as np


# Mesh distance is evaluated on each STL's convex hull. The tolerance absorbs
# small tessellation discrepancies where nominal CAD surfaces are in contact.
PENETRATION_TOLERANCE_M = 0.0005
MARGIN_SEARCH_M = 0.015
# Spatial tolerance for surface intersection on the original cavity STL.
SURFACE_TOLERANCE_M = 0.0001
CAVITY_MESH_NAMES = ("_Receiver_V5_", "_发射入口_", "_云台侧板_连电机_", "_入口内部夹板_")
HEAD_COVER_MESH_NAMES = ("_鹅颈盖板_",)
SEATED_STAGES = frozenset(("dock", "release", "recenter"))
HEAD_MOTION_STAGES = frozenset(("turn", "recenter"))
SUPPORTED_STAGES = frozenset(("turn", "approach", "grasp", "lift"))


@dataclass(frozen=True)
class ClearanceResult:
    passed: bool
    reason: str
    margin_m: float
    pair: tuple[str, str] | None = None
    distance: float | None = None


def _section_limits(triangles, distances, tangent):
    """Project each triangle's intersection with a plane onto their common line."""
    projection = np.einsum("ij,ikj->ik", tangent, triangles)
    next_projection = np.roll(projection, -1, axis=1)
    distances = np.where(np.abs(distances) < 1e-10, 0.0, distances)
    next_distances = np.roll(distances, -1, axis=1)
    valid = (distances == 0.0) | (distances * next_distances < 0.0)
    divisor = distances - next_distances
    weights = np.divide(distances, divisor, out=np.zeros_like(divisor), where=divisor != 0.0)
    points = projection + weights * (next_projection - projection)
    return np.min(np.where(valid, points, np.inf), axis=1), np.max(np.where(valid, points, -np.inf), axis=1)


def _transverse_intersection(first, second):
    """Find crossings with positive surface overlap, excluding mere tangencies."""
    first_lower, first_upper = first.min(axis=1), first.max(axis=1)
    second_lower, second_upper = second.min(axis=1), second.max(axis=1)
    first_near = np.all((first_lower <= second_upper.max(axis=0))
                        & (first_upper >= second_lower.min(axis=0)), axis=1)
    second_near = np.all((second_lower <= first_upper.max(axis=0))
                         & (second_upper >= first_lower.min(axis=0)), axis=1)
    first, second = first[first_near], second[second_near]
    first_lower, first_upper = first_lower[first_near], first_upper[first_near]
    second_lower, second_upper = second_lower[second_near], second_upper[second_near]
    for start in range(0, len(first), 256):
        batch = slice(start, start + 256)
        lower, upper = first_lower[batch], first_upper[batch]
        near = np.ones((len(lower), len(second)), dtype=bool)
        for axis in range(3):
            near &= ((lower[:, None, axis] <= second_upper[None, :, axis])
                     & (upper[:, None, axis] >= second_lower[None, :, axis]))
        rows, columns = np.nonzero(near)
        a, b = first[batch][rows], second[columns]
        normal_a = np.cross(a[:, 1] - a[:, 0], a[:, 2] - a[:, 0])
        normal_b = np.cross(b[:, 1] - b[:, 0], b[:, 2] - b[:, 0])
        normal_a /= np.maximum(np.linalg.norm(normal_a, axis=1)[:, None], 1e-15)
        normal_b /= np.maximum(np.linalg.norm(normal_b, axis=1)[:, None], 1e-15)
        distance_a = np.einsum("ij,ikj->ik", normal_b, a - b[:, :1])
        distance_b = np.einsum("ij,ikj->ik", normal_a, b - a[:, :1])
        spans = ((distance_a.min(axis=1) < -SURFACE_TOLERANCE_M)
                 & (distance_a.max(axis=1) > SURFACE_TOLERANCE_M)
                 & (distance_b.min(axis=1) < -SURFACE_TOLERANCE_M)
                 & (distance_b.max(axis=1) > SURFACE_TOLERANCE_M))
        tangent = np.cross(normal_a[spans], normal_b[spans])
        tangent /= np.maximum(np.linalg.norm(tangent, axis=1)[:, None], 1e-15)
        a_start, a_end = _section_limits(a[spans], distance_a[spans], tangent)
        b_start, b_end = _section_limits(b[spans], distance_b[spans], tangent)
        if np.any(np.minimum(a_end, b_end) - np.maximum(a_start, b_start) > SURFACE_TOLERANCE_M):
            return True
    return False


def _component_vertices(faces, vertex_count):
    parents = list(range(vertex_count))

    def root(index):
        while index != parents[index]:
            parents[index] = parents[parents[index]]
            index = parents[index]
        return index

    for first, second, third in faces.tolist():
        leader = root(first)
        parents[root(second)] = leader
        parents[root(third)] = leader
    return [index for index in np.unique(faces).tolist() if root(index) == index]


def _watertight(faces):
    edges = np.concatenate((faces[:, [0, 1]], faces[:, [1, 2]], faces[:, [2, 0]]))
    _, counts = np.unique(np.sort(edges, axis=1), return_counts=True, axis=0)
    return bool(np.all(counts == 2))


def _inside_mesh(points, triangles):
    """Use a ray parity test on closed STL components to catch containment."""
    lower, upper = triangles.min(axis=(0, 1)), triangles.max(axis=(0, 1))
    points = points[np.all((points > lower + SURFACE_TOLERANCE_M)
                           & (points < upper - SURFACE_TOLERANCE_M), axis=1)]
    if not len(points):
        return False
    direction = np.array((0.84, 0.47, 0.27))
    v0, v1, v2 = triangles.transpose(1, 0, 2)
    edge1, edge2 = v1 - v0, v2 - v0
    h = np.cross(direction, edge2)
    determinant = np.einsum("ij,ij->i", edge1, h)
    inverse = np.divide(1.0, determinant, out=np.zeros_like(determinant), where=np.abs(determinant) > 1e-14)
    for point in points:
        offset = point - v0
        u = inverse * np.einsum("ij,ij->i", offset, h)
        q = np.cross(offset, edge1)
        v = inverse * (q @ direction)
        on_triangle = ((inverse != 0) & (u >= -1e-10) & (v >= -1e-10) & (u + v <= 1.0 + 1e-10))
        hits = (inverse * np.einsum("ij,ij->i", edge2, q))[on_triangle]
        if np.any(np.abs(hits) <= SURFACE_TOLERANCE_M):
            continue
        positive = np.unique(np.rint(hits[hits > SURFACE_TOLERANCE_M] / 1e-7))
        if len(positive) % 2:
            return True
    return False


class Clearance:
    """Check current forward-kinematic poses without advancing simulation time."""

    def __init__(self, scene):
        self.model = scene.model
        self.data = scene.data
        model = self.model
        self.geom_box_center = model.geom_aabb[:, :3].copy()
        self.geom_box_half = model.geom_aabb[:, 3:].copy()
        self.geom_names = tuple(model.geom(i).name or f"geom {i}" for i in range(model.ngeom))
        self.body_geoms = {
            i: np.arange(start, start + count)
            for i, (start, count) in enumerate(zip(model.body_geomadr, model.body_geomnum))
            if count
        }
        self.body_indices = {body: index for index, body in enumerate(self.body_geoms)}
        self.body_offsets = [ids[0] for ids in self.body_geoms.values()]
        self.table = model.geom("rm_table").id
        table_body = model.geom_bodyid[self.table]
        self.payload = model.body("rm_payload").id
        self.mounting_body = model.body("link_14").id
        head_body = int(model.body_parentid[self.mounting_body])
        head_base = int(model.body_parentid[head_body])
        head_bodies = (self.mounting_body, head_body)
        self.head_bearing_pair = self._key(head_body, head_base)
        arm_bodies = tuple(sorted({int(model.joint(name).bodyid[0])
                                  for joints in scene.arm_joints for name in joints}))
        fixed_bodies = tuple(i for i in self.body_geoms if i not in (*arm_bodies, self.payload, table_body))
        self.excluded = {int(signature) & 0xFFFFFFFF for signature in model.exclude_signature}

        # CAD excludes the yaw bearing's complete parent/child pair. For the
        # head sweep, check it explicitly and allow only its original overlap.
        bearing_pair = ((head_body, head_base),)
        self.head_bearing_pairs = self._body_pairs(bearing_pair, honor_exclusions=False)
        table_pairs = self._body_pairs((table_body, i) for i in fixed_bodies if i != 0)
        self.layout_pairs = table_pairs
        self.dynamic_pairs = self._body_pairs((
            *combinations(arm_bodies, 2),
            *product(arm_bodies, (*fixed_bodies, table_body, self.payload)),
            *((self.payload, i) for i in (*fixed_bodies, table_body)),
        ))
        surroundings = tuple(i for i in fixed_bodies if i not in head_bodies)
        self.head_motion_pairs = (table_pairs + self.head_bearing_pairs
                                  + self._body_pairs(product(head_bodies, surroundings)))

        self.tool_contact_pairs = {
            self._key(model.geom(tool).id, model.geom(latch).id)
            for tool_names, latch_names in zip(scene.tool_interface_geoms, scene.latch_interface_geoms)
            for tool, latch in product(tool_names, latch_names)
        }
        self.payload_geoms = frozenset(self.body_geoms[self.payload])
        self.arm_geoms = frozenset(i for body in arm_bodies for i in self.body_geoms.get(body, ()))
        self.cavity_geoms = frozenset(i for candidate_body in head_bodies
                                      for i in self.body_geoms.get(candidate_body, ())
                                      if any(name in self.geom_names[i] for name in CAVITY_MESH_NAMES))
        self.head_cover_geoms = frozenset(i for body in head_bodies for i in self.body_geoms.get(body, ())
                                           if any(name in self.geom_names[i] for name in HEAD_COVER_MESH_NAMES))
        self.mesh_surfaces = {}
        self.cavity_cache = {}
        head_reference = mujoco.MjData(model)
        head_reference.qpos[scene.head_qpos_id] = scene.head_reference
        self.head_bearing_depths = self._contact_depths(head_reference, self.head_bearing_pairs)
        seated = mujoco.MjData(model)
        seated.qpos[scene.head_qpos_id] = scene.head_angle
        seated.mocap_pos[scene.payload_mocap_id] = scene.installed_position
        seated.mocap_quat[scene.payload_mocap_id] = scene.installed_quaternion
        self.mount_contact_depths = self._contact_depths(
            seated, self._body_pairs(((self.payload, self.mounting_body),)))

    @staticmethod
    def _key(first, second):
        return (first, second) if first < second else (second, first)

    def _body_pairs(self, candidates, *, honor_exclusions=True):
        """Build enabled geom pair groups for MuJoCo's existing body exclusions."""
        groups = []
        for first, second in candidates:
            if first not in self.body_geoms or second not in self.body_geoms:
                continue
            lower_body, upper_body = self._key(first, second)
            if honor_exclusions and ((int(lower_body) << 16) | int(upper_body)) in self.excluded:
                continue
            first_ids, second_ids = self.body_geoms[first], self.body_geoms[second]
            contype = self.model.geom_contype
            affinity = self.model.geom_conaffinity
            enabled = ((contype[first_ids, None] & affinity[None, second_ids]) != 0) | (
                (affinity[first_ids, None] & contype[None, second_ids]) != 0)
            if enabled.any():
                groups.append((first, second, enabled))
        return groups

    def _bounds(self, data):
        rotations = data.geom_xmat.reshape(-1, 3, 3)
        centers = data.geom_xpos + np.einsum("nij,nj->ni", rotations, self.geom_box_center)
        half_sizes = np.einsum("nij,nj->ni", np.abs(rotations), self.geom_box_half)
        return centers - half_sizes, centers + half_sizes

    def _near_pairs(self, bounds, groups, radius):
        lower, upper = bounds
        body_lower = np.minimum.reduceat(lower, self.body_offsets, axis=0)
        body_upper = np.maximum.reduceat(upper, self.body_offsets, axis=0)
        body_near = np.all(body_lower[:, None] - body_upper[None] <= radius, axis=2)
        body_near = body_near & body_near.T
        for first_body, second_body, enabled in groups:
            first_index = self.body_indices[first_body]
            second_index = self.body_indices[second_body]
            if not body_near[first_index, second_index]:
                continue
            first = self.body_geoms[first_body]
            second = self.body_geoms[second_body]
            a_lo, b_lo = lower[first], lower[second]
            a_hi, b_hi = upper[first], upper[second]
            # Reject separated pairs while the geometry is still axis-aligned.
            near = enabled.copy()
            for axis in range(3):
                near &= ((a_lo[:, None, axis] - b_hi[None, :, axis]) <= radius)
                near &= ((b_lo[None, :, axis] - a_hi[:, None, axis]) <= radius)
            rows, columns = np.nonzero(near)
            yield from zip(first[rows].tolist(), second[columns].tolist())

    def _contact_depths(self, data, groups):
        mujoco.mj_kinematics(self.model, data)
        depths = {}
        for first, second in self._near_pairs(self._bounds(data), groups, MARGIN_SEARCH_M):
            distance = mujoco.mj_geomDistance(self.model, data, first, second, MARGIN_SEARCH_M, None)
            if distance <= PENETRATION_TOLERANCE_M:
                depths[self._key(first, second)] = min(0.0, distance)
        return depths

    def _mesh_world(self, geom_id):
        geom = self.model.geom(geom_id)
        mesh_id = int(geom.dataid[0])
        if mesh_id not in self.mesh_surfaces:
            mesh = self.model.mesh(mesh_id)
            start, count = mesh.vertadr[0], mesh.vertnum[0]
            vertices = self.model.mesh_vert[start:start + count].astype(float)
            start, count = mesh.faceadr[0], mesh.facenum[0]
            faces = self.model.mesh_face[start:start + count].copy()
            anchors = _component_vertices(faces, len(vertices))
            self.mesh_surfaces[mesh_id] = (vertices, faces, anchors, _watertight(faces))
        vertices, faces, anchors, watertight = self.mesh_surfaces[mesh_id]
        rotation = self.data.geom_xmat[geom_id].reshape(3, 3)
        vertices = vertices @ rotation.T + self.data.geom_xpos[geom_id]
        return vertices[faces], vertices[anchors], watertight

    def _needs_surface_check(self, first, second):
        mesh_type = int(mujoco.mjtGeom.mjGEOM_MESH)
        if self.model.geom_type[first] != mesh_type or self.model.geom_type[second] != mesh_type:
            return False
        bodies = self.model.geom_bodyid
        return (self._key(first, second) in self.tool_contact_pairs
                or self._key(bodies[first], bodies[second]) == self.head_bearing_pair
                or (first in self.cavity_geoms and second in self.payload_geoms)
                or (second in self.cavity_geoms and first in self.payload_geoms)
                or (first in self.head_cover_geoms and second in self.arm_geoms)
                or (second in self.head_cover_geoms and first in self.arm_geoms))

    def _cavity_diagnostic(self, first, second):
        key = (first, second, self.data.geom_xpos[[first, second]].tobytes(),
               self.data.geom_xmat[[first, second]].tobytes())
        if key not in self.cavity_cache:
            a, points_a, closed_a = self._mesh_world(first)
            b, points_b, closed_b = self._mesh_world(second)
            if len(self.cavity_cache) >= 512:
                self.cavity_cache.clear()
            diagnostic = None
            if _transverse_intersection(a, b):
                diagnostic = "STL 三角面相交"
            elif closed_a and closed_b:
                diagnostic = "STL 实体包含" if _inside_mesh(points_a, b) or _inside_mesh(points_b, a) else ""
            self.cavity_cache[key] = diagnostic
        return self.cavity_cache[key]

    def _check(self, groups, stage):
        margin = MARGIN_SEARCH_M
        closest = None
        uncertain = None
        seated = (stage in SEATED_STAGES
                  and np.linalg.norm(self.data.xpos[self.payload] - self.data.xpos[self.mounting_body]) < 1e-7
                  and abs(self.data.xquat[self.payload] @ self.data.xquat[self.mounting_body]) > 1 - 1e-10)
        for first, second in self._near_pairs(self._bounds(self.data), groups, MARGIN_SEARCH_M):
            key = self._key(first, second)
            distance = mujoco.mj_geomDistance(self.model, self.data, first, second, MARGIN_SEARCH_M, None)
            pair = (self.geom_names[first], self.geom_names[second])
            if not math.isfinite(distance):
                return ClearanceResult(False, f"几何距离无效 {pair[0]} / {pair[1]}", 0.0, pair, distance)
            contact_depth = self.head_bearing_depths.get(key)
            if seated and contact_depth is None:
                contact_depth = self.mount_contact_depths.get(key)
            allowed_depth = 0.0 if contact_depth is None else contact_depth
            if distance < allowed_depth - PENETRATION_TOLERANCE_M:
                # Refine affected STL pairs where a convex hull can close a
                # cavity, fill an existing joint, or join unconnected parts.
                if self._needs_surface_check(first, second):
                    diagnostic = self._cavity_diagnostic(first, second)
                    if diagnostic == "":
                        if contact_depth is None and margin > 0.0:
                            margin, closest = 0.0, pair
                        continue
                    if diagnostic is None:
                        if uncertain is None:
                            reason = (f"{pair[0]} / {pair[1]} STL 未闭合，"
                                      f"仅测得凸包重叠 {-distance * 1000:.1f} mm，未能判定通过")
                            uncertain = ClearanceResult(False, reason, distance, pair, distance)
                        continue
                    reason = f"{pair[0]} / {pair[1]} {diagnostic}（凸包重叠 {-distance * 1000:.1f} mm）"
                else:
                    reason = f"{pair[0]} / {pair[1]} 穿透 {-distance * 1000:.1f} mm"
                return ClearanceResult(False, reason, distance, pair, distance)
            table_support = (stage in SUPPORTED_STAGES and self.table in key
                             and any(geom in self.payload_geoms for geom in key))
            if contact_depth is None and not table_support and distance < margin:
                margin = distance
                closest = pair
        return uncertain or ClearanceResult(True, "", margin, closest, margin if closest else None)

    def check_layout(self):
        return self._check(self.layout_pairs, "layout")

    def check(self, stage):
        groups = self.dynamic_pairs + self.head_motion_pairs if stage in HEAD_MOTION_STAGES else self.dynamic_pairs
        return self._check(groups, stage)
