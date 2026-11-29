"""Load the two RoboMaster CAD exports as a MuJoCo dry-fit workcell."""

from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np


FRONT = np.array((1.0, 0.0, 0.0))
GROUND_Z = -0.179685
TABLE_DEPTH = 0.450
TABLE_WIDTH = 0.750
TABLE_HEIGHT = 0.400
TABLE_TOP_Z = GROUND_Z + TABLE_HEIGHT

# The unloaded CAD export uses +Z up and +X toward the installed module nose. In the CAD
# component frames, the ReceiverBase ends at local -6 mm and the module RearCover
# at +32.27 mm. Extend these nominal face datums to each complete CAD assembly's
# actual support plane along the cylinder axis, including screw heads and tips.
TOOL_FACE_Z = -0.006
LATCH_FACE_Z = 0.03227
PEDESTAL_BODY = "link_14"
HEAD_JOINT = "joint_13"
PAYLOAD_BODY = "rm_payload"
TABLE_BODY = "rm_table"
GROUND_GEOM = "rm_ground"


def _xml_numbers(values):
    return " ".join(format(float(value), ".16g") for value in values)


def _parse_model(path):
    root = ET.parse(path).getroot()
    if root.tag != "mujoco" or root.find("asset") is None or root.find("worldbody") is None:
        raise ValueError(f"需要完整的 MuJoCo 整机 XML：{path}")
    return root


def _body(root, name):
    body = root.find(f"./worldbody//body[@name='{name}']")
    if body is None:
        raise ValueError(f"模型缺少刚体 {name}")
    return body


def _mesh_index(root):
    return {mesh.attrib["name"]: mesh for mesh in root.findall("./asset/mesh")}


def _geom_signature(geom, meshes):
    attributes = dict(geom.attrib)
    if "mesh" in attributes:
        attributes["mesh"] = meshes[attributes["mesh"]].get("file")
    return attributes


def _detached_geoms(new_model, old_model, new_meshes, old_meshes):
    new_body = _body(new_model, PEDESTAL_BODY)
    old_body = _body(old_model, PEDESTAL_BODY)
    for name in ("link_15", PEDESTAL_BODY):
        new_frame = _body(new_model, name)
        old_frame = _body(old_model, name)
        new_joint = new_frame.find("joint")
        old_joint = old_frame.find("joint")
        if (new_frame.attrib != old_frame.attrib or new_joint is None or old_joint is None
                or new_joint.attrib != old_joint.attrib):
            raise ValueError(f"新旧模型的装车基准不一致：{name}")
    old_named = {geom.attrib["name"]: geom for geom in old_body.findall("geom")}
    new_named = {geom.attrib["name"]: geom for geom in new_body.findall("geom")}
    for name, geom in new_named.items():
        if (name not in old_named
                or _geom_signature(geom, new_meshes) != _geom_signature(old_named[name], old_meshes)):
            raise ValueError(f"新旧模型的车身装配几何不一致：{name}")
    removed = [geom for name, geom in old_named.items() if name not in new_named]
    if not removed:
        raise ValueError("旧版总装和新版之间没有可识别的拆装部件")
    return removed


def _ring_geoms(geoms, meshes):
    return [geom for geom in geoms if "mesh" in geom.attrib
            and meshes[geom.get("mesh")].get("file", "").startswith("LockRing_InterlockR2")]


def _make_site(body, name, ring, face_offset, flip=False):
    quat = np.fromstring(ring.attrib["quat"], sep=" ")
    pos = np.fromstring(ring.attrib["pos"], sep=" ")
    offset = np.empty(3)
    mujoco.mju_rotVecQuat(offset, np.array((0.0, 0.0, face_offset)), quat)
    if flip:
        rotated = np.empty(4)
        mujoco.mju_mulQuat(rotated, quat, np.array((0.0, 1.0, 0.0, 0.0)))
        quat = rotated
    ET.SubElement(body, "site", name=name, pos=_xml_numbers(pos + offset),
                  quat=_xml_numbers(quat), size="0.003", rgba="1 0.78 0.25 1")


def _interface_group(body, ring):
    parent_name = ring.attrib["name"].split("_LockRing_InterlockR2", 1)[0] + "_"
    return tuple(geom.attrib["name"] for geom in body.findall("geom")
                 if geom.attrib["name"].startswith(parent_name))


def _load_assets(root, mesh_origins):
    assets = {}
    for index, mesh in enumerate(root.findall("./asset/mesh")):
        src = mesh_origins[mesh.attrib["name"]]
        # ASCII aliases avoid native Windows loading failures with these Chinese paths.
        filename = f"rm_mesh_{index:04d}{src.suffix.lower()}"
        assets[filename] = src.read_bytes()
        mesh.set("file", filename)
    root.find("compiler").attrib.pop("meshdir", None)
    return assets


def _add_environment(worldbody):
    ET.SubElement(worldbody, "geom", name=GROUND_GEOM, type="plane",
                  pos=_xml_numbers((0, 0, GROUND_Z)), size="3 3 .1", rgba=".23 .26 .30 1")
    table = ET.SubElement(worldbody, "body", name=TABLE_BODY)
    ET.SubElement(table, "geom", name=TABLE_BODY, type="box",
                  pos=_xml_numbers((0, 0, GROUND_Z + TABLE_HEIGHT / 2)),
                  size=_xml_numbers((TABLE_DEPTH / 2, TABLE_WIDTH / 2, TABLE_HEIGHT / 2)),
                  rgba=".46 .36 .28 1")
    ET.SubElement(worldbody, "light", name="rm_light", pos="-1 -1 2", directional="true",
                  dir=".5 .55 -1")


class AssemblyScene:
    arm_joints = (tuple(f"joint_{index}" for index in range(7, 13)),
                  tuple(f"joint_{index}" for index in range(1, 7)))
    tool_sites = ("rm_left_tool", "rm_right_tool")
    latch_sites = ("rm_left_latch", "rm_right_latch")

    def __init__(self, new_xml, old_xml):
        new_xml, old_xml = Path(new_xml), Path(old_xml)
        new_model, old_model = _parse_model(new_xml), _parse_model(old_xml)
        new_meshes, old_meshes = _mesh_index(new_model), _mesh_index(old_model)
        detached = _detached_geoms(new_model, old_model, new_meshes, old_meshes)
        mesh_origins = {name: new_xml.parent / "meshes" / mesh.attrib["file"]
                        for name, mesh in new_meshes.items()}
        worldbody = new_model.find("worldbody")
        payload = ET.SubElement(worldbody, "body", name=PAYLOAD_BODY, mocap="true")
        payload_rings = _ring_geoms(detached, old_meshes)
        if len(payload_rings) != 2:
            raise ValueError("拆装模块应有两个可识别的锁环")
        payload_rings.sort(key=lambda ring: float(ring.attrib["pos"].split()[0]))
        payload_ring_names = tuple(ring.attrib["name"] for ring in payload_rings)
        self.tool_geoms = []
        self.tool_interface_geoms = []
        for link_name, name in zip(("link_12", "link_6"), self.tool_sites):
            link = _body(new_model, link_name)
            rings = _ring_geoms(link.findall("geom"), new_meshes)
            if len(rings) != 1:
                raise ValueError(f"{link_name} 应有一个可识别的锁环")
            ring = rings[0]
            _make_site(link, name, ring, TOOL_FACE_Z, flip=True)
            self.tool_geoms.append(ring.attrib["name"])
            self.tool_interface_geoms.append(_interface_group(link, ring))
        self.tool_geoms = tuple(self.tool_geoms)
        self.tool_interface_geoms = tuple(self.tool_interface_geoms)
        for joints, color in zip(self.arm_joints, (".24 .65 .94 1", ".21 .72 .57 1")):
            for joint in joints:
                link = _body(new_model, joint.replace("joint_", "link_"))
                for geom in link.findall("geom"):
                    geom.set("rgba", color)

        for geom in detached:
            copy = deepcopy(geom)
            copy.set("name", "rm_payload_" + geom.attrib["name"])
            copy.set("rgba", ".96 .67 .21 1")
            mesh_name = geom.attrib["mesh"]
            new_name = "rm_payload_" + mesh_name
            if new_name not in mesh_origins:
                mesh = deepcopy(old_meshes[mesh_name])
                mesh.set("name", new_name)
                new_model.find("asset").append(mesh)
                mesh_origins[new_name] = old_xml.parent / "meshes" / mesh.attrib["file"]
            copy.set("mesh", new_name)
            payload.append(copy)
        self.latch_geoms = tuple("rm_payload_" + name for name in payload_ring_names)
        self.latch_interface_geoms = []
        for latch, ring in zip(self.latch_sites, payload_rings):
            qualified_ring = payload.find(f"geom[@name='rm_payload_{ring.attrib['name']}']")
            _make_site(payload, latch, qualified_ring, LATCH_FACE_Z)
            self.latch_interface_geoms.append(_interface_group(payload, qualified_ring))
        self.latch_interface_geoms = tuple(self.latch_interface_geoms)

        _add_environment(worldbody)
        option = new_model.find("option")
        flag = option.find("flag")
        if flag is None:
            flag = ET.SubElement(option, "flag")
        # The clearance evaluator queries selected geometry pairs explicitly.
        flag.set("contact", "disable")
        visual = ET.SubElement(new_model, "visual")
        ET.SubElement(visual, "global", offwidth="1280", offheight="720")
        assets = _load_assets(new_model, mesh_origins)
        self.model = mujoco.MjModel.from_xml_string(ET.tostring(new_model, encoding="unicode"), assets=assets)
        self.data = mujoco.MjData(self.model)
        self.mount_body_id = self.model.body(PEDESTAL_BODY).id
        self.payload_body_id = self.model.body(PAYLOAD_BODY).id
        self.payload_mocap_id = self.model.body(PAYLOAD_BODY).mocapid[0]
        self.table_body_id = self.model.body(TABLE_BODY).id
        head_joint = self.model.joint(HEAD_JOINT).id
        self.head_qpos_id = int(self.model.jnt_qposadr[head_joint])
        self.head_body_id = int(self.model.jnt_bodyid[head_joint])
        self.head_reference = float(self.data.qpos[self.head_qpos_id])
        mujoco.mj_kinematics(self.model, self.data)
        if not np.allclose(self.data.xaxis[head_joint], (0., 0., 1.), atol=1e-6):
            raise ValueError("云台关节的正方向与整机 +Z 轴不一致")
        self._configure_table()
        self.set_head(self.head_angle)
        self.installed_position, self.installed_quaternion = self.mounted_payload_pose()
        self.set_payload(self.installed_position, self.installed_quaternion)
        self.set_gap(0)
        mujoco.mj_kinematics(self.model, self.data)
        self.tool_face_offsets = self._fit_interface_faces(self.tool_sites, self.tool_interface_geoms)
        self.latch_face_offsets = self._fit_interface_faces(self.latch_sites, self.latch_interface_geoms)
        mujoco.mj_kinematics(self.model, self.data)
        self._verify_side_axes()
        self._installed_min, self._installed_max = self._payload_bounds()

    def _configure_table(self):
        left, right = (self.data.xanchor[self.model.joint(joints[0]).id]
                       for joints in self.arm_joints)
        separation = left - right
        separation[2] = 0.
        width = np.linalg.norm(separation)
        if width < 1e-6:
            raise ValueError("两肩关节的水平投影不足以确定靠台方向")
        self.tangent = separation / width
        self.front = np.array((self.tangent[1], -self.tangent[0], 0.))
        yaw = np.arctan2(self.front[1], self.front[0])
        # The CAD's +X is the reference head direction. Viewed from above, this
        # rotation points the head along the right-front approach normal.
        if not self.front[0] > 0 > self.front[1]:
            raise ValueError("由两肩确定的工作台方向未落在底盘右前方")
        self.head_angle = self.head_reference + float(yaw)
        self.table_basis = np.column_stack((self.front, self.tangent, (0., 0., 1.)))
        self.table_tangent_center = float(((left + right) / 2) @ self.tangent)
        mujoco.mju_axisAngle2Quat(self.model.body_quat[self.table_body_id],
                                 np.array((0., 0., 1.)), yaw)
        self.contact_projection, self.contact_geom = self._base_contact()

    def _base_contact(self):
        """Measure the foremost CAD mesh at the right-front stopping face."""
        base_geoms = np.flatnonzero(self.model.geom_bodyid == self.model.body("base_link").id)
        tires = [int(i) for i in base_geoms if "轮子的橡胶套" in self.model.geom(int(i)).name]
        if not tires:
            raise ValueError("底盘 CAD 缺少可识别的右前轮组")
        right_front = max(tires, key=lambda i: self.data.geom_xpos[i] @ self.front)
        wheel_prefix, marker, _ = self.model.geom(right_front).name.partition("_装配体4_")
        if not marker:
            raise ValueError("无法从 CAD 定位轮胎外侧所属的轮组")
        wheel_prefix += marker

        frontmost = None
        for geom_id in base_geoms:
            geom_id = int(geom_id)
            if self.model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_MESH:
                continue
            vertices = self._geom_vertices(geom_id)
            projection = vertices @ self.front
            peak = int(np.argmax(projection))
            distance = float(projection[peak])
            if frontmost is None or distance > frontmost[0]:
                frontmost = distance, geom_id, vertices[peak]
        if frontmost is None:
            raise ValueError("底盘 CAD 缺少用于计算靠台面的几何")
        distance, geom_id, point = frontmost
        name = self.model.geom(geom_id).name
        if (not name.startswith(wheel_prefix) or not GROUND_Z <= point[2] <= TABLE_TOP_Z
                or abs(point @ self.tangent - self.table_tangent_center) > TABLE_WIDTH / 2):
            raise ValueError("右前轮组外廓无法作为当前工作台的首次接触基准")
        return distance, name

    def _verify_side_axes(self):
        for sites in (self.tool_sites, self.latch_sites):
            left, right = (self.data.site(name).xpos @ self.tangent for name in sites)
            if not right < self.table_tangent_center < left:
                raise ValueError(f"底盘左右方向与模型中的 {sites[0]} 基准不一致")
        axes = [self.data.site(name).xmat.reshape(3, 3)[:, 2] for name in self.latch_sites]
        if axes[0] @ self.tangent < 0.99 or axes[1] @ self.tangent > -0.99:
            raise ValueError("旧总装的模块锁环方向与水平放置假设不一致")

    def _geom_vertices(self, geom_id):
        mesh_id = self.model.geom_dataid[geom_id]
        start = self.model.mesh_vertadr[mesh_id]
        count = self.model.mesh_vertnum[mesh_id]
        vertices = self.model.mesh_vert[start:start + count]
        return vertices @ self.data.geom_xmat[geom_id].reshape(3, 3).T + self.data.geom_xpos[geom_id]

    def _fit_interface_faces(self, sites, groups):
        """Keep the coaxial grasp while accounting for actual protruding CAD parts."""
        offsets = []
        for name, geoms in zip(sites, groups):
            site = self.model.site(name).id
            axis = self.data.site_xmat[site].reshape(3, 3)[:, 2]
            center = self.data.site_xpos[site]
            offset = max(float(np.max((self._geom_vertices(self.model.geom(geom).id) - center) @ axis))
                         for geom in geoms)
            body = self.model.site_bodyid[site]
            axis_local = self.data.xmat[body].reshape(3, 3).T @ axis
            self.model.site_pos[site] += offset * axis_local
            offsets.append(offset)
        return tuple(offsets)

    def _payload_bounds(self):
        lower, upper = [], []
        for geom_id in np.flatnonzero(self.model.geom_bodyid == self.payload_body_id):
            vertices = self._geom_vertices(geom_id) @ self.table_basis
            lower.append(vertices.min(axis=0))
            upper.append(vertices.max(axis=0))
        return np.min(lower, axis=0), np.max(upper, axis=0)

    def table_center(self, gap_mm):
        depth = self.contact_projection + gap_mm / 1000 + TABLE_DEPTH / 2
        return self.front * depth + self.tangent * self.table_tangent_center

    def set_gap(self, gap_mm):
        self.model.body_pos[self.table_body_id] = self.table_center(gap_mm)

    def pickup_pose(self, gap_mm):
        center = (self._installed_min + self._installed_max) / 2
        reference = self.table_basis @ np.array((center[0], center[1], self._installed_min[2]))
        target = self.table_center(gap_mm)
        target[2] = TABLE_TOP_Z
        return self.installed_position + target - reference, self.installed_quaternion.copy()

    def set_head(self, angle):
        self.data.qpos[self.head_qpos_id] = angle
        mujoco.mj_kinematics(self.model, self.data)

    def mounted_payload_pose(self):
        return self.data.xpos[self.mount_body_id].copy(), self.data.xquat[self.mount_body_id].copy()

    def set_payload(self, position, quaternion):
        self.data.mocap_pos[self.payload_mocap_id] = position
        self.data.mocap_quat[self.payload_mocap_id] = quaternion
