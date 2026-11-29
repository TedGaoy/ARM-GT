"""Current project URDF + recorded encoder mapping, displayed by real MuJoCo.

    Pose following uses mj_forward, never mj_step or a motor output API.
    Static compensation is independently evaluated with zero qvel/qacc.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
URDF = ROOT / "Docs/Models/zongzhuang_2.urdf"
REFERENCE = ROOT / "Docs/DR/Calibration/reference_pose_2026-11-15.json"
ASSETS = Path(__file__).resolve().parent / "assets/meshes"
COLORS = [(1., 1., 1., 1), (.20, .73, .71, 1), (.34, .64, .90, 1),
          (.92, .66, .30, 1), (.67, .49, .88, 1), (.24, .74, .80, 1), (.94, .49, .46, 1)]


def standby_angles():
    record = json.loads((ROOT / "Config/Arm/DrEmpower/standby_pose.json").read_text(encoding="utf-8-sig"))
    if (record.get("unit") != "deg" or record.get("coordinate_frame") != "dr_motor_native_absolute_angle" or
            [j["can_id"] for j in record["joints"]] != list(range(1, 7))):
        raise ValueError("待机显示零点必须使用六轴原生角度记录。")
    angles = np.asarray([j["target_deg"] for j in record["joints"]], dtype=float)
    if not np.all(np.isfinite(angles)):
        raise ValueError("待机显示零点包含无效角度。")
    return angles


class Alignment:
    def __init__(self, reference=REFERENCE, urdf=URDF):
        self.record = json.loads(Path(reference).read_text(encoding="utf-8-sig"))
        self.sha256 = hashlib.sha256(Path(urdf).read_bytes()).hexdigest()
        if self.record["urdf_sha256"].lower() != self.sha256:
            raise ValueError("参考姿态与当前 URDF 指纹不同，不能沿用映射。")
        joints = self.record["joints"]
        if [j["can_id"] for j in joints] != list(range(1, 7)):
            raise ValueError("参考记录必须按 CAN ID 1–6 排列。")
        self.zero = np.array([j["native_angle_deg"] for j in joints], dtype=float)
        self.direction = np.array(self.record["position_directions"], dtype=float)
        self.gravity = np.array(self.record["base_gravity_m_s2"], dtype=float)
        if (self.direction.shape != (6,) or not np.all(np.isin(self.direction, [-1, 1])) or
                self.zero.shape != (6,) or not np.all(np.isfinite(self.zero)) or
                self.gravity.shape != (3,) or not np.all(np.isfinite(self.gravity)) or
                self.record.get("reference_model_angles_rad") != [0.0] * 6):
            raise ValueError("参考角、方向或基座重力配置无效。")

    def to_model(self, native_deg):
        angles = np.asarray(native_deg, dtype=float)
        if angles.shape != (6,) or not np.all(np.isfinite(angles)):
            raise ValueError("六轴角度必须完整且有限。")
        return np.deg2rad((angles - self.zero) * self.direction)

    def to_native(self, model_nm):
        return np.asarray(model_nm, dtype=float) * self.direction


def make_xml(urdf=URDF, mesh_directory=ASSETS):
    """Retain all original origins, masses and inertias; only adapt visuals."""
    robot = ET.parse(urdf).getroot()
    for i, link in enumerate(robot.findall("link")):
        for collision in list(link.findall("collision")):
            link.remove(collision)  # Visualization, not a collision simulation.
        for vi, visual in enumerate(link.findall("visual")):
            visual.set("name", f"viewer_visual_{i}_{vi}")
            mesh = visual.find("geometry/mesh")
            if mesh is not None:
                path = Path(mesh_directory) / mesh.get("filename").rsplit("/", 1)[-1]
                if not path.is_file():
                    raise FileNotFoundError(f"缺少外形网格：{path}")
                # Use ASCII asset names in MuJoCo's VFS. Windows native file
                # loading cannot reliably open a mesh under a Unicode path.
                mesh.set("filename", path.name)
            material = visual.find("material")
            if material is not None:
                visual.remove(material)
            material = ET.SubElement(visual, "material", name=f"viewer_link_{i}")
            ET.SubElement(material, "color", rgba=" ".join(map(str, COLORS[i])))
    extension = robot.find("mujoco")
    if extension is None:
        extension = ET.SubElement(robot, "mujoco")
    compiler = ET.SubElement(extension, "compiler", discardvisual="false", fusestatic="false",
                             strippath="false", inertiafromgeom="false")
    assert compiler is not None
    return ET.tostring(robot, encoding="unicode")


def load_model(urdf=URDF, mesh_directory=ASSETS):
    xml = make_xml(urdf, mesh_directory)
    assets = {mesh.get("filename"): (Path(mesh_directory) / mesh.get("filename")).read_bytes()
              for mesh in ET.fromstring(xml).findall(".//visual/geometry/mesh")}
    return mujoco.MjModel.from_xml_string(xml, assets=assets)


class ArmModel:
    def __init__(self):
        self.alignment = Alignment()
        self.model = load_model()
        self.model.opt.gravity[:] = self.alignment.gravity
        self.model.vis.global_.offwidth = 1920
        self.model.vis.global_.offheight = 1080
        self.model.vis.quality.offsamples = 8
        self.model.vis.headlight.active = 1
        self.model.vis.headlight.ambient[:] = [.55, .55, .55]
        self.model.vis.headlight.diffuse[:] = [.75, .75, .75]
        self.model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        self.data = mujoco.MjData(self.model)
        self.gravity_data = mujoco.MjData(self.model)
        self.joints = np.array([self.model.joint(f"joint_{i}").id for i in range(1, 7)])
        self.qadr = np.array([self.model.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)])
        self.dadr = np.array([self.model.joint(f"joint_{i}").dofadr[0] for i in range(1, 7)])
        if self.model.nq != 6 or self.model.nv != 6 or self.model.nu != 0:
            raise ValueError("跟随模型必须恰好六个单轴关节，且没有控制执行器。")
        self.show_native(self.alignment.zero)

    def show_native(self, native_deg):
        q = self.alignment.to_model(native_deg)
        self.data.qpos[self.qadr] = q
        self.data.qvel[:] = 0
        mujoco.mj_forward(self.model, self.data)
        return q

    def gravity(self, model_q):
        q = np.asarray(model_q, dtype=float)
        if q.shape != (6,) or not np.all(np.isfinite(q)):
            raise ValueError("重力计算需要有效的六轴模型角。")
        d = self.gravity_data
        d.qpos[self.qadr] = q
        d.qvel[:] = 0
        d.qacc[:] = 0
        mujoco.mj_forward(self.model, d)
        # M*qacc + bias = applied. With zero velocity, bias is the required
        # compensation, not the opposite gravitational load.
        return d.qfrc_bias[self.dadr].copy()
