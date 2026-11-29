"""Offline reach sweep for a generic two-arm workcell carrying an inert block."""

import argparse
from dataclasses import dataclass
import math
import time

import mujoco
import numpy as np


BASE_FRONT = 0.210
TABLE_DEPTH = 0.450
TABLE_WIDTH = 0.750
TABLE_TOP = 0.400
STAND_X = 0.345
STAND_TOP = 0.620
TRANSFER_HEIGHT = 0.780
BLOCK_HALF = np.array((0.090, 0.110, 0.060))
SHOULDER = np.array((0.040, 0.330, 0.690))
UPPER = 0.400
FOREARM = 0.360
TOOL_OFFSET = 0.094
OPEN_SPREAD = 0.040
PATH_STEP = 0.005
# Ignore roundoff at intended surface tangencies. This is not a clearance margin.
PENETRATION_TOLERANCE = 1e-6


def arm_xml(name, side, rgba):
    x, y, z = SHOULDER
    return f"""
      <geom name="{name}_mount" type="capsule" fromto="{x} {side*y} 0.40 {x} {side*y} {z}"
            size="0.053" rgba="0.40 0.44 0.51 1"/>
      <body name="{name}_shoulder" pos="{x} {side*y} {z}">
        <joint name="{name}_yaw" axis="0 0 1" range="-175 175"/>
        <joint name="{name}_pitch" axis="0 -1 0" range="-120 120"/>
        <geom name="{name}_upper" type="capsule" fromto="0 0 0 {UPPER} 0 0"
              size="0.036" rgba="{rgba}"/>
        <body name="{name}_elbow_body" pos="{UPPER} 0 0">
          <joint name="{name}_elbow" axis="0 -1 0" range="-160 0"/>
          <geom name="{name}_forearm" type="capsule" fromto="0 0 0 {FOREARM} 0 0"
                size="0.030" rgba="{rgba}"/>
          <body name="{name}_wrist_body" pos="{FOREARM} 0 0">
            <joint name="{name}_wrist" type="ball"/>
            <geom name="{name}_stem" type="capsule" fromto="0 0 0 0.068 0 0"
                  size="0.014" rgba="0.36 0.39 0.46 1"/>
            <geom name="{name}_pad" type="box" pos="0.077 0 0" size="0.017 0.035 0.029"
                  rgba="{rgba}"/>
            <site name="{name}_tip" pos="{TOOL_OFFSET} 0 0" size="0.004" rgba="1 1 1 1"/>
          </body>
        </body>
      </body>"""


def make_model():
    hx, hy, hz = BLOCK_HALF
    return mujoco.MjModel.from_xml_string(f"""
    <mujoco model="Independent inert carry workcell">
      <compiler angle="degree"/>
      <option><flag contact="disable"/></option>
      <visual><global offwidth="1280" offheight="720"/><quality offsamples="8"/></visual>
      <asset>
        <texture name="grid" type="2d" builtin="checker" width="128" height="128"
                 rgb1="0.19 0.22 0.27" rgb2="0.25 0.28 0.33"/>
        <material name="floor" texture="grid" texrepeat="9 9" reflectance="0.08"/>
      </asset>
      <worldbody>
        <light pos="0.8 -0.7 2" directional="true" dir="-0.4 0.3 -1"/>
        <geom name="floor" type="plane" size="2 2 0.1" material="floor"/>
        <geom name="base" type="box" pos="0 0 0.22" size="{BASE_FRONT} 0.31 0.22"
              rgba="0.30 0.35 0.44 1"/>
        <geom name="stand" type="box" pos="{STAND_X} 0 {STAND_TOP/2}"
              size="0.115 0.140 {STAND_TOP/2}" rgba="0.20 0.41 0.36 1"/>
        <body name="table">
          <geom name="table" type="box" pos="0 0 {TABLE_TOP/2}"
                size="{TABLE_DEPTH/2} {TABLE_WIDTH/2} {TABLE_TOP/2}"
                rgba="0.48 0.37 0.25 1"/>
        </body>
        <body name="block" mocap="true">
          <geom name="block" type="box" size="{hx} {hy} {hz}" rgba="0.94 0.74 0.31 1"/>
        </body>
        {arm_xml('left', 1, '0.24 0.68 0.89 1')}
        {arm_xml('right', -1, '0.86 0.42 0.27 1')}
      </worldbody>
    </mujoco>""")


@dataclass(frozen=True)
class Frame:
    stage: str
    center: tuple[float, float, float]
    spread: float = 0.0


@dataclass(frozen=True)
class Result:
    gap_mm: int
    stage: str
    reason: str = ""
    extension_mm: float | None = None

    @property
    def passed(self):
        return not self.reason


def carry_frames(gap_mm):
    table_x = BASE_FRONT + gap_mm / 1000 + TABLE_DEPTH / 2
    pickup = (table_x, 0.0, TABLE_TOP + BLOCK_HALF[2])
    placed = (STAND_X, 0.0, STAND_TOP + BLOCK_HALF[2])
    waypoints = (
        Frame("预接近", pickup, OPEN_SPREAD),
        Frame("双手对准", pickup),
        Frame("抬离桌面", (table_x, 0.0, TRANSFER_HEIGHT)),
        Frame("搬向托架", (STAND_X, 0.0, TRANSFER_HEIGHT)),
        Frame("下降放置", placed),
        Frame("松手撤离", placed, OPEN_SPREAD),
    )
    yield waypoints[0]
    for start, end in zip(waypoints, waypoints[1:]):
        count = max(1, math.ceil(max(math.dist(start.center, end.center),
                                     abs(start.spread - end.spread)) / PATH_STEP))
        for index in range(1, count + 1):
            blend = index / count
            center = tuple(a + blend * (b - a) for a, b in zip(start.center, end.center))
            yield Frame(end.stage, center, start.spread + blend * (end.spread - start.spread))


def solve_arm(frame, side):
    wrist = np.array(frame.center)
    wrist[1] += side * (BLOCK_HALF[1] + TOOL_OFFSET + frame.spread)
    x, y, z = wrist - SHOULDER * (1, side, 1)
    horizontal = math.hypot(x, y)
    distance = math.hypot(horizontal, z)
    cosine = (distance**2 - UPPER**2 - FOREARM**2) / (2 * UPPER * FOREARM)
    if cosine < -1 - 1e-12 or cosine > 1 + 1e-12:
        raise ValueError("腕点超出臂展")
    elbow = -math.acos(np.clip(cosine, -1, 1))
    yaw = math.atan2(y, x)
    pitch = math.atan2(z, horizontal) - math.atan2(FOREARM * math.sin(elbow),
                                                  UPPER + FOREARM * math.cos(elbow))
    return (yaw, pitch, elbow), max(0.0, UPPER + FOREARM - distance)


class Workcell:
    def __init__(self):
        self.model = make_model()
        self.data = mujoco.MjData(self.model)
        self.table = self.model.body("table").id
        self.block = self.model.body("block").mocapid[0]
        self.arms = []
        self.pairs = []
        self.add_pairs([("base", "table"), ("base", "stand"), ("table", "stand")])
        self.structure_pair_count = len(self.pairs)
        arm_geoms = []
        for name, side in (("left", 1), ("right", -1)):
            joints = tuple(self.model.joint(f"{name}_{joint}").id
                           for joint in ("yaw", "pitch", "elbow"))
            wrist = self.model.joint(f"{name}_wrist").qposadr[0]
            self.arms.append((name, side, self.model.jnt_qposadr[list(joints)],
                              self.model.jnt_range[list(joints)], wrist))
            upper, forearm, stem, pad = parts = tuple(f"{name}_{part}"
                                                      for part in ("upper", "forearm", "stem", "pad"))
            arm_geoms.append(parts)
            self.add_pairs([(geom, obstacle) for geom in parts
                            for obstacle in ("floor", "table", "stand", "base", "block")])
            self.add_pairs([(upper, stem), (upper, pad), (forearm, pad)])
            own_mount = f"{name}_mount"
            other_mount = "right_mount" if side == 1 else "left_mount"
            self.add_pairs([(part, own_mount) for part in parts[1:]])
            self.add_pairs([(part, other_mount) for part in parts])
        self.add_pairs([(left, right) for left in arm_geoms[0] for right in arm_geoms[1]])
        self.add_pairs([("block", geom) for geom in ("floor", "table", "stand", "base",
                                                     "left_mount", "right_mount")])

    def add_pairs(self, pairs):
        for first, second in pairs:
            self.pairs.append((self.model.geom(first).id, self.model.geom(second).id,
                               f"{first} / {second}"))

    def set_gap(self, gap_mm):
        self.model.body_pos[self.table, 0] = BASE_FRONT + gap_mm / 1000 + TABLE_DEPTH / 2

    def pose(self, frame):
        extension = math.inf
        for name, side, indices, limits, wrist in self.arms:
            try:
                angles, remaining = solve_arm(frame, side)
            except ValueError as error:
                raise ValueError(f"{name} {error}") from error
            if np.any(angles < limits[:, 0] - 1e-12) or np.any(angles > limits[:, 1] + 1e-12):
                raise ValueError(f"{name} 超出示例关节限位")
            self.data.qpos[indices] = angles
            yaw, pitch, elbow = angles
            # Cancel the preceding pitch and yaw so the pad faces the block with Z up.
            pitch_quat = np.empty(4)
            yaw_quat = np.empty(4)
            mujoco.mju_axisAngle2Quat(pitch_quat, np.array([0., 1., 0.]), pitch + elbow)
            mujoco.mju_axisAngle2Quat(yaw_quat, np.array([0., 0., 1.]), -side * math.pi / 2 - yaw)
            mujoco.mju_mulQuat(self.data.qpos[wrist:wrist + 4], pitch_quat, yaw_quat)
            extension = min(extension, remaining)
        self.data.mocap_pos[self.block] = frame.center
        mujoco.mj_kinematics(self.model, self.data)
        return extension

    def collision(self, pairs):
        for first, second, label in pairs:
            distance = mujoco.mj_geomDistance(self.model, self.data, first, second, 0.001, None)
            if distance < -PENETRATION_TOLERANCE:
                return f"{label} 穿透 {-distance * 1000:.2f} mm"
        return ""

    def evaluate(self, gap_mm):
        self.set_gap(gap_mm)
        mujoco.mj_kinematics(self.model, self.data)
        reason = self.collision(self.pairs[:self.structure_pair_count])
        if reason:
            return Result(gap_mm, "工位布置", reason)
        extension = math.inf
        for frame in carry_frames(gap_mm):
            try:
                extension = min(extension, self.pose(frame))
            except ValueError as error:
                return Result(gap_mm, frame.stage, str(error))
            reason = self.collision(self.pairs[self.structure_pair_count:])
            if reason:
                return Result(gap_mm, frame.stage, reason)
        return Result(gap_mm, "完成", extension_mm=extension * 1000)


def configure_camera(camera):
    camera.lookat[:] = (0.405, 0.0, 0.41)
    camera.distance = 2.10
    camera.azimuth = 132
    camera.elevation = -30


def preview(cell, gap_mm):
    from mujoco import viewer

    cell.set_gap(gap_mm)
    frames = list(carry_frames(gap_mm))
    cell.pose(frames[0])
    mujoco.mj_forward(cell.model, cell.data)
    with viewer.launch_passive(cell.model, cell.data, show_left_ui=False,
                               show_right_ui=False) as window:
        with window.lock():
            configure_camera(window.cam)
        while window.is_running():
            for frame in frames:
                if not window.is_running():
                    return
                with window.lock():
                    cell.pose(frame)
                    mujoco.mj_forward(cell.model, cell.data)
                window.sync()
                time.sleep(0.027)
            time.sleep(0.6)


def main():
    parser = argparse.ArgumentParser(description="独立惰性测试块的双臂搬运距离扫描")
    parser.add_argument("--min-gap-mm", type=int, default=0, help="扫描起点，单位 mm")
    parser.add_argument("--max-gap-mm", type=int, default=450, help="扫描终点，单位 mm")
    parser.add_argument("--step-mm", type=int, default=1, help="扫描间隔，单位 mm")
    parser.add_argument("--preview", action="store_true", help="循环播放最远通过位置")
    parser.add_argument("--gap-mm", type=int, help="单独验证这个停车距离，供余量比较或回放")
    args = parser.parse_args()
    if not 0 <= args.min_gap_mm <= args.max_gap_mm or args.step_mm < 1:
        parser.error("扫描范围必须非负且顺序正确，步长至少为 1 mm。")
    if args.gap_mm is not None and args.gap_mm < 0:
        parser.error("停车距离必须非负。")

    cell = Workcell()
    gaps = sorted(set(range(args.min_gap_mm, args.max_gap_mm + 1, args.step_mm)) | {args.max_gap_mm})
    results = [cell.evaluate(gap) for gap in gaps]
    passing = [result for result in results if result.passed]
    print(f"停车扫描 {gaps[0]} 至 {gaps[-1]} mm，步长 {args.step_mm} mm；"
          f"路径增量不超过 {PATH_STEP * 1000:g} mm。", flush=True)
    print(f"通过 {len(passing)} / {len(results)} 个采样位置。", flush=True)
    maximum = passing[-1] if passing else None
    if maximum:
        print(f"首个通过 {passing[0].gap_mm} mm。", flush=True)
        print(f"最远通过 {maximum.gap_mm} mm，路径中最小腕点伸展余量 "
              f"{maximum.extension_mm:.2f} mm。", flush=True)
        next_result = next((item for item in results if item.gap_mm > maximum.gap_mm), None)
        if next_result:
            print(f"下一采样 {next_result.gap_mm} mm，{next_result.stage}，{next_result.reason}。", flush=True)
        else:
            print("最远通过点达到扫描上限。", flush=True)
    selected = maximum
    if args.gap_mm is not None:
        selected = cell.evaluate(args.gap_mm)
        if selected.passed:
            print(f"指定距离 {selected.gap_mm} mm 通过，路径中最小腕点伸展余量 "
                  f"{selected.extension_mm:.2f} mm。", flush=True)
            if maximum and selected.gap_mm <= maximum.gap_mm:
                print(f"比扫描最远通过点少 {maximum.gap_mm - selected.gap_mm} mm。", flush=True)
        else:
            print(f"指定距离 {selected.gap_mm} mm，{selected.stage}，{selected.reason}。", flush=True)
    if args.preview and selected and selected.passed:
        preview(cell, selected.gap_mm)


if __name__ == "__main__":
    main()
