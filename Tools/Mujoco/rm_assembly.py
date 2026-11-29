"""Offline geometric dry-fit of the RoboMaster dual-arm assembly sequence."""

import argparse
from dataclasses import dataclass
from itertools import product
import math
from pathlib import Path
import time

import mujoco
import numpy as np

from rm_assembly_clearance import Clearance, ClearanceResult
from rm_assembly_ik import ArmIK
from rm_assembly_scene import AssemblyScene


UP = np.array((0., 0., 1.))
POSITION_STEP = 0.005
ROTATION_STEP = math.radians(5)
APPROACH_OFFSET = 0.025
LIFT_PROFILES = (0.025, 0.040, 0.080, 0.120)
STAGES = {
    "layout": "工位布置",
    "turn": "云台转向工作台",
    "approach": "双手接近",
    "grasp": "卡扣对准",
    "lift": "抬离台面",
    "transfer": "搬向车身",
    "preinsert": "插入前对准",
    "insert": "沿接收座轴线平推",
    "dock": "装车终点",
    "release": "双手松开撤离",
    "recenter": "云台回正",
}
SIDES = ("左臂", "右臂")


def matrix(quaternion):
    rotation = np.empty((3, 3))
    mujoco.mju_quat2Mat(rotation.reshape(-1), quaternion)
    return rotation


@dataclass(frozen=True)
class Pose:
    xyz: np.ndarray
    quat: np.ndarray

    def shift(self, delta):
        return Pose(self.xyz + delta, self.quat)


def interpolate(start, end):
    qa, qb = start.quat, end.quat
    dot = float(np.clip(np.dot(qa, qb), -1., 1.))
    if dot < 0:
        qb, dot = -qb, -dot
    angle = math.acos(dot)
    distance = np.linalg.norm(end.xyz - start.xyz)
    count = max(1, math.ceil(max(distance / POSITION_STEP, 2 * angle / ROTATION_STEP)))
    for index in range(1, count + 1):
        if index == count:
            yield end
            continue
        fraction = index / count
        if angle < 1e-7:
            q = qa + fraction * (qb - qa)
        else:
            q = (math.sin((1 - fraction) * angle) * qa + math.sin(fraction * angle) * qb)
        yield Pose(start.xyz + fraction * (end.xyz - start.xyz), q / np.linalg.norm(q))


@dataclass(frozen=True)
class Frame:
    pose: Pose
    arms: tuple
    stage: str
    head_angle: float | None = None


@dataclass(frozen=True)
class Failure:
    stage: str
    reason: str


@dataclass(frozen=True)
class Result:
    gap_mm: int
    failure: Failure | None
    pickup: bool
    frames: tuple = ()
    lift_mm: int | None = None
    clearance_m: float | None = None
    preview_failure: Failure | None = None


class Assembly:
    def __init__(self, scene, insert_mm, *, kinematics_only=False):
        self.scene = scene
        self.model, self.data = scene.model, scene.data
        self.arms = tuple(ArmIK(self.model, site, joints)
                          for site, joints in zip(scene.tool_sites, scene.arm_joints))
        self.dock_pose = Pose(scene.installed_position, scene.installed_quaternion)
        self.preinsert_pose = self.dock_pose.shift(-scene.front * (insert_mm / 1000))
        self.set_payload(self.dock_pose)
        self.local_centers = []
        self.local_axes = []
        dock_rotation = matrix(self.dock_pose.quat)
        for name in scene.latch_sites:
            site = self.data.site(name)
            self.local_centers.append(dock_rotation.T @ (site.xpos - self.dock_pose.xyz))
            self.local_axes.append(dock_rotation.T @ site.xmat.reshape(3, 3)[:, 2])
        self.clearance = None if kinematics_only else Clearance(scene)
        self.dock_failure = None
        self.dock_candidates = None

    def set_payload(self, pose):
        self.scene.set_payload(pose.xyz, pose.quat)
        mujoco.mj_kinematics(self.model, self.data)

    def apply(self, frame):
        angle = self.scene.head_angle if frame.head_angle is None else frame.head_angle
        if self.data.qpos[self.scene.head_qpos_id] != angle:
            self.scene.set_head(angle)
        for arm, qpos in zip(self.arms, frame.arms):
            self.data.qpos[arm.qpos_ids] = qpos
        self.set_payload(frame.pose)

    def check(self, stage):
        if self.clearance is None:
            return ClearanceResult(True, "", math.inf)
        if stage == "layout":
            return self.clearance.check_layout()
        return self.clearance.check(stage)

    def target(self, pose, side, opening=0.):
        rotation = matrix(pose.quat)
        outward = rotation @ self.local_axes[side]
        center = pose.xyz + rotation @ self.local_centers[side]
        return center + opening * outward, -outward

    def axis_options(self, pose, stage):
        for arm in self.arms:
            self.data.qpos[arm.qpos_ids] = 0.
        self.set_payload(pose)
        options = []
        for index, arm in enumerate(self.arms):
            point, axis = self.target(pose, index)
            reference = arm.solve(self.data, point, axis=axis, seed=np.zeros(6))
            candidates = arm.solutions(self.data, point, axis=axis, seeds=(reference.q,),
                                       seed_count=24, max_solutions=10, random_seed=index)
            if not candidates:
                reason = (f"{SIDES[index]}未找到对准姿态，参考种子残差 "
                          f"{reference.position_error * 1000:.1f} mm / "
                          f"{math.degrees(reference.orientation_error):.1f}°")
                return (), Failure(stage, reason)
            options.append(candidates)
        indices = sorted(product(*(range(len(items)) for items in options)),
                         key=lambda pair: (max(pair), sum(pair)))
        return ((options[0][left], options[1][right]) for left, right in indices), None

    def relative_rotations(self, pose):
        rotations = []
        payload_rotation = matrix(pose.quat)
        for index, name in enumerate(self.scene.tool_sites):
            site_rotation = self.data.site(name).xmat.reshape(3, 3)
            _, axis = self.target(pose, index)
            x_axis = site_rotation[:, 0] - axis * np.dot(axis, site_rotation[:, 0])
            x_axis /= np.linalg.norm(x_axis)
            rotations.append(payload_rotation.T @ np.column_stack((x_axis, np.cross(axis, x_axis), axis)))
        return tuple(rotations)

    def step(self, previous, pose, local_rotations, stage, opening=0.):
        self.set_payload(pose)
        payload_rotation = matrix(pose.quat)
        positions = []
        for index, (arm, rotation, seed) in enumerate(zip(self.arms, local_rotations, previous.arms)):
            point, _ = self.target(pose, index, opening)
            result = arm.solve(self.data, point, rotation=payload_rotation @ rotation, seed=seed)
            if not result.converged:
                reason = (f"{SIDES[index]}未能保持卡扣相对位姿，残差 "
                          f"{result.position_error * 1000:.1f} mm / "
                          f"{math.degrees(result.orientation_error):.1f}°")
                return None, Failure(stage, reason), None
            if np.max(np.abs(result.q - seed)) > math.radians(15):
                return None, Failure(stage, f"{SIDES[index]}当前分支出现不连续的大角度变化"), None
            positions.append(result.q)
        frame = Frame(pose, tuple(positions), stage)
        self.apply(frame)
        check = self.check(stage)
        if not check.passed:
            return None, Failure(stage, check.reason), None
        return frame, None, check.margin_m

    def segment(self, previous, pose, rotations, stage, end_stage=None):
        path = list(interpolate(previous.pose, pose))
        frames = []
        margin = math.inf
        for index, target in enumerate(path):
            label = (end_stage or stage) if index == len(path) - 1 else stage
            previous, failure, distance = self.step(previous, target, rotations, label)
            if failure:
                return tuple(frames), failure, margin
            frames.append(previous)
            margin = min(margin, distance)
        return tuple(frames), None, margin

    def open_hands(self, frame, rotations, stage):
        frames = []
        margin = math.inf
        count = math.ceil(APPROACH_OFFSET / POSITION_STEP)
        for index in range(1, count + 1):
            opening = APPROACH_OFFSET * index / count
            frame, failure, distance = self.step(frame, frame.pose, rotations, stage, opening)
            if failure:
                return tuple(frames), failure, margin
            frames.append(frame)
            margin = min(margin, distance)
        return tuple(frames), None, margin

    def head_motion(self, start, end, arms, stage, table_pose=None):
        count = max(1, math.ceil(abs(end - start) / math.radians(1)))
        frames = []
        margin = math.inf
        for angle in np.linspace(start, end, count + 1):
            self.scene.set_head(angle)
            pose = table_pose if table_pose is not None else Pose(*self.scene.mounted_payload_pose())
            frame = Frame(pose, arms, stage, float(angle))
            self.apply(frame)
            check = self.check(stage)
            if not check.passed:
                reason = f"云台 {math.degrees(angle):.1f}°，{check.reason}"
                return tuple(frames), Failure(stage, reason), margin
            frames.append(frame)
            margin = min(margin, check.margin_m)
        return tuple(frames), None, margin

    def find_docks(self):
        options, fit_failure = self.axis_options(self.dock_pose, "dock")
        if fit_failure:
            self.dock_failure = fit_failure
            return ()
        candidates = []
        for pair in options:
            dock = Frame(self.dock_pose, tuple(item.q for item in pair), "dock")
            self.apply(dock)
            check = self.check("dock")
            if not check.passed:
                if self.dock_failure is None:
                    self.dock_failure = Failure("dock", check.reason)
                continue
            rotations = self.relative_rotations(self.dock_pose)
            insertion, failure, margin = self.segment(dock, self.preinsert_pose, rotations,
                                                      "insert", "preinsert")
            if failure:
                self.dock_failure = failure
                continue
            release, failure, release_margin = self.open_hands(dock, rotations, "release")
            if failure:
                self.dock_failure = failure
                continue
            returned, failure, return_margin = self.head_motion(
                self.scene.head_angle, self.scene.head_reference, release[-1].arms, "recenter")
            if failure:
                self.dock_failure = failure
                continue
            candidates.append(((dock,) + insertion, release + returned[1:], rotations,
                               min(check.margin_m, margin, release_margin, return_margin)))
            if len(candidates) == 12:
                break
        return tuple(candidates)

    def forward_prefix(self, grasp, rotations, lift):
        waypoints = ((grasp.pose.shift(lift * UP), "lift", None),
                     (self.preinsert_pose.shift(lift * UP), "transfer", None),
                     (self.preinsert_pose, "preinsert", None),
                     (self.dock_pose, "insert", "dock"))
        frames = [grasp]
        for target, stage, end_stage in waypoints:
            path, failure, _ = self.segment(frames[-1], target, rotations, stage, end_stage)
            frames.extend(path)
            if failure:
                return tuple(frames[1:]), failure
        released, failure, _ = self.open_hands(frames[-1], rotations, "release")
        frames.extend(released)
        if failure:
            return tuple(frames[1:]), failure
        returned, failure, _ = self.head_motion(self.scene.head_angle, self.scene.head_reference,
                                               frames[-1].arms, "recenter")
        return tuple(frames[1:]) + returned[1:], failure

    def check_pickup(self, pose, extend):
        options, fit_failure = self.axis_options(pose, "grasp")
        if fit_failure:
            return (), fit_failure
        first_failure = None
        best = ()
        best_stop = None
        tried = 0
        for pair in options:
            grasp = Frame(pose, tuple(item.q for item in pair), "grasp")
            self.apply(grasp)
            check = self.check("grasp")
            if check.passed:
                rotations = self.relative_rotations(pose)
                opened, failure, _ = self.open_hands(grasp, rotations, "approach")
                if not failure:
                    picked = tuple(reversed((grasp,) + opened))
                    if not extend:
                        return picked, None
                    for lift in LIFT_PROFILES:
                        self.apply(grasp)
                        path, stop = self.forward_prefix(grasp, rotations, lift)
                        candidate = picked + path
                        if stop is None:
                            return candidate, None
                        if preview_progress(candidate) > preview_progress(best):
                            best, best_stop = candidate, stop
                    tried += 1
                    if tried >= 6:
                        break
            else:
                failure = Failure("grasp", check.reason)
            if first_failure is None:
                first_failure = failure
        return (best, best_stop) if best else ((), first_failure)

    def evaluate(self, gap_mm, *, extend_partial=False):
        self.scene.set_head(self.scene.head_reference)
        self.scene.set_gap(gap_mm)
        mujoco.mj_kinematics(self.model, self.data)
        check = self.check("layout")
        if not check.passed:
            return Result(gap_mm, Failure("layout", check.reason), False)
        pickup = Pose(*self.scene.pickup_pose(gap_mm))
        arms = tuple(np.zeros_like(self.data.qpos[arm.qpos_ids]) for arm in self.arms)
        turning, failure, _ = self.head_motion(self.scene.head_reference, self.scene.head_angle,
                                               arms, "turn", pickup)
        if failure:
            return Result(gap_mm, failure, False, turning)
        if self.dock_candidates is None:
            # Solve fixed insertion and return candidates with the table parked away.
            # Every reused frame is checked again at the requested parking distance.
            self.scene.set_gap(5000)
            self.dock_candidates = self.find_docks()
            self.scene.set_gap(gap_mm)
        best_failure = self.dock_failure
        best_progress = -1
        for insertion, release, rotations, margin in self.dock_candidates:
            for frame in (*insertion, *release):
                self.apply(frame)
                check = self.check(frame.stage)
                if not check.passed:
                    best_failure = Failure(frame.stage, check.reason)
                    break
                margin = min(margin, check.margin_m)
            else:
                for lift in LIFT_PROFILES:
                    over_dock = self.preinsert_pose.shift(lift * UP)
                    over_pick = pickup.shift(lift * UP)
                    waypoints = ((over_dock, "preinsert", None), (over_pick, "transfer", None),
                                 (pickup, "lift", "grasp"))
                    frames = list(insertion)
                    clearance = margin
                    for index, (waypoint, stage, end_stage) in enumerate(waypoints):
                        path, failure, distance = self.segment(frames[-1], waypoint, rotations,
                                                               stage, end_stage)
                        if failure:
                            if index > best_progress:
                                best_failure, best_progress = failure, index
                            break
                        frames.extend(path)
                        clearance = min(clearance, distance)
                    else:
                        opened, failure, distance = self.open_hands(frames[-1], rotations, "approach")
                        if not failure:
                            frames.extend(opened)
                            return Result(gap_mm, None, True, tuple(reversed(frames)) + release,
                                          round(lift * 1000), min(clearance, distance))
                        best_failure, best_progress = failure, len(waypoints)
        self.scene.set_head(self.scene.head_angle)
        picked, pickup_failure = self.check_pickup(pickup, extend_partial)
        if not picked:
            return Result(gap_mm, pickup_failure or Failure("grasp", "未找到取件姿态"), False, turning)
        if extend_partial and pickup_failure is None:
            clearance = math.inf
            for frame in picked:
                self.apply(frame)
                clearance = min(clearance, self.check(frame.stage).margin_m)
            return Result(gap_mm, None, True, picked, clearance_m=clearance)
        return Result(gap_mm, best_failure or pickup_failure or Failure("insert", "未找到完整连续路径"),
                      True, picked, preview_failure=pickup_failure)


def preview_progress(frames):
    if not frames:
        return -1, 0
    stage = frames[-1].stage
    return tuple(STAGES).index(stage), sum(frame.stage == stage for frame in frames)


def preview(assembly, result):
    from mujoco import viewer

    assembly.scene.set_gap(result.gap_mm)
    assembly.apply(result.frames[0])
    mujoco.mj_forward(assembly.model, assembly.data)
    with viewer.launch_passive(assembly.model, assembly.data, show_left_ui=False,
                               show_right_ui=False) as window:
        with window.lock():
            center = assembly.scene.front * .29
            window.cam.lookat[:] = (center[0], center[1], .19)
            window.cam.distance = 2.10
            window.cam.azimuth = -5
            window.cam.elevation = -23
        blocked = result.preview_failure or result.failure
        while window.is_running():
            for index, frame in enumerate(result.frames):
                if not window.is_running():
                    return
                with window.lock():
                    assembly.apply(frame)
                    mujoco.mj_forward(assembly.model, assembly.data)
                last = index == len(result.frames) - 1
                status = f"Stopped: {blocked.stage}" if blocked and last else "Checked CAD sample"
                window.set_texts((mujoco.mjtFontScale.mjFONTSCALE_150,
                                  mujoco.mjtGridPos.mjGRID_TOPLEFT, status,
                                  f"{result.gap_mm} mm / {frame.stage}"))
                window.sync()
                time.sleep(0.033)
            time.sleep(0.65)


def describe(result):
    if result.failure:
        status = "取件对准通过" if result.pickup else "取件对准未通过"
        description = f"{result.gap_mm} mm · {status} · {STAGES[result.failure.stage]} · {result.failure.reason}"
        if result.preview_failure:
            stop = result.preview_failure
            description += f"\n  已验证前缀停在{STAGES[stop.stage]}：{stop.reason}"
        return description
    lift = f" · 抬升方案偏置 {result.lift_mm} mm" if result.lift_mm is not None else ""
    if not math.isfinite(result.clearance_m):
        return f"{result.gap_mm} mm · 全程运动学通过{lift} · 净空未检查"
    return (f"{result.gap_mm} mm · 完成装车及云台回正{lift} · "
            f"检查对最小净空 {result.clearance_m * 1000:.1f} mm")


def scan(assembly, gaps, *, refine, extend_partial=False):
    def evaluate(result_gap):
        result = assembly.evaluate(result_gap, extend_partial=extend_partial)
        print(describe(result), flush=True)
        return result

    results = {gap: evaluate(gap) for gap in gaps}
    if refine:
        extra = set()
        for passed in (lambda r: r.failure is None, lambda r: r.pickup):
            best = max((r.gap_mm for r in results.values() if passed(r)), default=None)
            if best is not None:
                next_gap = next((gap for gap in gaps if gap > best), best)
                extra.update(range(best + 1, next_gap))
        if extra:
            print("靠近最远通过点的区间按 1 mm 补扫。", flush=True)
        for gap in sorted(extra):
            results[gap] = evaluate(gap)
    return [results[gap] for gap in sorted(results)]


def main():
    downloads = Path.home() / "Downloads"
    parser = argparse.ArgumentParser(description="RoboMaster 双臂取件与水平装车离线仿真")
    parser.add_argument("--new-model", type=Path, default=downloads / "urdf (1)/urdf/总装_简装.xml")
    parser.add_argument("--old-model", type=Path, default=downloads / "urdf/urdf/总装_简装.xml")
    parser.add_argument("--min-gap-mm", type=int, default=0)
    parser.add_argument("--max-gap-mm", type=int, default=160)
    parser.add_argument("--step-mm", type=int, default=10)
    parser.add_argument("--insert-mm", type=int, default=50, help="从预对准位置往车头的水平推进距离")
    parser.add_argument("--gap-mm", type=int, help="只检查这个停车距离")
    parser.add_argument("--preview", action="store_true", help="播放通过碰撞检查的轨迹或前缀")
    parser.add_argument("--kinematics-only", action="store_true", help="仅计算臂展，不回放未做碰撞检查的轨迹")
    args = parser.parse_args()
    if not 0 <= args.min_gap_mm <= args.max_gap_mm or args.step_mm <= 0 or args.insert_mm <= 0:
        parser.error("扫描范围须非负且顺序正确，步长和插入行程须为正。")
    if args.gap_mm is not None and args.gap_mm < 0:
        parser.error("停车距离须为非负数。")

    print(f"沿接收座轴线推进 {args.insert_mm} mm，轨迹线位移采样增量最多 {POSITION_STEP * 1000:g} mm。",
          flush=True)
    if args.kinematics_only:
        print("运动学检查模式，碰撞及装配净空没有验证。", flush=True)
    try:
        scene = AssemblyScene(args.new_model, args.old_model)
    except (OSError, ValueError) as error:
        parser.exit(2, f"场景加载失败：{error}\n")
    assembly = Assembly(scene, args.insert_mm, kinematics_only=args.kinematics_only)
    print(f"右前轮组外廓靠台为 0 mm，云台目标角 {math.degrees(scene.head_angle):.2f}°。", flush=True)
    gaps = ([args.gap_mm] if args.gap_mm is not None else
            sorted(set(range(args.min_gap_mm, args.max_gap_mm + 1, args.step_mm)) | {args.max_gap_mm}))
    results = scan(assembly, gaps, refine=args.gap_mm is None and args.step_mm > 1,
                   extend_partial=args.gap_mm is not None and not args.kinematics_only)
    passing = [result for result in results if result.failure is None]
    picked = [result for result in results if result.pickup]
    selected = passing[-1] if passing else max((r for r in results if r.frames),
                                                key=lambda r: preview_progress(r.frames), default=None)
    if passing:
        qualifier = "全程运动学通过" if args.kinematics_only else "完成取件到装车"
        print(f"本轮最远{qualifier}的采样位置为 {selected.gap_mm} mm。", flush=True)
    else:
        print("本轮采样范围内未验证通过完整装车流程。", flush=True)
        if picked:
            print(f"通过取件对准的最远采样位置为 {picked[-1].gap_mm} mm。", flush=True)
    if args.preview and args.kinematics_only:
        print("运动学诊断不进入模型回放。", flush=True)
    if args.preview and selected and not args.kinematics_only:
        if args.gap_mm is None and selected.pickup and selected.failure:
            selected = assembly.evaluate(selected.gap_mm, extend_partial=True)
            print(describe(selected), flush=True)
        preview(assembly, selected)


if __name__ == "__main__":
    main()
