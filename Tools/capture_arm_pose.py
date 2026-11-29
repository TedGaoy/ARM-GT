"""Summarize SC2 capture logs. Never writes motor commands or live targets."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import statistics

ROOT = Path(__file__).resolve().parents[1]
HEADER = re.compile(r"^SC2 capture seq=(\d+) ms=(\d+) mode=DISABLED on=([0-9A-Fa-f]+) valid=([0-9A-Fa-f]+) set=([0-9A-Fa-f]+) ")
JOINT = re.compile(r"^J([1-6]) id=([1-6]) on=1 v=1 mdeg=(-?\d+) mrpm=(-?\d+) mNm=(-?\d+) age=(\d+)\s*$")


def parse_snapshots(text):
    accepted = []
    current = None
    for line in text.splitlines():
        if line.startswith("SC"):
            match = HEADER.match(line)
            current = None
            if match and all(int(v, 16) == 0x3f for v in match.groups()[2:]):
                current = {"seq": int(match[1]), "ms": int(match[2]), "joints": {}}
            continue
        if current is None:
            continue
        if line.startswith("J"):
            match = JOINT.match(line)
            if not match or match[1] != match[2] or int(match[6]) > 60:
                current = None
                continue
            joint_id = int(match[1])
            if joint_id in current["joints"]:
                current = None
                continue
            current["joints"][joint_id] = tuple(int(match[k]) for k in (3, 4, 5, 6))
            if len(current["joints"]) == 6:
                accepted.append(current)
                current = None
    return accepted


def summarize(text, kind):
    frames = parse_snapshots(text)
    if len(frames) < 5:
        raise ValueError("Need at least five complete valid SC2 capture snapshots")
    # Do not blend rebooted streams, repeated snapshots or reordered packets.
    seen = set()
    for index, frame in enumerate(frames):
        if frame["seq"] in seen:
            raise ValueError("Duplicate snapshot sequence")
        seen.add(frame["seq"])
        if index:
            for field in ("seq", "ms"):
                delta = (frame[field]-frames[index-1][field]) & 0xffffffff
                if delta == 0 or delta >= 0x80000000:
                    raise ValueError("Reboot or non-monotonic capture; use one continuous recording")
    joints = []
    for joint_id in range(1, 7):
        samples = [f["joints"][joint_id] for f in frames]
        angles = [x[0]/1000 for x in samples]
        joints.append({"can_id": joint_id, "native_angle_deg": statistics.median(angles),
                       "min_deg": min(angles), "max_deg": max(angles),
                       "spread_deg": max(angles)-min(angles),
                       "max_abs_speed_rpm": max(abs(x[1]) for x in samples)/1000,
                       "max_feedback_age_ms": max(x[3] for x in samples)})
    return {"schema_version": 1, "kind": kind, "unit": "deg",
            "coordinate_frame": "dr_motor_native_absolute_angle",
            "capture_motion_enabled": False, "approved_for_motion": False,
            "model_alignment_confirmed": False,
            "urdf_sha256": hashlib.sha256((ROOT/"Docs/Models/zongzhuang_2.urdf").read_bytes()).hexdigest(),
            "complete_samples": len(frames), "first_device_ms": frames[0]["ms"],
            "last_device_ms": frames[-1]["ms"],
            "max_sample_gap_ms": max((b["ms"]-a["ms"]) & 0xffffffff
                                     for a, b in zip(frames, frames[1:])),
            "j6_return_policy": "nearest_equivalent_once", "joints": joints}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    parser.add_argument("--kind", choices=("reference", "standby"), required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    output = args.output.resolve()
    if output == args.input.resolve() or output.is_relative_to(ROOT/"Config"):
        parser.error("Write a separate capture record, never overwrite a log or live configuration")
    result = summarize(args.input.read_text(encoding="utf-8-sig"), args.kind)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+"\n", encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
