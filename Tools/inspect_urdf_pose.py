"""Export model-frame transforms for an explicit URDF pose; no hardware mapping."""
import argparse
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET

from import_urdf_gravity import ROOT, load, mm, mv, rpy, vec, axis_rotation


def inspect(source, angles):
    chain, _ = load(source)
    robot = ET.parse(source).getroot()
    rotation, position = rpy([0, 0, 0]), [0.0, 0.0, 0.0]
    links = []
    joints = []
    for i in range(7):
        if i:
            xyz, fixed, axis, _, _ = chain[i-1]
            position = [a+b for a, b in zip(position, mv(rotation, xyz))]
            fixed_world = mm(rotation, fixed)
            joints.append({"id": i, "origin_m": position,
                           "axis_base": mv(fixed_world, axis)})
            rotation = mm(fixed_world, axis_rotation(axis, angles[i-1]))
        name = "base_link" if i == 0 else f"link_{i}"
        visual = robot.find(f"./link[@name='{name}']/visual")
        origin = visual.find("origin")
        mesh = visual.find("geometry/mesh")
        assert vec(mesh.get("scale", "1 1 1")) == [1, 1, 1]
        visual_xyz = mv(rotation, vec(origin.get("xyz")))
        links.append({"name": name, "mesh": mesh.get("filename"),
                      "rotation": mm(rotation, rpy(vec(origin.get("rpy")))),
                      "position_m": [a+b for a, b in zip(position, visual_xyz)]})
    return {"urdf_sha256": hashlib.sha256(source.read_bytes()).hexdigest(),
            "q_rad": angles, "frame": "URDF base_link",
            "hardware_alignment_confirmed": False, "links": links, "joints": joints}


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--urdf", type=Path, default=ROOT/"Docs/Models/zongzhuang_2.urdf")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = inspect(args.urdf, [0.0]*6)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2)+"\n", encoding="utf-8")
    for joint in result["joints"]:
        print(f"J{joint['id']} origin_mm={[round(x*1000,4) for x in joint['origin_m']]}")
