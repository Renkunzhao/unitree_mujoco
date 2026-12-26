#!/usr/bin/env python3
"""Generate the simulator's ``go2/go2.xml`` from the shared ``legged_models`` repository.

``legged_models`` holds the geometry, masses and motor data but no simulator interface. This adds
the joint friction from ``params.yaml``, the actuators, the depth camera, and the sensors read by
the ROS 2 bridge.

The file is not tracked by git; every build runs this script. To run it by hand:

    python3 build_from_legged_models.py [path to legged_models]

Without a path it uses $LEGGED_MODELS_DIR, then a ``legged_models`` folder next to this repository
or next to one of its parent folders.
"""

import argparse
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
LEGS = ("FR", "FL", "RR", "RL")  # motor order of /lowcmd and /lowstate
CLASSES = {"hip": "abduction", "thigh": "hip", "calf": "knee"}
START_POSITION = "0 0 1"  # clear of a bed surface when a scene opens
# Contact of the feet only: 0.01 s instead of MuJoCo's default 0.02 s.
FOOT_CONTACT = {"solref": "0.01 1", "solimp": "0.9 0.99 0.001 0.5 2"}


def find_models(path: Path | None) -> Path:
    if path is None and os.environ.get("LEGGED_MODELS_DIR"):
        path = Path(os.environ["LEGGED_MODELS_DIR"])
    candidates = [path] if path else [parent / "legged_models" for parent in HERE.parents[1:]]
    for candidate in candidates:
        if (candidate.expanduser() / "unitree_go2" / "params.yaml").is_file():
            return candidate.expanduser().resolve()
    raise SystemExit(f"legged_models not found in: {', '.join(map(str, candidates))}\n"
                     "Clone https://github.com/Renkunzhao/legged_models or set LEGGED_MODELS_DIR.")


def build_go2(models: Path) -> str:
    source = models / "unitree_go2"
    params = yaml.safe_load((source / "params.yaml").read_text())
    root = ET.parse(source / "xml" / "go2.xml").getroot()
    root.find("compiler").set("meshdir", str(source / "meshes"))
    base = root.find(".//body[@name='base_link']")
    base.set("pos", START_POSITION)
    # Placeholders: depth_camera.cc sets the pose and lens from the robot profile.
    ET.SubElement(base, "camera", name="front_depth_camera", mode="fixed", resolution="1 1")
    ET.SubElement(base, "geom", name="front_depth_camera_visual", type="box", size="0.0125 0.045 0.0125",
                  contype="0", conaffinity="0", group="1", rgba="0 0 0 0")
    root.find(".//default[@class='foot']/geom").attrib.update(FOOT_CONTACT)

    for name, joint in params["joints"].items():
        motor = params["motors"][joint["motor"]]
        for leg in LEGS:
            node = root.find(f".//joint[@name='{leg}_{name}_joint']")
            node.set("damping", str(motor["friction_viscous"]))
            node.set("frictionloss", str(motor["friction_static"]))

    for leg in LEGS:
        foot = root.find(f".//body[@name='{leg}_foot']")
        geom = foot.find(f"geom[@name='{leg}_foot_collision']")
        geom.set("name", leg)
        ET.SubElement(foot, "site", name=f"{leg}_site", type="sphere", size="0.025",
                      pos=geom.get("pos"), rgba="1 0 0 1")
        ET.SubElement(foot, "site", name=f"{leg}_force", type="sphere", size="0.017")

    actuator = ET.SubElement(root, "actuator")
    joints = [(leg, name) for leg in LEGS for name in CLASSES]
    for leg, name in joints:
        effort = params["joints"][name]["effort"]
        ET.SubElement(actuator, "motor", name=f"{leg}_{name}", joint=f"{leg}_{name}_joint",
                      ctrlrange=f"-{effort} {effort}")

    # The bridge reads the first 36 values by position and the rest by name.
    sensor = ET.SubElement(root, "sensor")
    for kind, suffix, extra in (("jointpos", "pos", {}), ("jointvel", "vel", {}),
                                ("jointactuatorfrc", "torque", {"noise": "0.01"})):
        for leg, name in joints:
            ET.SubElement(sensor, kind, name=f"{leg}_{name}_{suffix}",
                          joint=f"{leg}_{name}_joint", **extra)
    ET.SubElement(sensor, "framequat", name="imu_quat", objtype="site", objname="imu")
    ET.SubElement(sensor, "gyro", name="imu_gyro", site="imu")
    ET.SubElement(sensor, "accelerometer", name="imu_acc", site="imu")
    ET.SubElement(sensor, "framepos", name="frame_pos", objtype="xbody", objname="base_link")
    ET.SubElement(sensor, "framelinvel", name="frame_vel", objtype="xbody", objname="base_link")
    for kind, name, attributes in (
        ("touch", "touch", {"site": "{}_site"}),
        ("force", "grf", {"site": "{}_force"}),
        ("framequat", "quat", {"objtype": "site", "objname": "{}_force"}),
        ("framepos", "pos", {"objtype": "site", "objname": "{}_site"}),
        ("framelinvel", "linvel", {"objtype": "site", "objname": "{}_site"}),
        ("contact", "contact", {"geom1": "{}", "data": "force", "reduce": "netforce"}),
    ):
        for leg in LEGS:
            ET.SubElement(sensor, kind, name=f"{leg}_{name}",
                          **{key: value.format(leg) for key, value in attributes.items()})

    ET.indent(root)
    def git(*command: str) -> str:
        return subprocess.run(["git", "-C", str(models), *command, "--", "unitree_go2"],
                              check=True, capture_output=True, text=True).stdout.strip()

    commit = git("log", "-1", "--format=%h") + ("-dirty" if git("status", "--porcelain") else "")
    header = (f"<!-- Generated by build_from_legged_models.py from legged_models {commit}."
              " Do not edit. -->\n")
    return header + ET.tostring(root, encoding="unicode") + "\n"


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    parser.add_argument("legged_models", type=Path, nargs="?")
    parser.add_argument("--out", type=Path, default=HERE / "go2" / "go2.xml", help="output file")
    args = parser.parse_args()
    models = find_models(args.legged_models)
    text = build_go2(models)
    if not args.out.exists() or args.out.read_text() != text:
        args.out.write_text(text)
        print(f"{args.out} generated from {models}")


if __name__ == "__main__":
    main()
