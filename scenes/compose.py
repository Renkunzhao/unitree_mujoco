"""Put a robot, and optionally a bed, into a scene. Same rules as simulate/src/scene_builder.h.

    from compose import compose
    model = mujoco.MjModel.from_xml_string(compose("robots/go2/go2.xml", "scenes/flat.xml"))
"""

import re
from pathlib import Path

BED_MARKER = "<!-- BED: replaced by the --bed file -->"


def compose(robot_xml, scene_xml, bed_xml=None) -> str:
    robot_xml, scene_xml = Path(robot_xml).resolve(), Path(scene_xml).resolve()
    robot = re.sub(r'(\bmeshdir=")([^/"][^"]*")', rf"\g<1>{robot_xml.parent}/\g<2>", robot_xml.read_text())
    robot = robot[robot.index(">", robot.index("<mujoco")) + 1 : robot.rindex("</mujoco>")]
    scene = re.sub(r'(<(?:include|hfield)\b[^>]*\bfile=")([^/"][^"]*")', rf"\g<1>{scene_xml.parent}/\g<2>",
                   scene_xml.read_text())
    if (BED_MARKER in scene) != (bed_xml is not None):
        raise ValueError(f"{scene_xml.name} {'needs' if bed_xml is None else 'takes no'} bed")
    if bed_xml is not None:
        scene = scene.replace(BED_MARKER, f'<include file="{Path(bed_xml).resolve()}"/>')
    start = scene.index(">", scene.index("<mujoco")) + 1
    return scene[:start] + robot + scene[start:]
