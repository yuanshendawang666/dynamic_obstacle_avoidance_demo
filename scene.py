"""Build a small static-obstacle room from the external Menagerie A1 model."""
from __future__ import annotations

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

JOINTS = [f"{leg}_{joint}_joint" for leg in ("FL", "FR", "RL", "RR")
          for joint in ("hip", "thigh", "calf")]
BOUNDS = (-3.2, 3.2, -2.2, 2.2)
START = (-2.25, 0.)
GOAL = (2.25, 0.)


def make_model(asset: Path, obstacle_y=0., obstacle_half_width=.48, no_obstacle=False, moving_obstacle=None):
    import mujoco

    asset = Path(asset).resolve()
    root = ET.parse(asset).getroot()
    compiler = root.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(root, "compiler")
    compiler.set("meshdir", str(asset.parent/"assets"))
    compiler.set("texturedir", str(asset.parent/"assets"))
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.attrib.update(timestep=".002", integrator="implicitfast", cone="elliptic", iterations="60")
    for tag in ("actuator", "keyframe"):
        element = root.find(tag)
        if element is not None:
            root.remove(element)
    # Group 1: every robot geom, excluded from virtual lidar.
    for geom in root.iter("geom"):
        geom.set("group", "1")
    actuators = ET.SubElement(root, "actuator")
    for joint in JOINTS:
        ET.SubElement(actuators, "motor", joint=joint, ctrlrange="-33.5 33.5")
    visual = root.find("visual")
    if visual is None:
        visual = ET.SubElement(root, "visual")
    global_ = visual.find("global")
    if global_ is None:
        global_ = ET.SubElement(visual, "global")
    global_.attrib.update(offwidth="960", offheight="640")
    world = root.find("worldbody")

    def geom(name, kind, pos, size, color, **extra):
        return ET.SubElement(world, "geom", name=name, type=kind, pos=pos,
                             size=size, rgba=color, group="0", **extra)
    geom("floor", "plane", "0 0 0", "4 3 .1", ".75 .79 .82 1", friction="1 .01 .001")
    geom("wall_left", "box", "-3.23 0 .35", ".03 2.23 .35", ".41 .48 .54 1")
    geom("wall_right", "box", "3.23 0 .35", ".03 2.23 .35", ".41 .48 .54 1")
    geom("wall_top", "box", "0 2.23 .35", "3.26 .03 .35", ".48 .54 .60 1")
    geom("wall_bottom", "box", "0 -2.23 .35", "3.26 .03 .35", ".48 .54 .60 1")
    if not no_obstacle:
        geom("obstacle_box", "box", f"0 {obstacle_y} .30",
             f".42 {obstacle_half_width} .30", ".90 .45 .16 1",
             friction="1 .01 .001")
    if moving_obstacle is not None:
        from dynamic_control import CrossingMotion
        motion = CrossingMotion(**moving_obstacle)
        body = ET.SubElement(world, "body", name="crossing_body", mocap="true",
                             pos=" ".join(map(str,motion.position(0.))))
        ET.SubElement(body, "geom", name="obstacle_dynamic", type="box", group="0",
                      size=f"{motion.half_x} {motion.half_y} {motion.half_z}",
                      rgba=".95 .28 .12 1", contype="1", conaffinity="1",
                      friction="1 .01 .001")
    for name, xy, color in (("start_marker", START, ".19 .52 .91 .8"),
                             ("goal_marker", GOAL, ".16 .80 .45 .9")):
        marker = geom(name, "cylinder", f"{xy[0]} {xy[1]} .004",
                      ".19 .004", color, contype="0", conaffinity="0")
        marker.set("group", "3")
    ET.SubElement(world, "light", pos="-1 -1 4", dir=".1 .2 -1",
                  directional="true", diffuse=".8 .8 .8")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def cast_lidar(model, data, yaw, count=240, max_range=6.0):
    """Horizontal simulator rays emulate a 360-degree range sensor.

    The pose is simulator truth (G0 localization baseline). Only ranges, not
    obstacle names, dimensions or transforms, are passed to the mapper.
    """
    import mujoco

    bearings = np.linspace(-np.pi, np.pi, count, endpoint=False)
    point = np.r_[data.qpos[:2], .27].astype(np.float64)
    groups = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
    distances = np.full(count, max_range)
    hit = np.zeros(1, dtype=np.int32)
    for i, angle in enumerate(bearings+yaw):
        direction = np.array([np.cos(angle), np.sin(angle), 0.], dtype=np.float64)
        distance = mujoco.mj_ray(model, data, point, direction, groups, True, -1, hit)
        if 0 < distance < max_range:
            distances[i] = distance
    return bearings, distances
