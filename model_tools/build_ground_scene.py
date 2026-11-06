"""Build a free-base scene with separate, simple ground-contact geometry."""
import copy
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from calibrate_mass import ROOT, TARGET, load_model, rotation
from joint_constraints import apply_passive_joint_correction
from motor_convention import apply_motor_directions

GROUND_TARGET = ROOT / "robot.ground-scene.xml"
HIP_NAMES = ["1腿大腿_joint", "2腿大腿_joint", "3大腿_joint", "4大腿_joint"]
WHEEL_NAMES = ["1腿轮_joint", "2腿轮_joint"]


def format_vec(v):
    return " ".join(f"{x:.10g}" for x in v)


def prepare():
    root = ET.fromstring(TARGET.read_text(encoding="utf-8"))
    apply_passive_joint_correction(root)
    apply_motor_directions(root)
    original = copy.deepcopy(root)
    base_model = load_model(ET.tostring(root, encoding="unicode"), ROOT)
    base_data = mujoco.MjData(base_model)
    mujoco.mj_forward(base_model, base_data)
    import json
    parts = {p["part_id"]: p for p in json.loads((ROOT / "parts.json").read_text(encoding="utf-8"))["parts"]}
    # CAD meshes are visual assets here; their convex hulls are not contact shapes.
    for geom in root.findall(".//body/geom"):
        geom.set("contype", "0")
        geom.set("conaffinity", "0")
        geom.set("group", "1")
    root.set("model", "wheelleg_free_base_ground_scene")
    ET.SubElement(root, "option", {"timestep": "0.001", "integrator": "implicitfast",
                                   "iterations": "100", "tolerance": "1e-9", "gravity": "0 0 -9.81"})
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", {"offwidth": "960", "offheight": "720"})
    ET.SubElement(visual, "headlight", {"ambient": "0.5 0.5 0.5", "diffuse": "0.6 0.6 0.6"})
    asset = root.find("asset")
    ET.SubElement(asset, "texture", {"name": "floor_texture", "type": "2d", "builtin": "checker",
                                     "width": "256", "height": "256", "rgb1": "0.22 0.25 0.28", "rgb2": "0.3 0.33 0.36"})
    ET.SubElement(asset, "material", {"name": "floor_material", "texture": "floor_texture", "texrepeat": "10 10"})
    world = root.find("worldbody")
    ET.SubElement(world, "light", {"name": "scene_light", "pos": "0 -1 2", "dir": "0 0 -1", "diffuse": "0.7 0.7 0.7"})
    ET.SubElement(world, "geom", {"name": "ground", "type": "plane", "size": "2 2 0.05", "pos": "0 0 0",
                                   "material": "floor_material", "contype": "1", "conaffinity": "2",
                                   "friction": "0.6 0.005 0.00005", "condim": "3", "solref": "0.008 1"})
    base = root.find(".//body[@name='base_link']")
    ET.SubElement(base, "freejoint", {"name": "root_free"})

    def contact_geom(body, name, kind, **attrs):
        return ET.SubElement(body, "geom", {"name": name, "type": kind,
            "contype": "2", "conaffinity": "1", "group": "2", "density": "0",
            "friction": "0.6 0.005 0.00005", "condim": "3", "solref": "0.008 1",
            "rgba": "0.25 0.7 0.9 0.25", **attrs})

    radius = max(np.array(parts["part_049"]["bbox"]["max"])[[0, 2]] - np.array(parts["part_049"]["bbox"]["min"])[[0, 2]]) / 2000
    for side in (1, 2):
        wheel = root.find(f".//body[@name='{side}腿轮']")
        contact_geom(wheel, f"wheel_{side}_contact", "cylinder", pos="0 0 0", size=f"{radius:.10g} 0.010")
    # Major rigid payloads and plates get boxes, so the chassis can hit the floor when it falls.
    for pid in ("part_001", "part_087", "part_088", "part_105", "part_109"):
        geom = next(g for g in base.findall("geom") if g.get("mesh", "").startswith(pid))
        lo, hi = (np.array(parts[pid]["bbox"][key]) * 0.001 for key in ("min", "max"))
        assert np.allclose(rotation(geom), np.eye(3)), "Box assumption requires axis-aligned CAD base geometry"
        center = (lo + hi)/2 + np.fromstring(geom.get("pos"), sep=" ")
        contact_geom(base, f"chassis_{pid}_contact", "box", pos=format_vec(center), size=format_vec((hi-lo)/2))
    # Thin capsules approximate leg rods for floor contact. These are not self-collision meshes.
    for upper, lower in (("1腿大腿", "1腿小腿"), ("2腿大腿", "2腿小腿"), ("3大腿", "3小腿"), ("4大腿", "4小腿")):
        ub = root.find(f".//body[@name='{upper}']")
        lb = root.find(f".//body[@name='{lower}']")
        endpoint = np.fromstring(lb.get("pos"), sep=" ")
        contact_geom(ub, f"{upper}_contact", "capsule", fromto=format_vec(np.r_[np.zeros(3), endpoint]), size="0.004")
        endpoint = np.fromstring(lb.find("site").get("pos"), sep=" ")
        contact_geom(lb, f"{lower}_contact", "capsule", fromto=format_vec(np.r_[np.zeros(3), endpoint]), size="0.004")
    # Add cylindrical motor housing contact shapes in their existing CAD-aligned frames.
    user = json.loads((ROOT / "user_model.json").read_text(encoding="utf-8"))
    for side in (1, 2):
        name = f"{side}轮毂电机"
        body = root.find(f".//body[@name='{name}']")
        link = next(x for x in user["links"] if x["name"] == name)
        lo = np.min([parts[k]["bbox"]["min"] for k in link["part_ids"]], axis=0)*0.001
        hi = np.max([parts[k]["bbox"]["max"] for k in link["part_ids"]], axis=0)*0.001
        contact_geom(body, f"motor_{side}_contact", "cylinder", pos=format_vec((lo+hi)/2),
                     euler="1.5707963267948966 0 0", size=f"{max((hi-lo)[[0,2]])/2:.10g} {(hi-lo)[1]/2:.10g}")
    wheel_z = [base_data.xpos[mujoco.mj_name2id(base_model, mujoco.mjtObj.mjOBJ_BODY, f"{i}腿轮"), 2] for i in (1, 2)]
    spawn = radius - min(wheel_z) + 0.002
    base.set("pos", f"0 0 {spawn:.12g}")
    # Clear old fixed-base keyframes; the free joint adds seven qpos coordinates.
    for keyframe in list(root.findall("keyframe")):
        root.remove(keyframe)
    for actuator in list(root.findall("actuator")):
        root.remove(actuator)
    actuator = ET.SubElement(root, "actuator")
    for i, name in enumerate(HIP_NAMES + WHEEL_NAMES):
        limit = 3.5 if i < 4 else 2.8
        joint = root.find(f".//joint[@name='{name}']")
        joint.set("actuatorfrcrange", f"{-limit} {limit}")
        joint.set("actuatorfrclimited", "true")
        ET.SubElement(actuator, "motor", {"name": f"{'hip' if i<4 else 'wheel'}_{i+1 if i<4 else i-3}_torque",
            "joint": name, "gear": "1", "ctrllimited": "true", "ctrlrange": f"{-limit} {limit}",
            "forcelimited": "true", "forcerange": f"{-limit} {limit}"})
    initial_xml = ET.tostring(root, encoding="unicode")
    model = load_model(initial_xml, ROOT)
    keys = ET.SubElement(root, "keyframe")
    ET.SubElement(keys, "key", {"name": "home", "qpos": format_vec(model.qpos0)})
    assert [x.attrib for x in original.findall(".//body/inertial")] == [x.attrib for x in root.findall(".//body/inertial")]
    assert np.isclose(model.body_mass.sum(), base_model.body_mass.sum())
    assert sum(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE) == 1
    assert model.nu == 6
    GROUND_TARGET.write_text(ET.tostring(root, encoding="unicode", xml_declaration=True) + "\n", encoding="utf-8")
    return GROUND_TARGET


if __name__ == "__main__":
    print(prepare())
