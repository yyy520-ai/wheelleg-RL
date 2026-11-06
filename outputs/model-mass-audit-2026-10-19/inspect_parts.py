"""Static part identification previews, without changing the source MJCF."""
from pathlib import Path
import json
import math
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(r"E:\RL\模型\local_mveopfa7_g1s23n_mjcf_stl")
OUT = Path(__file__).resolve().parent
xml = (ROOT / "robot.xml").read_text(encoding="utf-8")
tree = ET.fromstring(xml)
assets = {x.get("file"): (ROOT / x.get("file")).read_bytes() for x in tree.findall("./asset/mesh")}
m = mujoco.MjModel.from_xml_string(xml, assets)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
m.vis.headlight.ambient[:] = [0.7, 0.7, 0.7]
m.vis.headlight.diffuse[:] = [0.6, 0.6, 0.6]
renderer = mujoco.Renderer(m, height=200, width=260)
font = ImageFont.truetype(r"C:\Windows\Fonts\arial.ttf", 16)
part_index = {p["part_id"]: p for p in json.loads((ROOT / "parts.json").read_text(encoding="utf-8"))["parts"]}
mesh_to_geom = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, int(m.geom_dataid[g]))[:8]: g
                for g in range(m.ngeom) if m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH}
sets = {
    "base-parts": [1, 6, 50, 52, 79, 80, 81, 86, 87, 88, 89, 90, 105, 106, 107, 108, 109, 93],
    "leg-parts": [2, 3, 4, 5, 53, 54, 55, 56, 57, 58, 59, 100, 101, 102, 103, 104],
    "wheel-parts": [7, 8, 9, 10, 11, 32, 33, 34, 49, 60, 91, 92, 99],
    "motor-parts": list(range(35, 49)),
}
for name, nums in sets.items():
    canvas = Image.new("RGB", (260 * 4, 240 * math.ceil(len(nums) / 4)), "#eeeeee")
    draw = ImageDraw.Draw(canvas)
    for i, num in enumerate(nums):
        pid = f"part_{num:03d}"
        g = mesh_to_geom[pid]
        m.geom_rgba[:] = [0.7, 0.7, 0.7, 0]
        m.geom_rgba[g] = [0.7, 0.7, 0.7, 1]
        camera = mujoco.MjvCamera()
        camera.lookat[:] = d.geom_xpos[g]
        camera.distance = max(0.025, float(m.geom_rbound[g]) * 3.5)
        camera.azimuth = 125
        camera.elevation = -25
        renderer.update_scene(d, camera=camera)
        x, y = (i % 4) * 260, (i // 4) * 240
        canvas.paste(Image.fromarray(renderer.render()), (x, y))
        p = part_index[pid]
        size = np.array(p["bbox"]["max"]) - np.array(p["bbox"]["min"])
        draw.text((x+4, y+202), pid + "  " + " x ".join(f"{a:.1f}" for a in size), font=font, fill="black")
    canvas.save(OUT / f"{name}.png")
renderer.close()
print("Part identification previews generated.")
