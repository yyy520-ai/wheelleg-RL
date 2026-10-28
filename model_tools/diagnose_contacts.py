"""Identify CAD mesh contact pairs in the inherited fixed-base assembly."""
from collections import defaultdict
import json
from pathlib import Path

import mujoco
import numpy as np

from calibrate_mass import ROOT, TARGET, load_model

m = load_model(TARGET.read_text(encoding="utf-8"), ROOT)
d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
info = {}
for c in d.contact:
    a, b = int(c.geom1), int(c.geom2)
    key = (a, b)
    if key not in info:
        info[key] = {
            "geom1": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, a),
            "geom2": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, b),
            "body1": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[a])),
            "body2": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, int(m.geom_bodyid[b])),
            "part1": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, int(m.geom_dataid[a])),
            "part2": mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_MESH, int(m.geom_dataid[b])),
            "count": 0, "max_penetration_mm": 0,
        }
    info[key]["count"] += 1
    info[key]["max_penetration_mm"] = max(info[key]["max_penetration_mm"], -float(c.dist)*1000)
rows = sorted(info.values(), key=lambda r: r["max_penetration_mm"], reverse=True)
out = Path(__file__).resolve().parents[1] / "outputs" / "leg-motion" / "initial-contacts.json"
out.write_text(json.dumps(rows, ensure_ascii=False, indent=2), encoding="utf-8")
print(json.dumps(rows, ensure_ascii=False, indent=2))
