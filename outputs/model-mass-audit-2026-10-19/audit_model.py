"""Read-only MJCF mass audit; writes reports and previews under this directory."""
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from PIL import Image

OUT = Path(__file__).resolve().parent
SOURCE = Path(r"E:\RL\模型\local_mveopfa7_g1s23n_mjcf_stl")
TABLE = Path(r"E:\RL\模型\称重表.xlsx")


def main():
    xml_path = SOURCE / "robot.xml"
    tracked = [xml_path, SOURCE / "user_model.json", SOURCE / "parts.json", TABLE]
    hashes = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in tracked}
    user = json.loads((SOURCE / "user_model.json").read_text(encoding="utf-8"))
    parts = json.loads((SOURCE / "parts.json").read_text(encoding="utf-8"))["parts"]
    xml = xml_path.read_text(encoding="utf-8")
    tree = ET.fromstring(xml)
    # In-memory assets avoid this MuJoCo build's Windows Unicode path failure.
    assets = {e.get("file"): (SOURCE / e.get("file")).read_bytes()
              for e in tree.findall("./asset/mesh")}
    model = mujoco.MjModel.from_xml_string(xml, assets)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    rows = []
    for link in user["links"]:
        body = tree.find(f".//body[@name='{link['name']}']")
        mass = float(body.find("inertial").get("mass"))
        idx = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, link["name"])
        prop = link["mass_properties"]
        rows.append({
            "body": link["name"], "part_count": len(link["part_ids"]),
            "json_mass_kg": link["mass"], "xml_mass_kg": mass,
            "compiled_mass_kg": float(model.body_mass[idx]),
            "mass_g": mass * 1000, "source": prop["source"],
            "volume_m3": prop["volume_m3"],
            "density_kg_m3": link["mass"] / prop["volume_m3"],
        })
    assignments = Counter(pid for link in user["links"] for pid in link["part_ids"])
    omitted = [p for p in parts if p["part_id"] not in assignments]
    with (OUT / "body-mass-audit.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (OUT / "unassigned-parts.json").write_text(
        json.dumps(omitted, ensure_ascii=False, indent=2), encoding="utf-8")
    lower_bound_g = 4 * 397 + 2 * 385 + 666 + 110
    report = {
        "date": "2026-10-19", "calibrated_to_weighing_table": False,
        "compiled_total_mass_kg": float(model.body_mass.sum()),
        "json_total_mass_kg": sum(x["mass"] for x in user["links"]),
        "all_bodies_geometry_source": all(x["source"] == "geometry" for x in rows),
        "all_densities_1200": all(abs(x["density_kg_m3"] - 1200) < 1e-8 for x in rows),
        "table_confirmed_unit": "g per item",
        "wheel_58g_includes_tire": True,
        "battery_666g_excludes_separate_27g_items": "tentative user clarification",
        "known_subset_g": lower_bound_g,
        "known_subset_definition": "4 DM3519 + 2 M3508 + battery assembly + Raspberry Pi",
        "known_subset_minus_model_g": lower_bound_g - model.body_mass.sum() * 1000,
        "cad_parts": len(parts), "assigned_unique_parts": len(assignments),
        "unassigned_parts": len(omitted),
        "duplicate_part_assignments": {k: v for k, v in assignments.items() if v > 1},
        "free_base_joint_count": int(sum(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE)),
        "actuators": [{"tag": x.tag, **x.attrib} for x in tree.find("actuator")],
        "force_limits_enabled": model.actuator_forcelimited.tolist(),
        "joint_force_limits_enabled": model.jnt_actfrclimited.tolist(),
        "joint_force_limits": model.jnt_actfrcrange.tolist(),
        "equality_constraints": model.neq,
        "initial_closure_position_error_m": data.efc_pos[:6].tolist(),
        "body_masses": rows,
    }
    # Preview lighting only; no physical model parameters or source files change.
    model.vis.headlight.ambient[:] = [0.65, 0.65, 0.65]
    model.vis.headlight.diffuse[:] = [0.7, 0.7, 0.7]
    renderer = mujoco.Renderer(model, height=480, width=640)
    for name, azimuth in [("model-oblique", 135), ("model-front", 90)]:
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [0.0, 0.0, -0.05]
        camera.distance = 0.65
        camera.azimuth = azimuth
        camera.elevation = -20
        renderer.update_scene(data, camera=camera)
        Image.fromarray(renderer.render()).save(OUT / f"{name}.png")
    renderer.close()
    assert hashes == {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in tracked}
    report["source_files_unchanged_sha256"] = hashes
    (OUT / "audit.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    table_rows = json.loads((OUT / "weighing-table.json").read_text(encoding="utf-8"))
    md = [
        "# 模型质量标定核查", "", "核查日期：2026-10-19。只读检查，原模型和称重表未修改。", "",
        "## 结论", "", "**当前模型尚未按称重表标定。**", "",
        f"MuJoCo 实际编译后的总质量为 **{model.body_mass.sum():.9f} kg**。13 个刚体均标记为 geometry 来源，质量除以体积均为 **1200 kg/m³**，因此仍是统一密度下的几何质量。",
        "", "四个 DM3519、两个 M3508、电池组合和树莓派按表已重 3134 g，比整份模型还重约 93.892 g。这只是无重叠的部分部件合计，不是整机实测总重；尚未加入腿杆、轮胎轮毂、轴承、板件和线束等。", "",
        "## 称重表与口径", "",
        "来源：E:/RL/模型/称重表.xlsx，Sheet1!A1:B19。Sheet2、Sheet3 为空。用户确认均为单件克重，轮毂 58 g 包含轮胎。666 g 的电池组合是否包含另外两项各 27 g 的固定件仍按用户的‘应该不包含’保留为待确认；本次未用该两项计算总质量。表中没有数量列，不能简单把 B1:B19 求和当作整机质量。", "",
        "| Excel 行 | 项目 | 单件质量（g） |", "| --- | --- | ---: |",
    ]
    md += [f"| {r['row']} | {r['name']} | {r['mass_g']:g} |" for r in table_rows]
    md += ["", "## 模型逐刚体质量", "",
           "表内项目与模型刚体不是一一对应。大腿刚体还合并了其他 CAD 零件，base_link 合并了 32 个 CAD 零件；不可把大腿组直接改成裸杆 37 g，或把机身直接改成底板 280 g。", "",
           "| 刚体名 | CAD 零件数 | MJCF 质量（g） | 几何密度（kg/m³） |",
           "| --- | ---: | ---: | ---: |"]
    md += [f"| {r['body']} | {r['part_count']} | {r['mass_g']:.3f} | {r['density_kg_m3']:.0f} |" for r in rows]
    md += ["", "其中两个‘轮毂电机’组各约 106.303 g，而表中 M3508 单件为 385 g；若组内包含完整电机，则仅电机就至少少计约 278.697 g/侧。轮组各约 56.694 g，与 58 g 接近并不证明完成标定，相关质量同样由统一密度计算，且组内还有其他零件。", "",
           "## 完整性与仿真配置", "",
           "- CAD 共 157 个零件，其中 117 个被分配到刚体，40 个未分配，因此不进入本次 MJCF。未分配项为 part_012～part_031、part_121～part_140；导出报告同样发出警告。零件名称仅为 solid/surface_shell，无法仅凭名称判断是否可忽略，需要机械核对其用途。",
           f"- 同一个 CAD 零件重复分配情况：{'发现重复' if report['duplicate_part_assignments'] else '未发现'}。这不等于称重项目之间不存在组合重叠。",
           "- XML 与 JSON 的刚体质量在导出舍入精度内一致；MuJoCo 能成功编译，两个闭环在初始姿态下的位置误差约为 1e-9 m。这里只验证初始装配，不证明加载运动稳定。",
           "- 当前无 freejoint，机身固定在世界坐标系，不能直接用于自由机身平衡训练。",
           "- 六路执行器均为 position（kp=50），不是目前规划的轮力矩接口。更正初版审计：执行器层虽未设置 forcerange，但关节层已启用 actuatorfrcrange，主动大腿为±3.5 N·m，轮关节为±10 N·m；不能据执行器层判定模型完全没有限矩。",
           "- 惯量与质心同样来自统一密度几何模型；校正质量时应按每个零件的真实质量重新组合质心与惯量。只改总质量或只改 mass 属性不足以形成可用动力学标定。", "",
           "## 后续标定所需", "",
           "1. 建立称重表项目 → CAD part_id → MJCF 刚体的映射，并确认单件数量、轴承数量、两个联轴器是否同时使用、电池固定件是否已计入组合。",
           "2. 明确 DM3519 电机本体、输出件以及 M3508 电机和轮子各自属于哪一运动刚体，避免把整台电机的质量错误分配给旋转轮组。",
           "3. 补齐或明确排除 40 个未分配零件，记录螺丝、线束、驱动器等未建模部件的附加质量。",
           "4. 重算各刚体质量、质心和惯量，最后用整机称重独立复核；质心与惯量仍需合理的几何或实测依据。",
           "5. 在单独训练模型中增加自由机身、地面接触、与实物一致的执行器及力矩限制，再进行加载和闭环运动验证。", "",
           "## 文件与证据", "",
           "- 原模型：E:/RL/模型/local_mveopfa7_g1s23n_mjcf_stl/robot.xml。",
           "- 源属性：同目录 user_model.json、parts.json、mjcf_export_report.json。",
           "- audit.json 包含编译质量、密度、配置检查和原文件 SHA256；body-mass-audit.csv 为逐刚体明细。",
           "- model-oblique.png、model-front.png 为原始模型初始姿态的静态预览，不是动态验证。", ""]
    (OUT / "质量核查报告.md").write_text("\n".join(md), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ["compiled_total_mass_kg", "all_densities_1200", "known_subset_g", "known_subset_minus_model_g", "unassigned_parts", "free_base_joint_count"]}, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
