"""Build a separate mass-corrected MJCF from weighing data and explicit part groups."""
import copy
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile

import mujoco
import numpy as np

from mesh_mass import combine, mass_properties

PROJECT = Path(__file__).resolve().parents[1]
ROOT = PROJECT / "模型" / "local_mveopfa7_g1s23n_mjcf_stl"
SOURCE = ROOT / "robot.xml"
TARGET = ROOT / "robot.mass-calibrated.xml"
CONFIG = ROOT / "mass_calibration.json"
TABLE = PROJECT / "模型" / "称重表.xlsx"


def read_table():
    ns = {"s": "http://schemas.openxmlformats.org/spreadsheetml/2006/main"}
    with zipfile.ZipFile(TABLE) as z:
        strings = []
        if "xl/sharedStrings.xml" in z.namelist():
            strings = ["".join(x.itertext()) for x in ET.fromstring(z.read("xl/sharedStrings.xml"))]
        cells = {}
        for c in ET.fromstring(z.read("xl/worksheets/sheet1.xml")).findall(".//s:c", ns):
            if c.find("s:f", ns) is not None:
                raise ValueError("Formula cells require explicit evaluation before calibration")
            v = c.find("s:v", ns)
            if c.get("t") == "inlineStr":
                value = "".join(x.text or "" for x in c.findall(".//s:t", ns))
            elif v is None:
                continue
            elif c.get("t") == "s":
                value = strings[int(v.text)]
            else:
                value = v.text
            cells[c.get("r")] = value
    return {i: {"name": str(cells[f"A{i}"]),
                "mass_g": float(str(cells[f"B{i}"]).removesuffix("g"))}
            for i in range(1, 20)}


def parts(*nums):
    return [f"part_{n:03d}" for n in nums]


def default_config(user):
    groups = []

    def add(name, rows, ids, basis):
        groups.append({"name": name, "table_rows": rows, "part_ids": ids,
                       "distribution": "mesh_volume", "basis": basis})

    for n in (6, 51, 61, 72):
        add(f"DM3519-{n}", [5], parts(n), "四台关节电机，按刚体归属和电机几何识别")
    for n in (50, 52, 74, 78):
        add(f"电机支架-{n}", [4], parts(n), "四个电机安装支架，几何识别")
    add("底板", [16], parts(1), "280×170×3 mm 底板")
    add("树莓派及保护壳", [8], parts(88), "用户确认 40×140×120 mm 大方块对应树莓派及保护壳；110g按该总成计")
    add("变压器", [18], parts(109), "用户确认 40×60×40 mm 小方块对应变压器")
    add("达妙板及模型外壳", [19], parts(106, 107, 108), "59×43 mm 控制板区域按28g总成近似，壳体与板卡之间按体积分配，待称重范围确认")
    add("支架板", [17], parts(105), "190×154×3 mm 镂空支架板，几何识别")
    add("电池及电池架开关", [12], parts(80, 81, 82, 83, 84, 85, 86, 87), "电池、托架、开关相关几何共用666g预算，按体积近似分配")
    add("两组电池固定结构", [14, 15], parts(89, 90, 93, 94, 95, 96, 97, 98), "暂将两块侧固定件与六根立柱合计按27+27g计；此分组待确认，避免与666g重复")
    for n in (2, 3, 73, 77):
        add(f"大腿杆-{n}", [1], parts(n), "四个大腿裸杆，几何识别")
    for n in (4, 62):
        add(f"内小腿-{n}", [6], parts(n), "内侧宽支架型小腿按41g；内外命名按几何推定")
    for n in (5, 76):
        add(f"外小腿-{n}", [7], parts(n), "外侧薄小腿按17g；内外命名按几何推定")
    for n in (53, 54, 100, 101, 64, 70, 112, 113):
        add(f"小法兰轴承-{n}", [10], parts(n), "17mm法兰外径、5mm厚，每个大腿两只，共八只，按6.5g/只近似")
    for i, pair in enumerate(((58, 59), (56, 57), (67, 68), (65, 66)), 1):
        add(f"打印联轴器-{i}", [11], parts(*pair), "用户确认四个大腿处使用打印联轴器；每对半件合计18g，按体积分配")
    for n in (7, 75):
        add(f"大法兰轴承-{n}", [2], parts(n), "39mm法兰外径、7mm厚，轮端每侧一只，共两只，按24g/只近似")
    by_name = {x["name"]: x for x in user["links"]}
    for i, excluded in ((1, parts(7, 60)), (2, parts(75, 63))):
        add(f"M3508-{i}", [9], [x for x in by_name[f"{i}轮毂电机"]["part_ids"] if x not in excluded],
            "整台M3508的385g分配给电机和减速器几何；外置大轴承和垫片另计。沿用原模型电机与轮子的运动归属")
    for i, n in enumerate((49, 71), 1):
        add(f"轮毂含轮胎-{i}", [3], parts(n), "用户确认58g包含轮胎，按轮几何整体近似")
    for i, pair in enumerate(((91, 92), (110, 111)), 1):
        add(f"外购轮联轴器-{i}", [13], parts(*pair), "用户确认两个轮子使用外购联轴器；每对半件合计46.5g，按体积分配")
    return {
        "version": 1, "table": "../称重表.xlsx", "units": "g per item",
        "method": "Measured assembly masses; uniform density within each grouped measurement; recombine CAD geometry tensors",
        "unweighed_parts_policy": "retain_original_geometry_density_1200",
        "calibration_grade": "quick_approximation_not_full_physical_identification",
        "groups": groups,
        "pending_confirmation": [
            "两项27g电池固定结构的确切范围及是否被666g总成包含，目前按独立54g分配给侧固定件与立柱。",
            "内外小腿命名、法兰轴承数量及部件识别来自几何推定。",
            "达妙板28g、树莓派110g是否包含所示外壳；目前分别作为各自模型区域总成质量使用。",
            "总成内各零件按体积分配质量，电池和电机内部的实际质量分布仍是近似。",
            "40个未分配CAD零件未增加几何；其质量可能部分由电机/电池等总成称重涵盖，尚无逐件归属。",
            "未设置电机转子/减速器等效转动惯量；沿用原模型运动归属和armature，不等于实物辨识。",
        ],
    }


def rotation(element):
    q = np.zeros(4)
    if element.get("quat"):
        q[:] = np.fromstring(element.get("quat"), sep=" ")
    else:
        angles = np.fromstring(element.get("euler", "0 0 0"), sep=" ")
        mujoco.mju_euler2Quat(q, angles, "xyz")
    matrix = np.zeros(9)
    mujoco.mju_quat2Mat(matrix, q)
    return matrix.reshape(3, 3)


def load_model(xml, folder):
    tree = ET.fromstring(xml)
    assets = {x.get("file"): (folder / x.get("file")).read_bytes()
              for x in tree.findall("./asset/mesh")}
    return mujoco.MjModel.from_xml_string(xml, assets)


def skeleton(element):
    attrs = {} if element.tag == "inertial" else dict(element.attrib)
    return [element.tag, attrs, (element.text or "").strip(), [skeleton(x) for x in element]]


def main():
    protected = [SOURCE, ROOT / "user_model.json", ROOT / "parts.json", TABLE]
    initial_hash = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
    user = json.loads((ROOT / "user_model.json").read_text(encoding="utf-8"))
    info = {x["part_id"]: x for x in json.loads((ROOT / "parts.json").read_text(encoding="utf-8"))["parts"]}
    if not CONFIG.exists():
        CONFIG.write_text(json.dumps(default_config(user), ensure_ascii=False, indent=2), encoding="utf-8")
    config = json.loads(CONFIG.read_text(encoding="utf-8"))
    table = read_table()
    xml = SOURCE.read_text(encoding="utf-8")
    original = ET.fromstring(xml)
    result = copy.deepcopy(original)
    used = {k for l in user["links"] for k in l["part_ids"]}
    mesh = {k: mass_properties(ROOT / info[k]["mesh_file"]) for k in used}
    new_mass = {k: v[0] * 1200 for k, v in mesh.items()}
    assigned = {}
    group_report = []
    for group in config["groups"]:
        ids = group["part_ids"]
        assert all(k in used for k in ids), group["name"]
        assert not set(ids) & assigned.keys(), group["name"]
        target_g = sum(table[r]["mass_g"] for r in group["table_rows"])
        volume = sum(mesh[k][0] for k in ids)
        for k in ids:
            new_mass[k] = target_g / 1000 * mesh[k][0] / volume
            assigned[k] = group["name"]
        group_report.append({**group, "target_mass_g": target_g,
                             "table_items": [table[r]["name"] for r in group["table_rows"]]})

    old_model = load_model(xml, ROOT)
    body_report = []
    for link in user["links"]:
        body = result.find(f".//body[@name='{link['name']}']")
        inertial = body.find("inertial")
        contributions = []
        old_contributions = []
        for geom in body.findall("geom"):
            pid = geom.get("mesh")[:8]
            vol, cad_com, perkg = mesh[pid]
            r = rotation(geom)
            offset = np.fromstring(geom.get("pos", "0 0 0"), sep=" ")
            local_com = r @ cad_com + offset
            mass = new_mass[pid]
            contributions.append((mass, local_com, mass * r @ perkg @ r.T))
            old_mass = vol * 1200
            old_contributions.append((old_mass, local_com, old_mass * r @ perkg @ r.T))
        mass, center, tensor = combine(contributions)
        reconstructed = combine(old_contributions)
        idx = mujoco.mj_name2id(old_model, mujoco.mjtObj.mjOBJ_BODY, link["name"])
        # Independent reproduction checks validate the CAD -> body-frame transformation.
        assert abs(reconstructed[0] - old_model.body_mass[idx]) < 2e-6
        np.testing.assert_allclose(reconstructed[1], old_model.body_ipos[idx], atol=2e-7, rtol=0)
        eig, axes = np.linalg.eigh(tensor)
        assert eig.min() > 0 and eig[-1] <= eig[0] + eig[1] + 1e-12
        if np.linalg.det(axes) < 0:
            axes[:, -1] *= -1
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, axes.ravel())
        old_mass = float(inertial.get("mass"))
        old_center = np.fromstring(inertial.get("pos"), sep=" ")
        inertial.set("mass", f"{mass:.12g}")
        inertial.set("pos", " ".join(f"{v:.12g}" for v in center))
        inertial.set("quat", " ".join(f"{v:.12g}" for v in quat))
        inertial.set("diaginertia", " ".join(f"{v:.12g}" for v in eig))
        body_report.append({"body": link["name"], "before_g": old_mass * 1000,
                            "after_g": mass * 1000,
                            "com_shift_mm": float(np.linalg.norm(center - old_center) * 1000),
                            "groups": sorted({assigned[k] for k in link["part_ids"] if k in assigned}),
                            "unweighed_parts": [k for k in link["part_ids"] if k not in assigned],
                            "com_body_m": center.tolist(), "inertia_body_kg_m2": tensor.tolist()})
    assert skeleton(original) == skeleton(result), "Unexpected non-inertial model change"
    output_xml = ET.tostring(result, encoding="unicode", xml_declaration=True)
    calibrated = load_model(output_xml, ROOT)
    data = mujoco.MjData(calibrated)
    mujoco.mj_forward(calibrated, data)
    np.testing.assert_allclose(calibrated.body_mass.sum(), sum(new_mass.values()), atol=1e-10, rtol=0)
    for row in body_report:
        idx = mujoco.mj_name2id(calibrated, mujoco.mjtObj.mjOBJ_BODY, row["body"])
        np.testing.assert_allclose(calibrated.body_mass[idx] * 1000, row["after_g"], atol=1e-7)
        np.testing.assert_allclose(calibrated.body_ipos[idx], row["com_body_m"], atol=1e-10)
        q = np.zeros(9)
        mujoco.mju_quat2Mat(q, calibrated.body_iquat[idx])
        r = q.reshape(3, 3)
        compiled_tensor = r @ np.diag(calibrated.body_inertia[idx]) @ r.T
        np.testing.assert_allclose(compiled_tensor, row["inertia_body_kg_m2"], atol=1e-11, rtol=1e-7)
    closure_error = float(np.max(np.abs(data.efc_pos[:6])))
    assert closure_error < 1e-7
    # Only test the inherited fixed-base model's finite short rollout, not free balance.
    for _ in range(250):
        mujoco.mj_step(calibrated, data)
        assert np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
        assert not any(w.number for w in data.warning)
    assert initial_hash == {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in protected}
    TARGET.write_text(output_xml + "\n", encoding="utf-8")
    # Validate saved bytes as well as the in-memory candidate.
    saved = load_model(TARGET.read_text(encoding="utf-8"), ROOT)
    unweighed = [{"part_id": k, "mass_g": new_mass[k] * 1000,
                  "policy": "original geometry density 1200 kg/m3"}
                 for k in sorted(used - assigned.keys())]
    report = {
        "date": "2026-10-19", "grade": config["calibration_grade"],
        "source": str(SOURCE), "target": str(TARGET),
        "table_sha256": initial_hash[str(TABLE)],
        "before_total_kg": float(old_model.body_mass.sum()),
        "after_total_kg": float(saved.body_mass.sum()),
        "measured_budget_g": sum(g["target_mass_g"] for g in group_report),
        "retained_unweighed_g": sum(x["mass_g"] for x in unweighed),
        "measured_groups": group_report, "bodies": body_report,
        "unweighed_parts": unweighed,
        "pending_confirmation": config["pending_confirmation"],
        "checks": {"saved_mjcf_compiles": True, "only_inertial_attributes_changed": True,
                   "source_files_unchanged": True, "compiled_mass_com_inertia_match": True,
                   "initial_loop_position_error_m": closure_error,
                   "fixed_base_rollout_steps": 250, "fixed_base_rollout_seconds": float(data.time),
                   "finite_rollout_without_mujoco_warnings": True,
                   "dynamic_balance_tested": False},
        "joint_force_limits": saved.jnt_actfrcrange.tolist(),
        "joint_force_limits_enabled": saved.jnt_actfrclimited.tolist(),
    }
    (ROOT / "mass_calibration_report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    counts = {i: sum(i in g["table_rows"] for g in group_report) for i in table}
    notes = [
        "# MJCF 质量速改版", "", "更新日期：2026-10-19。", "",
        "加载文件：`robot.mass-calibrated.xml`。原 `robot.xml`、CAD 网格和 `user_model.json` 保持不变。新模型与原文件共用同目录下的 meshes 文件夹，复制时应一并保留。", "",
        f"**原模型 {report['before_total_kg']:.6f} kg → 速改版 {report['after_total_kg']:.6f} kg。**",
        f"称重预算合计 {report['measured_budget_g']:.3f} g，另有 {report['retained_unweighed_g']:.3f} g 未称重小件沿用原始 1200 kg/m³ 几何估算。这个合计是按当前部件映射构成的模型质量，不是整机实测值。", "",
        "## 修改方法", "",
        "直接修改 MJCF 的 `<inertial>`，无需重新导出 CAD。先读取每个 STL 的几何体积、质心和惯量，将每项称重总成的质量分配到对应几何，再转换到刚体坐标系，用平行轴定理重新组合质量、质心和惯量。并非只修改 mass，也不是把整个刚体惯量机械地乘以同一个系数。",
        "", "总成内部暂按体积分配质量，因此电机、电池、外壳的真实内部质量分布仍为近似。几何映射、部件计数及未称重小件均保留在 JSON 中，方便修正。", "",
        "## 称重预算与数量", "",
        "数量按用户说明和几何识别确定；轴承数量、内外小腿命名及电池固定结构范围含待确认假设。", "",
        "| 称重表行 | 项目 | 单件质量（g） | 当前数量 | 小计（g） |",
        "| --- | --- | ---: | ---: | ---: |",
    ]
    for i, t in table.items():
        notes.append(f"| {i} | {t['name']} | {t['mass_g']:g} | {counts[i]} | {t['mass_g'] * counts[i]:g} |")
    notes += ["", "用户已明确：大方块是树莓派及保护壳，小方块是变压器；四个大腿连接处使用打印联轴器，两个轮子使用外购联轴器。本版将各处的一对联轴器半件作为一个称重总成，分别按18g和46.5g计，不把两种联轴器都加到轮子上。", "",
              "## 刚体质量变化", "",
              "| 刚体 | 原质量（g） | 速改质量（g） | 质心位移（mm） |",
              "| --- | ---: | ---: | ---: |"]
    notes += [f"| {b['body']} | {b['before_g']:.3f} | {b['after_g']:.3f} | {b['com_shift_mm']:.3f} |" for b in body_report]
    notes += ["", "大腿组每处约68g包含37g杆件、18g联轴器、两只各6.5g小法兰轴承和少量垫片。轮端固定组约409.18g包含385g电机、24g外置大法兰轴承及垫片；旋转轮组约105.33g包含58g轮毂轮胎、46.5g外购联轴器及垫圈。", "",
              "## 尚待确认", ""]
    notes += [f"- {x}" for x in config["pending_confirmation"]]
    notes += ["", "## 未称重零件", "",
              "以下零件未被强行指定称重值，沿用原几何估算。", "",
              "| part_id | 暂用质量（g） |", "| --- | ---: |"]
    notes += [f"| {x['part_id']} | {x['mass_g']:.6f} |" for x in unweighed]
    notes += ["", "## 验证结果与范围", "",
              "- 保存后的 MJCF 可由 MuJoCo 加载。逐刚体质量、质心、惯量与计算结果一致，主惯量为正且满足三角不等式。",
              "- 自动检查确认仅 `<inertial>` 属性发生变化；关节轴、零点、范围、驱动、闭环、网格、接触设置未改动。原文件哈希保持不变。",
              f"- 初始闭环位置误差最大约 {closure_error:.3g} m。沿用原固定机身配置运行250步（{data.time:.3f}秒），状态有限且无 MuJoCo 警告。",
              "- 当前仍是固定机身、六路位置执行器。关节层已经有限矩：主动大腿±3.5 N·m，轮关节±10 N·m；这些数值沿用原导出文件，未根据电机实测重新标定。",
              "- 此次未增加自由机身和地面，未调整控制接口，也未验证平衡能力或实物控制效果。", "",
              "## 查看模型", "",
              "在 Windows PowerShell 执行：", "", "```powershell",
              "Set-Location E:\\RL", ".\\.venv\\Scripts\\python.exe .\\model_tools\\view_model.py", "```", "",
              "查看脚本默认加载速改版，并通过内存加载方式规避本机 MuJoCo 对中文路径直接打开失败的问题。", "",
              "## 后续修改", "",
              "`mass_calibration.json` 记录每项称重对应的 part_id 分组。质量值每次从原称重表读取，不需要在JSON中重复填写。若确认映射或数量有变化，可调整JSON，再执行：", "", "```powershell",
              "Set-Location E:\\RL", ".\\.venv\\Scripts\\python.exe .\\model_tools\\calibrate_mass.py", "```", "",
              "脚本每次从未修改的原 robot.xml 和 STL 重建，覆盖速改 XML、说明和验证报告，不会在上一次结果上累积缩放。", "",
              "原 user_model.json 仍包含旧质量。若以后从该文件重新导出，将重新得到原几何质量，需再运行本脚本。", ""]
    (ROOT / "质量速改说明.md").write_text("\n".join(notes), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("target", "before_total_kg", "after_total_kg", "measured_budget_g", "retained_unweighed_g", "checks")}, ensure_ascii=False, indent=2))
    print("BODY MASS g: BEFORE -> AFTER")
    for row in body_report:
        print(f"{row['body']}: {row['before_g']:.3f} -> {row['after_g']:.3f}, COM shift {row['com_shift_mm']:.3f} mm")


if __name__ == "__main__":
    main()
