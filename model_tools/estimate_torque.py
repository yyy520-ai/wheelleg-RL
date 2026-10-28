"""Closed-chain static support-load estimate, not a dynamic or thermal validation."""
import json
from pathlib import Path

import mujoco
import numpy as np

from calibrate_mass import ROOT, TARGET, load_model

OUT = Path(__file__).resolve().parents[1] / "outputs" / "torque-estimate-2026-10-19"


def main():
    model = load_model(TARGET.read_text(encoding="utf-8"), ROOT)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    jid = lambda name: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
    dof = lambda name: int(model.jnt_dofadr[jid(name)])
    active_names = ["1腿大腿_joint", "2腿大腿_joint", "3大腿_joint", "4大腿_joint"]
    passive_names = ["1腿小腿_joint", "2腿小腿_joint", "3小腿_joint", "4小腿_joint"]
    wheel_names = ["1腿轮_joint", "2腿轮_joint"]
    active = [dof(n) for n in active_names]
    passive = [dof(n) for n in passive_names]
    wheel_dof = [dof(n) for n in wheel_names]

    def site_jac(name):
        idx = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, name)
        j = np.zeros((3, model.nv))
        mujoco.mj_jacSite(model, data, j, None, idx)
        return j

    def closure_jac():
        return np.vstack([site_jac(f"closure_00{i}_a_site") - site_jac(f"closure_00{i}_b_site") for i in (1, 2)])

    def wheel_jac(i):
        idx = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{i}腿轮")
        j = np.zeros((3, model.nv))
        mujoco.mj_jacBody(model, data, j, None, idx)
        return j, data.xpos[idx].copy()

    total_mass = float(model.body_mass.sum())
    weight = total_mass * 9.81
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    initial_com = data.subtree_com[base_id].copy()
    wheel_positions = [wheel_jac(i)[1] for i in (1, 2)]
    part_data = json.loads((ROOT / "parts.json").read_text(encoding="utf-8"))["parts"]
    wheel_part = next(x for x in part_data if x["part_id"] == "part_049")
    radius = (wheel_part["bbox"]["max"][0] - wheel_part["bbox"]["min"][0]) / 2000

    def support_estimate():
        c = closure_jac()
        t = np.zeros((model.nv, 6))
        t[active, np.arange(4)] = 1
        t[wheel_dof, [4, 5]] = 1
        independent = active + wheel_dof
        t[passive, :] = -np.linalg.pinv(c[:, passive]) @ c[:, independent]
        assert np.max(np.abs(c @ t)) < 1e-7
        external = np.zeros(model.nv)
        foot_jac = []
        for i in (1, 2):
            j, _ = wheel_jac(i)
            external += j.T @ np.array([0, 0, weight / 2])
            foot_jac.append((j @ t)[:, :4])
        torques = t.T @ (data.qfrc_bias - external)
        return torques[:4], foot_jac, float(np.linalg.cond(c[:, passive]))

    nominal, jacobians, condition = support_estimate()
    # Validate the reduced wheel Jacobian with branch-preserving finite differences.
    q0 = data.qpos.copy()
    c = closure_jac()
    tpassive = -np.linalg.pinv(c[:, passive]) @ c[:, active]
    fd_error = 0.0
    epsilon = 1e-6
    for k, index in enumerate(active):
        data.qpos[:] = q0
        data.qpos[model.jnt_qposadr[model.dof_jntid[index]]] += epsilon
        for n, index_p in enumerate(passive):
            data.qpos[model.jnt_qposadr[model.dof_jntid[index_p]]] += epsilon * tpassive[n, k]
        mujoco.mj_forward(model, data)
        for i in (1, 2):
            numerical = (wheel_jac(i)[1] - wheel_positions[i-1]) / epsilon
            fd_error = max(fd_error, float(np.max(np.abs(numerical - jacobians[i-1][:, k]))))
    data.qpos[:] = q0
    mujoco.mj_forward(model, data)
    assert fd_error < 1e-5

    # Solve nearby poses with the trunk fixed, preserving the initial branch where possible.
    legs = [([active[0], passive[0], active[1], passive[1]], 1),
            ([active[2], passive[2], active[3], passive[3]], 2)]

    def solve_leg(indices, side, target):
        q_indices = [int(model.jnt_qposadr[model.dof_jntid[d]]) for d in indices]
        for _ in range(80):
            mujoco.mj_forward(model, data)
            eq = model.eq_obj1id[side-1], model.eq_obj2id[side-1]
            residual_closure = (data.site_xpos[eq[0]] - data.site_xpos[eq[1]])[[0, 2]]
            j, position = wheel_jac(side)
            residual = np.r_[position[[0, 2]] - target, residual_closure]
            if np.linalg.norm(residual) < 1e-9:
                return True
            cj = closure_jac()[(side-1)*3:side*3]
            jac = np.vstack([j[[0, 2]][:, indices], cj[[0, 2]][:, indices]])
            delta = -np.linalg.solve(jac.T @ jac + 1e-9*np.eye(4), jac.T @ residual)
            scale = min(1.0, 0.15 / max(np.max(np.abs(delta)), 1e-12))
            data.qpos[q_indices] += scale * delta
            if np.max(np.abs(data.qpos[q_indices])) > 1.569:
                return False
        return False

    samples = []
    # Height measured from the midpoint of the hip axes to wheel-axis height.
    for height_mm in (70, 90, 110, 130, 145):
        for x_mm in (-20, 0, 20):
            data.qpos[:] = q0
            target = np.array([x_mm / 1000, -0.040250002 - height_mm / 1000])
            ok = all(solve_leg(indices, side, target) for indices, side in legs)
            if ok:
                mujoco.mj_forward(model, data)
                torque, _, cond = support_estimate()
                samples.append({"hip_to_wheel_vertical_mm": height_mm,
                                "wheel_x_from_hip_midpoint_mm": x_mm,
                                "static_torque_Nm": torque.tolist(),
                                "max_abs_static_Nm": float(np.max(np.abs(torque))),
                                "passive_constraint_condition": cond})
    data.qpos[:] = q0
    mujoco.mj_forward(model, data)
    midpoint = np.mean(wheel_positions, axis=0)
    com_offset = initial_com - midpoint
    estimate = {
        "model": str(TARGET), "mass_kg": total_mass,
        "wheel_radius_from_mesh_m": radius,
        "per_wheel_vertical_support_N": weight / 2,
        "joint_rated_output_torque_user_confirmed_Nm": 3.5,
        "wheel_output_rated_torque_user_approximate_Nm": 2.8,
        "wheel_driver_user_confirmed": "C620",
        "wheel_direct_to_gearbox_output_user_confirmed": True,
        "wheel_gearing": "2.8Nm assumed at gearbox output; no further gear multiplication",
        "per_wheel_force_at_2_8Nm_N": 2.8 / radius,
        "combined_force_at_2_8Nm_N": 5.6 / radius,
        "ideal_force_divided_by_weight": 5.6 / (radius * weight),
        "example_friction_coefficient_assumed": 0.6,
        "example_traction_torque_per_wheel_Nm": 0.6 * weight / 2 * radius,
        "nominal_joint_names": active_names,
        "nominal_static_torque_Nm": nominal.tolist(),
        "nominal_max_abs_static_torque_Nm": float(np.max(np.abs(nominal))),
        "nominal_passive_condition": condition,
        "jacobian_fd_max_error_m_per_rad": fd_error,
        "nominal_com_relative_to_wheel_midpoint_m": com_offset.tolist(),
        "nominal_quasistatic_lean_to_align_com_degrees": float(-np.degrees(np.arctan2(com_offset[0], com_offset[2]))),
        "nearby_pose_samples": samples,
        "limitations": [
            "Current mass mapping and internal mass distribution are approximate.",
            "Fixed trunk, equal vertical wheel support, no horizontal ground force; this is a leg support-load estimate, not full-body static equilibrium.",
            "No joint acceleration, impact, rolling resistance, slip, gearbox friction, motor speed/current/voltage/thermal derating or rotor reflected inertia.",
            "Near singularities, leg geometry and force direction strongly affect torque; sampled poses are not a complete operating envelope.",
            "The inherited model wheel torque clamp remains +/-10Nm; this report does not change it. Rated torque is not peak torque.",
        ],
    }
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "torque-estimate.json").write_text(json.dumps(estimate, ensure_ascii=False, indent=2), encoding="utf-8")
    peak_nominal = float(np.max(np.abs(nominal)))
    sample_peak = max(x["max_abs_static_Nm"] for x in samples)
    notes = [
        "# 轮足力矩需求初步估算", "", "日期：2026-10-19。", "",
        "## 初步结论", "",
        "现有模型支持这样的初步判断：DM3519额定3.5N·m用于当前质量和尺寸下的平地双轮静态支撑有余量；M3508减速箱输出端约2.8N·m也有较大的理论轮端驱动力。动态平衡、急刹、变腿长和冲击工况仍需自由机身接触仿真及电流/温升实测验证。", "",
        "## 输入与边界", "",
        f"- 质量速改MJCF：{TARGET}，总质量{total_mass:.6f}kg；质量分布及部分部件映射仍是近似。",
        "- 用户确认DM3519的3.5N·m是手册额定输出扭矩；M3508约2.8N·m按减速箱输出端额定扭矩使用，驱动器为C620，轮子直连输出轴。实际峰值扭矩、允许持续时间和力矩转速曲线尚未提供。",
        f"- 从轮网格得到轮半径约{radius * 1000:.2f}mm，轮胎实物有效滚动半径仍需复核。",
        "- 关节估算固定机身，按两轮均分竖向支撑力，无水平地面力；使用五连杆闭环约束消去被动关节，再通过有效雅可比和重力计算主动关节力矩。不是直接用整机重量乘整条腿长度。",
        "- 有效雅可比与有限差分交叉检查通过。此结果是腿部静态支撑载荷估算，不代表整机自由平衡已验证。", "",
        "## 当前姿态", "",
        f"每轮竖向支撑力约{weight / 2:.2f}N。", "",
        "| 主动关节 | 静态所需力矩绝对值（N·m） |", "| --- | ---: |",
    ]
    notes += [f"| {name} | {abs(value):.3f} |" for name, value in zip(active_names, nominal)]
    notes += ["", f"当前姿态最大值{peak_nominal:.3f}N·m，3.5N·m约为其{3.5 / peak_nominal:.1f}倍。这个比值仅比较额定输出与该静态估算，不是动态安全系数或持续堵转热裕量。", "",
              "## 附近姿态抽查", "",
              "髋轴中点到轮轴的竖向距离取70、90、110、130mm，轮轴前后偏移取-20、0、20mm，共12个由当前装配分支求得且在模型关节限位内的姿态。每个姿态都按同样的纯竖向支撑工况估算。145mm目标未由本次初值求解成功，不据此宣称机构绝对不可达。", "",
              f"这些姿态的关节最大静态力矩约{min(x['max_abs_static_Nm'] for x in samples):.3f}～{sample_peak:.3f}N·m。并非全工作空间扫描；没有覆盖接近奇异位置、侧翻、单侧卸载和碰撞。", "",
              "## M3508轮端", "",
              f"按输出端2.8N·m、半径{radius:.5f}m计算，单轮理论切向力约{2.8 / radius:.1f}N，两轮合计约{5.6 / radius:.1f}N。**2.8N·m已经是减速箱输出端扭矩，不再乘减速比。**该估算只表示驱动力容量，不代表实际能在地面传递这么大的力。", "",
              f"例如假设地面摩擦系数0.6、每轮法向力{weight / 2:.2f}N，单轮可传递的切向力约{0.6 * weight / 2:.2f}N，对应轮端扭矩约{0.6 * weight / 2 * radius:.3f}N·m。此工况下抓地力会先于2.8N·m容量成为限制。摩擦系数只是示例，需实测。", "",
              "## 建模与验证建议", "",
              "1. 在额定能力筛查模型中，可暂把主动关节输出限幅设为±3.5N·m、轮端输出限幅设为±2.8N·m；这只是额定数值下的简化约束。额定值不是峰值或严格的全转速包络，也不能当作所有工况的安全持续堵转值。",
              "2. 当前质量速改模型仍沿用原轮关节±10N·m，不能用这一级别的轮端能力验证额定2.8N·m方案。本次分析脚本未修改模型限矩。后续建立训练场景时应显式设置。",
              "3. 补充电机/驱动器电流标定、输出力矩-转速关系、供电限制、热保护、机械摩擦以及减速器等效惯量。M3508的物理轮端N·m需要按驱动协议和实测系数转换为C620电流指令。",
              "4. 自由机身接触仿真先测站立、低速移动、小扰动恢复，再测加减速和变腿长。统计关节与轮端峰值、RMS力矩、持续饱和时间、滑移、电流、温升以及姿态恢复。",
              "5. 若频繁饱和或连续输出温升过大，再调整姿态、控制带宽、动作幅度或电机选型。现有数据不足以给出动态平衡性能保证。", ""]
    (OUT / "力矩需求初步估算.md").write_text("\n".join(notes), encoding="utf-8")
    print(json.dumps(estimate, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
