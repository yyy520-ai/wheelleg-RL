"""Free-base ground contact check with hip PD and zero wheel balancing torque."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import time

import mujoco
import numpy as np
from PIL import Image

from build_ground_scene import HIP_NAMES, WHEEL_NAMES, prepare
from calibrate_mass import ROOT, load_model

OUT = Path(__file__).resolve().parents[1] / "outputs" / "ground-scene"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    path = prepare()
    model = load_model(path.read_text(encoding="utf-8"), ROOT)
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    output = OUT / stamp
    output.mkdir(parents=True, exist_ok=True)
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in HIP_NAMES + WHEEL_NAMES]
    qidx = model.jnt_qposadr[ids]
    vidx = model.jnt_dofadr[ids]
    ground = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "ground")
    base = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    wheel_geom = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, f"wheel_{i}_contact") for i in (1, 2)]
    radius = float(model.geom_size[wheel_geom[0], 0])
    initial_clearance = [float(data.geom_xpos[g, 2] - radius) for g in wheel_geom]
    viewer = None
    if not args.headless:
        import mujoco.viewer as api
        viewer = api.launch_passive(model, data)
        viewer.cam.lookat[:] = [0, 0, 0.09]
        viewer.cam.distance = 0.75
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -18
        viewer.opt.geomgroup[2] = 0
    renderer = mujoco.Renderer(model, height=480, width=640)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0, 0, 0.09]
    camera.distance = 0.75
    camera.azimuth = 135
    camera.elevation = -18
    visual_option = mujoco.MjvOption()
    visual_option.geomgroup[2] = 0
    renderer.update_scene(data, camera=camera, scene_option=visual_option)
    Image.fromarray(renderer.render()).save(output / "initial.png")
    seen_wheels = set()
    first_wheel_contact = None
    first_fall = None
    first_chassis_contact = None
    max_tilt = 0.0
    peak_gap = 0.0
    peak_penetration = 0.0
    peak_torque = np.zeros(6)
    support_force_samples = []
    rows = []
    contacts_other_than_ground = 0
    error = None
    interrupted = False
    t0 = time.perf_counter()
    duration = 4.0
    print("Simulation only. Hip PD holds the legs; wheel torque is ZERO. Falling is expected without balance control.")
    print(f"Model: {path}\nReports: {output}")
    try:
        for step in range(round(duration / model.opt.timestep)):
            if viewer is not None and not viewer.is_running():
                interrupted = True
                break
            # Controller gains are provisional, not experimentally identified motor parameters.
            data.ctrl[:4] = np.clip(-50 * data.qpos[qidx[:4]] - 0.8 * data.qvel[vidx[:4]], -3.5, 3.5)
            data.ctrl[4:] = 0
            mujoco.mj_step(model, data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all() or any(w.number for w in data.warning):
                error = "nonfinite_state_or_mujoco_warning"
                break
            # mj_step integrates positions after the force stage; refresh geometry consistently for diagnostics.
            mujoco.mj_forward(model, data)
            gaps = [float(np.linalg.norm(data.site_xpos[int(model.eq_obj1id[i])] - data.site_xpos[int(model.eq_obj2id[i])])) for i in range(model.neq)]
            peak_gap = max(peak_gap, max(gaps))
            actual_torques = data.qfrc_actuator[vidx]
            peak_torque = np.maximum(peak_torque, np.abs(actual_torques))
            tilt = float(np.arccos(np.clip(data.xmat[base].reshape(3, 3)[2, 2], -1, 1)))
            max_tilt = max(max_tilt, tilt)
            if first_fall is None and tilt > np.deg2rad(45):
                first_fall = float(data.time)
            vertical_force = 0.0
            for n, c in enumerate(data.contact):
                pair = {int(c.geom1), int(c.geom2)}
                if ground not in pair:
                    contacts_other_than_ground += 1
                    continue
                other = next(g for g in pair if g != ground)
                peak_penetration = max(peak_penetration, -float(c.dist))
                if other in wheel_geom:
                    seen_wheels.add(wheel_geom.index(other) + 1)
                    if first_wheel_contact is None:
                        first_wheel_contact = float(data.time)
                        renderer.update_scene(data, camera=camera, scene_option=visual_option)
                        Image.fromarray(renderer.render()).save(output / "first-contact.png")
                if first_chassis_contact is None and (mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, other) or "").startswith("chassis_"):
                    first_chassis_contact = float(data.time)
                force = np.zeros(6)
                mujoco.mj_contactForce(model, data, n, force)
                vertical_force += abs(float((c.frame.reshape(3, 3).T @ force[:3])[2]))
            support_force_samples.append(vertical_force)
            if step % 10 == 0:
                rows.append([data.time, *data.qpos[:3], np.rad2deg(tilt), *actual_torques,
                             max(gaps)*1000, vertical_force, data.ncon])
            if viewer is not None:
                if step % 16 == 0:
                    viewer.sync()
                remaining = t0 + data.time - time.perf_counter()
                if remaining > 0:
                    time.sleep(min(remaining, 0.01))
        renderer.update_scene(data, camera=camera, scene_option=visual_option)
        Image.fromarray(renderer.render()).save(output / "final.png")
    except KeyboardInterrupt:
        interrupted = True
    finally:
        renderer.close()
        if viewer is not None:
            viewer.close()
    # Verify motor ctrl is in output-axis Nm and both command/force caps are active.
    np.testing.assert_allclose(model.actuator_ctrlrange[:, 1], [3.5]*4 + [2.8]*2)
    np.testing.assert_allclose(model.actuator_forcerange[:, 1], [3.5]*4 + [2.8]*2)
    assert np.all(model.actuator_ctrllimited) and np.all(model.actuator_forcelimited)
    # Independent wheel-drive checks in gravity-free midair: opposite torque gives opposite response.
    original_gravity = model.opt.gravity.copy()
    model.opt.gravity[:] = 0
    pulse_results = []
    for side in (0, 1):
        signs = []
        for command in (-0.2, 0.2):
            pulse = mujoco.MjData(model)
            mujoco.mj_resetDataKeyframe(model, pulse, 0)
            pulse.qpos[2] += 1.0
            pulse.ctrl[4+side] = command
            for _ in range(20):
                pulse.ctrl[:4] = np.clip(-50*pulse.qpos[qidx[:4]] - 0.8*pulse.qvel[vidx[:4]], -3.5, 3.5)
                mujoco.mj_step(model, pulse)
            signs.append(float(pulse.qvel[vidx[4+side]]))
        assert signs[0] < 0 < signs[1]
        pulse_results.append({"wheel": side+1, "commands_Nm": [-0.2, 0.2], "joint_velocity_rad_s": signs})
    model.opt.gravity[:] = original_gravity
    clamp_checks = []
    for side in (0, 1):
        for command in (-4.0, 4.0):
            probe = mujoco.MjData(model)
            mujoco.mj_resetDataKeyframe(model, probe, 0)
            probe.ctrl[4+side] = command
            mujoco.mj_forward(model, probe)
            actual = float(probe.qfrc_actuator[vidx[4+side]])
            np.testing.assert_allclose(actual, np.sign(command)*2.8, atol=1e-10)
            clamp_checks.append({"wheel": side+1, "requested_Nm": command, "applied_Nm": actual})
    complete = not interrupted and error is None and data.time >= duration - 1e-6
    passed = complete and len(seen_wheels) == 2 and peak_gap < 0.005 and peak_penetration < 0.01 and contacts_other_than_ground == 0
    report = {
        "model": str(path), "mass_kg": float(model.body_mass.sum()),
        "free_joints": int(sum(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE)),
        "actuator_order": HIP_NAMES + WHEEL_NAMES,
        "torque_limits_Nm": model.actuator_ctrlrange[:, 1].tolist(),
        "controller": {"hip_kp": 50, "hip_kd": 0.8, "wheel_torque_Nm": [0, 0], "balance_controller_present": False},
        "wheel_radius_m": radius, "initial_wheel_clearance_m": initial_clearance,
        "wheel_sides_with_ground_contact": sorted(seen_wheels),
        "first_wheel_contact_s": first_wheel_contact, "first_tilt_over_45deg_s": first_fall,
        "first_chassis_ground_contact_s": first_chassis_contact,
        "fell_or_body_ground_contact": first_fall is not None or first_chassis_contact is not None,
        "max_base_tilt_deg": float(np.rad2deg(max_tilt)),
        "max_loop_gap_mm": peak_gap*1000, "max_ground_penetration_mm": peak_penetration*1000,
        "peak_actual_torque_Nm": peak_torque.tolist(),
        "simulated_seconds": float(data.time), "completed": complete,
        "error": error, "checks_passed": passed,
        "mujoco_warning_counts": [int(w.number) for w in data.warning],
        "self_collision": "disabled by explicit masks; CAD meshes are visual only; proxy contacts are robot-ground only",
        "wheel_drive_sign_checks": pulse_results,
        "wheel_torque_clamp_checks": clamp_checks,
        "scope": "Contact and numeric smoke test only; a fall without wheel balance control is expected, not a failed balance policy.",
    }
    (output / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    (OUT / "latest-report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    with (output / "motion.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "base_x", "base_y", "base_z", "tilt_deg",
                         *[f"torque_{i}_Nm" for i in range(6)], "max_loop_gap_mm", "ground_force_z_N", "ncon"])
        writer.writerows(rows)
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Reports: {output}")
    if not passed and not interrupted:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
