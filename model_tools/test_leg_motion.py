"""Fixed-base, sequential +/-5 degree joint checks in simulation only."""
import argparse
import csv
from datetime import datetime
import json
from pathlib import Path
import time

import mujoco
import numpy as np

from calibrate_mass import ROOT, TARGET, load_model
from prepare_motion_model import prepare

JOINTS = ["1腿大腿_joint", "2腿大腿_joint", "3大腿_joint", "4大腿_joint"]
OUT = Path(__file__).resolve().parents[1] / "outputs" / "leg-motion"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true", help="Run without opening a viewer")
    parser.add_argument("--original-model", action="store_true", help="Diagnose the original CAD collision setup")
    args = parser.parse_args()
    model_path = TARGET if args.original_model else prepare()
    model = load_model(model_path.read_text(encoding="utf-8"), ROOT)
    assert not np.any(model.jnt_type == mujoco.mjtJoint.mjJNT_FREE), "This test requires the fixed-base model"
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in JOINTS]
    qidx = model.jnt_qposadr[ids]
    vidx = model.jnt_dofadr[ids]
    actuators = [int(np.flatnonzero(model.actuator_trnid[:, 0] == j)[0]) for j in ids]
    sites = [(int(model.eq_obj1id[i]), int(model.eq_obj2id[i])) for i in range(model.neq)]
    assert model.neq == 2
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    output = OUT / stamp
    output.mkdir(parents=True, exist_ok=True)
    amplitude = np.deg2rad(5)
    settle = 3.0
    period = 6.0
    finish = settle + len(JOINTS) * period + 3.0
    control = np.zeros(model.nu)
    viewer = None
    if not args.headless:
        import mujoco.viewer as viewer_api
        model.vis.headlight.ambient[:] = [0.65, 0.65, 0.65]
        model.vis.headlight.diffuse[:] = [0.7, 0.7, 0.7]
        viewer = viewer_api.launch_passive(model, data)
        viewer.cam.lookat[:] = [0, 0, -0.05]
        viewer.cam.distance = 0.65
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -20

    rows = []
    peaks = np.zeros(4)
    errors = np.zeros(4)
    saturation = np.zeros(4, dtype=int)
    gap_peak = 0.0
    sample_count = 0
    max_contacts = 0
    previous_phase = None
    stopped = None
    all_limits = model.jnt_actfrcrange[:, 1]
    limits = all_limits[ids]
    t_wall = time.perf_counter()
    print("Simulation only: fixed trunk, gravity on, each hip moves +5 deg then -5 deg. Ctrl+C to stop.")
    print(f"Model: {model_path}\nReports: {output}")
    try:
        iteration = 0
        while data.time < finish:
            if viewer is not None and not viewer.is_running():
                stopped = "viewer_closed"
                break
            control[:] = 0
            phase = "settle"
            if data.time >= settle:
                k = int((data.time - settle) / period)
                if k < len(JOINTS):
                    u = ((data.time - settle) - k * period) / period
                    # Zero position, velocity and acceleration at segment boundaries.
                    control[actuators[k]] = amplitude * np.sin(2 * np.pi * u) ** 3
                    phase = JOINTS[k]
                else:
                    phase = "return_home"
            if phase != previous_phase:
                print(f"t={data.time:.1f}s: {phase}")
                previous_phase = phase
            data.ctrl[:] = control
            mujoco.mj_step(model, data)
            if not np.isfinite(data.qpos).all() or not np.isfinite(data.qvel).all():
                stopped = "nonfinite_state"
                break
            if any(w.number for w in data.warning):
                stopped = "mujoco_warning"
                break
            gaps = np.array([np.linalg.norm(data.site_xpos[a] - data.site_xpos[b]) for a, b in sites])
            gap_peak = max(gap_peak, float(gaps.max()))
            if gaps.max() > 0.005:
                stopped = "closure_gap_exceeds_5mm"
                break
            if np.max(np.abs(data.qvel)) > 20:
                stopped = "joint_speed_exceeds_20rad_s"
                break
            torques = data.qfrc_actuator[vidx].copy()
            actual = data.qpos[qidx].copy()
            targets = control[actuators].copy()
            peaks = np.maximum(peaks, np.abs(torques))
            errors = np.maximum(errors, np.abs(actual - targets))
            saturation += np.abs(torques) >= limits * 0.99
            sample_count += 1
            max_contacts = max(max_contacts, data.ncon)
            if iteration % 5 == 0:
                rows.append([data.time, phase, *np.rad2deg(targets), *np.rad2deg(actual),
                             *torques, *gaps * 1000, data.ncon])
            if viewer is not None:
                if iteration % 8 == 0:
                    viewer.sync()
                remaining = t_wall + data.time - time.perf_counter()
                if remaining > 0:
                    time.sleep(min(remaining, 0.02))
            iteration += 1
    except KeyboardInterrupt:
        stopped = "user_interrupted"
    finally:
        if viewer is not None:
            viewer.close()
    completed = stopped is None and data.time >= finish
    passed = completed and gap_peak < 0.001 and np.max(np.rad2deg(errors)) < 3 and not np.any(saturation)
    report = {
        "model": str(model_path), "simulation_only": True,
        "source_model_modified": False, "fixed_base": True,
        "amplitude_deg": 5, "joint_cycle_seconds": period,
        "simulated_seconds": float(data.time), "completed": completed,
        "stop_reason": stopped, "checks_passed": bool(passed),
        "max_closure_gap_mm": gap_peak * 1000,
        "max_contact_points": max_contacts,
        "collision_adjustment": "none" if args.original_model else "two specific mounted motor-housing/closure-bracket pairs excluded; other collision settings retained",
        "max_tracking_error_deg": np.rad2deg(errors).tolist(),
        "peak_actual_joint_actuator_torque_Nm": peaks.tolist(),
        "torque_saturation_fraction": (saturation / max(1, sample_count)).tolist(),
        "joint_order": JOINTS, "joint_torque_limits_Nm": limits.tolist(),
        "mujoco_warning_counts": [int(w.number) for w in data.warning],
        "criteria": {"closure_gap_mm_below": 1, "max_tracking_error_deg_below": 3,
                     "torque_saturation_required": "none", "complete_sequence_required": True},
        "scope": "Small-angle fixed-base check only; not free-base balance, full workspace, or real hardware validation.",
    }
    with (output / "motion.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "phase", *[f"target_{i}_deg" for i in range(1, 5)],
                         *[f"actual_{i}_deg" for i in range(1, 5)],
                         *[f"torque_{i}_Nm" for i in range(1, 5)], "closure_1_mm", "closure_2_mm", "contacts"])
        writer.writerows(rows)
    (output / "report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "latest-report.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"Reports saved: {output}")
    if completed and not passed:
        raise SystemExit(1)
    if stopped and stopped not in ("viewer_closed", "user_interrupted"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
