"""Measured wheel gearbox friction: stiction > running friction, per wheel and direction.

MuJoCo `frictionloss` is a single dry-friction level, so it cannot by itself make
breakaway larger than running friction. Here each wheel has a stick/slip state:

- stuck:  dof_frictionloss = breakaway (resampled from the measured samples each
          time the wheel re-sticks, which stands in for the angle dependence)
- moving: dof_frictionloss = coulomb[dir], plus viscous[dir] * speed via qfrc_applied

A stuck wheel starts moving once |speed| > BREAK_SPEED; a moving wheel sticks again
when |speed| < STICK_SPEED. The torque surplus at the switch (breakaway - coulomb)
is what makes the real wheel "not move, then shoot off".
"""
import json
from pathlib import Path

import mujoco
import numpy as np

DEFAULT_PARAMS = Path(__file__).resolve().parents[1] / "calibration" / "wheel-friction.json"
BREAK_SPEED_RAD_S = 0.1
STICK_SPEED_RAD_S = 0.02
MODES = ("none", "measured", "random")
FRICTION_SOLREF = (0.002, 1.0)
FRICTION_SOLIMP = (0.99, 0.999)
RANDOM_SCALE = (0.75, 1.25)   # per-episode, per-wheel, per-quantity scale in "random" mode


class WheelFriction:
    def __init__(self, model, mode="measured", params_path=DEFAULT_PARAMS):
        if mode not in MODES[1:]:
            raise ValueError(f"wheel friction mode must be one of {MODES[1:]}")
        self.model, self.mode = model, mode
        self.params_path = Path(params_path)
        self.params = json.loads(Path(params_path).read_text(encoding="utf-8"))
        wheels = [self.params["wheels"][n] for n in ("right", "left")]
        self.dofs = np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, w["joint"])]
                              for w in wheels])
        # [wheel, direction(pos=0, neg=1)]
        self.coulomb0 = np.array([[w["coulomb_nm"]["pos"], w["coulomb_nm"]["neg"]] for w in wheels])
        self.viscous0 = np.array([[w["viscous_nm_per_rad_s"]["pos"], w["viscous_nm_per_rad_s"]["neg"]] for w in wheels])
        self.samples = [np.array(w["breakaway_samples_nm"]) for w in wheels]
        # Default friction constraints are soft (solref 0.02): with the light wheel the
        # "stuck" wheel crept at >10 rad/s under 0.1 N*m. Stiffen them so a stuck wheel
        # creeps < 0.05 rad/s up to breakaway.
        for dof in self.dofs:
            model.dof_solref[dof] = FRICTION_SOLREF
            model.dof_solimp[dof, :2] = FRICTION_SOLIMP
        self.rng = np.random.default_rng()
        self.reset(self.rng)

    def reset(self, rng):
        self.rng = rng
        if self.mode == "random":
            lo, hi = RANDOM_SCALE
            self.scale = rng.uniform(lo, hi, size=(2, 3))  # wheel x (breakaway, coulomb, viscous)
        else:
            self.scale = np.ones((2, 3))
        self.coulomb = self.coulomb0 * self.scale[:, 1:2]
        self.viscous = self.viscous0 * self.scale[:, 2:3]
        self.stuck = np.ones(2, bool)
        self.breakaway = np.array([self._draw(i) for i in range(2)])
        self.events = 0
        self.stuck_steps = 0
        self.steps = 0

    def _draw(self, i):
        return max(float(self.rng.choice(self.samples[i])) * self.scale[i, 0], float(self.coulomb[i].max()))

    def apply(self, data):
        """Call before every mj_step. Returns indices of wheels that just broke away."""
        broke = []
        for i, dof in enumerate(self.dofs):
            w = float(data.qvel[dof])
            if self.stuck[i] and abs(w) > BREAK_SPEED_RAD_S:
                self.stuck[i] = False
                self.events += 1
                broke.append(i)
            elif not self.stuck[i] and abs(w) < STICK_SPEED_RAD_S:
                self.stuck[i] = True
                self.breakaway[i] = self._draw(i)
            d = 0 if w >= 0 else 1
            self.model.dof_frictionloss[dof] = self.breakaway[i] if self.stuck[i] else self.coulomb[i, d]
            data.qfrc_applied[dof] = 0.0 if self.stuck[i] else -self.viscous[i, d] * w
        self.steps += 1
        self.stuck_steps += int(self.stuck.any())
        return broke

    def describe(self):
        return {"mode": self.mode, "params": str(self.params_path.name),
                "break_speed_rad_s": BREAK_SPEED_RAD_S, "stick_speed_rad_s": STICK_SPEED_RAD_S,
                "random_scale": RANDOM_SCALE if self.mode == "random" else None}
