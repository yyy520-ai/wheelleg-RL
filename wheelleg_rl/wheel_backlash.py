"""Gearbox backlash between the M3508 rotor and the wheel (output-side angles).

Lumped model: while the gear teeth are in contact the commanded torque reaches the wheel;
when the torque reverses the rotor (reflected inertia `rotor_inertia`) first has to cross the
gap on its own and the wheel gets no motor torque until the teeth meet on the other side.
The rotor inertia stays lumped in the wheel joint armature in MuJoCo, so this only models the
torque dead time, not the impact. gap = 0 passes the torque straight through.
"""
import numpy as np


class WheelBacklash:
    def __init__(self, rotor_inertia, dt):
        self.rotor_inertia, self.dt = float(rotor_inertia), float(dt)
        self.gap = np.zeros(2)

    def reset(self, gap_rad, rng):
        self.gap = np.asarray(gap_rad, float)
        self.offset = rng.uniform(-0.5, 0.5, 2)*self.gap   # rotor angle - wheel angle
        self.side = np.zeros(2)                              # +1/-1 teeth in contact, 0 free
        self.rotor_speed = np.zeros(2)

    def __call__(self, torque, wheel_speed):
        out = np.zeros(2)
        for i in range(2):
            tau, half = float(torque[i]), self.gap[i]/2
            if half <= 0:
                out[i] = tau
                continue
            if self.side[i] != 0:
                if tau*self.side[i] > 0:
                    out[i] = tau
                    continue
                self.side[i] = 0
                self.rotor_speed[i] = wheel_speed[i]
            self.rotor_speed[i] += tau/self.rotor_inertia*self.dt
            self.offset[i] += (self.rotor_speed[i] - wheel_speed[i])*self.dt
            if abs(self.offset[i]) >= half:
                self.side[i] = np.sign(self.offset[i])
                self.offset[i] = self.side[i]*half
                self.rotor_speed[i] = wheel_speed[i]
                out[i] = tau if tau*self.side[i] > 0 else 0.0
        return out
