"""Keyboard commands injected at sensor sampling, using the deployed motion contract."""
import math

from robot_interface.leg_motion import CONTRACT, validate_program


class KeyboardControl:
    def __init__(self, spec, speed=.06, yaw_rate=.3, *, motion_amplitude_mm=2.,
                 motion_period=6., motion_duration=18.):
        if (not math.isfinite(speed) or not 0 < speed <= spec['velocity_command']['max_m_s'] or
                not math.isfinite(yaw_rate) or not 0 < yaw_rate <= spec['yaw_command']['max_rad_s']):
            raise ValueError('Keyboard speed/yaw rate must be positive and within the policy limits')
        self.spec, self.speed, self.yaw_rate = spec, speed, yaw_rate
        self.motion_settings = {'amplitude_m': motion_amplitude_mm/1000.,
                                'period_s': motion_period, 'duration_s': motion_duration}
        if spec.get('leg_motion'):
            validate_program({'mode': 'heave', **self.motion_settings}, spec)
        elif (motion_amplitude_mm, motion_period, motion_duration) != (2., 6., 18.):
            raise ValueError('Motion settings require a leg-motion policy')
        self.quit = False
        self.reset()

    def reset(self):
        self.keys = set()
        self.paused = self.reset_requested = False
        self.request = None
        self.phase = 'idle'
        self.program = {'mode': 'off'}
        self.started_at = self.stopped_at = 0.
        self.message = 'W/S forward/back | A/D turn | 1 heave 2 sway 0 cancel | Space stop | R reset P pause Q quit'

    def release_all(self):
        self.keys.clear()
        self.request = None

    def press(self, key):
        key = key.lower()
        if key in self.keys:
            return
        self.keys.add(key)
        if key in ('q', 'escape'):
            self.quit = True
        elif key == 'p':
            self.paused = not self.paused
            self.release_all()
            self.keys.add('p')
        elif key == 'r':
            self.reset_requested = True
            self.release_all()
        elif key == 'space':
            self.release_all()
            self.keys.add('space')
            self.request = 'cancel'
        elif not self.paused and key in ('1', '2', '0'):
            self.request = {'1': 'heave', '2': 'sway', '0': 'cancel'}[key]

    def release(self, key):
        self.keys.discard(key.lower())

    def observe(self, env, state):
        """Called once per sensor sample, before shared odometry/history update."""
        speed = self.speed * (int('w' in self.keys)-int('s' in self.keys))
        yaw = self.yaw_rate * (int('a' in self.keys)-int('d' in self.keys))
        if self.paused or 'space' in self.keys:
            speed = yaw = 0.
        env.command_velocity, env.command_yaw_rate = speed, yaw
        state = {**state, 'command_velocity_m_s': speed, 'command_yaw_rate_rad_s': yaw}
        request, self.request = self.request, None
        if not self.spec.get('leg_motion'):
            if request is not None:
                self.message = 'This policy has no leg-motion contract'
            return state
        at = env.steps*env.dt
        if ((self.phase == 'active' and at-self.started_at >= self.program['duration_s']) or
                (self.phase == 'stopping' and at-self.stopped_at >= CONTRACT['ramp_s'])):
            self.phase, self.program = 'idle', {'mode': 'off'}
            self.message = 'Motion complete; standing/driving'
        driving = bool(speed or yaw)
        if self.phase == 'active' and (driving or request is not None):
            self.phase, self.stopped_at = 'stopping', at
            self.message = 'Stopping motion smoothly (2 s)'
        elif request in ('heave', 'sway') and self.phase == 'idle':
            w, x, y, z = state['quaternion_wxyz']
            roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
            pitch = math.asin(max(-1., min(1., 2*(w*y-z*x))))
            settled = (max(abs(roll), abs(pitch)) <= math.radians(5) and
                       max(abs(v) for v in state['wheel_velocity_rad_s']) <= 1.)
            if at < CONTRACT['start_s'] or driving or not settled:
                self.message = 'Motion rejected: wait 5 s, release driving keys and settle upright'
            else:
                self.program = validate_program({'mode': request, **self.motion_settings}, self.spec)
                self.phase, self.started_at = 'active', at
                state['leg_motion_restart'] = True
                self.message = 'Started '+request
        env.motion_program = dict(self.program)
        state.update(leg_motion_program=self.program, leg_motion_cancel=self.phase == 'stopping')
        return state
