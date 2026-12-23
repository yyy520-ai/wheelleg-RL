"""Keyboard commands injected at sensor sampling, using the deployed velocity commands."""
import math


class KeyboardControl:
    def __init__(self, spec, speed=.06, yaw_rate=.3):
        if (not math.isfinite(speed) or not 0 < speed <= spec['velocity_command']['max_m_s'] or
                not math.isfinite(yaw_rate) or not 0 < yaw_rate <= spec['yaw_command']['max_rad_s']):
            raise ValueError('Keyboard speed/yaw rate must be positive and within the policy limits')
        self.speed, self.yaw_rate = speed, yaw_rate
        self.quit = False
        self.reset()

    def reset(self):
        self.keys = set()
        self.paused = self.reset_requested = False
        self.message = 'W/S forward/back | A/D turn | Space stop | R reset P pause Q quit'

    def release_all(self):
        self.keys.clear()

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
        return state
