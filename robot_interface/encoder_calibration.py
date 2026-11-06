"""Convert unwrapped motor-shaft radians into canonical model joint radians."""
import numpy as np


def motor_to_model_position(motor_rad, reference_motor_rad, signs, reductions, q_ref_rad):
    arrays = [np.asarray(v, dtype=float) for v in
              (motor_rad, reference_motor_rad, signs, reductions, q_ref_rad)]
    if any(v.shape != (4,) or not np.isfinite(v).all() for v in arrays):
        raise ValueError('Expected five finite four-element arrays; calibration must be known')
    motor, reference, sign, ratio, q_ref = arrays
    if not np.all(np.isin(sign, [-1, 1])) or not np.all(ratio > 0):
        raise ValueError('Signs must be +/-1 and reductions must be positive')
    return q_ref + sign * (motor - reference) / ratio


def motor_to_model_velocity(motor_rad_s, signs, reductions):
    # Only use this if velocity feedback has independently been confirmed motor-side.
    return motor_to_model_position(motor_rad_s, [0]*4, signs, reductions, [0]*4)
