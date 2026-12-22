"""Banked-dive vertical thrust floor for the compiled crafts' steps (`bodied`), past a dive's speed.

Twin of `kit.dive_vertical`: the floor tilts past level only where the craft corners hard and runs fast.
"""
from typing import Any

from machine.aircraft.helicopter.kit import SO3


def dive_vertical_np(ay_raw, a_horiz, light_val, falling, gravity, *, speed, moving: Any = 1.0):
    """Banked-dive vertical thrust floor matching `kit.dive_vertical`, at `speed` m/s along the floor."""
    import numpy as np
    blend = np.clip((a_horiz - SO3['dive_start_g'] * gravity) / (SO3['dive_span_g'] * gravity), 0.0, 1.0) * np.clip(
        (speed * moving - SO3['dive_start_m_s']) / SO3['dive_span_m_s'], 0.0, 1.0)
    ay_floor = (1.0 - blend) * (light_val * gravity) + blend * np.minimum(
        light_val * gravity, SO3['dive_tilt_share'] * a_horiz)
    ay_des = np.maximum(ay_raw, ay_floor)
    return ay_des, np.where(falling, np.minimum(0.0, ay_des), ay_des)
