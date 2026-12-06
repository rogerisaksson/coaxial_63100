"""Baked face hull tables: per-camera calibration and the packed hull grids (face_hull bakes them)."""

#: Per-camera native-resolution 6-DoF calibration `(dfov, dtx, dty, dtz, dcx_px, dcy_px)`.
CAM_DELTAS: dict[str, tuple[float, ...]] = {
    'front': (0.0000, 0.0000, 0.0000, 0.0000, 3.5000, 1.5000),
    'profile90': (0.0280, -0.1120, 0.6600, 0.0000, -5.7850, 0.2850, -0.4900),
    'threeQuarter': (0.6971, -4.4615, -0.0750, -0.9525, -2.4850, -1.2850, -1.1200),
    'rear': (1.0540, 0.2920, 0.1050, 1.2000, 1.8050, -11.0850, 0.1400),
}

#: Byte-delta 2D-Lorenzo compressed base64 tables (`head_dr`, `neck_xz`, `panel_grids`, `front_outer_x`).
HULL_PACKED = (
    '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'
    'Z1DO1JT6SIkfff+z7z+pb7me'
)
