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
    '/gPRB76e'
)
