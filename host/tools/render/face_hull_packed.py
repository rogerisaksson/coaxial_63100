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
    'KEzIMyhnakp9rMSPv//Z9x9MjLme'
)
