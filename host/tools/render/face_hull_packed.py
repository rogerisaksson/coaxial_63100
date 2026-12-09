"""Baked face hull tables: per-camera calibration and the packed hull grids (face_hull bakes them)."""

#: Per-camera native-resolution 6-DoF calibration `(dfov, dtx, dty, dtz, dcx_px, dcy_px)`.
CAM_DELTAS: dict[str, tuple[float, ...]] = {
    'front': (0.0000, 0.0000, 0.0000, 0.0000, 3.5000, 1.5000),
    'profile90': (0.0280, -0.1120, 0.6600, 0.0000, -5.7850, 0.2850, -0.4900),
    'threeQuarter': (0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 1.1453),
    'rear': (1.0540, 0.2920, 0.1050, 1.2000, 1.8050, -11.0850, 0.1400),
}

#: Byte-delta 2D-Lorenzo compressed base64 tables (`head_dr`, `neck_xz`, `panel_grids`, `front_outer_x`).
HULL_PACKED = (
    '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'
)
