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
