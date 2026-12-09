"""Baked face hull tables: per-camera calibration and the packed hull grids (face_hull bakes them)."""

#: Per-camera native-resolution 6-DoF calibration `(dfov, dtx, dty, dtz, dcx_px, dcy_px)`.
CAM_DELTAS: dict[str, tuple[float, ...]] = {
    'front': (0.0000, 0.0000, 0.0000, 0.0000, 3.5000, 1.5000),
    'profile90': (0.0280, -0.1120, 0.6600, 0.0000, -5.7850, 0.2850, -0.4900),
    'threeQuarter': (0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 3.0529),
    'rear': (1.0540, 0.2920, 0.1050, 1.2000, 1.8050, -11.0850, 0.1400),
}

#: Byte-delta 2D-Lorenzo compressed base64 tables (`head_dr`, `neck_xz`, `panel_grids`, `front_outer_x`).
HULL_PACKED = (
    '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'
)
