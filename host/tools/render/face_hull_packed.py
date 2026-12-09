"""Baked face hull tables: per-camera calibration and the packed hull grids (face_hull bakes them)."""

#: Per-camera native-resolution 6-DoF calibration `(dfov, dtx, dty, dtz, dcx_px, dcy_px)`.
CAM_DELTAS: dict[str, tuple[float, ...]] = {
    'front': (0.0000, 0.0000, 0.0000, 0.0000, 3.5000, 1.5000),
    'profile90': (0.0280, -0.1120, 0.6600, 0.0000, -5.7850, 0.2850, -0.4900),
    'threeQuarter': (0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 0.0000, 1.0260),
    'rear': (1.0540, 0.2920, 0.1050, 1.2000, 1.8050, -11.0850, 0.1400),
}

#: Byte-delta 2D-Lorenzo compressed base64 tables (`head_dr`, `neck_xz`, `panel_grids`, `front_outer_x`).
HULL_PACKED = (
    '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'
)
