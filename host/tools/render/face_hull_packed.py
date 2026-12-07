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
    'vBjIozAh16CcqQF8oMQPnv/Z8x8S/L2e'
)
