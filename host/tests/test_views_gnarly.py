#!/usr/bin/env python3
"""C11 retrofuturism suite: FLIR, degauss, HV brownout, P7 radar, gimbal RF, VU, Sync, and hex."""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from gynoid_kit import Report
from tools.dev.focus import chosen


def test_flir_and_degauss_brownout(report):
    """C11 SIMD FLIR ironbow grading, Ctrl+D degauss coil, HV brownout, and H-sync lock-in."""
    import numpy as np
    from coaxial.graphics import quadcopter, shapes
    from rich.console import Console
    from rich.panel import Panel
    from terminal.ui import bindings, chrome, crt_coil, crt_fx, phosphor
    from terminal.views.quad import keys as craft_keys
    from tools.cores import raster_retro as c_retro

    depth = np.array([[0.0, 0.5, 0.5]], np.float64)
    rgba = np.array([[[10, 20, 30, 255], [40, 50, 70, 255], [245, 75, 20, 255]]], np.uint8)
    ok_flir = c_retro.flir_grade(depth, rgba, 88.0, 25.0)
    bg_same = tuple(rgba[0, 0, :3].tolist()) == (10, 20, 30)
    cold_indigo = int(rgba[0, 1, 2]) > int(rgba[0, 1, 0]) and int(rgba[0, 1, 2]) > 70
    hot_bright = int(rgba[0, 2, 0]) > 220 and int(rgba[0, 2, 1]) > 140
    pose_q = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 12.0), 'acc': (0.0, 36.0, 0.0),
              'turn': shapes.turn_about('z', 0.0), 'h': 2.0}
    rot_q = [(0.1, 450.0, 82.0, 76.0, 68.0)] * 4
    flir_spec = {'_craft_inset': ((0.0, 0.0, 0.0), False, False, False, False,
                                  [(0.1, 450.0, 65.0)] * 4, ('FL', 'FR', 'RL', 'RR'),
                                  60.0, 90.0, {}, (1, True), True, True, True, 48.2, 84.0)}
    flir_lines = quadcopter.render(pose_q, rot_q, 96, 28, gate=1, inset=flir_spec, clock=2.0)
    flir_plain = '\n'.join(flir_lines)
    report.check('C11 SIMD FLIR ironbow grades cold vs molten thermal parts and renders FLIR badge + hex strip',
                 ok_flir and bg_same and cold_indigo and hot_bright
                 and 'FLIR // IRONBOW' in flir_plain and 'WEP_LIM' in flir_plain,
                 f'cold={rgba[0,1,:3].tolist()} hot={rgba[0,2,:3].tolist()}')

    crt_fx.reset_fx()
    leaving, rest = bindings.act_on(craft_keys.PAD, ['\x04'], {'flir': False}, now=10.0)
    dg_u, dg_env = crt_fx.degauss_level(10.08)
    crt_coil.set_brownout(0.85, volts=45.0, now=10.0)
    crt_fx.trigger_sync(now=10.0, burn=False)
    br_ok = crt_coil.brownout_level(10.08) > 0.7 and crt_coil.hsync_level(10.08) > 0.5
    bad_w = []
    con = Console(width=84, height=24, force_terminal=True, color_system='truecolor')
    for prof in phosphor.PROFILES:
        phosphor.set_profile(prof)
        lines = chrome.Crt(Panel('\u28ff' * 30, width=84)).lines(con, con.options.update(width=84, height=24))
        for ri, segs in enumerate(lines):
            w_r = sum(len(s.text) for s in segs)
            if w_r != 84:
                bad_w.append((prof, ri, w_r))
    phosphor.set_profile('spinner')
    crt_fx.reset_fx()
    report.check('Ctrl+D degauss, HV brownout, and H-sync lock-in run C11 grid solver with exact width',
                 leaving is None and not rest and dg_u > 0.0 and dg_env > 0.5 and br_ok and not bad_w,
                 f'dg=({dg_u:.2f},{dg_env:.2f}) br={br_ok} bad={bad_w[:3]}')


def test_p7_radar_gimbal_rf_and_meters(report):
    """P7 radar trail, 16mm/RF gimbal, C11 VU needle & MAGI Sync-Ratio parity, and hex bus strip."""
    import math
    import numpy as np
    from coaxial.graphics import avionics, craft_view, inset as gfx_inset, onboard, retro_meters, retro_sync, shapes
    from machine.aircraft import grounds
    from tools.cores import raster_retro as c_retro

    avionics.reset_radar_trail()
    pts_w = [(math.sin(k * 0.25) * 9.0 + 12.0, 2.0, float(k) * 1.4 - 4.0) for k in range(13)]
    for k, pt in enumerate(pts_w[:-1]):
        avionics.gate_radar(pt, 180.0, 110, 32, 1, grounds, clock=1.0 + k * 0.2)
    rad_t = avionics.gate_radar(pts_w[-1], 180.0, 110, 32, 1, grounds, clock=3.4)
    p7_pks = {avionics.packed(rgb, avionics.RADAR_BG) for rgb in avionics.RADAR_P7_INKS}
    p7_cells = sum(1 for cp, pk in rad_t.values() if pk in p7_pks and 0x2801 <= cp <= 0x28FF)
    # Exercise real NumPy array pose fields (`flying.py` passes ndarrays, never Python tuples).
    pose_np_calm = {'at': np.array([0.0, 4.0, 0.0]), 'vel': np.array([0.0, 0.0, 1.0]),
                    'acc': np.array([0.0, 0.0, 0.0]), 'turn': shapes.turn_about('z', 0.0)}
    pose_np_hard = {'at': np.array([0.0, 1.0, 0.0]), 'vel': np.array([0.0, 0.0, 10.0]),
                    'acc': np.array([0.0, 38.0, 0.0]), 'turn': shapes.turn_about('z', 0.0)}
    rf_calm = onboard.rf_level(pose_np_calm)
    rf_hard = onboard.rf_level(pose_np_hard, over=True)
    full_spec = {'_craft_inset': ((0.0, 0.0, 0.0), True, True, True, True,
                                  [(0.1, 450.0, 65.0)] * 2, ('PROP', 'VECT'),
                                  60.0, 90.0, {}, (99, True), True, True, True, 48.0, 78.0)}
    resolved, is_flir, _pk_c = craft_view.resolve_inset(full_spec, pose_np_hard, 50.0, 16.0, 110, 32, 1, line_=False, field=grounds, clock=2.0)
    pic_clean = onboard.picture((0.0, 2.0, 0.0), (0.0, 0.0, 0.0), 1, False, grounds,
                                vel=(0.0, 0.0, 0.0), clock=1.0, rf_stress=0.0)
    pic_rf = onboard.picture((0.0, 2.0, 0.0), (0.0, 0.0, 0.0), 1, False, grounds,
                             vel=(0.0, 0.0, 0.0), clock=1.0, rf_stress=0.8)
    dock_sp = gfx_inset.docked(pic_clean, 100, 30, 'GIMBAL', '00:00:01', sprockets=True, phase=1.0)
    sp_n = sum(1 for cp, _pk in dock_sp.values() if cp == ord('\u25aa'))
    report.check('P7 phosphor radar trail, 16mm gimbal sprockets, and C11 RF-multipath glitch activate cleanly',
                 p7_cells >= 2 and rf_calm == 0.0 and rf_hard > 0.5 and pic_rf != pic_clean
                 and sp_n >= 8 and bool(resolved) and is_flir,
                 f'p7={p7_cells} rf=({rf_calm:.2f},{rf_hard:.2f}) sp={sp_n} res={len(resolved)}')

    retro_meters.reset_meters()
    vu_par = all(c_retro.vu_needle(14, 4, f, 0.78) == retro_meters.vu_py(14, 4, f, 0.78)
                 for f in (0.0, 0.45, 0.88, 1.0))
    vu_ov = retro_meters.vu_meter(0.95, 110, 32, clock=1.0, taken=rad_t)
    vu_no_hit = bool(vu_ov) and not (set(vu_ov) & set(rad_t))
    lw = [0.6 * (1 if i % 2 else -1) for i in range(16)]
    rw = [-0.5 * (1 if i % 2 else -1) for i in range(16)]
    sync_par = c_retro.sync_waves(10, 3, lw, rw, 0.34) == retro_sync.sync_py(10, 3, lw, rw, 0.34)
    now_eq = {'torque': {'left_hip_pitch': 12.0, 'left_knee': 12.0, 'left_ankle_pitch': 12.0,
                         'right_hip_pitch': 12.0, 'right_knee': 12.0, 'right_ankle_pitch': 12.0}}
    s_ok = []
    for _ in range(4):
        s_ok = retro_sync.sync_scope(now_eq, 0.96, 0.96, 'NOMINAL')
    retro_meters.reset_meters()
    now_div = {'torque': {'left_hip_pitch': 42.0, 'left_knee': 45.0, 'left_ankle_pitch': 38.0,
                          'right_hip_pitch': -40.0, 'right_knee': -42.0, 'right_ankle_pitch': -35.0}}
    s_bad = []
    for _ in range(4):
        s_bad = retro_sync.sync_scope(now_div, 0.40, 0.45, 'CRITICAL')
    ok_txt = '\n'.join(r.plain for r in s_ok)
    bad_txt = '\n'.join(r.plain for r in s_bad)
    pose_h = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 8.0), 'acc': (0.0, 12.0, 0.0)}
    hx_ok = retro_meters.hex_bus_strip(pose_h, [{'amps': 22.0}], 56.4, 96.0, 100, 28, clock=1.0, over=False, worst_soa=0.52)
    hx_hi = retro_meters.hex_bus_strip(pose_h, [{'amps': 22.0}], 56.4, 138.0, 100, 28, clock=1.0, over=False, worst_soa=0.80)
    hx_hot = retro_meters.hex_bus_strip(pose_h, [{'amps': 22.0}], 56.4, 154.0, 100, 28, clock=1.0, over=False, worst_soa=0.90)
    hx_txt = ''.join(chr(hx_ok[k][0]) for k in sorted(hx_ok))
    hi_txt = ''.join(chr(hx_hi[k][0]) for k in sorted(hx_hi))
    hot_txt = ''.join(chr(hx_hot[k][0]) for k in sorted(hx_hot))
    report.check('C11 VU needle & MAGI Sync-Ratio match Python bit-for-bit and detect desync + MOSFET hex alarm',
                 vu_par and vu_no_hit and sync_par and 'LOCKED' in ok_txt and 'DESYNC!' in bad_txt
                 and 'CRC:OK' in hx_txt and 'THM_HI' in hi_txt and 'THM_SOA' in hot_txt,
                 f'vu={vu_par}/{vu_no_hit} sync={sync_par} hx={hx_txt.strip()!r} hot={hot_txt.strip()!r}')

    # Rotor observer right-column Tektronix FOC panel replaces PHASES with 5 exact 36-cell rows.
    from coaxial.graphics import foc_panel
    foc_panel.reset_rotor_wave()
    r_rows = []
    for k in range(6):
        r_rows = foc_panel.rotor_rows(2.5, 18.0 - 4.0 * k, 0.7 * k, 180.0, (14.2, -7.1, -7.1), 50.0, clock=0.2 * k)
    widths = [len(ln.plain) for ln in r_rows]
    r_txt = '\n'.join(ln.plain for ln in r_rows)
    report.check('rotor observer Tektronix FOC panel emits 5 exact 36-cell P31 rows with Id/Iq and 3-phase readouts',
                 len(r_rows) == 5 and widths == [36] * 5 and 'Id' in r_txt and 'Iq' in r_txt
                 and 'A+14.2' in r_txt and 'B -7.1' in r_txt,
                 f'widths={widths} head={r_rows[0].plain!r}')

    # Board Attitude Tektronix P31 quaternion S3 sphere + 4-channel oscilloscope C11 parity & layout.
    from coaxial.graphics import quat_panel
    quat_panel.reset_quat_scope()
    q_par_s = (c_retro.quat_sphere(14, 6, 0.25, -0.15, 0.35, 0.89, [0.1, 0.2], wake_y=[0.05, 0.12])
               == quat_panel.sphere_py(14, 6, 0.25, -0.15, 0.35, 0.89, [0.1, 0.2], wake_y=[0.05, 0.12]))
    qi_h = [0.4 * math.sin(k * 0.4) for k in range(16)]
    qj_h = [0.3 * math.cos(k * 0.3) for k in range(16)]
    qk_h = [0.2 * math.sin(k * 0.2 + 1.0) for k in range(16)]
    qw_h = [math.sqrt(max(0.0, 1.0 - a * a - b * b - c * c)) for a, b, c in zip(qi_h, qj_h, qk_h)]
    q_par_w = (c_retro.quat_waves(19, 4, qi_h, qj_h, qk_h, qw_h)
               == quat_panel.waves_py(19, 4, qi_h, qj_h, qk_h, qw_h))
    q_rows = []
    ux, uy, uz = 2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0
    for k in range(8):
        ang = k * 0.18
        s_a, c_a = math.sin(ang), math.cos(ang)
        q_rows = quat_panel.quat_rows((s_a * ux, s_a * uy, s_a * uz, c_a), clock=1.0 + k * 0.05)
    q_widths = [len(ln.plain) for ln in q_rows]
    q_txt = '\n'.join(ln.plain for ln in q_rows)
    q_drift = quat_panel.quat_rows((0.6, 0.3, 0.4, 0.5), clock=2.0)
    report.check('C11 Tektronix P31 quaternion sphere & 4-ch waves match Python bit-for-bit and emit 6x36 rows',
                 q_par_s and q_par_w and len(q_rows) == 6 and q_widths == [36] * 6
                 and 'w' in q_txt and 'd/s' in q_txt and 'DRIFT' in q_drift[0].plain
                 and 'i' in q_txt and 'j' in q_txt and 'k' in q_txt,
                 f'par=({q_par_s},{q_par_w}) widths={q_widths} head={q_rows[0].plain!r}')

    # Vertical high-speed upward quad climb emits an isotropic deep wake (>10 vertical dots, unclipped at 9.5).
    from coaxial.graphics import card, engine, gpu, gpu_motion, quadcopter
    found = card.adapter()
    if found is not None:
        w_u, h_u, dt_u = 120, 36, 0.033
        r4 = [(0.2, 220.0, 35.0, 32.0, 28.0)] * 4
        fine_up = engine.fine(engine.camera(w_u, h_u, 2.0, distance=2.0 * quadcopter.SIGHT, zoom=1.0))
        with gpu.LitRaster(found=found) as lr:
            wb = gpu_motion.world_blur_for(lr)
            assert wb is not None
            gpu_motion.reset_motion()
            for k, (y, vy) in enumerate(((1.0, 5.0), (1.42, 13.0), (2.06, 20.5))):
                p, n, u, mat, idx = quadcopter._posed({'at': (0.0, y, 0.0), 'vel': (0.0, vy, 0.0),
                                                       'turn': shapes.turn_about('z', 0.0)}, r4, False)
                dep_up, _ = lr.raster(p, n, u, mat, idx, shapes.view(30.0, 12.0), fine_up,
                                      centre=(0.0, y, 0.0), reach=3.0, clock=12.0 + k * dt_u)
            up_out = wb.render_mesh(w_u, h_u, lr, gpu_motion.mask_vacated(dep_up), chased=False)
        cy_up = np.nonzero(np.asarray(dep_up) > 0.0)[0]
        by_up = np.nonzero(np.asarray(up_out[0][0]))[0] if up_out else np.array([], int)
        up_tail = (int(by_up.max()) - int(cy_up.max())) if (len(by_up) and len(cy_up)) else 0
        report.check('high-speed upward quad climb emits unclipped isotropic vertical motion-blur wake',
                     up_tail >= 10, f'up_tail={up_tail}')


def test_futaba_mode2_transmitter_overlay(report):
    """Futaba Mode 2 RC transmitter docks bottom-center for all four craft, yields cleanly, and toggles on J."""
    from coaxial.graphics import (aerobat as aero_gfx, avionics, craft_view, foc_panel, helicopter as heli_gfx,
                                  ornithopter as orni_gfx, quadcopter, rc_tx, retro_meters, shapes)
    from machine.aircraft import grounds
    from terminal.views.quad import keys as craft_keys

    rc_tx.reset_tx()
    turn0 = shapes.turn_about('z', 0.0)
    aero_s = rc_tx.sticks_of('aerobat', {'controls': (1.0, -0.30, -0.45, 0.55), 'spin': (0.0, 4.0, 0.0)},
                             [{'w': 550.0}, {'w': 550.0}], 785.0)
    quad_s = rc_tx.sticks_of('quad', {'spin': (1.5, -2.0, 2.5)},
                             [{'w': 320.0}, {'w': 380.0}, {'w': 420.0}, {'w': 360.0}], 451.0)
    heli_s = rc_tx.sticks_of('helicopter', {'controls': (-0.50, 0.25, -0.35, 0.10), 'spin': (0.0, -3.0, 0.0)},
                             [{'w': 300.0}, {'w': 900.0}], 450.0)
    orni_s = rc_tx.sticks_of('ornithopter', {'controls': (0.45, -0.20, 0.30, 0.0), 'spin': (0.0, 2.0, 0.0)},
                             [{'w': 320.0}, {'w': 320.0}], 450.0)
    idle_s = rc_tx.sticks_of('quad', {'spin': (0.0, 0.0, 0.0)}, [{'w': 0.0}] * 4, 451.0)
    signs_ok = (aero_s[0] < -0.3 and aero_s[1] > 0.2 and aero_s[2] > 0.8 and aero_s[3] < -0.2
                and quad_s[0] > 0.2 and quad_s[1] > 0.5 and quad_s[2] > 0.3 and quad_s[3] > 0.2
                and heli_s[0] > 0.3 and heli_s[1] == -0.50 and heli_s[2] < -0.2 and heli_s[3] > 0.2
                and orni_s[0] < -0.2 and orni_s[1] == 0.45 and orni_s[2] > 0.2 and orni_s[3] < -0.1
                and idle_s[:4] == (0.0, -1.0, 0.0, 0.0))
    report.check('Futaba Mode 2 stick extraction maps THR/COL/STR, RUD, ELE, AIL across all four craft',
                 signs_ok, f'aero={aero_s[:4]} quad={quad_s[:4]} heli={heli_s[:4]} orni={orni_s[:4]}')

    # Dock bottom-center cleanly without colliding with radar, VU, FOC, or hex strip.
    rad = avionics.gate_radar((0.0, 2.0, 0.0), 180.0, 108, 34, 1, grounds, clock=1.0)
    vu = retro_meters.vu_meter(0.5, 108, 34, clock=1.0, taken=rad)
    foc = foc_panel.docked([{'angle': 0.1, 'w': 400.0, 'amps': 20.0}] * 2, ('PROP', 'VECT'), 108, 34, taken={**rad, **vu})
    taken = {**rad, **vu, **foc}
    tx_cells = rc_tx.docked(aero_s, 108, 34, clock=1.0, taken=taken)
    bot_r = max(r for r, _c in tx_cells)
    lft_c, rgt_c = min(c for _r, c in tx_cells), max(c for _r, c in tx_cells)
    hx = retro_meters.hex_bus_strip({'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 5.0), 'acc': (0.0, 0.0, 0.0)},
                                    [{'amps': 12.0}], 58.0, 32.0, 108, 34, clock=1.0, taken={**taken, **tx_cells})
    txt = ''.join(chr(tx_cells[k][0]) for k in sorted(tx_cells))
    no_fit = rc_tx.docked(aero_s, 40, 20, clock=1.0)
    held = {'tx': True}
    craft_keys.PAD['keys']['j'](held, 'j', 1.0)
    off = held['tx']
    craft_keys.PAD['keys']['J'](held, 'J', 2.0)
    report.check('Futaba transmitter docks bottom-center, clears adjacent HUD widgets, and toggles on J',
                 bool(tx_cells) and not (set(tx_cells) & set(taken)) and not (set(tx_cells) & set(hx))
                 and bot_r == 33 and abs((lft_c + rgt_c) * 0.5 - 53.5) <= 1.0
                 and 'FUTABA M2' in txt and 'THR/RUD' in txt and 'ELE/AIL' in txt and 'AERO' in txt
                 and not no_fit and off is False and held['tx'] is True,
                 f'bot={bot_r} cols=({lft_c},{rgt_c}) off={off}')

    # Live render smoke across all four aircraft graphics modules with `_craft_inset`.
    pose = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 8.0), 'acc': (0.0, 0.0, 0.0), 'turn': turn0,
            'h': 2.0, 'controls': (0.4, 0.1, -0.2, 0.3), 'phase': 0.5}
    tags_ok = []
    for gfx, st, rots, lbls, badge in (
        (quadcopter, quad_s, [(0.1, 350.0, 40.0, 38.0, 35.0)] * 4, ('FL', 'FR', 'RR', 'RL'), 'QUAD'),
        (heli_gfx, heli_s, [(0.1, 300.0, 40.0, 38.0, 35.0)] * 2, ('MAIN', 'TAIL'), 'HELI'),
        (orni_gfx, orni_s, [(0.1, 320.0, 40.0, 38.0, 35.0)] * 2, ('FORE', 'AFT'), 'ORNI'),
        (aero_gfx, aero_s, [(0.1, 550.0, 40.0, 38.0, 35.0)] * 2, ('PROP', 'VECT'), 'AERO'),
    ):
        spec = {'_craft_inset': ((0.0, 0.0, 0.0), False, False, False, False,
                                 [(0.1, r[1], 18.0) for r in rots], lbls, 60.0, 90.0, {},
                                 (7, False), False, True, False, 58.0, 40.0, 38.0, 0.0, True, st)}
        res, _fl, _pk = craft_view.resolve_inset(spec, pose, 50.0, 16.0, 104, 34, None, line_=False, field=grounds, clock=1.5)
        plain = '\n'.join(gfx.render(pose, rots, 104, 34, inset=spec, clock=1.5))
        tags_ok.append(bool(res) and 'FUTABA M2' in plain and badge in plain)
    report.check('all four aircraft renderers draw the bottom-center Futaba Mode 2 overlay',
                 all(tags_ok), str(tags_ok))

    # Neutral stick deadband + low-pass damping kills chatter; Futaba stays locked horizontally under banking pitch ladder.
    rc_tx.reset_tx()
    neutral_drift = []
    for k in range(12):
        jit = 0.08 * (1 if k % 2 == 0 else -1)
        rc_tx.docked((jit, 0.25, -jit, jit * 0.8, 'aerobat'), 108, 34, clock=0.05 * k)
        sm = rc_tx.TRAIL['smooth']
        if sm is not None and (abs(sm[0]) > 1e-9 or abs(sm[2]) > 1e-9 or abs(sm[3]) > 1e-9):
            neutral_drift.append(sm)
    tx_lefts = set()
    for roll_deg, vy in ((0.0, 0.0), (28.0, -4.5), (-32.0, -5.0), (45.0, 4.0)):
        p_bank = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, vy, 12.0), 'acc': (0.0, 0.0, 0.0),
                  'turn': shapes.turn_about('z', roll_deg), 'h': 2.0}
        spec_b = {'_craft_inset': ((0.0, 0.0, 0.0), True, True, True, True,
                                   [(0.1, 450.0, 22.0)] * 2, ('PROP', 'VECT'),
                                   60.0, 90.0, {}, (15, True), True, True, False, 56.4, 42.0, 42.0, 0.0, True, aero_s)}
        res_b, _, _ = craft_view.resolve_inset(spec_b, p_bank, 35.0, 12.0, 108, 34, 1, line_=False, field=grounds, clock=2.0)
        bot_cols = [c for (r, c), (cp, _pk) in res_b.items() if r == 33 and cp == ord('\u2570')]
        if bot_cols:
            tx_lefts.add(bot_cols[0])
    report.check('Futaba gimbals damp neutral chatter and stay horizontally locked under banking pitch ladder',
                 not neutral_drift and tx_lefts == {40},
                 f'drift={len(neutral_drift)} tx_lefts={sorted(tx_lefts)}')


def test_centered_compass_and_dcbus_stack(report):
    """DC bus/temp telemetry strip anchors on row 0 directly above the viewport-centered compass tape."""
    from coaxial.graphics import avionics_retro, craft_view, engine, reticle, retro_meters, shapes
    from machine.aircraft import grounds

    pose = {'at': (0.0, 2.0, 0.0), 'vel': (0.0, 0.0, 12.0), 'acc': (0.0, 6.0, 0.0),
            'turn': shapes.turn_about('z', 0.0), 'h': 2.0}
    m = shapes.view(35.0, 12.0)
    st = (0.0, 0.2, 0.1, -0.1, 'QUAD', 'THR', 'COL')
    bad = []
    for w in (148, 124, 108, 96):
        spec = {'_craft_inset': ((0.0, 0.0, 0.0), True, True, True, True,
                                 [(0.1, 450.0, 22.0)] * 4, ('FL', 'FR', 'RR', 'RL'),
                                 60.0, 90.0, {}, (w, True), True, True, False, 56.4, 42.0, 42.0, 0.25, True, st)}
        inset, _fl, _pk = craft_view.resolve_inset(spec, pose, 35.0, 12.0, w, 34, 1, line_=False, field=grounds, clock=2.0)
        gimbal_l = w - 38
        hx_cols = sorted(c for r, c in inset if r == 0 and c < gimbal_l)
        c_mid = reticle.compass_mid(w, set(inset), (1, 2))
        c_ov = reticle.compass_tape(pose['at'], m, w, 34, gate=1, field=grounds, taken=set(inset), row=1)
        c1_cols = sorted(c for r, c in c_ov if r == 1)
        c2_cols = sorted(c for r, c in c_ov if r == 2)
        if not hx_cols or not c1_cols or not c2_cols or (set(c_ov) & set(inset)):
            bad.append((w, 'missing_or_overlap', len(hx_cols), len(c1_cols), len(set(c_ov) & set(inset))))
            continue
        hx_mid = 0.5 * (hx_cols[0] + hx_cols[-1])
        cp_mid = 0.5 * (c1_cols[0] + c1_cols[-1])
        if abs(hx_mid - cp_mid) > 0.6 or c_mid is None or max(hx_cols[-1], c1_cols[-1]) >= gimbal_l - 1:
            bad.append((w, 'misaligned', hx_mid, cp_mid, gimbal_l))
        if w >= 108 and (abs(cp_mid - w // 2) > 0.5 or abs(hx_mid - w // 2) > 0.5):
            bad.append((w, 'not_centered', hx_mid, cp_mid, w // 2))

    # When DC bus strip is toggled off, compass rises to row 0..1 centered; FLIR + PASS clear compass cleanly.
    spec_off = {'_craft_inset': ((0.0, 0.0, 0.0), True, False, False, False,
                                 [(0.1, 450.0, 22.0)] * 4, ('FL', 'FR', 'RR', 'RL'),
                                 60.0, 90.0, {}, (10, False), False, False, False, 56.4, 42.0, 42.0, 0.0, True, st)}
    ins_off, _, _ = craft_view.resolve_inset(spec_off, pose, 35.0, 12.0, 124, 34, 1, line_=False, field=grounds, clock=2.0)
    fine = engine.fine(engine.camera(124, 34, 2.0, distance=10.0, zoom=1.0))
    _b, _f, merged_off = reticle.overlays(pose, m, fine, pose['at'], 124, 34, 2.0, gate=1, field=grounds, inset=ins_off)
    off_r0 = sorted(c for r, c in (merged_off or {}) if r == 0 and c < 124 - 38)
    off_centered = bool(off_r0) and abs(0.5 * (off_r0[0] + off_r0[-1]) - 62.0) <= 0.5

    hx_only = retro_meters.hex_bus_strip(pose, [{'amps': 22.0}], 56.4, 82.0, 124, 34, clock=1.0)
    fl_b = retro_meters.flir_badge(82.0, 124, 34, taken=hx_only)
    cp_b = reticle.compass_tape(pose['at'], m, 124, 34, gate=1, field=grounds, taken={**hx_only, **fl_b}, row=1)
    avionics_retro.reset_gate_pass()
    avionics_retro.gate_pass_banner(1, 124, 34, clock=2.0, taken={**hx_only, **cp_b})
    pb = avionics_retro.gate_pass_banner(2, 124, 34, clock=2.1, taken={**hx_only, **cp_b})
    stack_ok = ({r for r, _c in fl_b} == {3} and bool(cp_b) and bool(pb)
                and not (set(cp_b) & set(fl_b)) and not (set(pb) & set(cp_b)))
    report.check('compass centers at viewport mid directly beneath row-0 DC bus strip across widths without overlap',
                 not bad and off_centered and stack_ok,
                 f'bad={bad} off_centered={off_centered} stack_ok={stack_ok}')


ROSTER = (test_flir_and_degauss_brownout, test_p7_radar_gimbal_rf_and_meters,
          test_futaba_mode2_transmitter_overlay, test_centered_compass_and_dcbus_stack)


def main(argv=None):
    """Run all gnarly C11 retrofuturism checks, or those matching `argv`."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
