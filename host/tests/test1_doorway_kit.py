"""Test 1 doorway integration checks: ajar door, 40 mm sill bar, table corner, and 0 N m ankles."""
import math


def _ajar_parity_check(report):
    """Verify `DOOR_AJAR` C vs Python parity: tall frame ramped, interior table full, 0 N m ankles."""
    import numpy as np
    from machine.body import bemf, capsules
    from machine.law import room as law_room, schema, statics
    from machine.stack import wbc, wrench
    from machine.world import physics
    from tools.cores import model, schema as c_schema, schema_twin
    b, world = wbc.Body(), physics.World()
    statics.on_soles(world, b)
    ws = c_schema.laid()
    R0 = model.rotation(world.data.qpos[3:7])
    base = np.r_[R0.ravel(), world.data.qpos[:3]]
    q = world.data.qpos[7:7 + b.n - 6].copy()
    v = np.zeros(b.n)
    v[b.act[law_room.R_SH]] = 1.4
    posed = ws.pose(base, q)
    r_hand = 0.5 * (posed['p0'][15] + posed['p1'][15])
    s = wbc.sense(b, world.data.qpos, v)
    lo, hi = bemf.bounds(v[b.act], 48.0, bemf.PEAK)
    ask = {'stance': (True, True), 'com_acc': np.zeros(3), 'posture': s['q'].copy(),
           'turns': (s['turns'][0]['quat'], s['turns'][1]['quat']), 'swing': {}, 'fold': {}, 'wep': False}
    got = wrench.step(b, s, ask)
    jc = np.vstack([s['feet'][0]['J6'], s['feet'][1]['J6']])
    st = {
        'base': base, 'q': q, 'v': v, 'M': s['M'], 'qacc0': got['qacc'], 'tau0': got['tau'],
        'lo': lo, 'hi': hi, 'bemf_lo': lo, 'bemf_hi': hi, 'jc': jc, 'n_c': 12,
        'box_c': np.array([[r_hand[0], 1.20, r_hand[2] + 0.14], [r_hand[0], 0.72, r_hand[2] + 0.10]]),
        'box_h': np.array([[0.05, 0.90, 0.05], [0.05, 0.04, 0.05]]),
        'box_r': np.repeat(np.eye(3)[None], 2, 0),
        'box_slot': np.array([10, 11], dtype=np.int32),
        'box_kind': np.array([schema.KIND_DOOR, schema.KIND_PLAIN], dtype=np.uint8),
        'box_perm': None, 'cap_yield': None, 'skin_touch': None, 'payloads': (),
        'act': np.ascontiguousarray(b.act, np.int32),
        'ankles': np.ascontiguousarray(law_room.ANKLES, np.int32),
        'floor_y': 0.0, 'kp': schema.KP, 'kd': schema.KD, 'floor_room': law_room.FLOOR_ROOM,
        'influence': schema.INFLUENCE, 'horizon': schema.HORIZON,
        'approach_window': law_room.APPROACH_WINDOW, 'priority_ratio': law_room.PRIORITY_RATIO,
        'damp': law_room.STANCE_DAMP, 'alpha': capsules.ALPHA, 'spill_kg': schema.SPILL_KG,
        'slabs': capsules.SLABS, 'step_min_m': law_room.STEP_MIN_M,
        'furn_max_h': law_room.FURNITURE_MAX_H, 'surprise_n': law_room.SURPRISE_N, 'n_box': 2,
        'target_slot': -1, 'furn_mode': 0, 'door_open': law_room.DOOR_AJAR,
    }
    c_res, py_res = ws.step(st), schema_twin.room_step_twin(st)
    ank = list(law_room.ANKLES)
    cp_err = max(float(np.max(np.abs(c_res['tau'] - py_res['tau']))),
                 float(np.max(np.abs(c_res['qacc'] - py_res['qacc']))),
                 float(np.max(np.abs(c_res['row_kkt'] - py_res['row_kkt']))))
    ank_err = float(np.max(np.abs(c_res['dtau'][ank])))
    mode_door = law_room._door_open({'twist': (0.5, 0.0, 0.0)}, {'ajar': True, 'phase': 'door'})
    mode_walk = law_room._door_open({'twist': (0.5, 0.0, 0.0)}, {'ajar': True, 'phase': 'walk'})
    report.check('DOOR_AJAR ramps tall frame while keeping table full (C==Py %.1e, ankles %.1e N m)' % (cp_err, ank_err),
                 mode_door == law_room.DOOR_AJAR and mode_walk == law_room.DOOR_SHUT
                 and c_res['evaded'] and cp_err < 1e-13 and ank_err == 0.0,
                 (mode_door, mode_walk, c_res['evaded'], cp_err, ank_err))


def test_test1_door_sill_and_table_corner(report):
    """Test 1 end-to-end: 0.80 ajar door, 40 mm sill bar, and interior table corner with 0 N m ankles."""
    from tools.sim import doorway
    _ajar_parity_check(report)
    got = doorway.run(0.8, 25.0)
    yaw_ok = 48.0 <= abs(float(got['chest_yaw_600_deg'])) <= 72.0
    tuck_ok = min(got['elbows_600_deg']) >= 20.0 and max(got['rolls_600_deg']) <= -3.0
    bar_ok = got['hits']['sill'] == 0 and float(got['bar_sole_m']) >= 0.080
    tab_ok = got['hits']['table'] == 0 and 0.025 <= float(got['trailing_table_m']) <= 0.25
    ank_ok = float(got['max_ankle_nm']) == 0.0 and math.isfinite(float(got['trailing_table_m']))
    report.check('Test 1 ajar door + 40 mm sill + table corner: chest %+.1f deg, bar %.1f mm (0 hits), '
                 'table %.1f mm (0 hits), ankles %.3f N m'
                 % (got['chest_yaw_600_deg'], 1e3 * got['bar_sole_m'], 1e3 * got['trailing_table_m'], got['max_ankle_nm']),
                 bool(got['passed']) and got['fell'] is None and not got['bumps']
                 and yaw_ok and tuck_ok and bar_ok and tab_ok and ank_ok,
                 {k: v for k, v in got.items() if k != 'rows'})
