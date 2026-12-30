"""Room body-schema tests for test_shield.py: slabs, payloads, ankle-null QP, table corner."""
import math


def _brute_box(p0, p1, r0, r1, c, h, R, steps=20001):
    """Tapered-capsule-to-OBB clearance by a fine 20 001-point walk along the capsule axis."""
    import numpy as np
    s = np.linspace(0.0, 1.0, steps)
    p = p0[None, :] + s[:, None] * (p1 - p0)[None, :]
    q = (p - c[None, :]) @ R
    w = q - np.clip(q, -h[None, :], h[None, :])
    w2 = (w * w).sum(1)
    gaps = h[None, :] - np.abs(q)
    dist = np.where(w2 > 1e-30, np.sqrt(np.maximum(w2, 0.0)), -gaps.min(1))
    rad = r0 + s * (r1 - r0)
    return float((dist - rad).min())


def _base_state(b, world, v, *, n_c=12, box_c, box_h, box_r, box_slot, box_perm=None, payloads=(),
                cap_yield=None, skin_touch=None, lo_scale=1.0):
    """Build one complete `wbc_schema_room_step` state dict on standing robot `(b, world)`."""
    import numpy as np
    from machine.body import bemf, capsules
    from machine.law import room as schema_room, schema
    from machine.stack import wbc, wrench
    from tools.cores import model
    s = wbc.sense(b, world.data.qpos, v)
    R0 = model.rotation(world.data.qpos[3:7])
    base = np.r_[R0.ravel(), world.data.qpos[:3]]
    q = world.data.qpos[7:7 + b.n - 6].copy()
    lo, hi = bemf.bounds(v[b.act], 48.0, bemf.PEAK)
    lo_b, hi_b = lo_scale * lo, lo_scale * hi
    ask = {'stance': (n_c >= 6, n_c >= 12), 'com_acc': np.zeros(3), 'posture': s['q'].copy(),
           'turns': (s['turns'][0]['quat'], s['turns'][1]['quat']), 'swing': {}, 'fold': {}, 'wep': False}
    got = wrench.step(b, s, ask)
    jc = np.vstack([s['feet'][k]['J6'] for k in range(n_c // 6)]) if n_c else np.zeros((0, b.n))
    nb = len(box_c)
    return {
        'base': base, 'q': q, 'v': v, 'M': s['M'], 'qacc0': got['qacc'], 'tau0': got['tau'],
        'lo': lo_b, 'hi': hi_b, 'bemf_lo': lo, 'bemf_hi': hi, 'jc': jc, 'n_c': len(jc),
        'box_c': np.asarray(box_c, float), 'box_h': np.asarray(box_h, float),
        'box_r': np.asarray(box_r, float), 'box_slot': np.asarray(box_slot, np.int32),
        'box_kind': np.zeros(nb, np.uint8),
        'box_perm': None if box_perm is None else np.asarray(box_perm, np.uint8),
        'cap_yield': cap_yield,
        'skin_touch': skin_touch,
        'payloads': payloads,
        'act': np.ascontiguousarray(b.act, np.int32),
        'ankles': np.ascontiguousarray(schema_room.ANKLES, np.int32),
        'floor_y': 0.0, 'kp': schema.KP, 'kd': schema.KD, 'floor_room': schema_room.FLOOR_ROOM,
        'influence': schema.INFLUENCE, 'horizon': schema.HORIZON,
        'approach_window': schema_room.APPROACH_WINDOW, 'priority_ratio': schema_room.PRIORITY_RATIO,
        'damp': schema_room.STANCE_DAMP, 'alpha': capsules.ALPHA, 'spill_kg': schema.SPILL_KG,
        'slabs': capsules.SLABS, 'step_min_m': schema_room.STEP_MIN_M,
        'furn_max_h': schema_room.FURNITURE_MAX_H, 'surprise_n': schema_room.SURPRISE_N, 'n_box': nb,
        'target_slot': -1, 'furn_mode': 0, 'door_open': 0,
    }


def test_the_room_capsules_slabs_and_payload_slots(report):
    """22-capsule 64B schema (18 body + 4 spliced payload slots, +28 mm buffer), 3 foliated SDF slabs,
    exact tapered-capsule-to-OBB clearance (C vs Python vs 20 001-point walk), 160 mm affordance contact
    permeability windows, and payload-vs-world / payload-vs-body checks."""
    import numpy as np
    from machine.body import capsules
    from machine.law import room as schema_room, statics
    from machine.stack import wbc
    from machine.world import physics
    from tools.cores import schema as c_schema, schema_twin
    rng = np.random.default_rng(19)
    worst_walk, worst_cp = 0.0, 0.0
    for k in range(28):
        p0 = rng.normal(scale=0.35, size=3)
        p1 = p0 + (np.zeros(3) if k < 4 else rng.normal(scale=0.4, size=3))
        r0 = float(0.02 + 0.04 * (k % 3))
        r1 = r0 if k % 2 == 0 else float(0.015 + 0.02 * (k % 4))
        c = np.zeros(3) if k < 10 else rng.normal(scale=0.3, size=3)
        h = np.array([0.08 + 0.1 * (k % 3), 0.06 + 0.08 * ((k + 1) % 3), 0.09 + 0.07 * ((k + 2) % 3)])
        q_rot, _ = np.linalg.qr(rng.normal(size=(3, 3)))
        if np.linalg.det(q_rot) < 0.0:
            q_rot[:, 0] *= -1.0
        d_c, n_c, s_c = c_schema.cap_box(p0, p1, r0, r1, c, h, q_rot)
        d_py, n_py, s_py = schema_twin.cap_box_twin(p0, p1, r0, r1, c, h, q_rot)
        d_br = _brute_box(p0, p1, r0, r1, c, h, q_rot)
        worst_walk = max(worst_walk, abs(d_c - d_br))
        worst_cp = max(worst_cp, abs(d_c - d_py), float(np.max(np.abs(n_c - n_py))), abs(s_c - s_py))
    report.check('22-capsule layout (18+4, 64B, +28 mm payload buffer, 3 slabs); cap_box within %.1e of 20k walk, C==Py %.1e'
                 % (worst_walk, worst_cp),
                 capsules.NUM_BODY == 18 and capsules.NUM_PAYLOAD == 4 and capsules.TOTAL_CAPS == 22
                 and capsules.ALIGNMENT_B == 64 and abs(capsules.PAYLOAD_BUFFER - 0.028) < 1e-12
                 and capsules.SLABS == ((0.0, 0.26), (0.26, 0.98), (0.98, 1.92))
                 and worst_walk < 1e-6 and worst_cp < 1e-13, '')
    # Affordance permeability ramp over 160 mm approach window and directional tactile-wrench surprise yield
    p_open = schema_room.permeability(0.05, schema_room.PERM_OPEN)
    p_half = schema_room.permeability(schema_room.FLOOR_ROOM + 0.5 * schema_room.APPROACH_WINDOW, schema_room.PERM_RAMP)
    p_full = schema_room.permeability(0.05, schema_room.PERM_FULL)
    p_w_pos = schema_room.permeability(0.01, schema_room.PERM_FULL, fn=12.0)
    p_w_neg = schema_room.permeability(0.01, schema_room.PERM_FULL, fn=-12.0)
    p_w_far = schema_room.permeability(0.10, schema_room.PERM_FULL, fn=12.0)
    report.check('affordance permeability: open=0, 160 mm ramp mid=%.2f, unscheduled=1, wrench +12 near=0 / -12=1 / far=1' % p_half,
                 p_open == 0.0 and abs(p_half - 0.5) < 1e-12 and p_full == 1.0
                 and p_w_pos == 0.0 and p_w_neg == 1.0 and p_w_far == 1.0, '')
    # Foliation masks and 4 spliced payload slots (world exclusion on source_slot + payload-vs-body self check)
    b, world = wbc.Body(), physics.World()
    statics.on_soles(world, b)
    ws = c_schema.laid()
    # Boxes: floor slab (ignored), sub-tarsal sill, mid-pelvic table, high-thoracic lintel, carried source box
    box_c = [[0.0, 0.01, 0.0], [0.5, 0.12, 0.5], [0.5, 0.74, 0.5], [0.5, 1.65, 0.5], [0.22, 0.86, 0.05]]
    box_h = [[1.0, 0.01, 1.0], [0.2, 0.05, 0.2], [0.3, 0.02, 0.2], [0.4, 0.05, 0.05], [0.05, 0.05, 0.05]]
    box_r = [np.eye(3)] * len(box_c)
    # Four payload slots spliced; slot 0 attached to left_forearm right near torso (triggers payload-vs-body self check!)
    pls = (
        capsules.splice_payload('left_forearm', (-0.12, -0.05, 0.0), (-0.12, -0.15, 0.0), 0.06, source_slot=77),
        capsules.splice_payload('right_forearm', (0.0, -0.05, 0.05), (0.0, -0.15, 0.05), 0.02, source_slot=78),
        capsules.splice_payload('left_hand', (0.0, -0.05, 0.02), (0.0, -0.08, 0.02), 0.02, source_slot=79),
        capsules.splice_payload('right_hand', (0.0, -0.05, 0.02), (0.0, -0.08, 0.02), 0.02, source_slot=80),
    )
    st = _base_state(b, world, np.zeros(b.n), n_c=12, box_c=box_c, box_h=box_h, box_r=box_r,
                     box_slot=[1, 2, 3, 4, 77], payloads=pls)
    res = ws.step(st)
    slabs_ok = (res['box_slab'].tolist() == [0, 1, 2, 4, 2])
    self_hit = any(int(c_i) == 18 and int(b_i) < 0 for c_i, b_i in zip(res['row_cap'], res['row_box']))
    source_ignored = not any(int(c_i) == 18 and int(b_i) == 4 for c_i, b_i in zip(res['row_cap'], res['row_box']))
    report.check('3 SDF slabs %s; 4 payload slots spliced with source-slot excluded and body self-check active'
                 % res['box_slab'].tolist(), slabs_ok and self_hit and source_ignored and res['evaded'],
                 'rows=%s boxes=%s' % (res['row_cap'].tolist(), res['row_box'].tolist()))


def test_the_room_shield_allocates_in_the_ankle_null_space_and_spills_to_balance(report):
    """Khatib dynamically-consistent contact + ankle-null QP in C vs Python across double stance, single
    stance, and flight: 0.0 N m and 0.0 rad/s^2 on all 4 ankles, live BEMF box bounds kept, non-negative
    KKT multipliers exported, and saturated trunk/shoulder rows spill planar acceleration to balance bus."""
    import numpy as np
    from machine.law import room as schema_room, statics
    from machine.stack import wbc
    from machine.world import physics
    from tools.cores import model, schema as c_schema, schema_twin
    b, world = wbc.Body(), physics.World()
    statics.on_soles(world, b)
    ws = c_schema.laid()
    R0 = model.rotation(world.data.qpos[3:7])
    posed = ws.pose(np.r_[R0.ravel(), world.data.qpos[:3]], world.data.qpos[7:7 + b.n - 6])
    r_hand = 0.5 * (posed['p0'][15] + posed['p1'][15])
    thorax = 0.5 * (posed['p0'][8] + posed['p1'][8])
    v = np.zeros(b.n)
    v[b.act[schema_room.R_SH]] = 1.6
    ank = list(schema_room.ANKLES)
    ank_act = b.act[ank]
    worst_cp, worst_ank_t, worst_ank_a = 0.0, 0.0, 0.0
    phases_ok = True
    for n_c in (12, 6, 0):
        st = _base_state(b, world, v, n_c=n_c,
                         box_c=[[r_hand[0], r_hand[1], r_hand[2] + 0.09]],
                         box_h=[[0.04, 0.04, 0.04]], box_r=[np.eye(3)], box_slot=[10])
        c_res = ws.step(st)
        py_res = schema_twin.room_step_twin(st)
        worst_cp = max(worst_cp, float(np.max(np.abs(c_res['tau'] - py_res['tau']))),
                       float(np.max(np.abs(c_res['qacc'] - py_res['qacc']))),
                       float(np.max(np.abs(c_res['row_kkt'] - py_res['row_kkt']))))
        worst_ank_t = max(worst_ank_t, float(np.max(np.abs(c_res['dtau'][ank]))))
        worst_ank_a = max(worst_ank_a, float(np.max(np.abs(c_res['dqdd'][ank_act]))))
        in_box = bool((c_res['tau'] >= st['lo'] - 1e-9).all() and (c_res['tau'] <= st['hi'] + 1e-9).all())
        kkt_ok = bool(c_res['n_held'] >= 1 and (c_res['row_kkt'] >= -1e-12).all())
        phases_ok = phases_ok and c_res['evaded'] and in_box and kkt_ok
    # Trunk saturation spillover to centroidal balance bus: box right behind thorax with tight BEMF box
    v_tr = np.zeros(b.n)
    v_tr[2] = -0.8
    st_spill = _base_state(b, world, v_tr, n_c=12,
                           box_c=[[thorax[0], thorax[1], thorax[2] - 0.12]],
                           box_h=[[0.15, 0.15, 0.03]], box_r=[np.eye(3)], box_slot=[20], lo_scale=0.05)
    sp_res = ws.step(st_spill)
    sp_py = schema_twin.room_step_twin(st_spill)
    spill_diff = float(np.max(np.abs(sp_res['com_acc'] - sp_py['com_acc'])))
    # Directional skin_touch yield in C vs Python: box just ahead (+z) of right hand, outward normal -z
    skin_along = np.zeros(c_schema.NUM_SKIN * 3)
    skin_opp = np.zeros(c_schema.NUM_SKIN * 3)
    skin_along[14 * 3 + 2] = -20.0
    skin_opp[14 * 3 + 2] = 20.0
    st_ya = _base_state(b, world, v, n_c=12, box_c=[[r_hand[0], r_hand[1], r_hand[2] + 0.09]],
                        box_h=[[0.04, 0.04, 0.04]], box_r=[np.eye(3)], box_slot=[10], skin_touch=skin_along)
    st_yo = _base_state(b, world, v, n_c=12, box_c=[[r_hand[0], r_hand[1], r_hand[2] + 0.09]],
                        box_h=[[0.04, 0.04, 0.04]], box_r=[np.eye(3)], box_slot=[10], skin_touch=skin_opp)
    ya_c, ya_py = ws.step(st_ya), schema_twin.room_step_twin(st_ya)
    yo_c, yo_py = ws.step(st_yo), schema_twin.room_step_twin(st_yo)
    w_ok = (not ya_c['evaded']) and (not ya_py['evaded']) and yo_c['evaded'] and yo_py['evaded']
    report.check('double/single/flight C==Py %.1e, ankle dtau=%.1e N m, dqdd=%.1e; balance bus spills +z %.2f m/s^2 (C==Py %.1e); wrench yield=%s'
                 % (worst_cp, worst_ank_t, worst_ank_a, float(sp_res['com_acc'][2]), spill_diff, w_ok),
                 phases_ok and worst_cp < 1e-11 and worst_ank_t == 0.0 and worst_ank_a == 0.0
                 and sp_res['evaded'] and float(sp_res['com_acc'][2]) > 0.2 and float(sp_res['com_acc'][1]) == 0.0
                 and spill_diff < 1e-11 and w_ok, '')


def _run_corner_pass(shield_on):
    """Walk past the lodge table corner in a fresh session while swinging the left arm into `(0.90, 0.74, -0.45)`."""
    import numpy as np
    from machine.law import room as schema_room
    from machine.process import sprung, worker
    from machine.senses import edge, touch
    from machine.stack import rounds
    sh_l, sr_l, el_l = [rounds.DRIVEN.index('left_' + k) for k in ('shoulder', 'shoulder_roll', 'elbow')]
    ank = list(schema_room.ANKLES)
    arm_skin = touch.ARMS[0]
    s = worker.session()
    g = s['g']
    m, d = g['world'].model, g['world'].data
    if not shield_on:
        g['schema_room'] = lambda _g, _s, _si, _ai, got, _v: got
    worker.apply(s, {'scenario': 'flat'})
    sprung.relaid(g, where=(0.20, -0.18), yaw=0.5 * math.pi)
    g['world']._mj.mj_forward(m, d)
    for _ in range(int(round(0.2 / worker.DT))):
        worker.stepped(s)
    worker.apply(s, {'heading': 0.5 * math.pi, 'twist': (0.69, 0.0, 0.0)})
    tbl_bid = m.body('table').id
    l_arm_bids = {m.body(nm).id for nm in ('left_upper_arm', 'left_forearm', 'left_hand', 'left_fingers')}
    tbl_gids = [gi for gi in range(m.ngeom) if m.geom_bodyid[gi] == tbl_bid]
    arm_gids = [gi for gi in range(m.ngeom) if m.geom_bodyid[gi] in l_arm_bids]
    tbl_hits, max_f, min_geom, min_room_d, evades = 0, 0.0, 999.0, 999.0, 0
    max_ank_t, max_ank_a = 0.0, 0.0
    ank_act = g['body'].act[ank]
    for _ in range(int(round(3.6 / worker.DT))):
        x_now = float(g['est']['pos'][0])
        if 0.80 <= x_now <= 1.20:
            g['posture'][sh_l], g['posture'][sr_l], g['posture'][el_l] = 0.25, 0.45, -0.25
        else:
            g['posture'][sh_l] = g['posture'][sr_l] = g['posture'][el_l] = 0.0
        worker.stepped(s)
        t_arr = g['sense'][edge.TOUCH].reshape(-1, 3)
        for ci in range(d.ncon):
            con = d.contact[ci]
            b1, b2 = int(m.geom_bodyid[con.geom1]), int(m.geom_bodyid[con.geom2])
            if (b1 == tbl_bid and b2 in l_arm_bids) or (b2 == tbl_bid and b1 in l_arm_bids):
                tbl_hits += 1
                max_f = max(max_f, max(float(np.linalg.norm(t_arr[k])) for k in arm_skin))
        for ag in arm_gids:
            for tg in tbl_gids:
                min_geom = min(min_geom, float(g['world']._mj.mj_geomDistance(m, d, ag, tg, 0.5, None)))
        info = g.get('schema') or {}
        if info.get('room_evaded'):
            evades += 1
            min_room_d = min(min_room_d, float(info['room_d']))
            max_ank_t = max(max_ank_t, float(np.max(np.abs(info['dtau'][ank]))))
            max_ank_a = max(max_ank_a, float(np.max(np.abs(info['dqdd'][ank_act]))))
        if x_now > 1.35:
            break
    return {'hits': tbl_hits, 'max_f': round(max_f, 1), 'min_geom_mm': round(1e3 * min_geom, 1),
            'min_room_d_mm': round(1e3 * min_room_d, 1) if evades else None,
            'evades': evades, 'ank_nm': max_ank_t, 'ank_qdd': max_ank_a,
            'x': round(float(g['est']['pos'][0]), 2), 'fallen': s['fallen_at']}


def test_an_arm_swung_at_a_table_corner_stops_short_with_zero_ankle_torque(report):
    """DOD (docs/todo/protocol.md step 5): swinging the left arm into the lodge table corner (0.90, 0.74, -0.45)
    during a run strikes the corner unshielded; with the C room body schema active the arm stops short of the
    corner with 0 arm-table contacts, positive geom and room clearances, 0.0 N m to all 4 ankles, and stays up."""
    from machine.world import physics
    physics.ROOM = 1.0
    try:
        bare = _run_corner_pass(False)
        held = _run_corner_pass(True)
    finally:
        physics.ROOM = 0.0
    report.check('unshielded arm strikes table corner (%d contacts, %.1f N, %.1f mm); shielded stops short (%d contacts, %.1f mm geom, %.1f mm room, %.1f N m ankles)'
                 % (bare['hits'], bare['max_f'], bare['min_geom_mm'], held['hits'], held['min_geom_mm'],
                    held['min_room_d_mm'] or 0.0, held['ank_nm']),
                 bare['hits'] > 100 and bare['max_f'] > 50.0 and bare['min_geom_mm'] < -3.0
                 and held['hits'] == 0 and held['max_f'] == 0.0 and held['min_geom_mm'] > 0.0
                 and (held['min_room_d_mm'] or 0.0) > 0.0 and held['evades'] > 0
                 and held['ank_nm'] == 0.0 and held['ank_qdd'] == 0.0
                 and held['x'] >= 1.35 and held['fallen'] is None,
                 'bare=%s held=%s' % (bare, held))
