"""Room body-schema shield runtime: constants, permeability, and C runner (`wbc_schema.c`).

    d, n, s = room.cap_box(p0, p1, r0, r1, c, h, R)  # exact tapered capsule-OBB clearance
    step = room.room_laid(body)                      # C room-shield runner bound once per session

Each law pass poses the 18 body capsules (with rigid fingers on `hand-carpal`) and up to 4 carried payload
slots on 64-byte aligned arrays, foliates room boxes across the kernel's 3 SDF slabs, gates affordance
contact permeability over the 160 mm approach window and tactile surprise yield at 9.5 N, and solves the
second-order ECBF QP in the Khatib dynamically-consistent contact and ankle-torque null space so evasion
applies 0 N m to all 4 ankle joints while trunk or shoulder saturation spills to the centroidal balance bus.
"""
import functools
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine.body import bemf, capsules
from machine.law import latent, modal
from machine.law.schema import HORIZON, INFLUENCE, KD, KP, SPILL_KG, room as room_boxes
from machine.senses import edge
from machine.stack.shrunk import box
from machine.stack.wrench import STANCE_DAMP
from machine.texts import kernel
from machine.way import furniture, pullback

#: Room static skin margin (m), 160 mm approach permeability ramp (m), and surprise-reflex threshold (N).
FLOOR_ROOM = float(kernel.node('xform-universal-spatial-awareness', 'braking-cocoon')['base-margin-m'])
APPROACH_WINDOW = float(kernel.node('xform-universal-spatial-awareness', 'ecbf-permeability')['normal-attenuation-ramp-m'])
SURPRISE_N = float(kernel.node('specialize-with-tactile-surprise-reflex', 'surprise-reflex')['unscheduled-force-threshold-n'])
#: Null-space priority saturation share (`enforce-second-order-ecbf-shield`).
SAT_THRESH = float(kernel.node('xform-universal-spatial-awareness', 'ecbf-shield')['allocation-hierarchy']['nullspace-saturation-threshold'])
PRIORITY_RATIO = 1.0 - SAT_THRESH
#: Total room influence threshold (m).
THRESH_ROOM = FLOOR_ROOM + INFLUENCE
#: Minimum obstacle height above the floor (m, ignores floor/deck slabs) and max fixture top height (m).
STEP_MIN_M = 0.03
FURNITURE_MAX_H = 1.55
#: Contact-proximity yield gate multiple of `FLOOR_ROOM` and balance-bus planar spillover cap (m/s^2).
YIELD_MULT = 2.0
COM_CAP = 1.5
#: Numerical floors matching `wbc_schema_geom.c`, `wbc_schema.c`, and `wbc_schema_qp.c`.
METRIC_FLOOR, REG_EPS, MARGIN_FLOOR, REACH_MIN = 1e-4, 1e-9, 1e-6, 1e-9
TINY, W2_EPS, A_EPS, TAPER_EPS = 1e-15, 1e-30, 1e-24, 1e-12
#: Maximum contact rows stacked in Khatib projector and maximum active ECBF rows per pass.
MAX_CONTACTS, MAX_ROWS = 36, 32
#: Permeability mode codes and door permeability codes matching `wbc_schema.h`.
PERM_FULL, PERM_RAMP, PERM_OPEN = 0, 1, 2
DOOR_SHUT, DOOR_PUSH, DOOR_AJAR = 0, 1, 2
#: Body capsule index markers matching `wbc_schema.c` and `wbc_schema_qp.c`.
CAP_UPPER_FIRST, CAP_HEAD, CAP_TRUNK_LO, CAP_SH_HI = 6, 9, 6, 11
CAP_KNEE_L, CAP_KNEE_R = 16, 17
#: Driven indices of the 4 ankle joints and the 2 shoulder pitch joints (`bemf.DRIVEN` order).
ANKLES = tuple(i for i, nm in enumerate(bemf.DRIVEN) if 'ankle' in nm)
L_SH = bemf.DRIVEN.index('left_shoulder')
R_SH = bemf.DRIVEN.index('right_shoulder')
PEAK = np.asarray(bemf.PEAK, dtype=np.float64)
#: Stunts whose active fixture contact opens furniture permeability windows (`gate-affordance-contact-permeability`).
_FURN_STUNTS = frozenset({'sit_chair', 'rise_chair', 'lie_bed', 'leg_bed', 'rise_bed', 'hop_down_chair', 'hop_up_chair'})
#: Driven joint index groups for kernel 7-DOF limb-retraction synergies (strictly upper-body: 0 ankle or leg joints).
UPPER_SYN = tuple(bemf.DRIVEN.index(nm) for nm in (
    'spine_roll', 'spine', 'waist',
    'left_shoulder_roll', 'left_elbow',
    'right_shoulder_roll', 'right_elbow',
))
HEAD_SYN = UPPER_SYN + tuple(bemf.DRIVEN.index(nm) for nm in ('neck', 'head'))
#: Head link index in `wbc_body_t` and per-capsule `edge.SKIN` mapping matching `wbc_schema.c`.
LINK_HEAD = 5
CAP_SKIN0 = (10, 18, 9, 17, 8, 16, 0, 1, 1, 3, 4, 12, 5, 13, 6, 14, 9, 17)
CAP_SKIN1 = (11, 19, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 7, 15, -1, -1)
CAP_SLINK1 = (26, 35, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, 12, 17, -1, -1)


@functools.cache
def _c_schema():
    """Return `tools.cores.schema` when a host C compiler or compiled `wbc` library is present, else None."""
    from tools.cores import wbc
    from tools.cores.build import find_cc
    if find_cc() is None and not wbc.current():
        return None
    from tools.cores import schema as c_schema
    return c_schema


def cap_box(p0, p1, r0, r1, c, h, R):
    """Exact tapered-capsule-to-OBB `(clearance, world_normal, s)` via C `wbc_schema_geom.c` or its twin."""
    core = _c_schema()
    if core is not None:
        return core.cap_box(p0, p1, r0, r1, c, h, R)
    from tools.cores import schema_twin
    return schema_twin.cap_box_twin(p0, p1, r0, r1, c, h, R)


def permeability(clr, mode, *, floor_room=FLOOR_ROOM, approach_window=APPROACH_WINDOW,
                 yielded=False, fn=0.0, surprise_n=SURPRISE_N):
    """Normal ECBF permeability weight in `[0, 1]` matching `wbc_schema.c::record_cap_box`."""
    near = float(clr) <= YIELD_MULT * float(floor_room)
    if ((yielded or float(fn) >= float(surprise_n)) and near) or mode == PERM_OPEN:
        return 0.0
    if mode == PERM_RAMP:
        return min(1.0, max(0.0, (float(clr) - float(floor_room)) / float(approach_window))) if approach_window > REACH_MIN else 0.0
    return 1.0


def _furn_mode(g, ask_in):
    """Affordance furniture permeability mode: 0 full protection, 1 160 mm approach ramp, 2 live contact open."""
    weighed = g['weighed_w'].tolist()
    live = sum(weighed[1:]) + float(ask_in.get('sat', 0.0)) + float(g.get('chained', 0))
    if live > 1e-3 or g.get('active_entry') in _FURN_STUNTS:
        return PERM_OPEN
    told = g['told'].tolist()
    to_m = g['st'][latent.TO][latent.MANIFOLD].tolist()
    if sum(told[1:]) + sum(to_m[1:]) > 1e-6 or bool(ask_in.get('hands')):
        return PERM_RAMP
    er = g.get('_errand')
    leaving = er is not None and er.get('kind') in ('leave', 'caught')
    docking = er is not None and er.get('kind') in _FURN_STUNTS and er.get('phase') in ('settle', 'turn', 'place', 'done')
    if leaving or docking:
        return PERM_RAMP
    return PERM_FULL


def _stack_contacts(jc_buf, s_in, ask_in):
    """Copy active foot and body contact Jacobians into preallocated `jc_buf`; return row count."""
    n_c = 0
    stance = ask_in['stance']
    feet = s_in['feet']
    if stance[0]:
        jc_buf[n_c:n_c + 6] = feet[0]['J6']
        n_c += 6
    if stance[1]:
        jc_buf[n_c:n_c + 6] = feet[1]['J6']
        n_c += 6
    for cp in s_in.get('contacts', ()):
        j_c = cp['J']
        rows = len(j_c)
        if n_c + rows <= MAX_CONTACTS:
            jc_buf[n_c:n_c + rows] = j_c
            n_c += rows
    return n_c


def _door_open(g, er):
    """Door permeability code: 1 push hinged leaf, 2 ramp tall frame on locked-ajar exit, 0 full."""
    if er is not None and er.get('ajar'):
        return DOOR_AJAR if er.get('phase') == 'door' else DOOR_SHUT
    tw = g.get('twist')
    fwd = float(tw[0]) > 0.0 if tw else False
    return DOOR_PUSH if (fwd or (er is not None and er.get('phase') in ('out', 'door'))) else DOOR_SHUT


def _pose_base(g, obs, f0, f1, base_buf):
    """Return `(base_12, floor_y)` in `g['things']`'s frame (`inekf` under `eyes`, `furniture.where` without)."""
    obs_b = obs['base']
    fy = float(f0[1]) if float(f0[1]) <= float(f1[1]) else float(f1[1])
    ekf = g.get('inekf')
    if ekf is None:
        return obs_b, fy
    use_ekf = bool(g.get('eyes')) or ('world' not in g)
    ep = ekf['p'] if use_ekf else furniture.where(g)
    if use_ekf:
        rm = ekf['R']
        base_buf[0], base_buf[1], base_buf[2] = float(rm[0, 0]), float(rm[0, 1]), float(rm[0, 2])
        base_buf[3], base_buf[4], base_buf[5] = float(rm[1, 0]), float(rm[1, 1]), float(rm[1, 2])
        base_buf[6], base_buf[7], base_buf[8] = float(rm[2, 0]), float(rm[2, 1]), float(rm[2, 2])
    else:
        base_buf[:9] = obs_b[:9]
    base_buf[9], base_buf[10], base_buf[11] = float(ep[0]), float(ep[1]), float(ep[2])
    return base_buf, fy - float(obs_b[10]) + float(ep[1])


def _room_state(g, s_in, ask_in, got, cfg):
    """Build one `wbc_schema_room_step` state dict from live law state and reusable `cfg` buffers. The torques' box is the
    step's own (`shrunk.box`): each drive's clamp as derated, within the back-EMF's bounds. Told those bounds alone, 300 N m an
    elbow, a row no drive could meet asked the elbow 280 N m and flung the arm at the post it was to clear, 480 N."""
    body, jc_buf, base_buf, act_i32, ank_i32, box_arrays, payloads = cfg
    nb, box_c, box_h, box_r, box_slot, box_kind = box_arrays
    obs, er = g['observer'], g.get('_errand')
    base, floor_y = _pose_base(g, obs, s_in['feet'][0]['sole'], s_in['feet'][1]['sole'], base_buf)
    _limit, lo, hi = box(body, ask_in)
    return {
        'base': base, 'q': obs['q'], 'v': s_in['v'], 'M': s_in['M'],
        'qacc0': got['qacc'], 'tau0': got['tau'], 'lo': lo, 'hi': hi,
        'bemf_lo': ask_in['lo'], 'bemf_hi': ask_in['hi'],
        'jc': jc_buf, 'n_c': _stack_contacts(jc_buf, s_in, ask_in),
        'box_c': box_c, 'box_h': box_h, 'box_r': box_r, 'box_slot': box_slot, 'box_kind': box_kind,
        'box_perm': None, 'cap_yield': None, 'skin_touch': g['sense'][edge.TOUCH],
        'payloads': payloads, 'act': act_i32, 'ankles': ank_i32,
        'floor_y': floor_y, 'kp': KP, 'kd': KD, 'floor_room': FLOOR_ROOM,
        'influence': INFLUENCE, 'horizon': HORIZON, 'approach_window': APPROACH_WINDOW,
        'priority_ratio': PRIORITY_RATIO, 'damp': STANCE_DAMP,
        'alpha': capsules.ALPHA, 'spill_kg': SPILL_KG,
        'slabs': capsules.SLABS, 'step_min_m': STEP_MIN_M, 'furn_max_h': FURNITURE_MAX_H,
        'surprise_n': SURPRISE_N, 'n_box': nb,
        'target_slot': int(er.get('slot', -1)) if er else -1,
        'furn_mode': _furn_mode(g, ask_in),
        'door_open': _door_open(g, er),
    }


def room_laid(body):
    """Create the reusable C room-shield step bound to `body` (`wbc_schema.c`, fallback `schema_twin`)."""
    core = _c_schema()
    ws = core.laid() if core is not None else None
    jc_buf = np.zeros((MAX_CONTACTS, body.n), dtype=np.float64)
    base_buf = np.zeros(12, dtype=np.float64)
    act_i32 = np.ascontiguousarray(body.act, dtype=np.int32)
    ank_i32 = np.ascontiguousarray(ANKLES, dtype=np.int32)
    empty = (0, np.zeros((0, 3), dtype=np.float64), np.zeros((0, 3), dtype=np.float64),
             np.zeros((0, 3, 3), dtype=np.float64), np.zeros(0, dtype=np.int32), np.zeros(0, dtype=np.uint8))

    def run(g, _s, s_in, ask_in, got, _volts):
        things, payloads = g.get('things', ()), g.get('payloads', ())
        boxes = room_boxes(things) if things else None
        if boxes is not None and int(boxes['count']) > 0:
            box_arrays = (int(boxes['count']), boxes['centre'], boxes['half'], boxes['R'], boxes['slots'], boxes['kinds'])
        else:
            box_arrays = empty
        if box_arrays[0] == 0 and not payloads:
            g['_schema_com'] = (0.0, 0.0, 0.0)
            g['_room_shield'] = None
            return got
        state = _room_state(g, s_in, ask_in, got, (body, jc_buf, base_buf, act_i32, ank_i32, box_arrays, payloads))
        if ws is not None:
            res = ws.step(state)
        else:
            from tools.cores import schema_twin
            res = schema_twin.room_step_twin(state)
        if res['evaded']:
            got['tau'] = res['tau']
            got['qacc'] = res['qacc']
        com_acc = np.asarray(res['com_acc'], dtype=np.float64)
        g['_schema_com'] = (float(com_acc[0]), 0.0, float(com_acc[2]))
        pullback.note_held(g, box_arrays, res, float(g['fr'][modal.DT]))
        info = g.get('schema')
        if isinstance(info, dict):
            info.update(room_d=res['min_d'], room_lse=res['lse_d'], room_rows=res['n_rows'],
                        room_held=res['n_held'], room_evaded=res['evaded'], dtau=res['dtau'],
                        dqdd=res['dqdd'], kkt=res['row_kkt'], row_cap=res['row_cap'],
                        row_box=res['row_box'], row_n=res['row_n'], crural_d=res['crural_d'],
                        crural_n=res['crural_n'], slabs=res['cap_slab'], balance_bus=com_acc)
        return got

    return run
