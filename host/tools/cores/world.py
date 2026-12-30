"""The robot's world in C (wbc_world.c): drives, gearboxes, meters, link, switch between MuJoCo steps.

    at, rated, before, after, paired, s, kept = world.laid(w)   # on the robot's world `w`, anew where `w.reset` lays its link
    hold = world.held(vel, of, at, lie, still, by_geom, live, n, low) # its loose things asleep held a pass: woken
    s, stuck, slipped = world.stuck(pair, at, slip, row, held, borne, grip, share, step_s, fade)   # contacts' slips
    loop, data = world.numpy_tanh()                             # numpy's own float64 tanh loop, for C to call

`machine.world.physics.World.advance`'s steps where nothing else is asked of them (`machine.world.steps`), the same
arithmetic in the same order (test_tick): between MuJoCo's steps the robot's world's three C calls, its link's
compiled part and its room's contacts read in Python were 37 us a pass of the door errand's; the robot's ankles'
leaves made its world's steps python's whole, its gearboxes' numpy 279 us of a walk's pass, now
theirs in C.
"""
import ctypes
import functools

import numpy as np

from machine.carried import carrying
from tools.cores import motion, mujoco_built, wbc

_d, _i, _vp = ctypes.c_double, ctypes.c_int, ctypes.c_void_p
#: A ufunc's inner loop (numpy's PyUFuncGenericFunction): its arguments, its length, their strides, its data.
_LOOP = ctypes.CFUNCTYPE(None, _vp, _vp, _vp, _vp)
#: numpy_tanh's probe runs this far either way: past it tanh is 1.
TANH_SPAN = 40.0


class _Ufunc(ctypes.Structure):

    """The head of numpy's PyUFuncObject (numpy/ufuncobject.h) past the object's own: its loops, their data, their
    types (nargs a loop) - its public fields, in their order."""

    _fields_ = [('head', ctypes.c_byte * object.__basicsize__), ('nin', _i), ('nout', _i), ('nargs', _i),
                ('identity', _i), ('functions', ctypes.POINTER(_vp)), ('data', ctypes.POINTER(_vp)), ('ntypes', _i),
                ('reserved1', _i), ('name', ctypes.c_char_p), ('types', ctypes.POINTER(ctypes.c_char))]


class Boxes(ctypes.Structure):

    """wbc_boxes_t: the robot's gearboxes, pointing at `gearbox.Boxes`'s arrays and its world's braking."""

    _fields_ = ([(name, _vp) for name in ('on', 'k', 'c', 'j', 'gap', 'shock', 'mesh', 'v_mesh', 'inv_m',
                                           'observe', 'track', 'peak', 'damping', 'delta', 'w', 'hat', 'p_int',
                                           'drive', 'asked', 'rate', 'q_step', 'went', 'tanh', 'tanh_data')]
                + [(name, _d) for name in ('ahead_wind', 'ahead_play', 'play_nm', 'rate_s')]
                + [('substeps', _i), ('spare', _i)])


class Steps(ctypes.Structure):

    """wbc_steps_t: the robot's world's steps, pointing at its pass's struct, MuJoCo's data and its arrays."""

    _fields_ = ([(name, _vp) for name in ('pass_', 'd', 'blas', 'target', 'rate', 'was', 'link_v', 'link_peak',
                                           'link_bled', 'link_id', 'link_kt', 'link_ohm', 'link_amps',
                                           'link_left', 'link_knot', 'link_span', 'link_slope',
                                           'link_v_rc1', 'link_v_rc2', 'link_v_hyst', 'link_temp_c', 'link_r_eff',
                                           'link_i_pack', 'link_house_j', 'link_eta', 'link_inv_eta', 'link_sw_a',
                                           'link_sw_i', 'link_aux_w', 'link_seg_r', 'link_seg_l',
                                           'link_stub_r', 'link_stub_l',
                                           'link_r_in', 'link_l_in', 'link_c_bulk', 'link_r_bulk', 'link_c_damp',
                                           'link_r_damp', 'link_c_emi', 'link_g_div',
                                           'link_i_seg', 'link_i_in', 'link_v_tap', 'link_v_board', 'link_v_bulk',
                                           'link_v_damp', 'link_v_min', 'link_v_max', 'link_cable_w', 'link_cable_j',
                                           'link_board_w', 'link_board_j', 'link_cm_v', 'link_i_limb',
                                           'chain_idx', 'chain_off', 'chain_len',
                                           'switch_geom', 'hands', 'boxes', 'stuck')]
                + [(name, _d) for name in ('onset_v', 'clamp_v', 'pack_v', 'pack_ohm', 'pack_l_h',
                                           'per_a', 'r1_ohm', 'tau1_s', 'r2_ohm', 'tau2_s', 'hyst_v',
                                           'hyst_inv_as', 'c_th_j_k', 'r_th_k_w', 'r_temp_k', 'r_soc_low', 'soc_low_knee',
                                           'coulomb_eff', 'ambient_c', 'temp_ref_k', 'temp_min_k', 'step_s',
                                           'switch_s', 'switched')]
                + [('lamp', _i), ('knots', _i), ('nchains', _i), ('spare', _i)])


class Held(ctypes.Structure):

    """wbc_held_t: the robot's loose things asleep as `machine.world.loose.stick` holds them a pass, pointing at their
    arrays."""

    _fields_ = ([(name, _vp) for name in ('by_geom', 'live', 'vel', 'of', 'at', 'lie', 'still', 'woken')]
                + [('low', _d)] + [(name, _i) for name in ('nvel', 'nat', 'nstill', 'nthing')])


class Stuck(ctypes.Structure):

    """wbc_stuck_t: the world's contacts' slips as `machine.world.stiction` keeps them, pointing at their arrays."""

    _fields_ = ([(name, _vp) for name in ('pair', 'at', 'slip', 'row', 'held', 'borne', 'grip', 'share')]
                + [('step_s', _d), ('fade', _d), ('cap', _i), ('n', _i)])


@functools.lru_cache(maxsize=None)
def typed():
    """The library's steps typed, wbc_steps_t's and wbc_boxes_t's sizes the C's."""
    lib = wbc.library()
    lib.wbh_link_knots.restype = _i
    for name, mirror in (('steps', Steps), ('boxes', Boxes), ('held', Held), ('stuck', Stuck)):
        size = getattr(lib, 'wbh_%s_size' % name)
        size.restype = _i
        if size() != ctypes.sizeof(mirror):
            raise ValueError('wbc_%s_t is %d bytes, its mirror %d' % (name, size(), ctypes.sizeof(mirror)))
    for name, args, back in (('rated', [_vp, _d], None), ('drives', [_vp, _d], None), ('stuck_step', [_vp], None),
                             ('before', [_vp, _d], None), ('contacts_after', [_vp], None), ('rest_after', [_vp], None),
                             ('after', [_vp], None), ('join_before', [_vp, _d], None),
                             ('ahead_pelvis', [_vp, _vp, _vp, _vp], _i),
                             ('split_after', [_vp, _vp, _vp, _vp], _i),
                             ('advance', [_vp, _vp, _vp, _vp, _d, _d, _i], _i),
                             ('posed', [_vp, _vp, _vp, _i, _i, _vp, _i, _vp, _i, _vp, _vp, _vp, _vp, _vp], None),
                             ('paired', [_vp, _vp, _vp, _d], _i), ('ahead', [_vp, _vp, _vp], _i),
                             ('behind', [], _i), ('held', [_vp, _vp], _i), ('stuck', [_vp, _vp], None),
                             ('slipped', [_vp, _vp], None)):
        fn = getattr(lib, 'wbh_world_' + name)
        fn.argtypes, fn.restype = args, back
    return lib


@functools.lru_cache(maxsize=None)
def _mujoco_dll():
    """MuJoCo's native shared library loaded once beside its Python package, or None."""
    import glob
    import os
    import mujoco
    folder = os.path.dirname(mujoco.__file__)
    found = glob.glob(os.path.join(folder, mujoco_built.MUJOCO_DLL)) + glob.glob(os.path.join(folder, 'libmujoco*'))
    return ctypes.CDLL(found[0]) if found else None


@functools.lru_cache(maxsize=None)
def staged():
    """(a stage begun on the thread of the robot's C's beside its law, its join, MuJoCo's `mj_step1`, `mj_step2`
    where its library holds them): None where MuJoCo's library is not found beside its package."""
    mj_dll = _mujoco_dll()
    if mj_dll is None:
        return None
    lib = typed()
    return (lib.wbh_world_ahead, lib.wbh_world_behind, ctypes.cast(mj_dll.mj_step1, _vp).value,
            ctypes.cast(mj_dll.mj_step2, _vp).value)


@functools.lru_cache(maxsize=None)
def _posed_fn():
    """`(wbh_world_posed, mj_kinematics address)` or `None` when MuJoCo's library is absent."""
    mj_dll = _mujoco_dll()
    if mj_dll is None:
        return None
    return typed().wbh_world_posed, ctypes.cast(mj_dll.mj_kinematics, _vp).value


def posed(m, d, qpos, bodies, jnt):
    """Batch `mj_kinematics` and frame gather in C (`wbc_world_posed`), or `None`."""
    pair = _posed_fn()
    if pair is None:
        return None
    fn, kin = pair
    q_c = np.ascontiguousarray(qpos, dtype=np.float64)
    b_c = np.ascontiguousarray(bodies, dtype=np.int32)
    j_c = np.ascontiguousarray(jnt, dtype=np.int32)
    if (q_c.ndim != 2 or q_c.shape[1] != m.nq or b_c.ndim != 1 or j_c.ndim != 1
            or (len(b_c) and (int(b_c.min()) < 0 or int(b_c.max()) >= m.nbody))
            or (len(j_c) and (int(j_c.min()) < 0 or int(j_c.max()) >= m.njnt))):
        return None
    n, nb, nj = len(q_c), len(b_c), len(j_c)
    xpos = np.empty((n, nb, 3), dtype=np.float64)
    xmat = np.empty((n, nb, 3, 3), dtype=np.float64)
    axis = np.empty((n, nj, 3), dtype=np.float64)
    anchor = np.empty((n, nj, 3), dtype=np.float64)
    if n > 0:
        fn(kin, m._address, d._address, n, m.nq, q_c.ctypes.data, nb, b_c.ctypes.data, nj, j_c.ctypes.data,
           xpos.ctypes.data, xmat.ctypes.data, axis.ctypes.data, anchor.ctypes.data)
    return xpos, xmat, axis, anchor


@functools.lru_cache(maxsize=None)
def numpy_tanh():
    """(numpy's own float64 tanh loop, its data): the loop `np.tanh` runs an array through - numpy's SIMD on this host,
    its bits not libm's in a fifth of its values -, found in its ufunc's loops by their types and checked on a probe
    to the bit: C calling it gets numpy's bits, as C calling numpy's own BLAS gets its (`motion.numpy_blas`)."""
    u, code = _Ufunc.from_address(id(np.tanh)), np.dtype(np.float64).num
    found = [k for k in range(u.ntypes) if u.nargs == 2 and u.types[2 * k] == u.types[2 * k + 1] == bytes([code])]
    if u.name != b'tanh' or not found:
        raise RuntimeError("numpy's tanh lays no float64 loop in its ufunc's head: the robot's gearboxes in C need it")
    loop, data = u.functions[found[0]], u.data[found[0]]
    x = np.concatenate([np.linspace(-TANH_SPAN, TANH_SPAN, 4097), np.geomspace(1e-300, 1e3, 4097)])
    y = np.empty_like(x)
    _LOOP(loop)(ctypes.cast((_vp * 2)(x.ctypes.data, y.ctypes.data), _vp),
                ctypes.cast((ctypes.c_ssize_t * 1)(len(x)), _vp), ctypes.cast((ctypes.c_ssize_t * 2)(8, 8), _vp), data)
    if y.tobytes() != np.tanh(x).tobytes():
        raise RuntimeError("numpy's float64 tanh loop is not np.tanh's to the bit")
    return loop, data


def boxed(w):
    """wbc_boxes_t on the robot's world `w`'s gearboxes (`w.boxes`, their arrays stepped in place) and its braking,
    with what it points at; (None, ()) where none is stepped (`w.sprung`)."""
    from machine.body import drives, gearbox
    if not w.sprung:
        return None, ()
    bx, point = w.boxes, wbc.pointer
    on = np.ascontiguousarray(bx.sprung, np.bool_)
    loop, data = numpy_tanh()
    b = Boxes(on=point(on, np.bool_), damping=point(w.damping), tanh=loop, tanh_data=data,
              **{k: point(getattr(bx, k)) for k in ('k', 'c', 'j', 'gap', 'shock', 'mesh', 'v_mesh', 'inv_m',
                                                     'observe', 'track', 'peak', 'delta', 'w', 'hat', 'p_int',
                                                     'drive', 'asked', 'rate', 'q_step', 'went')},
              ahead_wind=drives.AHEAD_WIND, ahead_play=drives.AHEAD_PLAY, play_nm=gearbox.PLAY_NM,
              rate_s=gearbox.RATE_S, substeps=gearbox.SUBSTEPS)
    return b, (on,)


def laid(w):
    """(its address, rated, before, after, paired - each a call of its address -, the struct, what it points at) on the
    robot's world `w`: its pass's struct (`w.passing`), MuJoCo's data, the robot's setpoints, its DC link
    (`w.link`, laid anew by `w.reset`), its room's switch where its room is laid (`room.switch`), the
    robot's gearboxes where any is stepped (`boxed`), its contacts' slips (`w.stuck`, `machine.world.stiction`)."""
    from machine.body import battery, dclink
    from machine.world import physics, room
    lib, link, point = typed(), w.link, wbc.pointer
    if len(link['knot']) > lib.wbh_link_knots():
        raise ValueError("the packs' rest curve is %d pieces, wbc_steps_t's most %d (WBC_LINK_KNOTS)"
                         % (len(link['knot']), lib.wbh_link_knots()))
    masks = room.switch(w) if physics.ROOM else (None, None)
    boxes, held = boxed(w)
    flat_idx, offs, lens = [], [], []
    for chain in dclink.CHAINS:
        offs.append(len(flat_idx))
        lens.append(len(chain))
        flat_idx.extend(chain)
    chain_idx = np.ascontiguousarray(flat_idx or [0], np.int32)
    chain_off = np.ascontiguousarray(offs, np.int32)
    chain_len = np.ascontiguousarray(lens, np.int32)
    s = Steps(pass_=ctypes.addressof(w.passing), d=w.data._address, blas=ctypes.addressof(motion.own_blas()),
              target=point(w.target), rate=point(w.rate), was=point(w.was),
              **{'link_' + k: point(link[k]) for k in ('v', 'peak', 'bled', 'id', 'kt', 'ohm', 'amps', 'left',
                                                        'knot', 'span', 'slope', 'v_rc1', 'v_rc2', 'v_hyst', 'temp_c',
                                                        'r_eff', 'i_pack', 'house_j', 'eta', 'inv_eta', 'sw_a', 'sw_i',
                                                        'aux_w', 'seg_r', 'seg_l', 'stub_r', 'stub_l',
                                                        'r_in', 'l_in', 'c_bulk', 'r_bulk', 'c_damp', 'r_damp',
                                                        'c_emi', 'g_div', 'i_seg', 'i_in', 'v_tap', 'v_board',
                                                        'v_bulk', 'v_damp', 'v_min', 'v_max', 'cable_w', 'cable_j',
                                                        'board_w', 'board_j', 'cm_v', 'i_limb')},
              chain_idx=point(chain_idx, np.int32), chain_off=point(chain_off, np.int32),
              chain_len=point(chain_len, np.int32),
              switch_geom=None if masks[0] is None else point(masks[0], np.bool_),
              hands=None if masks[1] is None else point(masks[1], np.bool_),
              boxes=None if boxes is None else ctypes.addressof(boxes), stuck=ctypes.addressof(w.stuck[0]),
              onset_v=dclink.ONSET_V, clamp_v=dclink.CLAMP_V,
              pack_v=dclink.FOOT_V, pack_ohm=dclink.PACK_OHM, pack_l_h=dclink.PACK_L_H,
              per_a=dclink.PER_AS * physics.STEP_S, r1_ohm=battery.R1_OHM, tau1_s=battery.TAU1_S,
              r2_ohm=battery.R2_OHM, tau2_s=battery.TAU2_S, hyst_v=battery.HYST_V, hyst_inv_as=battery.HYST_INV_AS,
              c_th_j_k=battery.C_TH_J_K, r_th_k_w=battery.R_TH_K_W, r_temp_k=battery.R_TEMP_K,
              r_soc_low=battery.R_SOC_LOW, soc_low_knee=battery.SOC_LOW_KNEE,
              coulomb_eff=battery.COULOMB_EFF, ambient_c=battery.AMBIENT_C,
              temp_ref_k=battery.TEMP_REF_K, temp_min_k=battery.TEMP_MIN_K,
              knots=len(link['knot']), nchains=len(dclink.CHAINS), spare=0, step_s=physics.STEP_S,
              switch_s=room.SWITCH_S, switched=getattr(w, 'switched', room.SWITCH_S), lamp=int(getattr(w, 'lamp', False)))
    at = ctypes.addressof(s)
    rated, before, after, paired = (functools.partial(getattr(lib, 'wbh_world_' + k), at)
                                    for k in ('rated', 'before', 'after', 'paired'))
    stg = staged()
    s._split = (functools.partial(lib.wbh_world_drives, at), functools.partial(lib.wbh_world_stuck_step, at),
                functools.partial(lib.wbh_world_contacts_after, at), functools.partial(lib.wbh_world_rest_after, at),
                None if stg is None else functools.partial(stg[0], stg[2], w.model._address, w.data._address),
                None if stg is None else stg[1])
    s._fused = (functools.partial(lib.wbh_world_join_before, at),
                None if stg is None else functools.partial(lib.wbh_world_split_after, at, stg[2], w.model._address,
                                                           w.data._address),
                None if stg is None else functools.partial(lib.wbh_world_ahead_pelvis, at, stg[2], w.model._address,
                                                           w.data._address),
                None if stg is None else functools.partial(lib.wbh_world_advance, at, stg[2], stg[3], w.model._address))
    return at, rated, before, after, paired, s, (link, masks, boxes, held, chain_idx, chain_off, chain_len)


def held(vel, of, at, lie, still, by_geom, live, *, nthing, low):
    """The robot's loose things asleep held a pass in C (wbc_world_held) on `loose.held_asleep`'s arrays - their velocities
    three a thing, which they are, their coordinates, where each lies, their velocities held still, each geom's thing
    asleep, the geoms of what moves -: a call of MuJoCo's data, the things that woke (none: each held where it lies,
    still)."""
    lib, point = typed(), wbc.pointer
    ints = [np.ascontiguousarray(a, np.int32) for a in (by_geom, vel, of, at, still)]
    kept = ints + [np.ascontiguousarray(live, np.bool_), np.ascontiguousarray(lie, np.float64), np.zeros(nthing, np.uint8)]
    s = Held(**{k: point(a, np.int32) for k, a in zip(('by_geom', 'vel', 'of', 'at', 'still'), ints)},
             live=point(kept[5], np.bool_), lie=point(kept[6]), woken=point(kept[7], np.uint8), low=low,
             nvel=len(vel), nat=len(at), nstill=len(still), nthing=nthing)
    fn, address, woken = lib.wbh_world_held, ctypes.addressof(s), kept[7]

    def hold(d):
        return np.flatnonzero(woken).tolist() if fn(d._address, address) else []
    return carrying(hold, kept=(s, kept))


def stuck(pair, at, slip, row, held, borne, grip, *, share, step_s, fade):
    """(wbc_stuck_t on `machine.world.stiction.laid`'s arrays - each contact's geoms, where it bore, its slip, its
    friction rows' slips this step, what of its slip its cone held, its normal force; MuJoCo's geoms' friction and
    each geom's sliding share of it -, a step, s, and the friction's fade to its sliding share, 1 / v^2; its
    friction rows sprung between MuJoCo's step's halves (wbc_world_stuck), its slips yielded after it
    (wbc_world_slipped), each a call of MuJoCo's data)."""
    lib, point = typed(), wbc.pointer
    s = Stuck(pair=point(pair, np.int32), at=point(at), slip=point(slip), row=point(row), held=point(held),
              borne=point(borne), grip=point(grip), share=point(share), step_s=step_s, fade=fade, cap=len(at), n=0)
    address = ctypes.addressof(s)
    return (s, lambda d, fn=lib.wbh_world_stuck: fn(d._address, address),
            lambda d, fn=lib.wbh_world_slipped: fn(d._address, address))
