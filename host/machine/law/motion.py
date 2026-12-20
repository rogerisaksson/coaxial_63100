"""The robot's motion pass: what its sensors read, via its latent loop, to what its drives are told.

The world is never seen: the robot's array is `machine.senses.edge`'s.

    motion.control(g, dt)    # a pass of the loop, every `g['every']`: the robot's ask solved, its legs' stiffness
    motion.drives(g, dt, step)    # every pass: each drive's setpoint, feed and clamp, `g['cmd']`; `step` its pass's C

`g` is `sprung.laid`'s; its `sense` the edge's array, its `est` the robot's estimate
(`machine.senses.estimate`).
"""
import ctypes
import math
import os

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')

import numpy as np

from machine import libm
from machine.law import barrier, brace, composer, impedance, latent, modal, release, schema, se2, somatic, supervisor, support
from machine.body import bemf, capsules, figure, servos
from machine.senses import estimate, field, grip, inekf, observer, situation, touch
from machine.moves import cascade, emancipation, seated
from machine.stack import chain
from machine.senses import edge
from machine.texts import ortho
from machine.eyes import vision
from machine.way import cocoon, wayfinder
from machine.law.upper import step_modal


#: The robot's axial stiffness in its latent state, where it goes and where it comes from; past HOP_K
#: (midpoint between resting axial stiffness and knee-lever throw stiffness, N/m) a hop's.
_AXIAL_K = tuple(block.start + latent.K.start + modal.AXIAL for block in (latent.TO, latent.FROM))
_L_CR = 0.5 * modal.LEG_M * libm.sin(math.radians(abs(figure.SQUAT['left_ankle'])))
HOP_K = round(0.5 * (0.625 * modal.LIMB_KD[0] * figure.mass() + servos.SERVO['knee'][1] / (_L_CR * _L_CR)), -2)
#: The robot's surety its brace takes it over below (`bw`), WEP surety floor and hop drive ceiling (`[gait.brace]`).
BRACE_SURETY, WEP_SURETY_MIN, HOP_DRIVE_MAX = (
    brace.B['surety_thresh'], brace.B['wep_surety_min'], brace.B['hop_drive_max'])
CAPPED_ARITY = 11
def axial_k(st):
    """The robot's axial stiffness asked in its latent `st`, the stiffer of where it goes and where it
    comes from, N/m."""
    return max(float(st[_AXIAL_K[0]]), float(st[_AXIAL_K[1]]))


OBS_R1, OBS_R2, OBS_R3 = int(observer.ROWS[1]), int(observer.ROWS[2]), int(observer.ROWS[3])


def _sense_mid(g, body, s, dt):
    """Grip, loads, slope friction and drive bounds computed while `g['observer']` steps beside."""
    y_in = g['sense']
    g['grip'] = g['felt'](g['grip'], g['grip_seen'], g['grip_settled'], body.d.xmat[g['grip_at']].reshape(2, 2, 3, 3),
                          y_in[edge.TOUCH].reshape(-1, 3),
                          g['est']['slip'], float(g['fr'][modal.WEIGHT]), dt, g['grip_prior'])
    g['loads'] = y_in[edge.LOAD].tolist()
    g['held'] = g['outside'](g['grip'], g['situations']['grips'])
    g['_mu'] = g['sloped'](g['grip'], g['situations']['grips'])
    g['_bounds'] = g['bounds'](s['v'][body.act], float(y_in[edge.LINK][0]))


def seen(g, dt):
    """`wbc.sense`'s view of the robot as its sensors and its estimate have it, `dt` s on: both in C bit
    for bit once built (`g['estimated']`, `laid`; `g['sensed']`, `sprung.laid`)."""
    body, limbs = g['body'], g['limbs']
    qpos, qvel = g['estimated'](g['est'], body, g['sense'], dt)
    s = observer.beside(g['observer'], g, body, limbs, qpos, qvel, dt, mid=_sense_mid)
    obs = g['observer']
    soles, un, nrm, wt = obs['soles'], g['unanchored'], obs['normal'], float(g['fr'][modal.WEIGHT])
    shares = g['_shares']
    shares[0] = float(soles[0]) * float(un[0]) / wt
    shares[1] = float(soles[1]) * float(un[1]) / wt
    shares[2] = float((nrm[OBS_R1] + nrm[OBS_R2]) + nrm[OBS_R3]) / wt
    inekf.stepped(g['inekf'], body, g['sense'], shares, dt, g['inekf_points'], g['inekf_step'], glue=g['inekf_glue'])
    palmar = g['palmar'] = min(float(g['told'][ortho.PALMAR]), float(g['st'][latent.TO][latent.MANIFOLD.start + ortho.PALMAR]))
    # what bears the robot and, sat, its seat's cone in C on its contacts before any is a dict
    # (`emancipation.seated`)
    s['prop'], s['contacts'], s['palms'] = g['borne'](body, s, g['sense'], wt, palmar,
                                                      g['a'][modal.LET_GO], g)
    return s


def _step_latent(g, dt):
    """The robot's latent state stepped: `waits.woken_rows` and `latent.step` compiled in C (`g['waits']`,
    `g['latent']`)."""
    g['waits'].woken(g['tab'], g['t'], dt)
    return g['latent'](g['st'], latent.bucketed(g['tab'], g['_tab_pad']), g['t'], dt, g['out'])


def surety(g, dt, ct=math.nan):
    """The robot's surety field stepped `dt` s on its arrays (`surety.field`, in C): `g['surety']` in
    [0, 1], `g['surety_vec']` (s_ax, s_lat, d_ax, d_lat), `g['surety_probe']`."""
    cur, vec = g['surety_field'](float(g['surety']), dt, ct, float(g['t']))
    s_ax, s_lat, d_ax, d_lat, g['surety_probe'] = vec.tolist()
    g['surety'], g['surety_vec'] = cur, (s_ax, s_lat, d_ax, d_lat)
    return cur


def _chained(g, _s, _ask):
    """Whether the robot's closed chains held it at its last pass: its rise's gate works then alone."""
    return g.get('chained', 0)


def _loose(_g, _s, _ask):
    """The robot's rise's gate at rest: no chain of its own closed."""
    return 0.0


@composer.capability(_chained, _loose)
def gated(g, s, ask):
    """The robot's rise's gate (`chain.outside`) on its state `s` and its `ask`, a part composed by its
    chains."""
    return chain.outside(s, ask, g['loads'], float(g['fr'][modal.OMEGA]), float(g['fr'][modal.WEIGHT]), g['told'])



def control(g, dt):
    """A pass of the robot's latent loop on what it senses: `g['got']` solved, `g['leg_kp']` its legs'
    stiffness by their stance."""
    body, ev, y_in = g['body'], g['every'], g['sense']
    g['t_law'] = g['t']
    s = g['s'] = g['seen_fn'](g, dt * ev)
    y = g['modal_sensed'](s, g['loads'], g['y'])
    y[modal.CELLS] = y_in[edge.CELLS]
    y[modal.GRIP] = g['held']
    g['into'] = g['read'](g['situations'], g['readings'](
        y, g['fr'], g['a'], g['grip'], g['_touch_v'], float(g['fr'][modal.WEIGHT])))
    g['waits_backs'](g, dt * ev)
    out = _step_latent(g, dt * ev)
    # the robot's legs released as told and as what else bears its allows (`emancipation`): weighed, its hands told,
    # unfelt, kept them standing
    told = g['told'] = out[latent.MANIFOLDED].copy()
    weighed = g['weighed_w'] = g['weighed'](g['observer'], told, float(g['fr'][modal.WEIGHT]), dt * ev)
    out[latent.HELD] *= weighed[0]
    g['melt_step'](g, out, told, weighed, dt * ev)
    g['em_step'](g, s, out, told, dt * ev)
    unfelt, lean = g['unfelt_lean'](told, weighed)
    g['seek'](g['field'], g['field_due'](g, dt * ev), y, lean, float(g['st'][latent.TO][latent.Z][modal.AXIAL]), dt * ev, out)
    g['twist_fn'](g, dt * ev, out)
    sits = g['situations']
    g['gripped'](out, g['held'], g['a'][modal.STANCE], sits['caps'], g['into'], sits['floors'], sits['period'], g['eased'], dt * ev)
    g['touch_fn'](g, out, dt * ev)
    dq, imp = step_modal(g, s, y, y_in, out)
    w_back = float(g.get('_w_back', 0.0))
    imp[modal.HEADED][1] += w_back * (float(g.get('_backing_yaw', 0.0)) - imp[modal.HEADED][1])
    torso_yaw, head_yaw, reach_rad, elbow_rad, bank_roll = wayfinder.poised(g, s, dt * ev)
    duck_bend, duck_pitch = wayfinder.ducked(g, s, dt * ev)
    imp[modal.HEADED][1] += torso_yaw
    imp[modal.ROLLED][1] += bank_roll
    imp[modal.REACHED] += reach_rad
    imp[modal.ELBOWED] += elbow_rad
    imp[modal.BEND] += duck_bend
    imp[modal.WANT][1] += duck_pitch
    sr = g['surety_fn'](g, dt * ev)
    bw = libm.sq(max(0.0, 1.0 - libm.quart(sr / BRACE_SURETY)))
    sw = 1.0 - bw
    _, _, d_ax, d_lat = g['surety_vec']
    w_hop = float((axial_k(g['st']) > HOP_K) & (g['st'][latent.TO][latent.AMP][modal.DRIVE] < HOP_DRIVE_MAX))
    q_post = g['sured'](imp, g['posture'], dq, g['brace'], sw, bw, d_ax, d_lat)
    # the robot's legs as what bears it holds them, as far as it is sure of it: toppling, the
    # tuck's (`brace`)
    posed = g['poses'](imp, y, g['fr'], q_post, g['bend'], g['arms'], g['reaches'], g['folds'], body.knees,
                       np.multiply(weighed, sw, out=g['_w_sw']), g.get('_twist_clear', 0.0) * sw)
    ask = g['ask'] = g['given'](g, imp, y, posed)
    lg = g['a'][modal.LET_GO]
    ask['let_cap'], ask['sat'] = g['let_cap'], max(g['sat'], float(g['a'][modal.BORNE]) * max(float(lg[0]), float(lg[1])))
    ask['com_acc'] = g['em_settled'](g, ask['com_acc'], s)
    g['em_opened'](g, s, ask, dt * ev)
    g['somatic_asked'](g, s, out, told, ask)
    # control's weighing between its parts at once (`upright.weighs`, its C `g['upright']`): what it reads, none of
    # them writes before it is read below
    seat, hold, w_neck, w_base, w_hop_base, w_hop_base2, pelvic = g['upright'](g, s, told, ask, sw, w_hop)
    ask['sat'] = max(ask['sat'], seat)
    g['observer']['slide'][:] = ask['slide']
    held, rest = g['em_held'](g, s, unfelt)
    g['support'] = held
    ask['com_acc'] = barrier.barred(ask['com_acc'], s['com'], s['vcom'], float(g['fr'][modal.OMEGA]), held, rest, g['ringed'],
                                    hull_=g['hull'])
    barrier.ahead(g['ringed'], g['ringed_ahead'])
    ask['posture'][g['head_idx']] += head_yaw
    ask['posture'], g['schema'] = g['shielded'](g, observer.cleared(g, s), s, ask, float(y_in[edge.LINK][0]))
    ask['mu'] = g['_mu']
    ask['hold'] = hold
    w_up = g['_w_up']
    w_up[0], w_up[1], w_up[2], w_up[3] = w_neck, w_base, w_hop_base, w_hop_base2
    M = g['braced'].scaled(s['M'], w_up)
    lo, hi = g['_bounds']
    # the robot's rise's gate keeps closed chains only as they leave it, never taking it into them
    ask['outside'] = gated(g, s, ask)
    ask['lean'] = chain.rise()[0] * ask['outside']
    chained = g['chained'] = chain.chained(ask)
    # thighs join the cone only while seated upright with hands bearing (soles, ischia, palms)
    told = (g.get('palmar', 0.0) > 0.0) & (float(ask.get('reclined', 0.0)) <= 0.5)
    legs = body.legs[:int(pelvic & told) * len(body.legs)]
    # the step's inputs kept for the robot's introspection (`borne.named`, chain_trace's replay), its answer
    # `got`
    g['solve_in'] = (dict(s, M=M, contacts=chain.bearing(s, g['loads'], ask['stance'], chained, g['emancipation']['iota'],
                                                          legs)),
                     dict(ask, wep=bool((g['left'] > 0.0) & (sr > WEP_SURETY_MIN)), derate=g['_derate'], lo=lo, hi=hi))
    g['got'] = g['solves'][chained](body, *g['solve_in'])
    got = g['got']
    g['seat_sum'](g, s, got)
    st_f = g['_stance_f']
    st_f[0], st_f[1] = ask['stance']
    g['jeff'], g['leg_kp'] = g['braced'].blend(s['M'], M, s['q'], s['v'], s['h'], ask['posture'], got['qacc'], got['tau'],
                                               got['over'], sw, bw, d_ax, d_lat, w_hop, w_up, st_f)
    _told(g)
    g['released'](g['release'], g['weighed_w'], g['a'], g['distal'], g['distal_side'], release.passengers(g, ask))
    vision.joined(g)  # any look in flight not already joined by `wayfinder.gauged` joins after the solve


def _told(g):
    """The solve's answer and the robot's drives' inertia told its drives' step (`g['drives']`'s
    arrays, `laid`): what it reads every pass till the robot's law's next."""
    g['told_fn'](g)


def laid(g):
    """The drive-side step laid in C (`wbc_pass.c`, `tools.cores.wbc.Drives`) pointing at `g`'s arrays once
    (`g['cmd']`), with the law's parts compiled from numpy (`_compiled`) and those written in C (`_cored`)."""
    _compiled(g)
    _cored(g)
    names = [figure.JOINTS[j] for j in g['joints']]
    kept = _drive_arrays(g, names)
    _driven(g, names, kept)
    from tools.cores import quick_law, tick
    g['tick'] = tick.laid(g, HOP_K, se2.WEP_S, se2.WEP_FILL)
    quick_law.laid(g)


def _compiled(g):
    """The law's numpy compiled, a part each (`tools.cores.bodied`)."""
    from tools.cores import bodied
    g['estimated'] = bodied.on_body(estimate.step, 'estimate', (0, 2), body=1)
    g['felt'] = bodied.on_args(grip.felt, 'felt', (0, 1, 2, 3, 4, 5, 6, 8))
    g['weighed'] = bodied.on_args(observer.weighed, 'weighed', (0, 1, 2, 3))
    g['clear'] = bodied.on_body(capsules.felt, 'clear', (1,))
    g['gap'] = bodied.on_shapes(wayfinder.gap, 'gap', (0, 1, 2, 3, 4, 5))
    g['rooms'] = bodied.on_shapes(cocoon.rooms_of, 'rooms', (0, 1, 2, 3, 4, 5))     # the cocoon's room along a way
    g['outside'] = bodied.on_args(grip.outside, 'outside', (0, 1))
    g['sloped'] = bodied.on_args(grip.sloped, 'sloped', (0, 1))     # each sole's slope (`ask['mu']`): numpy's 24 us
    g['readings'] = bodied.on_args(situation.readings, 'readings', (0, 1, 2, 3, 4, 5))
    g['read'] = bodied.on_args(situation.read, 'read', (0, 1))
    g['modes'] = bodied.on_args(modal.read, 'modes', (0, 1, 2))     # the robot's modes said to its page (`sprung.state`)
    g['pitched'] = bodied.on_args(modal.pitched, 'pitched', (0, 1))     # the robot's trunk reclined (`modal.given`)
    g['capped'] = bodied.on_args(somatic.capped, 'capped', tuple(range(CAPPED_ARITY)))     # the robot's ask's caps (`somatic.asked`)
    g['told_on'] = bodied.on_args(emancipation.on_floor, 'told_on', tuple(range(6)))     # `emancipation.told_on`
    g['settling'] = bodied.on_args(emancipation.settling, 'settling', tuple(range(10)))     # `emancipation.settled`
    g['bounds'] = bodied.on_args(bemf.bounds, 'bounds', (0, 1))     # the robot's drives' torque bounds at their speeds
    g['gripped'] = bodied.on_args(situation.gripped, 'gripped', tuple(range(9)))
    g['sured'] = bodied.on_args(brace.sured, 'sured', tuple(range(8)))     # the robot's ask and posture by its surety
    g['released'] = bodied.on_args(release.released, 'released', (0, 1, 2, 3, 5))     # the joints' clamps' shares
    g['poses'] = bodied.on_args(modal.poses, 'poses', (0, 1, 2, 3, 4, 5, 6, 7, 9, 10))
    g['ringed'] = bodied.on_shapes(barrier.ringed, 'ringed', (0, 1, 2, 3, 4, 5))
    g['ringed_ahead'] = list(barrier.HULLS)
    g['modal_sensed'] = bodied.on_args(modal.sensed, 'modal_sensed', (0, 1, 2))     # the robot's sensing's arrays walked in C
    # the robot's edge's `y` an input of each, not a constant: guarded as one, a world laid anew (its own `y`) traced
    # and held both again, each held kept (`kept`) - 13 MB a world
    g['inekf_points'] = bodied.on_body(inekf.points, 'inekf_points', (1, 2, 3))
    g['inekf_step'] = bodied.on_args(inekf.step, 'inekf', (0, 1, 2, 3, 4))
    from tools.cores import inekf as c_inekf
    g['inekf_glue'] = c_inekf.glued()     # `inekf.stepped`'s arithmetic around its points and step, in C
    g['seek'] = bodied.on_args(field.seek, 'seek', (0, 1, 2, 3, 4, 6))
    g.update(cascade.compiled())
    g['kept'] = bodied.on_args(seated.kept, 'kept', (0, 1, 2, 3, 4, 5))
    g['shield'] = bodied.on_args(schema.shield, 'shield', (0, 1, 2, 3, 4, 5, 6))
    g['impedance'] = bodied.on_args(impedance.ask, 'impedance', (0, 1, 2, 3))
    g['latent'] = bodied.on_shapes(latent.step, 'latent', (0, 1, 2, 3, 4))
    g['_tab_pad'] = latent.pads()
    g['couple'] = bodied.on_args(support.couple, 'couple', (0, 1, 2, 3, 4, 5))


def _cored(g):
    """The law's parts written in C, each pointed at `g`'s arrays once, and the arrays they share."""
    from tools.cores import motion as c_motion, surety as c_surety, touch as c_touch, twist as c_twist
    from tools.cores import brace as c_brace, wait as c_wait
    k, body = c_motion.laid(), g['body']
    g['surety_field'] = c_surety.laid(k, g['sense'], g['y'], g['fr'], g['a'], g['st'], g['out'])
    from tools.cores import borne as c_borne
    g['borne'] = c_borne.laid(body)
    g['em_supports'] = c_borne.supported(g['borne'])     # `emancipation.supports` on its contacts, in C
    g['leaned'] = c_borne.leaned(g['borne'])     # `somatic.leaned` on its contacts, in C
    g['hull'] = c_borne.hulled()     # `barrier.hull` of what bears it, in C
    from tools.cores import upright as c_upright
    g['upright'] = c_upright.uprighted(g, g['borne'])     # `upright.weighs`, control's weighing, in C
    g['_skin_ids'] = np.array([body.m.body(n).id for n in edge.SKIN])
    g['schema_at'], g['schema_body'] = capsules.ids(body.m), capsules.Own(body)
    g['_tips'] = np.array(touch.TIPS)
    g['touched_step'] = c_touch.laid(k, g['sense'], body.d.xmat, body.d.xpos, g['_skin_ids'], g['_tips'], g['y'],
                                     fr=g['fr'], a=g['a'], st=g['st'], out=g['out'], rest=g['rest'], state=g['touched'])
    g['twist_step'] = c_twist.laid(k, g['sense'], g['y'], g['fr'], g['a'], g['st'], g['out'], posture=g['posture'],
                                   state=g['twisted'], words=g['words'], waist=g['waist_idx'], head=g['head_idx'])
    g['waits'] = c_wait.laid(k, g['a'], g['out'], g['y'], g['fr'], g['st'])
    g['_cv_sh'] = list(g['cervical']) + list(g['limbs']['shoulders'])
    g['_acv_sh'] = body.act[g['_cv_sh']]
    g['_derate'] = g['wep_lim'] / np.maximum(1.0, body.wep)
    g['_w_up'] = np.zeros(4)
    g['_shares'] = np.zeros(3)
    g['_stance_f'] = np.zeros(2)
    names = [figure.JOINTS[j] for j in g['joints']]
    g['brace'] = np.array([[d.get(n, 0.0) for n in names] for d in (brace.TUCK, brace.AX, brace.LAT)])
    g['braced'] = c_brace.laid(body, g['brace'], g['_cv_sh'], g['_acv_sh'], g['legs'], g['free_kp'])


def _drive_arrays(g, names):
    """{name: array} of the drives' step's own: `names`' clamps, loads and each spring's share of its torque loop."""
    from machine.body import drives as body_drives
    body, joints, n = g['body'], g['joints'], len(names)
    trk = np.array([body_drives.track(nm) for nm in names], dtype=np.float64)
    kw = np.maximum([body_drives.wind(nm) for nm in names], 1e-9)
    ks = np.maximum([body_drives.series(nm) for nm in names], 1e-9)
    jj = np.maximum([body_drives.armature(nm) for nm in names], 1e-9)
    w_cl = np.sqrt((1.0 / (1.0 / kw + 1.0 / ks)) * (1.0 + trk) / jj)
    sea = np.where(trk > 0.0, np.minimum(1.0, w_cl / g['wo']), 0.0)
    return {'joints': np.ascontiguousarray(joints, dtype=np.int32),
            'act': np.ascontiguousarray(body.act, dtype=np.int32), 'sb': np.zeros(n), 'feed': np.zeros(n),
            'limit': np.zeros(n), 'clamp_j': np.ascontiguousarray(g['clamp'][joints], dtype=np.float64),
            'qacc': np.zeros(body.n, dtype=np.float64), 'tau': np.zeros(n, dtype=np.float64),
            'jeff': np.ascontiguousarray(g['jeff'], dtype=np.float64), 'over': np.zeros(n, dtype=np.bool_),
            'sea': np.ascontiguousarray(sea, dtype=np.float64),
            'release': np.ones(n)}


def _driven(g, names, kept):
    """The drives' step's struct pointed at `g`'s arrays and at `kept`, held to the C's own and bound (`g['drives']`)."""
    from machine.body import gait as body_gait
    from tools.cores import wbc as cores
    body, n = g['body'], len(names)
    g['release'], g['distal'] = kept['release'], np.array([float(nm.endswith(release.DISTAL)) for nm in names])
    g['_qd_j'], g['_joints_i'] = np.zeros(n), kept['joints']
    g['distal_side'] = np.array([int(nm.startswith('right_')) for nm in names])
    g['got'] = {'qacc': kept['qacc'].copy(), 'tau': kept['tau'].copy(), 'over': kept['over'].copy()}
    k, bus, _arrays = g['bus'] = supervisor.bus(names, g['rate_hz'])
    stop_width, _stiff, _damp, stop_reach = body.buffers[1]
    d_g = body_gait.table('drives')
    p = cores.Drives(n=n, q_at=edge.Q.start, qd_at=edge.QD.start, qm_at=edge.QM.start, knee_nm=se2.KNEE_NM,
                     knee_soft=se2.KNEE_SOFT, leak_s=se2.LEAK_S, wep_hold_s=se2.WEP_HOLD_S,
                     bus_k=ctypes.addressof(k), bus=ctypes.addressof(bus), posture_kd=supervisor.POSTURE_KD,
                     stop_width=stop_width, stop_reach=stop_reach,
                     knee_under=d_g['knee_under_rad'], knee_pull=d_g['knee_pull_nms'],
                     knee_ramp=d_g['knee_ramp_rad'], knee_ramp_span=d_g['knee_ramp_span_rad'],
                     knee_stop_k=d_g['knee_stop_nm_rad'], knee_soft_max=d_g['knee_soft_max'],
                     knee_ramp_max=d_g['knee_ramp_max'], passive_damp=d_g['passive_damp_1_s'],
                     passive_j_cap=d_g['passive_j_cap_kg_m2'], qacc_max=d_g['qacc_max_rad_s2'],
                     eso_z_share=d_g['eso_z_share'], eso_j_floor=d_g['eso_j_floor_kg_m2'],
                     eso_q_band=d_g['eso_q_band_rad'], ref_v_max=d_g['ref_v_max_rad_s'],
                     hop_neck_lo=d_g['hop_neck_lo_rad'], hop_neck_hi=d_g['hop_neck_hi_rad'],
                     hop_head_lim=d_g['hop_head_lim_rad'])
    p.knee[0], p.knee[1] = body.knees
    p.cervical[0], p.cervical[1] = g['cervical']
    for name, arr in (('joints', kept['joints']), ('act', kept['act'])):
        setattr(p, name, cores.pointer(arr, np.int32))
    for name, arr in (('y', g['sense']), ('clamp', body.clamp), ('wep', body.wep), ('wep_lim', g['wep_lim']),
                      ('clamp_j', kept['clamp_j']), ('q_lo', g['q_lo']), ('q_hi', g['q_hi']), ('eso', g['eso']),
                      ('ref_q', g['ref_q']), ('ref_v', g['ref_v']), ('hold', g['hold']), ('sb', kept['sb']),
                      ('feed', kept['feed']), ('limit', kept['limit']), ('qacc', kept['qacc']),
                      ('tau', kept['tau']), ('jeff', kept['jeff']), ('release', kept['release'])):
        setattr(p, name, cores.pointer(arr))
    p.over = cores.address(kept['over'])
    p.sea = cores.pointer(kept['sea'])
    lib = cores.library()
    cores.held('wbc_drives_t', lib.wbh_pass_drives_laid, cores.PASS_LAID['drives'], ctypes.byref(p),
               edge.Q.stop - edge.Q.start, len(kept['qacc']), len(g['sense']))
    g['cmd'] = {'target': g['ref_q'], 'feed': kept['feed'], 'limit': kept['limit'].copy()}
    g['drives'] = (p, kept, lib.wbh_pass_drives)


def drives(g, dt, step):
    """Each driven joint's setpoint (`g['ref_q']`), feed and clamp (`g['cmd']`) this pass, its
    observer stepped on its motor's encoder - the robot's surety as it tilts or slips, a hop, which WEP
    limit is its own - in one C call, `step`'s (its address and call on the tick's arguments: `g['tick'][:2]`
    the tick alone, `tools.cores.tick`; the robot's pass's, `tools.cores.beat`, its law's joints told the
    robot's boards after it, the robot's felt before it where it is both), how far the robot rests limp told it
    (`se2.limp`); `drives_twin` its python."""
    g['quick_drives'](g, dt, step)


def drives_twin(g, dt):
    """`drives` in python: the step in C (`laid`), told here what of the robot it reads whole."""
    p, _kept, step = g['drives']
    held, wo = float(g['hold'].any()), g['wo']
    ys = surety(g, dt)
    drv = 1.0 - libm.cube(1.0 - ys)
    wo_s = wo * drv
    striding = float(g['a'][modal.STRIDES]) * min(max(float(g['out'][latent.HELD]), 0.0), 1.0)
    st0, st1 = float(g['a'][modal.STANCE][0]), float(g['a'][modal.STANCE][1])
    stood0 = (st0 * (1.0 - st1)) * striding
    stood1 = (st1 * (1.0 - st0)) * striding
    in_hop = int(axial_k(g['st']) > HOP_K)
    step(ctypes.byref(p), dt, wo_s, wo_s * wo_s * wo_s, drv, stood0, stood1, in_hop, 1)
    # a setpoint within its drive's range (the manifest's): asked compression 4.0 the pattern's
    # ankle ask of -77 deg wound the joint to 215.8 of its -45..42 and felled the robot at 3.0 s.
    np.minimum(np.maximum(g['ref_q'], g['rng'][:, 0], out=g['ref_q']), g['rng'][:, 1], out=g['ref_q'])
    # the robot's clamps told as the step left them, zero where it rests limp (`se2.LIMP`), into a
    # buffer laid once: rebound to its own product a pass, the clamps froze at the first pass's and a rise
    # from the low chair fell at 31.9 s that stood
    np.multiply(_kept['limit'], 1.0 - se2.limp(g), out=g['cmd']['limit'])
    g['left'] = min(se2.WEP_S, max(0.0, g['left'] + dt * (se2.WEP_FILL * (1.0 - held) - held)))
