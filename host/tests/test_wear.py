#!/usr/bin/env python3
"""The robot's identification on-line, under a load (`machine.identify.wear`). On the robot's walk with its jeans on, a load
put in its hand read with no alarm and laid into its law, the filter in its worker and on the page;
a knee's friction doubled, a hip's torque an amp down a fifth and a slipped encoder zero named and
nothing else, the load still read; on the boxed stand a box's play doubled and a slipped encoder
zero named; standing on its insoles, a load on its back read and laid into its law; the hours run
and the service left in what it tells; its windows read apart landing as they land here."""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from gynoid_kit import Report
from machine.body import mjcf
from machine.world import physics
from machine import sown

#: The robot's walk's phases, s: as built, carrying LOAD_KG in its left hand, then - from a wear
#: window's start (`wear.WINDOW_S`), WORN_S its windows whole - a knee's friction FRICTION_X, a hip's torque
#: an amp TORQUE_X of themselves and an elbow's encoder slipped ZERO_RAD besides; a load read within this of
#: itself; the stand's campaign, s, with a knee's play PLAY_X; the robot's back's load, kg, read standing on
#: its insoles.
NOMINAL_S, LOADED_S, WORN_S = 12.0, 12.0, 14.0
LOAD_KG, WITHIN, FRICTION_X, TORQUE_X, ZERO_RAD = 0.5, 0.3, 2.0, 0.8, 0.02
CAMPAIGN_S, PLAY_X = 24.0, 2.0
TORSO_KG, SWAY_S = 1.5, 6.0


def laid():
    """The robot's session on the gym's floor with its jeans on (`mjcf.HEM_KG`), and the filter in its
    worker (`s['wear']`)."""
    from machine.process import worker
    was = mjcf.STAND
    physics.ROOM, physics.SIGHT, mjcf.STAND = 0.0, 0.0, 0.0
    try:
        s = worker.session()
    finally:
        mjcf.STAND = was  # set back to 1.0, every session after it stood the robot on the gym's stand
    return s, s['wear']


def _walked(s, until, walked=True):
    """The robot's worker stepped on to `until` s, its walk at 0.69 m/s from 1 s when `walked`."""
    from machine.process import worker
    g = s['g']
    told = g['t'] >= 1.0
    while g['t'] < until and s['fallen_at'] is None:
        if walked and g['t'] >= 1.0 and not told:
            worker.apply(s, {'twist': (0.69, 0.0, 0.0)})
            told = True
        worker.stepped(s)


def changed(world, change):
    """`change` on the world's model, the robot's state kept."""
    m, d = world.model, world.data
    qpos, qvel = d.qpos.copy(), d.qvel.copy()
    change(m)
    world._mj.mj_setConst(m, d)
    d.qpos[:], d.qvel[:] = qpos, qvel
    world._mj.mj_forward(m, d)


def test_a_load_is_read_and_the_robots_wear_named(report):
    """Walking as built with the robot's jeans on (`mjcf.HEM_KG`) nothing is named and no load read; LOAD_KG
    put in its left hand is read within WITHIN of itself in LOADED_S with no alarm and laid into the
    robot's law (`g['body']`, `g['fr']`), the worker's state and the page's SERVICE box showing it; the
    robot's left knee's friction FRICTION_X, its left hip's torque an amp TORQUE_X and the robot's
    right elbow's encoder zero ZERO_RAD besides, each is named within WORN_S and nothing else, the load still
    read; the hours run in what it tells, service due."""
    from machine.law import modal
    from machine.process import worker
    from machine.body.figure import JOINTS
    from terminal.views import humanoid_column
    s, w = laid()
    g, world = s['g'], s['g']['world']
    m = world.model
    hand = m.body('left_hand').id
    hand0 = float(g['body'].m.body_mass[hand])
    weight0 = float(g['fr'][modal.WEIGHT])
    _walked(s, NOMINAL_S)
    built = worker.told(s)['wear']
    report.check('walking as built %.0f s (hems %.2f kg): nothing named, no load read, %d-%d rows read a drive a window' % (
        NOMINAL_S, mjcf.HEM_KG, min(built['read']), max(built['read'])),
                 s['fallen_at'] is None and not built['alarms'] and max(abs(v[0]) for v in built['load'].values()) < WITHIN * LOAD_KG,
                 'alarms %s; load %s; residual %.2f-%.2f N m' % (built['alarms'], {k: round(v[0], 2) for k, v in built['load'].items()},
                                                                 min(built['residual']), max(built['residual'])))
    changed(world, lambda m: m.body_mass.__setitem__(hand, m.body_mass[hand] + LOAD_KG))
    _walked(s, NOMINAL_S + LOADED_S)
    now = worker.told(s)
    loaded = now['wear']
    hand_read = float(loaded['load']['left_hand'][0])
    law_dm = float(g['body'].m.body_mass[hand]) - hand0
    law_dw = (float(g['fr'][modal.WEIGHT]) - weight0) / modal.G
    boxes = humanoid_column.boxes({'recording': None, 'recorded': None}, now, 'cpu')
    shown = '\n'.join('%s\n%s' % (b.title, getattr(b.renderable, 'plain', '')) for b in boxes)
    report.check('%.1f kg in the robot\'s left hand: read %.2f kg in %.0f s, %.2f in the right, nothing named; %.2f kg laid into its law and on the page' % (
        LOAD_KG, hand_read, LOADED_S, loaded['load']['right_hand'][0], law_dm),
                 s['fallen_at'] is None and abs(hand_read - LOAD_KG) < WITHIN * LOAD_KG
                 and abs(loaded['load']['right_hand'][0]) < WITHIN * LOAD_KG and not loaded['alarms']
                 and abs(law_dm - hand_read) < 1e-6 and abs(law_dw - hand_read) < 0.1
                 and 'SERVICE' in shown and ('%+.2f kg L' % hand_read) in shown,
                 'alarms %s; law dm %.3f, dw %.3f; hangs %s m' % (
                     loaded['alarms'], law_dm, law_dw, np.round(loaded['load']['left_hand'][1], 3)))
    knee, hip = world.vadr[JOINTS.index('left_knee')], m.joint('left_hip').id
    elbow = JOINTS.index('right_elbow')
    act = int(np.flatnonzero(m.actuator_trnid[:, 0] == hip)[0])

    def worn(m):
        m.dof_frictionloss[knee] *= FRICTION_X
        m.actuator_gear[act, 0] *= TORQUE_X
    changed(world, worn)
    world.boxes.zero[elbow] = ZERO_RAD
    _walked(s, NOMINAL_S + LOADED_S + WORN_S)
    told = worker.told(s)['wear']
    named = sorted(name for name, _v, _b in told['alarms'])
    report.check('its left knee\'s friction x%.0f, left hip\'s kt x%.1f and right elbow\'s zero %+.0f mrad: named in %.0f s and nothing else, the load still %.2f kg' % (
        FRICTION_X, TORQUE_X, 1e3 * ZERO_RAD, WORN_S, told['load']['left_hand'][0]),
                 s['fallen_at'] is None and named == ['left_hip.kt', 'left_knee.f', 'right_elbow.zero']
                 and abs(told['load']['left_hand'][0] - LOAD_KG) < WITHIN * LOAD_KG
                 and abs(told['drift']['right_elbow']['zero'] - ZERO_RAD) < 1e-3,
                 'alarms %s; knee f %+.2f N m, hip kt %+.3f, elbow zero %+.4f rad' % (
                     told['alarms'], told['drift']['left_knee']['f'], told['drift']['left_hip']['kt'],
                     told['drift']['right_elbow']['zero']))
    from machine.identify import wear
    report.check('%.4f hours run, service due now on %s; %.0f h left as built' % (told['hours'], told['next'], built['left_h']),
                 abs(told['hours'] - g['t'] / 3600.0) < 2 * wear.WINDOW_S / 3600.0 and told['left_h'] == 0.0
                 and told['next'] in named and abs(built['left_h'] - w['service']['hours']) < 0.1)


def test_a_box_played_out_and_a_zero_slipped_are_named(report):
    """On the boxed stand (`physics.BOXED`), the robot's left knee's play PLAY_X and its right hip's encoder
    zero ZERO_RAD: the campaign's windows read and name both, no other box's play or zero; the
    wind-ups within their band."""
    from machine.identify import campaign, wear
    from machine.stack import wbc
    from machine.body.figure import JOINTS
    was = mjcf.STAND, physics.BOXED
    mjcf.STAND, physics.BOXED = 1.0, 1.0
    try:
        world = physics.World()
        world.reset(campaign.pose(), where=(0.0, mjcf.STAND_M, 0.0))
        world.boxes.gap[JOINTS.index('left_knee')] *= PLAY_X
        world.boxes.zero[JOINTS.index('right_hip')] = ZERO_RAD
        ys, taus, touched = campaign.excite(world, campaign.setpoints(world, CAMPAIGN_S, np.random.default_rng(1)))
    finally:
        mjcf.STAND, physics.BOXED = was
    w = wear.laid(wbc.Body(identified=False))
    wear.boxed(w, ys, taus, physics.STEP_S)
    told = wear.told(w)
    played = [name for name, _v, _b in told['alarms'] if name.endswith('.play')]
    slipped = [name for name, _v, _b in told['alarms'] if name.endswith('.zero')]
    zero_read = told['drift']['right_hip']['zero']
    report.check('its left knee\'s play x%.0f and right hip\'s zero %+.0f mrad on the stand: both named (zero %+.1f mrad), no other box\'s; %d boxes read, touched %d' % (
        PLAY_X, 1e3 * ZERO_RAD, 1e3 * zero_read, len(told['boxes']), touched),
                 played == ['left_knee.play'] and slipped == ['right_hip.zero']
                 and abs(zero_read - ZERO_RAD) < 0.2 * ZERO_RAD
                 and not [n for n, _v, _b in told['alarms'] if n.endswith('.wind_up')],
                 'alarms %s; wind-ups %s' % (told['alarms'], {k: round(v[1], 2) for k, v in told['boxes'].items()}))


def test_a_load_on_the_robots_back_is_read_off_its_insoles(report):
    """Standing on the robot's insoles (`sway`), TORSO_KG put on its back (`torso`) is read off its insoles'
    rows (`wear.torso_load`, `wear.window`) within WITHIN of itself and laid into its law."""
    from machine.law import modal
    from machine.process import worker
    s, _w = laid()
    g, world = s['g'], s['g']['world']
    m = world.model
    torso = m.body('torso').id
    torso0 = float(g['body'].m.body_mass[torso])
    weight0 = float(g['fr'][modal.WEIGHT])
    changed(world, lambda m: m.body_mass.__setitem__(torso, m.body_mass[torso] + TORSO_KG))
    worker.apply(s, {'say': 1})
    _walked(s, SWAY_S, walked=False)
    told = worker.told(s)['wear']
    read_kg = float(told['load']['torso'][0])
    law_dm = float(g['body'].m.body_mass[torso]) - torso0
    law_dw = (float(g['fr'][modal.WEIGHT]) - weight0) / modal.G
    report.check('%.1f kg on the robot\'s back standing on its insoles: read %.2f kg off its insoles and laid into its law (%.2f kg)' % (
        TORSO_KG, read_kg, law_dm),
                 s['fallen_at'] is None and abs(read_kg - TORSO_KG) < WITHIN * TORSO_KG
                 and abs(law_dm - read_kg) < 1e-6 and abs(law_dw - read_kg) < 1e-6,
                 'read %.3f kg at %s m; law dm %.3f, dw %.3f' % (
                     read_kg, np.round(told['load']['torso'][1], 3), law_dm, law_dw))


#: The robot's walk carrying LOAD_KG from pass LOADED_AT, the first window's landed, to APART_S: two windows
#: read.
LOADED_AT, APART_S = 4600, 9.0
#: The longest a late read is looked for, s.
LATE_S = 30.0


def _late(s):
    """A paced loop at a landing its wear's read is not in for (`worn.Apart.paced`): (whether it was told nothing
    and went on, whether the read landed a pass after)."""
    import time
    from machine.process import worn
    held, at, told = s['worn'], s['passes'] + worn.LAND, None
    held.paced = True
    held.shut(s['passes'])
    first, until = held.due(at, s['g']), time.perf_counter() + LATE_S
    while told is None and time.perf_counter() < until:
        time.sleep(LATE_S / 3000.0)
        at += 1
        told = held.due(at, s['g'])
    return first is None, told is not None


def _carried(apart):
    """The robot's walk to APART_S, LOAD_KG put in its left hand at pass LOADED_AT, its wear's windows here or
    apart (`machine.process.worn`): (its passes' hash, each landing's pass and hand load, its law's hand mass,
    whether it stood, whether every window was read apart)."""
    import hashlib
    from machine.process import worker, worn
    s = worker.session(walks=True)
    g, world = s['g'], s['g']['world']
    hand = world.model.body('left_hand').id
    if apart:
        s['worn'] = worn.Apart(worker.DT).start()
        s['worn'].laid(s['wear'])
    h, d, landed, was = hashlib.sha1(), world.data, [], s['wear_told']
    while g['t'] < APART_S - 1e-9 and s['fallen_at'] is None:
        if s['passes'] == LOADED_AT:
            changed(world, lambda m: m.body_mass.__setitem__(hand, m.body_mass[hand] + LOAD_KG))
        worker.stepped(s)
        for a in (d.qpos, d.qvel, d.ctrl, g['out'], g['y'], s['torque']):
            h.update(a.tobytes())
        if s['wear_told'] is not was:
            was = s['wear_told']
            landed.append((s['passes'], was['load']['left_hand'][0]))
    stood, read = s['fallen_at'] is None, getattr(s['worn'], 'aside', None) is not None
    hand_kg = float(g['body'].m.body_mass[g['body'].m.body('left_hand').id])
    late = _late(s) if apart else None
    s['worn'].close()
    return h.hexdigest(), landed, hand_kg, stood, read, late


def test_the_robots_wear_apart_lands_as_here(report):
    """The robot's walk carrying LOAD_KG from LOADED_AT, its wear's windows read here and apart
    (`worn.Here`, `worn.Apart`): each window's load laid on its LAND passes after it shut, the same
    load the same pass, the robot's law the same and it every pass the same bits; apart, every window
    read there. Paced to the wall, a landing whose read is not in tells nothing, the loop not held, and lays it the
    pass it comes."""
    from machine.process import worn
    here, apart = _carried(False), _carried(True)
    shut = [k - worn.LAND for k, _load in here[1]]
    report.check('its wear here and apart: %.2f kg laid into the robot\'s law at passes %s, each LAND after its window shut, bit for bit' % (
        here[1][-1][1] if here[1] else float('nan'), [k for k, _load in here[1]]),
                 here[:3] == apart[:3] and here[3] and apart[3] and apart[4] and len(here[1]) == 2
                 and all(k % 4000 == 1 for k in shut) and here[1][-1][1] > 0.2 * LOAD_KG,
                 'here %s, stood %s; apart %s, stood %s, read apart %s' % (here[1], here[3], apart[1], apart[3], apart[4]))
    report.check('paced, a landing before its read is in is told nothing and the read laid a pass after',
                 apart[5] == (True, True), 'told nothing %s, laid after %s' % apart[5])


def test_the_campaign_kernels_in_c_are_python_s(report):
    """`tools.cores.identify` low-pass, hem-anchor, and capsule self-contact kernels match Python."""
    from machine.identify import campaign, sysid
    from machine.senses import edge
    from machine.stack import wbc
    from tools.cores import build, identify
    body = wbc.Body(identified=False)
    lay = sysid.laid(body)
    rng = np.random.default_rng(7)
    x1, x2 = rng.normal(size=257), rng.normal(size=(311, 97))
    a = float(np.exp(-2.0 * np.pi * campaign.SMOOTH_HZ * 0.001))
    c1, c2 = identify.lowpass(x1, a), identify.lowpass(x2, a)
    p1, p2 = campaign.lowpass_py(x1, 0.001), campaign.lowpass_py(x2, 0.001)
    has_cc = build.find_cc() is not None
    report.check('identify.lowpass matches Python bit for bit on 1-D and 97-column 2-D arrays',
                 (not has_cc) or (c1 is not None and c2 is not None
                                  and np.array_equal(c1.view(np.int64), p1.view(np.int64))
                                  and np.array_equal(c2.view(np.int64), p2.view(np.int64))))
    ys = np.zeros((133, edge.SENSED))
    quat = rng.normal(size=(len(ys), 4))
    ys[:, edge.QUAT] = quat / np.linalg.norm(quat, axis=1, keepdims=True)
    ys[:, edge.GYRO] = rng.normal(size=(len(ys), 3))
    ys[:, edge.ACCEL] = rng.normal(size=(len(ys), 3))
    ys[:, edge.Q] = sown.uniform(rng, -1.8, 1.8, size=(len(ys), edge.Q.stop - edge.Q.start))
    ys[:, edge.QD] = rng.normal(size=(len(ys), edge.QD.stop - edge.QD.start))
    got_hit = identify.self_hit(lay, ys, edge.QUAT.start, edge.Q.start)
    want_hit = campaign.self_hit_py(lay, ys)
    report.check('identify.self_hit matches Python bit for bit across %d random poses (%d overlaps)' % (
        len(ys), int(want_hit.sum())),
                 (not has_cc) or (got_hit is not None and np.array_equal(got_hit, want_hit) and int(want_hit.sum()) > 0))
    offsets = (edge.QUAT.start, edge.GYRO.start, edge.ACCEL.start, edge.Q.start, edge.QD.start)
    hem_err = 0.0
    hem_ok = True
    for k in lay['hems']:
        got_h = identify.hem_anchor(body.m, lay, ys, 0.001, k, offsets)
        want_h = campaign.hem_anchor_py(body.m, lay, ys, 0.001, k)
        if has_cc:
            hem_ok = hem_ok and got_h is not None
            if got_h is not None:
                hem_err = max(hem_err, max(float(np.max(np.abs(g - w))) for g, w in zip(got_h, want_h)))
    report.check('identify.hem_anchor matches Python across %d hems (worst %.2e)' % (len(lay['hems']), hem_err),
                 (not has_cc) or (hem_ok and hem_err < 1e-11), 'worst %.2e' % hem_err)
    if has_cc and lay['hems']:
        identify.CAPS.clear()
        identify.HEMS.clear()
        for _ in range(2):
            b2 = wbc.Body(identified=False)
            lay2 = sysid.laid(b2)
            identify.self_hit(lay2, ys[:4], edge.QUAT.start, edge.Q.start)
            identify.hem_anchor(b2.m, lay2, ys[:4], 0.001, lay2['hems'][0], offsets)
        no_pin = (len(identify.CAPS) == 1 and len(identify.HEMS) == 1
                  and all(isinstance(k, bytes) for k in identify.HEMS)
                  and all(isinstance(v, dict) for v in identify.HEMS.values()))
        report.check('identify caches key by topology digest without pinning MjModel or duplicating entries',
                     no_pin, 'caps=%d hems=%d' % (len(identify.CAPS), len(identify.HEMS)))
    from machine.aircraft import weather
    from tools.cores import quick, world as c_world
    rp = quick.row_putter()
    if rp is not None:
        ro = np.zeros((3, 5), dtype=np.float64)
        ro.flags.writeable = False
        refused = (not rp(ro, 1, np.ones(3), np.ones(2), 3, 2)) and float(ro.sum()) == 0.0
        rw = np.arange(15, dtype=np.float64).reshape(3, 5)
        wrote = bool(rp(rw, 1, rw[1, 1:4], np.array([10.0, 11.0]), 3, 2))
        aliased_ok = wrote and rw[1].tolist() == [6.0, 7.0, 8.0, 10.0, 11.0]
        report.check('quick.row_put refuses read-only arrays and handles aliased views via memmove',
                     refused and aliased_ok, 'refused=%s rw1=%s' % (refused, rw[1].tolist()))
    bad_q = c_world.posed(body.m, body.d, np.zeros((1, 2)), [0], [0])
    bad_b = c_world.posed(body.m, body.d, np.zeros((1, body.m.nq)), [body.m.nbody], [0])
    bad_j = c_world.posed(body.m, body.d, np.zeros((1, body.m.nq)), [0], [-1])
    report.check('world.posed rejects malformed qpos width and out-of-range body/joint indices',
                 bad_q is None and bad_b is None and bad_j is None,
                 'q=%s b=%s j=%s' % (bad_q is None, bad_b is None, bad_j is None))
    a_w = weather.air(seed=5)
    weather.blown(a_w, 0.01)
    d1 = weather.decay_held
    weather.blown(a_w, 0.02)
    d2 = weather.decay_held
    report.check('weather.decay_held is an immutable tuple snapshot per dt',
                 isinstance(d1, tuple) and isinstance(d2, tuple) and d1[0] == 0.01 and d2[0] == 0.02,
                 '%s %s' % (type(d1).__name__, type(d2).__name__))


def test_no_false_alarm_on_chair_sit_rise_and_shove_fall(report):
    """Sitting on a chair, rising and falling from a shove raise no wear alarm (rigid or boxed)."""
    from machine.process import worker
    from tools.sim import house, scenarios
    alarms = []

    def watch(s):
        wt = s['wear_told']
        if wt['alarms'] and (not alarms or alarms[-1] != wt['alarms']):
            alarms.append(list(wt['alarms']))

    chair_res = scenarios.ran('chair', laid=watch)
    was_b = physics.BOXED
    physics.BOXED = 1.0
    try:
        x, z, yaw = house.docked('sit_chair')[0]
        w = house.Watch(x, z, yaw)
        s, g = w.s, w.g
        cmds = [(3.0, {'say': 'sit_chair'}), (10.5, {'say': 'rise_chair'})]
        ci = 0
        for _ in range(int(15.5 / worker.DT)):
            while ci < len(cmds) and g['t'] >= cmds[ci][0]:
                worker.apply(s, cmds[ci][1])
                ci += 1
            worker.stepped(s)
            watch(s)
        boxed_stood = s['fallen_at'] is None
        s['worn'].close()
        was_r, was_s = physics.ROOM, physics.SIGHT
        physics.ROOM, physics.SIGHT = 0.0, 0.0
        try:
            s2 = worker.session()
            g2 = s2['g']
            shove_cmds = [(0.5, {'twist': (0.69, 0.0, 0.0)}), (3.7, {'push': (220.0, 0.0, 0.0), 'seconds': 0.35})]
            ci2 = 0
            for _ in range(int(7.0 / worker.DT)):
                while ci2 < len(shove_cmds) and g2['t'] >= shove_cmds[ci2][0]:
                    worker.apply(s2, shove_cmds[ci2][1])
                    ci2 += 1
                worker.stepped(s2)
                watch(s2)
                if s2['epoch'] > 0:
                    break
            shove_fell = s2['fallen_at'] is not None or s2['epoch'] > 0
            s2['worn'].close()
        finally:
            physics.ROOM, physics.SIGHT = was_r, was_s
    finally:
        physics.BOXED = was_b
    report.check('no false wear alarm through chair sit/rise (rigid and boxed) and a 220 N shove fall',
                 chair_res['stood'] and chair_res['met'] and boxed_stood and shove_fell and not alarms,
                 'chair=(%s,%s) boxed_stood=%s shove_fell=%s alarms=%s' % (
                     chair_res['stood'], chair_res['met'], boxed_stood, shove_fell, alarms))


def test_a_drive_named_is_told_its_share(report):
    """The robot walking as built and on legs whose drives give DRIFTED of their torque
    (`tools.sim.trimmed`): as built every board is told all of what is asked; drifted it stands, and
    its hips' and knees' boards are told what makes their torque the law's again, within TOLD; a hip's roll,
    read on its sole alone (`stance`), is told its share too."""
    import multiprocessing
    from concurrent.futures import ProcessPoolExecutor
    from tools.sim import trimmed
    jobs = [('as built', 0.69, TRIMMED_S), ('legs %s' % DRIFTED, 0.69, TRIMMED_S)]
    with ProcessPoolExecutor(2, mp_context=multiprocessing.get_context('spawn')) as pool:
        built, worn = pool.map(trimmed._one, jobs)
    report.check('as built every board is told all of what is asked; legs x%s: stood, a hip told %.2f of it' % (
        DRIFTED, worn['trim']),
                 built['fell'] is None and built['most'] == 0.0 and worn['fell'] is None
                 and abs(worn['trim'] - 1.0 / DRIFTED) < TOLD and abs(worn['read'] - DRIFTED) < TOLD
                 and 'left_hip_roll' not in worn['off'] and 'right_hip_roll' not in worn['off'],
                 'built %s; drifted %s' % (built, worn))


#: A drifted leg's drives' share of their torque, how near its boards are told its inverse, the walk's s.
DRIFTED, TOLD, TRIMMED_S = 0.85, 0.03, 30.0


ROSTER = (test_the_campaign_kernels_in_c_are_python_s,
          test_a_load_is_read_and_the_robots_wear_named,
          test_a_box_played_out_and_a_zero_slipped_are_named,
          test_a_load_on_the_robots_back_is_read_off_its_insoles,
          test_the_robots_wear_apart_lands_as_here,
          test_no_false_alarm_on_chair_sit_rise_and_shove_fall,
          test_a_drive_named_is_told_its_share)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
