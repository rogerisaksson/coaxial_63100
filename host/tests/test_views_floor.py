"""The HUMANOID page's floor: its horizons, an externality each; the arrows of its commands."""
import sys

from tools.dev.focus import chosen
from views_kit import Report, looked_round, typed


def test_the_robots_horizon(report):
    """Z draws the robot's horizon from its law's reading, which its state carries: an
    externality each, the floor a leg reaches and the room its law allows it, each arm's band; Z
    cycles the modes."""
    import math
    import numpy as np
    from coaxial.graphics import gynoid, horizon
    from machine.body import reach
    from machine.process import sprung
    from machine.law import stride
    from machine.body.figure import ANKLE_H
    from terminal.views import humanoid_keys, viewpoint
    z3 = np.zeros(27)
    seen = sprung.state(sprung.laid(every=3), z3, z3, 0.0, 1.0, None)['horizon']
    report.check('its state: centre of mass, capture point under it, soles, both standing, the robot\'s shoulders\' range',
                 abs(seen['xi'][0] - seen['com'][0]) < 0.02 and abs(seen['xi'][1] - seen['com'][2]) < 0.02
                 and len(seen['soles']) == 2 and seen['stance'] == (1.0, 1.0) and seen['shoulder'][0] < 0.0 < seen['shoulder'][1], seen)
    hip = (0.095, 0.80, 0.0)
    ring = horizon.reachable(0, hip, 0.0)
    far = max(math.hypot(a[0] - hip[0], a[2] - hip[2]) for a, _b in ring)
    turn, floor = horizon.foot_turn(0.0), horizon.surface_at(hip[0], hip[2], ())[0]
    on = all(min(reach.margins(reach.over(0, hip, (0.98 * (a[0] - hip[0]) + hip[0], floor + ANKLE_H, 0.98 * (a[2] - hip[2]) + hip[2]),
                                          turn))) >= 0.0 for a, _b in ring)
    straight = horizon.reachable(0, (0.095, ANKLE_H + reach.THIGH + reach.SHANK, 0.0), 0.0)
    report.check('the floor the robot\'s left leg reaches from a hip 0.80 m up, a double support\'s: a ring of %d, as far as %.2f m, '
                 'each point within its stops; from a straight leg\'s, under its sole' % (len(ring), far),
                 len(ring) == horizon.RING_N and 0.2 < far < stride.REACH_M and on
                 and max(math.hypot(a[0] - 0.095, a[2]) for a, _b in straight) < 0.1)
    arm = horizon.band((0.148, 1.345, 0.0), 0.0, -1.13, 2.62)
    report.check("an arm's band: two arcs of %d and their ends, the outer the arm's length from the shoulder" % horizon.RING_N,
                 len(arm) == 2 * horizon.RING_N + 2 and abs(math.dist(arm[0][0], (0.148, 1.345, 0.0)) - (horizon.UPPER_ARM + horizon.FOREARM)) < 1e-9)
    xs = [pt[0] for seg in horizon.room((0.0, 0.0), (-0.1, 0.0), 1.0, 0.0) for pt in seg]
    report.check("the left sole's room: REACH_M about the robot's centre of mass, APART_M past the right",
                 abs(max(xs) - stride.REACH_M) < 1e-9 and abs(min(xs)) < 1e-9 and not horizon.room(
                     (0.0, 0.0), (0.5, 0.0), 1.0, 0.0), (min(xs), max(xs)))
    now = {'heading': 0.0, 'where': (0.0, 0.855, 0.0), 'turn': (1, 0, 0, 0), 'angles': {},
           'horizon': {'com': (0.0, 0.85, 0.0), 'xi': (0.05, 0.1), 'soles': ((0.1, 0.0, 0.0), (-0.1, 0.0, 0.0)),
                       'stance': (1.0, 0.0)}}
    got = horizon.segments(now)
    report.check("all: each leg's reach dim, a standing sole's room dim, a swinging one's bright, capture point, arms",
                 [ink for _segs, ink in got] == [horizon.REACH_INK, horizon.REACH_INK, horizon.ROOM_INK, horizon.SWING_INK,
                                                  horizon.CAPTURE_INK, horizon.ARM_INK, horizon.ARM_INK], [ink for _s, ink in got])
    report.check('soles alone, arms alone, off',
                 horizon.ARM_INK not in [ink for _s, ink in horizon.segments(now, show='soles')]
                 and {ink for _s, ink in horizon.segments(now, show='arms')} == {horizon.ARM_INK}
                 and horizon.segments(now, show='off') == [])
    st = {**viewpoint.HOME, 'orbit': False}
    modes = []
    for _ in range(4):
        typed(humanoid_keys.PAD, 'z', st)
        modes.append(st['horizon'])
    typed(humanoid_keys.PAD, 'Z', st)
    report.check('z cycles soles, arms, all, off; Z back; and it draws on it',
                 modes == ['soles', 'arms', 'all', 'off'] and st['horizon'] == 'all' and gynoid.render(
                     {}, 64, 28, colour=False) != gynoid.render({}, 64, 28, colour=False, horizon=got), modes)


def test_surface_arrows_setpoint_actual_and_landing_zones(report):
    """The arrows on the floor: asked, done, a hop, a stop, a fall."""
    import numpy as np
    from coaxial.graphics import arrows, gynoid
    from machine.world import physics
    from machine.process import sprung
    from terminal.views import humanoid_keys
    z3 = np.zeros(27)
    b0, w = sprung.state(sprung.laid(every=3), z3, z3, 0.0, 1.0, None), physics.World()
    w.scenario('slope')
    y0, _ = arrows.surface_at(0.0, 1.2, w.props())
    y1, n1 = arrows.surface_at(0.0, 2.8, w.props())
    report.check('the arrow on the slope', y1 > y0 + 0.03 and n1[2] < -0.01)
    w.scenario('hole')
    report.check('and in the hole', arrows.surface_at(0.0, 0.55, w.props())[0] < -0.08)

    def held(word, setpoint, actual=(0.0, 0.0, 0.0)):
        keys = dict({k: k in word.lower() for k in 'wsadqe'}, shift=word != word.lower())
        return dict(humanoid_keys.pad(), keys=keys, setpoint=setpoint, actual=actual)

    nw0 = dict(b0, twist=(0.69, 0.0, 0.0), velocity=(0.0, 0.02), speed=0.02, doing='walk')
    sw0 = arrows.describe(nw0, held('w', (0.69, 0.0, 0.0)))
    sw_mid = arrows.describe(dict(nw0, velocity=(0.0, 0.35), speed=0.35), held('w', (0.69, 0.0, 0.0)))
    sw_blk = arrows.describe(dict(nw0, velocity=(0.0, 0.0), speed=0.0), held('w', (0.69, 0.0, 0.0)))
    sw_rev = arrows.describe(dict(nw0, velocity=(0.0, -0.25), speed=-0.25), held('w', (0.69, 0.0, 0.0)))
    nw_fast = dict(b0, twist=(1.4, 0.0, 0.0), velocity=(0.0, 1.35), speed=1.35, doing='jog')
    sw1 = arrows.describe(nw_fast, held('W', (1.4, 0.0, 0.0)))
    report.check('W / Shift+W arrow hollow at first, empty blocked, filled by speed',
                 sw0['kind'] == 'locomotion' and abs(sw0['origin'][0]) < 0.05 and sw_blk['fill'] == 0.0 and sw_rev['fill'] == 0.0
                 and 0.0 < sw0['fill'] < 0.20 < sw_mid['fill'] < 0.85 < sw1['fill'] <= 1.0 and sw1['setpoint'][0] > sw0['setpoint'][0]
                 and len(sw0['frame_segments']) > 10 and len(sw1['fill_segments']) > len(sw0['fill_segments']))

    swa = arrows.describe(dict(b0, doing='turn_left', heading=0.35, velocity=(0.0, 0.69), twist_actual=(0.69, 0.0, 0.70)),
                          held('wa', (0.69, 0.0, 0.7)))
    ssa = arrows.describe(dict(b0, doing='turn_back_left', heading=-0.35, velocity=(0.0, -0.35), twist_actual=(-0.35, 0.0, -0.70)),
                          held('sa', (-0.35, 0.0, 0.7)))
    sq_side = arrows.describe(dict(b0, doing='strafe_left', twist_actual=(0.0, 0.45, 0.0)), held('q', (0.0, 0.5, 0.0)))
    s_spin = arrows.describe(dict(b0, doing='turn_left'), held('a', (0.0, 0.0, 0.7), (0.0, 0.0, 0.6)))
    mx = lambda sp, i: max(p[i] for s in sp['frame_segments'] for p in s)
    report.check('an arc left, a sidestep and a turn in place render cleanly',
                 swa['kind'] == 'locomotion' and mx(swa, 0) > 0.15 and swa['setpoint'][1] == 0.0
                 and abs(swa['pelvis_yaw']) < 1e-6 and 0.10 < swa['heading'] < 0.15
                 and swa['fill_segments'][-1][0] == swa['frame_segments'][-1][1]
                 and ssa['kind'] == 'locomotion' and mx(ssa, 0) > 0.15 and ssa['fill'] == 1.0
                 and arrows.pelvis_yaw({'turn': (1, 0, 0, 0), 'heading': 0.8}) == 0.0
                 and sq_side['kind'] == 'locomotion' and mx(sq_side, 0) > 0.25
                 and s_spin['kind'] == 'locomotion' and len(s_spin['frame_segments']) > 10 and s_spin['fill'] > 0.5)

    shop = arrows.describe(dict(b0, doing='throw', where=(0.0, 1.02, 0.0)))
    report.check('a hop: an arrow up, framed and filled',
                 shop['kind'] == 'jump' and mx(shop, 1) > 0.75 and len(shop['fill_segments']) > 5)

    sstop = arrows.describe(dict(b0, doing='brake', velocity=(0.0, 0.45), speed=0.45))
    report.check('a stop: its bar and its arrow',
                 sstop['kind'] == 'stop' and len(sstop['target_segments']) >= 8 and sstop['landing'][2] > 0.25)

    sfall = arrows.describe(dict(b0, doing='controlled_fall', velocity=(0.35, 0.50), where=(0.0, 0.82, 0.0)))
    report.check('a fall: its touch-down and its ring',
                 sfall['kind'] == 'fall' and sfall['landing'] is not None and sfall['landing'][2] > 0.20 and len(sfall['target_segments']) >= 16)

    report.check('the arrows drawn on it',
                 gynoid.render(b0['angles'], 64, 28, colour=False)
                 != gynoid.render(b0['angles'], 64, 28, colour=False, arrows=(nw_fast, held('W', (1.4, 0.0, 0.0)))))


def test_balloons_on_what_the_robot_sees(report):
    """Each thing the robot has seen a balloon's offer, the one it faces first (`gym.offered`), keyed
    F1 on - one alone too; a chair's seat and back one thing, a mattress out of its reach none,
    what bears it alone; turned away still offered, laid anew forgotten -; F opens the choice, a
    digit within `console_reads.HOLD_WINDOW_S` says that one at its thing, F again or the window lapsed
    the first's, the function key at once, a click the first's; a digit with no F the gym's
    entry; a balloon on the viewport over each."""
    import math
    from types import SimpleNamespace as SN
    from terminal.ui import console_reads
    from terminal.views import gym, humanoid_keys, scanner, viewpoint
    up = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    room = [('wood', (1.5, 0.45, 0.8), (0.22, 0.02, 0.22), up), ('bed', (-1.8, 0.35, 1.8), (0.5, 0.12, 1.0), up),
            ('door', (0.75, 1.05, 3.5), (0.45, 1.05, 0.03), up), ('wood', (1.5, 0.72, 1.02), (0.22, 0.25, 0.02), up)]
    sent = []
    st = {'body': SN(send=lambda **kw: sent.append(kw)), 'scanner': scanner.VisionScanner(), 'tour': None,
          **viewpoint.HOME, 'now': {'where': (0.0, 0.9, 0.2), 'heading': 0.0, 'props': room}}
    unseen = gym.offered(st)
    looked_round(st['scanner'], st['now'])
    shown = [(key, verb) for key, verb, *_rest in gym.offered(st)]
    report.check('before a look round the door ahead alone: the bed and the chair aside the robot\'s eyes have not shown',
                 [o[1] for o in unseen] == ['exit_door'], unseen)
    report.check('looked round, the door ahead, the bed and the chair aside the robot has seen, the one it faces first, '
                 'F1 F2 F3',
                 shown == [('F1', 'exit_door'), ('F2', 'lie_bed'), ('F3', 'sit_chair')]
                 and gym.prompt(st) == '[F1] exit door  [F2] lie bed  [F3] sit chair', (shown, gym.prompt(st)))
    typed(humanoid_keys.PAD, ('f', '3', 'f', 'f', 'f2', 'f'), st)
    opened = st.get('choosing') is not None
    humanoid_keys.lapsed(st, st['choosing'] + 2.0 * console_reads.HOLD_WINDOW_S)
    typed(humanoid_keys.PAD, '2', st, st['f_at'] + 2.0 * console_reads.HOLD_WINDOW_S)
    viewpoint.mouse(st, lambda: (100, 40), humanoid_keys.clicked)['on_click'](20, 10)
    said = [(c['say'], tuple(round(v, 9) for v in c.get('at', ()))) for c in sent]
    door = ('exit_door', (0.75, 3.5))
    report.check('F then 3 the chair, F F the door at once, F2 the bed, F lapsed the door, 2 with no F the '
                 "gym's second, a click with none open nothing",
                 opened and said == [('sit_chair', (1.5, 0.8)), door, ('lie_bed', (-1.8, 1.8)), door, (1, ())],
                 said)
    st['now'] = dict(st['now'], heading=math.pi)
    behind = [(key, verb) for key, verb, *_rest in gym.offered(st)]
    st['now'] = dict(st['now'], epoch=1)
    report.check('turned away, what the robot has seen still offered, each at its key; laid anew, none of it',
                 behind == shown and gym.offered(st) == [], behind)
    st['now'] = {'where': (0.0, 0.9, 0.2), 'heading': 0.0, 'props': room + [
        ('chair', (0.0, 0.43, 0.88), (0.22, 0.02, 0.22), up), ('chair', (0.0, 0.65, 1.10), (0.22, 0.2, 0.02), up)]}
    looked_round(st['scanner'], st['now'])
    ahead = gym.offered(st)
    st['now'] = {'where': (0.0, 0.9, 0.0), 'heading': 0.0, 'scenario': 'mattress',
                 'props': [('bed', (0.0, 0.08, 2.5), (0.45, 0.08, 0.95), up)]}
    far = gym.offered(st)
    st['now'] = dict(st['now'], props=[('bed', (0.0, 0.08, 0.6), (0.45, 0.08, 0.95), up)])
    near = gym.offered(st)
    report.check('a chair ahead, seat and back, one thing first; a mattress out of the robot\'s reach none, in it lie_floor',
                 [o[1] for o in ahead] == ['sit_chair', 'exit_door', 'lie_bed', 'sit_chair'] and abs((ahead[0][3] or (1.0,))[0]) < 1e-9
                 and far == [] and [o[1] for o in near] == ['lie_floor'], (ahead, far, near))

    def balloons_of(now, sc):
        st.update(now=now, scanner=sc)
        drawn = gym.ballooned(st, gym.offered(st), 110, 36, (0.0, 0.0))
        return ([(o[1], o[3] and tuple(round(c, 9) for c in o[3] or ())) for o in gym.offered(st)],
                ''.join(chr(code) for _at, (code, _key) in sorted((drawn or {}).items())))
    sitting, sc = {'where': (1.5, 0.6, 0.8), 'heading': math.pi, 'doing': 'seated', 'props': room}, scanner.VisionScanner()
    sc.identified(dict(sitting, where=(1.5, 0.9, 0.2), heading=0.0, doing=None))
    seated, unseen = balloons_of(sitting, sc), balloons_of(dict(sitting, props=[]), scanner.VisionScanner())
    crouched = balloons_of({'where': (0.0, 0.7, 0.0), 'heading': 0.0, 'doing': gym.CROUCHED, 'props': []}, None)
    report.check("seated, the chair under the robot seen before it sat, facing away, its rise there, its balloon on it; "
                 "on a seat the robot's eyes know no thing of, none; crouched on the floor, its rise, no balloon",
                 seated[0] == [('rise_chair', (1.5, 0.45, 0.8))] and 'F1 rise chair' in seated[1]
                 and unseen == ([], '') and crouched == ([('stand', None)], ''), (seated, unseen, crouched))
    st.update(now={'where': (0.0, 0.9, 0.2), 'heading': 0.0, 'props': room}, scanner=scanner.VisionScanner())
    looked_round(st['scanner'], st['now'])
    drawn = gym.ballooned(st, gym.offered(st), 110, 36, (0.0, 0.0))
    text = ''.join(chr(code) for _at, (code, _key) in sorted(drawn.items()))
    report.check('a balloon on the viewport over each', all(w in text for w in ('F1 go out', 'F2 lie down', 'F3 sit')),
                 text)
    st['now'] = dict(st['now'], docks=[{'at': [(-1.8, 0.47, 0.8), (-1.8, 0.47, 2.8)], 'chosen': 1, 'kind': 'lie_bed'}])
    drawn = gym.ballooned(st, gym.offered(st), 110, 36, (0.0, 0.0))
    rings = {chr(code): at for at, (code, _ink) in drawn.items() if chr(code) in '\u25cb\u25c9'}
    mid = tuple(round(sum(c) / len(rings)) for c in zip(*rings.values()))
    tip = chr(drawn.get(mid, (32, 0))[0])
    spoked = sum(0x2800 < code < 0x2900 for _at, (code, _ink) in drawn.items())
    report.check("the robot's errand's docks a ring each on the viewport, the one laid filled, the bed's balloon's "
                 'tip between them, a line of dots to each', sorted(rings) == sorted('\u25cb\u25c9') and tip in '\u25be\u25c2\u25b8'
                 and spoked > 0, (rings, mid, tip, spoked))
    st['now'] = dict(st['now'], heading=math.pi)
    drawn_away = gym.ballooned(st, gym.offered(st), 110, 36, (0.0, 0.0))
    text_away = ''.join(chr(code) for _at, (code, _key) in sorted(drawn_away.items()))
    rings_away = {chr(code) for _at, (code, _ink) in drawn_away.items() if chr(code) in '\u25cb\u25c9'}
    report.check('turned away, identified balloons and their dock rings remain visible in the viewport',
                 all(w in text_away for w in ('F1 go out', 'F2 lie down', 'F3 sit')) and rings_away == {'\u25cb', '\u25c9'},
                 (text_away, rings_away))
    stool = ('stool', (0.55, 0.36, -0.80), (0.17, 0.04, 0.17), up)
    st['now'] = dict(st['now'], heading=0.0, props=[p for p in room if p[0] != 'door'] + [stool])
    looked_round(st['scanner'], st['now'])
    mid_keys = [(k, v) for k, v, *_r in gym.offered(st)]
    st['now'] = dict(st['now'], props=room + [stool])
    back_keys = [(k, v) for k, v, *_r in gym.offered(st)]
    report.check('a new detection during a transient absence takes F4 without stealing F1, and F1 returns intact',
                 ('F4', 'sit_chair') in mid_keys and all(k != 'F1' for k, _v in mid_keys)
                 and back_keys == [('F1', 'exit_door'), ('F2', 'lie_bed'), ('F3', 'sit_chair'), ('F4', 'sit_chair')],
                 (mid_keys, back_keys))
    sc_eyes = scanner.VisionScanner()
    now_eyes: dict = {'where': (0.0, 0.9, 0.0), 'heading': math.pi, 'eyes': True, 'epoch': 2, 't': 0.1,
                      'things': (), 'props': room}
    st_eyes: dict = dict(st, scanner=sc_eyes, slots=None, now=now_eyes)
    before_look = gym.offered(st_eyes)
    st_eyes['now'] = dict(now_eyes, t=1.0,
                          things=[('bed', (-1.8, 0.35, 1.8), (0.5, 0.12, 1.0), up, 1, 1.0, 0.01),
                                  ('chair', (2.4, 0.70, 0.75), (0.75, 0.05, 0.48), up, 4, 1.0, 0.0)],
                          named=('bed', 'chair'), groups=(0, 1), buildings=())
    after_gaze = [(k, v) for k, v, *_r in gym.offered(st_eyes)]
    st_eyes['now'] = dict(now_eyes, t=1.5, things=(), props=[], named=(), groups=(), buildings=())
    remembered = [(k, v) for k, v, *_r in gym.offered(st_eyes)]
    report.check('under stereo eyes: empty things never leak props, gaze-seen bed outside ACROSS is keyed F1, '
                 '0.75 m loft is no chair, and transient stereo drop keeps F1',
                 before_look == [] and after_gaze == [('F1', 'lie_bed')] and remembered == [('F1', 'lie_bed')],
                 (before_look, after_gaze, remembered))
    import numpy as np
    from coaxial.graphics import balloons, inset
    from terminal.views import show_humanoid
    st_eyes['now'] = dict(now_eyes, t=2.0,
                          things=[('stool', (-1.8, 0.35, 1.8), (0.35, 0.12, 0.35), up, 1, 1.0, 0.0)],
                          named=('stool',), groups=(0,), buildings=())
    reclassed = [(k, v) for k, v, *_r in gym.offered(st_eyes)]
    st_eyes['now'] = dict(now_eyes, t=2.5,
                          things=[('chair', (1.5, 0.45, 0.8), (0.22, 0.02, 0.22), up, 7, 1.0, 0.0)],
                          named=('chair',), groups=(0,), buildings=())
    gym.offered(st_eyes)
    st_eyes['now'] = dict(now_eyes, t=3.0,
                          things=[('stool', (1.5, 0.45, 0.8), (0.22, 0.02, 0.22), up, 7, 1.0, 0.0)],
                          named=('stool',), groups=(0,), buildings=())
    kept_chair = [o[4].split()[0] for o in gym.offered(st_eyes) if o[0] == 'F2']
    st_eyes['now'] = dict(st_eyes['now'], where=(0.0, 0.9, 0.04))
    d_a = [o[4] for o in gym.offered(st_eyes) if o[0] == 'F2']
    st_eyes['now'] = dict(st_eyes['now'], where=(0.0, 0.9, 0.07))
    d_b = [o[4] for o in gym.offered(st_eyes) if o[0] == 'F2']
    mid_rise = gym.offered(dict(st_eyes, now=dict(st_eyes['now'], doing='sit_up')))
    sent.clear()
    now_face: dict = {'where': (0.0, 0.9, 0.2), 'heading': 0.0, 'props': room}
    st_face: dict = dict(st, body=SN(send=lambda **kw: sent.append(kw)), slots=None, choosing=None, now=now_face)
    looked_round(st_face['scanner'], now_face)
    gym.offered(st_face)
    st_face['now'] = dict(now_face, heading=math.atan2(1.5, 0.6))
    gym.chose(st_face, None)
    _, clip_a, _ = balloons.between([(20, 10)], ['lie_bed'], 'lie_bed', [(28, -14), (10, 5)],
                                    mine=0, centre=(24, 2), size=(110, 36))
    _, clip_b, _ = balloons.between([(20, 10)], ['lie_bed'], 'lie_bed', [None, (10, 5)],
                                    mine=0, centre=(24, 2), size=(110, 36))
    thumb = np.zeros((24, 36, 3), dtype=np.uint8)
    pip = inset.eyes((thumb, [('bed', (200, 140, 80), [(20, 20), (90, 20), (90, 90), (20, 90)]),
                              ('bed', (200, 140, 80), [(140, 110), (220, 110), (220, 190), (140, 190)])]), 110, 36)
    pip_txt = ''.join(chr(code) for _rc, (code, _k) in sorted(pip.items()))
    held_c: dict = {}
    c1 = show_humanoid.steady_int(12.48, held_c, ('torque', 'spine'))
    c2 = show_humanoid.steady_int(12.56, held_c, ('torque', 'spine'))
    report.check('stereo reclass retires stale verb, chair never downgrades to stool, tenths and callouts hold '
                 'deadband, mid-rise hides room balloons, bare F picks faced offer, clipped rings and PiP stay steady',
                 reclassed == [('F1', 'sit_chair')] and kept_chair == ['chair'] and d_a == d_b and mid_rise == []
                 and [c['say'] for c in sent] == ['sit_chair'] and clip_a == clip_b == (24, 2)
                 and pip_txt.count('bed') == 1 and c1 == c2 == '12',
                 (reclassed, kept_chair, d_a, d_b, mid_rise, sent, clip_a, clip_b, pip_txt.count('bed'), c1, c2))


def test_fuzzy_corridor_funnel_and_racing_line(report):
    """Fuzzy corridor EDT, off-center racing sightline, narrowing docking funnel, curved trail, and corridor arc cone."""
    import math
    import numpy as np
    from machine.eyes import voxels
    from machine.law import latent, se2
    from machine.process import worker
    from machine.senses import edge
    from machine.way import corridor, free_floor, route, steer
    c0 = np.zeros(route.grid()[1], bool)
    ic, jc = route._cell(0.0, 0.0)
    c0[ic, jc] = True
    d34 = float(free_floor.clearance(c0)[ic + 3, jc + 4])
    held = free_floor.built(np.zeros_like(c0))
    cv, _ = route.rounded(np.zeros_like(c0), [(0.0, 0.2), (0.0, 3.5)])
    cv_bend, _ = route.rounded(np.zeros_like(c0), [(0.0, 0.2), (0.0, 2.0), (2.0, 2.0)])
    at = (0.26, 0.4)
    _, a1, *_ = route.ahead(cv, 0, at)
    _, af, _, _, _, _, slk = corridor.ahead(cv, 0, at, held)
    _, b1, *_ = route.ahead(cv_bend, 0, (0.0, 0.4))
    _, bf, *_ = corridor.ahead(cv_bend, 0, (0.0, 0.4), held)
    e1, ef = abs(math.atan2(a1[0] - at[0], a1[1] - at[1])), abs(math.atan2(af[0] - at[0], af[1] - at[1]))
    er = {'x_dock': 0.0, 'z_dock': 2.5, 'nx': 0.0, 'nz': -1.0, 'tx': -1.0, 'tz': 0.0,
          'd_stage': 0.5, 'lat_tol': 0.14, 'through': False, 'way': [(0.0, 2.0)], 'curve': (), 'held': held}
    af0, sf0, _ = corridor.funnel_aim((-0.55, 0.2), 2.3, 0.55, er, held, (0.0, 2.0))
    af1, sf1, _ = corridor.funnel_aim((-0.05, 1.98), 0.52, 0.05, er, held, (0.0, 2.0))
    s = worker.session()
    for _ in range(30):
        worker.stepped(s)
    g = s['g']
    py = float(edge.yaw(g['sense']))
    tw = []
    for cm in (0.0, 0.70):
        g.update(asked=None, has_heading=0.0, _steer_spin=False, _steer_arc=True, heading=py)
        g['st'][latent.NOW][latent.GAIN] = 1.0
        steer.steer(g, s['gym'], lambda _g, _m, c: tw.append(c['twist']), 0.75, 1.0, se2.WALK_SPEED, 0.75, aim_m=1.2, pushing=False, pyaw=py, bend=0.0, vy=0.0, corridor_m=cm)
    report.check('fuzzy corridor keeps racing sightlines, cuts corner apexes, narrows funnel slack, draws trail, and holds arcs',
                 math.isclose(d34, 5.0 * voxels.CELL_M, rel_tol=1e-5) and slk > 0.4 and ef < 0.1 * e1
                 and bf[0] > 0.5 > b1[0] and sf0 > 0.35 and sf1 < 0.07 and af0[1] < 2.0 and abs(af1[0]) <= 0.14
                 and len(corridor.trail((-0.55, 0.2), er)) >= 5 and tw[0][0] == 0.0 and tw[1][0] == se2.WALK_SPEED, tw)


ROSTER = (test_the_robots_horizon, test_surface_arrows_setpoint_actual_and_landing_zones,
          test_balloons_on_what_the_robot_sees, test_fuzzy_corridor_funnel_and_racing_line)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, report.skipped))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
