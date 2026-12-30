"""The HUMANOID page's hands: its mouse on the view, its keys on the robot's loop and on the view."""
import math
import sys
from types import SimpleNamespace as SN

from tools.dev.focus import chosen
from views_kit import Report, typed


def test_the_humanoid_pages_mouse(report):
    """The HUMANOID page holds the mouse, a key typed kept (`viewpoint`)."""
    from terminal.ui import console, console_mouse, console_reads
    from terminal.views import humanoid_keys, viewpoint
    keys = console.Keys(console=True, mouse=True, select=frozenset(), pan=True)
    esc = chr(27)
    keys._buffer = esc + '[<2;5;20M' + esc + '[<34;9;23M' + esc + '[<34;12;26M' + 'f'
    leave, zoom = keys.poll()
    report.check('a right drag moves by its cells, zooms nothing, F typed',
                 leave is None and zoom == 0.0 and keys.panned() == (7, 6) and keys.taken() == ['f'])
    keys._buffer = esc + '[<2;5;20M' + esc + '[200~qa'
    first = keys.poll()
    keys._buffer += 'A' + esc + '[201~' + 's'
    report.check('a paste dropped whole, split over two reads, the key after it kept',
                 first[0] is None and keys.poll()[0] is None and keys.taken() == ['s'])
    state: dict = dict(viewpoint.HOME, orbit=False, last_t=None)
    viewpoint.moved(state, 10, 0, 120, 50)
    viewpoint.turned(state, 5, 2)
    report.check('the view moved against the drag, turned and tipped',
                 state['pan'][0] < 0.0 and state['yaw'] > viewpoint.YAW and state['pitch'] > viewpoint.PITCH)
    typed(humanoid_keys.PAD, 'v', state)
    report.check('V home starts straight behind at yaw 180',
                 viewpoint.YAW == 180.0 and all(state[k] == v for k, v in viewpoint.HOME.items()))
    viewpoint.mouse(state, lambda: (120, 50), humanoid_keys.clicked)['on_drag'](5, 0)
    report.check('a left drag to the right turns the robot the way the left arrow does', state['yaw'] < viewpoint.YAW)
    told = []
    clicks = dict(state, body=SN(send=lambda **cmd: told.append(cmd)), choosing=None, tour=None)
    viewpoint.mouse(clicks, lambda: (120, 50), humanoid_keys.clicked)['on_click'](10, 10)
    report.check('a click on the view with no choice open says the robot\'s nothing', told == [], told)
    sgr = [('\x1b', 27, 1), ('[', 219, 1), ('<', 226, 1), ('0', 48, 1), (';', 188, 1),
           ('5', 53, 2), (';', 188, 1), ('2', 50, 2), ('M', 77, 1),
           ('\x1b', 27, 1), ('[', 219, 1), ('<', 226, 1), ('0', 48, 1), (';', 188, 1),
           ('5', 53, 2), (';', 188, 1), ('2', 50, 2), ('m', 77, 1)]
    keys._buffer = ''.join(keys._key_of(SN(ch=c, vk=v, repeat=r, down=1)) for c, v, r in sgr)
    lv_c, _ = keys.poll()
    keys._buffer = ''.join(sum((keys._mouse_of(SN(pos=SN(X=x, Y=10), buttons=b, flags=console_reads.MOUSE_MOVED))
                                for x, b in ((10, 1), (15, 1), (18, 0))), []))
    keys.poll()
    d_ok = (keys.clicked() == [(55, 22)] and keys.dragged() == (5, 0)
            and keys._buttons == 0 and console_mouse.LEFT not in keys._held)
    keys._grabbed, keys._held, keys._buttons, keys._held_at = True, {console_mouse.LEFT: ((5, 2), None)}, 1, 0.0
    keys._hold = lambda: setattr(keys, '_held_at', 999.0)
    keys.poll()
    keys._async_keys, keys._heard, keys._is_console_focused = True, console_reads.UNTOLD, lambda: False
    unfoc = keys.held()
    keys._is_console_focused = lambda: True
    keys._heard = console_reads.UNTOLD
    vk0_ok = keys._TOK_VK.get('w') == 87 and keys.held() is None
    report.check('a click by key records, a drag and its release no click, a stuck drag reset, ConPTY vk0/focus safe',
                 lv_c is None and d_ok and keys._buttons == 0 and not keys._held and keys._held_at == 999.0
                 and unfoc is None and vk0_ok)


def test_the_humanoid_pages_keys(report):
    """The page's keys are the robot's verbs, the gym's and the view's: Backspace lands its anew, digits
    say entries, the side arrows turn the view, up and down the column's, the scene keys say nothing."""
    from terminal.ui import bindings
    from terminal.views import show_humanoid, viewpoint
    pad = show_humanoid.PAD
    sent = []
    st: dict = {'body': SN(send=lambda **cmd: sent.append(cmd)), 'orbit': False, 'called': 'strong',
                'shown': 'torque', 'skin': 'dressed', **viewpoint.HOME}
    typed(pad, ('\x08', '4'), st)
    report.check('Backspace lands the robot\'s anew, 4 says the fourth entry', sent == [{'restart': True}, {'say': 3}])
    typed(pad, 'ltuuuUo', st)
    s_pwr = st['shown']
    typed(pad, 't', st)
    s_tmp = st['shown']
    typed(pad, 't', st)
    report.check('L the next callouts, T cycles power -> temp -> torque, U U U Shift+U its shell, O the orbit',
                 st['called'] == 'all' and (s_pwr, s_tmp, st['shown']) == ('power', 'temp', 'torque')
                 and st['skin'] == 'shell' and st['orbit'] is True)
    letters = ''.join(sorted(k for k in pad['keys'] if len(k) == 1 and k.isalpha() and k.islower()))
    report.check('its letters: verbs, the view, the lab - none moves it', letters == 'cfhlnoprtuvxz', letters)
    sent.clear()
    yaw = st['yaw']
    typed(pad, ('left', '<', '\r'), st)
    report.check("the left arrow turns the view, up and down the column's, < lays the next scene, Enter again",
                 st['yaw'] < yaw and bindings.act_on(pad, ['up', 'down'], st)[1] == ['up', 'down']
                 and sent == [{'scenario': 'lodge'}] * 2, sent)
    st.update(orbit=False)
    for _ in range(4):
        show_humanoid.scripted(st, 'o.x')
    report.check("--keys types a key a frame, '.' none: O the first frame, X the third, nothing after",
                 st['orbit'] is True and st['shoulder'] == -1.0 and st['frame'] == 4)


def test_a_held_p_charges_a_push(report):
    """P held charges a push CHARGE_N_S a second, landing RELEASE_S after its repeats stop."""
    import math
    from terminal.views import humanoid_keys, viewpoint
    st: dict = {'charge': None, **viewpoint.HOME}
    typed(humanoid_keys.PAD, 'p', st, 0.0)
    lone = (humanoid_keys.released(st, 0.5), humanoid_keys.released(st, 1.0))
    report.check('a lone press lands FIRST_S on, a tap of a push', lone[0] == 0.0 and 0.0 < lone[1] < 20.0)
    for k in range(11):
        typed(humanoid_keys.PAD, 'p', st, 10.0 + k / 10)
    held, soon, landed = humanoid_keys.charging(st, 11.0), humanoid_keys.released(st, 11.1), humanoid_keys.released(st, 11.3)
    report.check('held a second it charges CHARGE_N_S, lands RELEASE_S after the last repeat',
                 abs(held - humanoid_keys.CHARGE_N_S) < 5.0 and soon == 0.0
                 and abs(landed - humanoid_keys.CHARGE_N_S) < 20.0 and st['charge'] is None)
    a = viewpoint.along(dict(viewpoint.HOME, yaw=0.0))
    b = viewpoint.along(dict(viewpoint.HOME, yaw=90.0))
    report.check('the push comes along the view over the floor: from +z at yaw 0, from +x at 90',
                 max(abs(x - y) for x, y in zip(a, (0.0, 0.0, -1.0))) < 1e-9
                 and max(abs(x - y) for x, y in zip(b, (-1.0, 0.0, 0.0))) < 1e-9
                 and abs(math.sqrt(sum(x * x for x in a)) - 1.0) < 1e-9)


def test_vision_scanner_docked_pip_and_affordances(report):
    """The stereo scanner finds a support near the robot, F says its verb at it and the page prompts
    it; the balloons' keys on the docked plate (test_views_floor: the balloons)."""
    from terminal.views import gym, humanoid_keys, scanner
    sc = scanner.VisionScanner()
    report.check('model identification resolves or reports local stereo',
                 'clef' in sc.model_name() or 'stereo' in sc.model_name())
    now = {'where': (0.0, 0.0, 0.0), 'turn': (1, 0, 0, 0), 'angles': {}, 'heading': 0.0,
           'props': [('chair', (0.0, 0.45, 0.9), (0.22, 0.02, 0.22), ((1, 0, 0), (0, 1, 0), (0, 0, 1)))]}
    det = sc.scan(now, 0.0)
    report.check('a chair in the robot\'s sight, its verb sit_chair',
                 len(det) == 1 and det[0]['kind'] == 'chair'
                 and det[0]['affordances'] == [('sit_chair', 'sit')])
    sent = []
    st = {'body': SN(send=lambda **kw: sent.append(kw)), 'scanner': sc, 'now': now, 'yaw': 180.0, 'tour': None}
    cells = scanner.docked_vision(sc, now, 100, 40, gym.offered(st))
    chars = ''.join(chr(c) for c, _k in cells.values())
    report.check('the docked eyes name the chair and F1 on it', 'chair' in chars and '[F1] sit' in chars)
    typed(humanoid_keys.PAD, 'f', st)
    report.check('F by the chair says sit_chair at it, the page prompts it, a plain hop unprompted',
                 [(c['say'], tuple(round(v, 9) for v in c['at'])) for c in sent] == [('sit_chair', (0.0, 0.9))]
                 and gym.prompt(st) == '[F1] sit chair', (sent, gym.prompt(st)))


def test_the_robots_verbs_and_the_chase(report):
    """Space hops - up onto a chair close ahead, down from its seat -, C crouches and stands the robot, X
    swaps the shoulder; the view eases behind it as it goes, not after a look nor standing."""
    import math
    from terminal.views import humanoid_keys, scanner, viewpoint
    sent, pad = [], humanoid_keys.PAD
    chair = [('chair', (0.0, 0.45, 0.5), (0.22, 0.02, 0.22), ((1, 0, 0), (0, 1, 0), (0, 0, 1)))]
    st: dict = {'body': SN(send=lambda **cmd: sent.append(cmd)), 'scanner': scanner.VisionScanner(), 'tour': None,
                **viewpoint.HOME, 'now': {'where': (0.0, 0.9, 0.0), 'heading': 0.0, 'doing': 'rest', 'props': chair}}
    typed(pad, ' ', st)
    st['now'] = dict(st['now'], where=(0.0, 1.35, 0.0))
    typed(pad, ' ', st)
    st['now'] = dict(st['now'], where=(0.0, 0.9, 0.0), props=[])
    typed(pad, ' ', st)
    report.check('Space hops the robot up onto a chair close ahead, down from its seat, in place with none',
                 sent == [{'say': 'hop_up_chair'}, {'say': 'hop_down_chair'}, {'say': 'hop'}], sent)
    sent.clear()
    typed(pad, 'c', st)
    st['now'] = dict(st['now'], doing='down')
    typed(pad, 'cx', st)
    report.check('C crouches the robot and stands it from it; X looks over the robot\'s other shoulder',
                 sent == [{'say': 'crouch'}, {'say': 'stand'}] and st['shoulder'] == -1.0
                 and viewpoint.panned(st)[0] == -viewpoint.SHOULDER_M)
    t, behind = 100.0, 180.0 + math.degrees(1.0)
    went, looked, stood = ({**viewpoint.HOME, 'orbit': False} for _ in range(3))
    looked['looked'] = t + 0.5
    for view, going in ((went, True), (looked, True), (stood, False)):
        for dt in (0.0, viewpoint.LAG_S):
            viewpoint.chased(view, 1.0, going, t + 0.5 + dt)
    from coaxial.graphics import arrows
    errands = [arrows.describe(dict(st['now'], doing=d, entry=e, velocity=(0.0, 0.35)))['kind']
               for e in ('sit_chair', 'lie_bed', 'stairs_walk') for d in ('init_walk', 'brake', 'stand', e)]
    orb = {**viewpoint.HOME, 'orbit': False, 'left_held': True}
    viewpoint.mouse(orb, lambda: (120, 50), humanoid_keys.clicked)['on_drag'](30, 5)
    yaw_held, pitch_held = orb['yaw'], orb['pitch']
    viewpoint.chased(orb, 0.0, True, t)
    viewpoint.chased(orb, 0.0, True, t + 5.0)
    held_ok = orb['yaw'] == yaw_held and orb['pitch'] == pitch_held
    orb['left_held'] = False
    viewpoint.chased(orb, 0.0, True, t + 5.0 + viewpoint.LAG_S)
    ret_ok = abs((orb['yaw'] - yaw_held) / (180.0 - yaw_held) - (1.0 - math.exp(-1.0))) < 1e-6 and orb['pitch'] < pitch_held
    report.check('the view eases behind the robot as it goes, 63 % in LAG_S; left-drag holds while pressed and returns on release',
                 abs((went['yaw'] - 180.0) / (behind - 180.0) - (1.0 - math.exp(-1.0))) < 1e-6
                 and looked['yaw'] == stood['yaw'] == 180.0 and held_ok and ret_ok
                 and errands == ['fall'] * 8 + ['locomotion'] * 4)


def test_scenario_deck_tour_handoff_and_cybernetic_hud(report):
    """Floor scenarios, [ / ] cycle, F up from what bears the robot, the tour as an agent's commands,
    BAL/THM/STB gauges, and 40-cell HUD boxes."""
    import io
    from rich.console import Console
    from machine.world import floor
    from machine.law import se2
    from machine.way import tour
    from terminal.ui import stage
    from terminal.views import gym, humanoid_column, humanoid_keys, scanner, show_humanoid, viewpoint

    miss = [s for s in floor.SCENARIOS if s not in gym.SCENARIO_DESC]
    sent, pad = [], humanoid_keys.PAD
    st = {'body': SN(send=lambda **cmd: sent.append(cmd)), 'scenario': 'chair', 'pad': humanoid_keys.pad(),
          'tour': None, **viewpoint.HOME, 'now': {'doing': 'rest', 'where': (0.0, 0.9, 0.0)}}
    typed(pad, 'N', st)
    report.check('every floor scenario described, Shift+N shoves 200 N along the view',
                 not miss and abs(sent[0]['push'][2] - 200.0) < 1e-9, miss)
    sent.clear()
    nows = ({'doing': 'lower', 'where': (0.0, 0.72, 0.0), 'scenario': 'chair'}, {'doing': 'sit_edge', 'scenario': 'bed'},
            {'doing': 'seat_land', 'where': (0.0, 1.25, 0.0), 'scenario': 'chair'},
            {'doing': 'kneel', 'scenario': 'mattress'}, {'doing': 'down', 'scenario': 'flat'})
    for now in nows:
        st['now'] = now
        typed(pad, 'f', st)
    report.check("up from a chair, a bed, a seat, a mattress, a crouch; F with none of them seen the crouch's alone",
                 [gym.contextual_rise(n) for n in nows] == ['rise_chair', 'rise_bed', 'hop_down_chair', 'rise_floor', 'stand']
                 and sent == [{'say': 'stand'}], sent)
    sent.clear()
    st['scenario'] = 'bed'
    typed(pad, '[', st)
    report.check('[ from bed back to the low chair', st['scenario'] == 'chair_low' and {'scenario': 'chair_low'} in sent)
    sent.clear()
    typed(pad, ']', st)
    sc = scanner.VisionScanner()
    det = sc.scan({'where': (0.0, 0.9, 0.0), 'heading': 0.0, 'scenario': 'mattress',
                   'props': [('bed', (0.0, 0.08, 0.9), (0.45, 0.08, 0.95), ((1, 0, 0), (0, 1, 0), (0, 0, 1)))]}, 0.0)
    report.check('] the bed; a mattress ahead seen',
                 st['scenario'] == 'bed' and {'scenario': 'bed'} in sent
                 and len(det) == 1 and det[0]['kind'] == 'mattress'
                 and det[0]['affordances'] == [('lie_floor', 'lie down')])

    sent.clear()
    typed(pad, 'H', st)
    tr, vis = st['tour'], set()
    for _ in range(2 * int(sum(step[1] for step in tour.STEPS)) + 2):
        if gym.touring(st):
            vis.add(tr.step_idx)
            tr.step(st, 0.5)
    verbs = {c['say'] for c in sent if 'say' in c}
    report.check('H tours every step, sending what an agent sends: twists, verbs, scenes, pushes',
                 tr is not None and st.get('tour') is tr and len(vis) == len(tour.STEPS)
                 and all(set(c) <= {'twist', 'say', 'scenario', 'push', 'seconds'} for c in sent)
                 and verbs == {v for v, _ in scanner.AFFORDANCES.values()} | {'rise_chair', 'rise_bed', 'rise_floor'},
                 verbs)
    typed(pad, 'w', st)
    report.check('a key that moves the robot ends the tour', st.get('tour') is None)

    nom = {'fallen': False, 'doing': 'walk', 'watts': 120.0, 'turn': (1, 0, 0, 0), 'loads': (160.0, 160.0),
           'where': (0.0, 0.9, 0.0), 'cadence': 0.9, 'phase': 0.2, 'ratio': 1.2, 'speed': 0.65,
           'velocity': (0.0, 0.65), 'twist': (0.0, 0.0, 0.0), 'angles': {}, 'torque': {}, 'power': {}, 'temp': {}, 'peak': {}}
    bal, thm, stb, tag = humanoid_column.telemetry_core(nom)
    eb, _, es, et = humanoid_column.telemetry_core(dict(nom, doing='sit_edge', loads=(0.0, 0.0), where=(0.0, 0.55, 0.0)))
    report.check('walking and a stunt read high BAL/THM/STB, NOMINAL',
                 bal > 0.9 and thm > 0.85 and stb > 0.9 and tag == 'NOMINAL' and (eb, es, et) == (0.95, 0.95, 'NOMINAL'))
    cb, _, cs, ct = humanoid_column.telemetry_core(dict(nom, fallen=True))
    _, _, _, ft = humanoid_column.telemetry_core(dict(nom, doing='controlled_fall'))
    report.check('fallen CRITICAL, a controlled fall ALERT', (cb, cs, ct, ft) == (0.0, 0.0, 'CRITICAL', 'ALERT'))
    st.update(now=nom, recording=None, recorded=None, shown='torque', scanner=sc, tour=None)
    report.check('the header: BAL, THM, STB', all(w in show_humanoid.gauges(st).plain for w in ('BAL', 'THM', 'STB')))
    vpb = show_humanoid.badge(80, 24, st)
    r1 = ''.join(chr(c) for (r, _), (c, _) in sorted(vpb.items()) if r == 1)
    jr = humanoid_column.joint_row({'temp': {'spine': 42.0}}, 'spine', 'spine', 'temp')[1].plain
    buf = io.StringIO()
    c40 = Console(file=buf, width=40, theme=stage.THEME, legacy_windows=False)
    for b in humanoid_column.boxes(st, nom, 'dots'):
        c40.print(b)
    b_txt = buf.getvalue()
    report.check('the badge strip, the tour in the boxes, 40 cells fit',
                 all(w in r1 for w in ('BAL', 'THM', 'STB', 'NOMINAL')) and callable(show_humanoid.boot)
                 and len(gym.boxes(nom, tour=SN(done=False, current_label=lambda: 'x'))) == 2 and '42\u00b0C' in jr and len(jr) == 25
                 and '\u2026' not in b_txt and ('%+5.2f' % se2.WALK_SPEED) in b_txt and len(show_humanoid.legend('temp', 60)) > 20)


def test_the_robots_clothes_bend_at_the_joints(report):
    """A stride: the seat's dots on the swung thigh's side follow it, the tee's hem the pelvis
    under a bent spine, the sleeves the torso; the rest of the robot as unbent."""
    from coaxial.graphics import gynoid
    body = gynoid.body()
    stride = {'left_hip': -35.0, 'right_hip': 25.0, 'left_knee': 15.0, 'right_knee': 40.0, 'spine': 15.0,
              'left_shoulder': 30.0, 'right_shoulder': -30.0}
    bent, _n = body.pose(stride, dense=True)
    kept, body.bends = body.bends, []
    try:
        stiff, _n = body.pose(stride, dense=True)
    finally:
        body.bends = kept
    moved = {body.parts[i][0]: float(abs(bent[lo:hi] - stiff[lo:hi]).max())
             for i, (lo, hi) in enumerate(body.dense_spans) if hi > lo}
    cloth = {k: v for k, v in moved.items() if v > 1e-9}
    report.check('the seat, the tee, the shins and the sleeves bend by 1-8 cm; nothing else moves',
                 set(cloth) == {'cloth_seat', 'cloth_tee', 'cloth_left_shin', 'cloth_right_shin',
                                'cloth_left_sleeve', 'cloth_right_sleeve'}
                 and all(0.01 < v < 0.08 for v in cloth.values()),
                 {k: round(v, 3) for k, v in cloth.items()})
    import numpy as np
    from coaxial.graphics import lit, shapes
    from tools.cores import build, raster as c_raster
    has_cc = build.find_cc() is not None
    frames = body.frames_at(stride)
    mp_c = c_raster.moved(body.dense[0], body.dense[1], body.dense_spans, frames)
    mp_p = shapes.moved_py(body.dense[0], body.dense[1], body.dense_spans, frames)
    m, fine, centre = gynoid.looked(120, 40, 30.0, 8.0, 1.0, (0.0, 0.0))
    pr_c = c_raster.project(bent, m, fine, centre)
    pr_p = lit.project_py(bent, m, fine, centre)
    sp_c = c_raster.splat_bins(bent, body.dense[3], m, fine, centre, lit.UNDER, lit.LAYER_M)
    sp_p = lit.splat_bins_py(bent, body.dense[3], m, fine, centre)
    raster_ok = (not has_cc) or (
        mp_c is not None and pr_c is not None and sp_c is not None
        and np.array_equal(mp_c[0], mp_p[0]) and np.array_equal(mp_c[1], mp_p[1])
        and all(np.array_equal(a, b) for a, b in zip(pr_c, pr_p))
        and np.array_equal(sp_c[0], sp_p[0]) and np.array_equal(sp_c[1], sp_p[1])
    )
    report.check('C11 raster kernels match Python moved, project and 2x2 splat bins on dressed mesh', raster_ok)


def test_a_scene_laid_anew_is_told_the_keys_again(report):
    """W held through a scene change: the robot's loop lays its anew with no twist, and the page tells
    it the keys' twist again as it sees the new scene, not only when the keys change."""
    from terminal.views import humanoid_keys, viewpoint
    sent = []
    state = {'body': SN(send=lambda **cmd: sent.append(cmd)), 'now': {'scenario': 'chair'}, 'tour': None,
             **viewpoint.HOME, 'pad': humanoid_keys.pad()}
    humanoid_keys.polled(['w'], state['pad'], 0.0)
    humanoid_keys.steered(state, 0.0, 0.0)
    humanoid_keys.polled(['w'], state['pad'], 0.05)
    humanoid_keys.steered(state, 0.05, 0.0)
    state['now'] = {'scenario': 'bed'}
    humanoid_keys.polled(['w'], state['pad'], 0.1)
    humanoid_keys.steered(state, 0.1, 0.0)
    twists = [c['twist'] for c in sent if 'twist' in c]
    report.check('the walk told once on W, not again the next frame, again on the new scene',
                 len(twists) == 2 and twists[0] == twists[1] and twists[0][0] > 0.5, twists)


def test_the_robots_chat_a_drawer(report):
    """The robot's chat slides as ?'s help (`gym.drawer`): up with the greeting as the page opens, down
    HELP_S after; up on / while the robot's prompt is open, HELP_S after its answer, then down; its
    lead a braille turning."""
    from terminal.ui.recorder import SPIN
    from terminal.ui.taskbar import HELP_S, SLIDE_S
    from terminal.views import gym
    st, t = {'chat_rows': [gym.CHAT_GREETING]}, 100.0
    opened = [gym.drawer(st, t + k * SLIDE_S / 2.0) for k in range(3)]
    greeted = [gym.drawer(st, t + HELP_S - 0.01), gym.drawer(st, t + HELP_S + SLIDE_S)]
    gym.open_prompt(st)
    typing = [gym.drawer(st, t + 30.0), gym.drawer(st, t + 30.0 + 2.0 * HELP_S)]
    gym.submit_prompt(st, 'hello')
    answered = [gym.drawer(st, t + 60.0), gym.drawer(st, t + 60.0 + HELP_S + SLIDE_S)]
    lead = str(gym.chat_box(st, 80).renderable).splitlines()[-1].split()[0]
    full = gym.CHAT_ROWS + 2
    report.check('opened 0, half, all of its rows; the greeting HELP_S up, then down; / up while typing; '
                 'the answer HELP_S up, then down; a braille its lead',
                 opened == [0, full // 2, full] and greeted == [full, 0] and typing == [full, full]
                 and answered == [full, 0] and lead in SPIN, (opened, greeted, typing, answered, lead))


ROSTER = (test_the_humanoid_pages_mouse, test_the_humanoid_pages_keys, test_a_held_p_charges_a_push, test_vision_scanner_docked_pip_and_affordances, test_the_robots_verbs_and_the_chase,
          test_scenario_deck_tour_handoff_and_cybernetic_hud, test_the_robots_clothes_bend_at_the_joints,
          test_a_scene_laid_anew_is_told_the_keys_again, test_the_robots_chat_a_drawer)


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
