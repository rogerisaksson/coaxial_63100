"""The rotor demo's segments on the stand-in, each started on its own and judged by what it is."""
import math
import sys

from tools.dev.focus import chosen
from views_kit import Report


def run(segment, extra=2.0):
    """The rotor page from `segment` on, its length and `extra` seconds: a row a frame - its
    time, the segment, the stage, rpm, the current's size, the stand-in's true shaft, degrees
    unwrapped, whether the envelope throttled, the mark as drawn and the pole pairs - and
    whether the page kept half its frame rate. A stand-in is told a frame's seconds each frame
    (`Told`): on the wall's a CI runner drew 10-12 frames a second, the speed loop sampled that
    seldom, and the fixed wing climbed to 1862 rpm of 1870."""
    from coaxial.comm.hostclock import Told
    from coaxial.draw import cross_section
    from terminal.ui.screen import FPS_CAP
    from terminal.views import show_rotor_observer as view
    from terminal.views.rotor import motions
    from tools.render import page

    rows, real, was, shaft = [], view.compose, motions.START_AT, [0.0, None]
    real_render, marks = cross_section.render, []

    def render(*a, **k):
        marks.append(k.get('pointer_deg'))
        return real_render(*a, **k)

    told, feeds = [], []

    class Feed:
        """The page's feed read once a frame, on the frame's thread: on its own at 20 Hz of the
        wall it landed the stepper's vector between frames as the host's load had it, the rotor
        rang 12 degrees about it and went 52-80 of 60 under a full run, 56 and 52 in lockstep."""

        def __init__(self, read, period=0.0):
            self.read = read
            self.stopping = False
            feeds.append(self)

        def start(self):
            return self

        def stop(self):
            self.stopping = True
            return self

    def compose(rig, origin, console, v):
        paced = getattr(rig.board.drive, 'paced', None)
        if paced is not None and not told:
            told.append(Told(paced))
            told[0]._at = v['clock'].now()
            rig.board.host_clock = v['clock'] = told[0]
        if told:
            told[0].sleep(1.0 / FPS_CAP)
        if feeds:
            feeds[-1].read()
        n = len(marks)
        out = real(rig, origin, console, v)
        st = v['state'] or {}
        pairs = max(1.0, v['params'].get('motor_pole_pairs') or 1.0)
        theta = rig.board.drive.model.read().get('theta', 0.0)
        step = ((theta - shaft[1] + math.pi) % math.tau - math.pi) if shaft[1] is not None else 0.0
        shaft[0], shaft[1] = shaft[0] + math.degrees(step) / pairs, theta
        rows.append((v['clock'].now(), v.get('segment'), v.get('stage'),
                     st.get('omega_hat', 0.0) / pairs * 60.0 / math.tau,
                     math.hypot(st.get('id', 0.0), st.get('iq', 0.0)), shaft[0],
                     bool((v.get('budget') or {}).get('throttling')),
                     marks[-1] if len(marks) > n else None, pairs))
        return out
    seconds = sum(stage[2] for stage in motions.CYCLE if stage[0] == segment) + extra
    feed = view.Feed
    view.compose, motions.START_AT, cross_section.render, view.Feed = (compose, segment, render,
                                                                       Feed)
    try:
        page.frame('rotor_observer', 150, 44, frames=int(seconds * FPS_CAP))
    finally:
        view.compose, motions.START_AT, cross_section.render, view.Feed = (real, was, real_render,
                                                                           feed)
    rows = [r for r in rows if r[1] == segment]
    stages = []
    for row in rows:
        if not stages or stages[-1][0] != row[2]:
            stages.append((row[2], []))
        stages[-1][1].append(row)
    rate = (len(rows) - 1) / max(1e-9, rows[-1][0] - rows[0][0]) if len(rows) > 1 else 0.0
    return stages, rate >= FPS_CAP / 2.0, rate


def paced(report, name, kept, rate):
    """Whether the page kept half its rate for `name`'s physics - the loop steps a frame."""
    if not kept:
        report.skip(name, 'the page drew %.1f frames a second, under half its rate' % rate)
    return kept


def test_servo_moves_and_stops(report):
    """SERVO: out, stop, back, stop - each move up to its speed its way, each stop at rest."""
    stages, kept, rate = run('SERVO')
    if not paced(report, 'the servo\'s moves', kept, rate):
        return
    moves = [st for name, st in stages if name == 'move']
    stops = [st for name, st in stages if name == 'stop']
    reached = [max((r[3] for r in st), key=abs) for st in moves]
    ends = [abs(st[-1][3]) for st in stops]
    report.check('each move reaches 70 % of its 900 rpm, its way; each stop ends under a tenth',
                 len(reached) >= 2 and all(abs(a) >= 630.0 for a in reached)
                 and reached[0] * reached[1] < 0.0 and bool(ends) and max(ends) <= 90.0,
                 'moves %s rpm, stops at %s' % (['%.0f' % a for a in reached],
                                               ['%.0f' % e for e in ends]))


def test_stepper_steps_its_way(report):
    """STEPPER: a held vector stepped 15 degrees at a time, the rotor after it each way."""
    from terminal.views.rotor import motions
    stages, kept, rate = run('STEPPER')
    if not paced(report, 'the stepper\'s steps', kept, rate):
        return
    runs = [st for name, st in stages if name in ('steps', 'back')]
    asked = [(s[3] or 0.0) * 6.0 * s[2] for s in motions.CYCLE
             if s[0] == 'STEPPER' and s[1] in ('steps', 'back')]
    went = [st[-1][5] - st[0][5] for st in runs]
    # Within 0.7-1.3 of the command each way: a rotor that slipped past its vector went 1.8
    # times the turn back and still passed a floor alone.
    report.check('the rotor steps each run\'s commanded turn to 30 %, its way',
                 len(went) == len(asked) == 2
                 and all(0.7 <= g / a <= 1.3 for g, a in zip(went, asked) if a),
                 'went %s of %s degrees' % (['%.0f' % g for g in went],
                                            ['%.0f' % a for a in asked]))
    # The mark after the vector, a step at a time: drawn off the angle over the pole pairs it
    # skipped a pitch, 51 degrees, at each electrical turn, twice a run.
    drawn = [[r[7] for r in st if r[7] is not None] for st in runs]
    leaps = [max((abs(b - a) for a, b in zip(m, m[1:])), default=0.0) for m in drawn]
    turns = [m[-1] - m[0] if m else 0.0 for m in drawn]
    pitch = 360.0 / (runs[0][0][8] if runs and runs[0] else 1.0)
    report.check('and the mark goes with it, never 0.4 of a pitch at once',
                 len(turns) == len(asked) == 2 and max(leaps) < 0.4 * pitch
                 and all(0.7 <= t / a <= 1.3 for t, a in zip(turns, asked) if a),
                 'the mark %s of %s degrees, its largest step %.1f' % (
                     ['%.0f' % t for t in turns], ['%.0f' % a for a in asked], max(leaps)))


def test_fixed_wing_climbs_blips_and_glides(report):
    """FIXED WING: a slow climb against the propeller, cruise, a blip over it, a glide."""
    from terminal.views.rotor import motions
    stages, kept, rate = run('FIXED WING')
    if not paced(report, 'the fixed wing\'s flight', kept, rate):
        return
    by = {}
    for name, st in stages:
        by.setdefault(name, []).append(st)
    climb, glide = by.get('climb', [[]])[0], by.get('glide', [[]])[0]
    cruise_rpm = abs(climb[-1][3]) if climb else 0.0
    cruise = next(s[3] for s in motions.CYCLE if s[0] == 'FIXED WING' and s[1] == 'cruise') or 0.0
    # Each blip from where it began: the envelope throttling the cruise, it sags under the
    # climb's top, and a blip judged against that top read as none (2 419 of 2 740).
    # A blip the envelope held - the clamp throttled to the cruise's own current - lifts
    # nothing, and says so: judged, it is the throttle's to show.
    blips = by.get('blip', [])
    lifts = [max(abs(r[3]) for r in st) - abs(st[0][3]) for st in blips]
    held = [any(r[6] for r in st) for st in blips]
    report.check('the climb comes to 85 % of cruise, and each blip lifts it past where it '
                 'was unless the envelope holds the clamp',
                 cruise_rpm >= 0.85 * cruise and bool(lifts)
                 and all(lift > 0.0 or throttled for lift, throttled in zip(lifts, held)),
                 'climbed to %.0f rpm, the blips %s' % (cruise_rpm, ', '.join(
                     '%+.0f rpm%s' % (lift, ' throttled' if throttled else '')
                     for lift, throttled in zip(lifts, held))))
    # Past its first 0.3 s: the frames before the setpoint lands carry the cruise's current.
    let_go = [r for r in glide if r[0] - glide[0][0] >= 0.3] if glide else []
    report.check('and the glide slows on the drag and the propeller alone',
                 bool(let_go) and abs(glide[-1][3]) < abs(glide[0][3])
                 and max(r[4] for r in let_go) < 2.0,
                 '%.0f -> %.0f rpm, %.1f A at most' % (glide[0][3], glide[-1][3],
                                                       max(r[4] for r in let_go))
                 if let_go else 'none')


def test_quad_stabs_either_way(report):
    """QUAD: a hover and stabs either side of it - each stab moves the speed its way."""
    from terminal.views.rotor import motions
    stages, kept, rate = run('QUAD')
    if not paced(report, 'the quad\'s stabs', kept, rate):
        return
    targets = [float(s[3] or 0.0) for s in motions.CYCLE if s[0] == 'QUAD' and s[1] == 'stab']
    stabs = [st for name, st in stages if name == 'stab']
    moved = [st[-1][3] - st[0][3] for st in stabs]
    # A stab up under a clamp the envelope throttled lifts nothing, as FIXED WING's blip: CI's
    # 3.12 runner, -22 rpm toward 2 400 (18c4f90).
    held = [any(r[6] for r in st) for st in stabs]
    report.check('each stab moves the speed toward its target, one up unless the envelope '
                 'holds the clamp',
                 len(moved) == len(targets) and all(
                     m * (t - 2000.0) > 0.0 or (throttled and t > 2000.0)
                     for m, t, throttled in zip(moved, targets, held)),
                 ', '.join('%+.0f rpm toward %.0f%s' % (m, t, ' throttled' if throttled else '')
                           for m, t, throttled in zip(moved, targets, held)))


def test_joint_holds_against_its_load(report):
    """JOINT: the vector held against gravity's load, the current flowing all the while."""
    from terminal.views.rotor import motions
    stages, kept, rate = run('JOINT', extra=1.0)
    if not paced(report, 'the joint\'s hold', kept, rate):
        return
    held = [r for name, st in stages if name == 'hold' for r in st][10:]
    if not held:
        report.check('the joint holds', False, 'no frames of its hold')
        return
    wander = max(r[5] for r in held) - min(r[5] for r in held)
    report.check('the joint holds its angle within 20 degrees on the vector\'s current',
                 wander < 20.0 and min(r[4] for r in held) >= 0.8 * motions.HOLD_A,
                 '%.1f degrees of travel, %.1f A at least' % (wander, min(r[4] for r in held)))


def test_rotor_blend_and_setpoint_dedup(report):
    """`blend_rotor` keeps `theta_hat` phase-locked to unwrapped `travel` across multi-turn
    intervals and snaps on mode cuts; `motions._write` deduplicates identical wire-quantized
    setpoints until invalidated by `forget_written`."""
    import types
    from terminal.views import show_rotor_observer as rotor_view
    from terminal.views.rotor import motions

    pairs, origin_deg = 7.0, 12.5
    sa = {'mode': 'sensorless', 'travel': 0.0, 'omega_hat': 100.0, 'id': 0.0, 'iq': 10.0,
          'vd': 0.0, 'vq': 5.0, 'vdc': 63.0, 'eps': 0.0, 'ih': 0.0, 'e_bemf': 0.0,
          '_pole_pairs': pairs, '_travel_from': origin_deg}
    sb = dict(sa, travel=140.0, omega_hat=200.0, iq=20.0)
    mid = rotor_view.blend_rotor(sa, sb, 0.4)
    pitch = 360.0 / pairs
    err = abs(((mid['travel'] - math.degrees(mid['theta_hat']) / pairs + origin_deg)
               + pitch / 2.0) % pitch - pitch / 2.0)
    snap_ok = rotor_view.blend_rotor(sa, dict(sb, mode='hold'), 0.5) == {}
    blend_ok = (abs(mid['travel'] - 56.0) < 1e-9 and abs(mid['iq'] - 14.0) < 1e-9
                and err < 1e-9 and snap_ok)

    writes, view = [], {}
    fake = types.SimpleNamespace(write=lambda **kw: writes.append(kw))
    motions._write(fake, view, id_ref=12.0, iq_ref=0.0)
    motions._write(fake, view, id_ref=12.0001, iq_ref=0.0)
    motions._write(fake, view, id_ref=12.0, iq_ref=1.5)
    motions.forget_written(view)
    motions._write(fake, view, id_ref=12.0, iq_ref=1.5)
    dedup_ok = (len(writes) == 3 and writes[1] == {'iq_ref': 1.5}
                and writes[2] == {'id_ref': 12.0, 'iq_ref': 1.5})
    report.check('rotor blend phase-locks theta_hat to travel and motions._write deduplicates setpoints',
                 blend_ok and dedup_ok, (blend_ok, dedup_ok, err, writes))


def test_single_boot_capsule_on_emu_and_rotor(report):
    """`open_rig` on `emulator://` starts Renode and opens the rig inside one single `boot`
    capsule (never flashing two capsules back to back), and `warmup.BOOT_MIN_S` holds fast links."""
    from contextlib import contextmanager
    import types
    from terminal import warmup
    from terminal.ui import screen
    from tools.emu import protocol_emulator

    boots, steps = [], []

    @contextmanager
    def fake_boot(label, console=None):
        boots.append(label)
        yield lambda share=None, text=None: steps.append((share, text))

    class FakeRig:
        def __init__(self, **_kw):
            self.session = None

        def open(self):
            return self

    was = (screen.boot, screen.Coaxial63100, screen.sto.watch,
           protocol_emulator.running, protocol_emulator.started)
    screen.boot = fake_boot
    screen.Coaxial63100 = FakeRig
    screen.sto.watch = lambda _rig: None
    protocol_emulator.running = lambda _url: False
    protocol_emulator.started = lambda urls, told=None: told and told(1.0, '1 OF 1 RENODE ANSWERING')
    try:
        rig = screen.open_rig('LINKING ROTOR OBSERVER', port='emulator://', power_afe=False)
    finally:
        (screen.boot, screen.Coaxial63100, screen.sto.watch,
         protocol_emulator.running, protocol_emulator.started) = was

    labels = [txt for _sh, txt in steps if txt]
    one_capsule = (rig is not None and len(boots) == 1 and 'STARTING RENODE' in labels
                   and 'LINKING ROTOR OBSERVER' in labels and warmup.BOOT_MIN_S >= 0.3)
    report.check('open_rig on emulator:// runs Renode startup and link inside one boot capsule',
                 one_capsule, (boots, labels, warmup.BOOT_MIN_S))


ROSTER = (test_servo_moves_and_stops, test_stepper_steps_its_way,
          test_fixed_wing_climbs_blips_and_glides, test_quad_stabs_either_way,
          test_joint_holds_against_its_load, test_rotor_blend_and_setpoint_dedup,
          test_single_boot_capsule_on_emu_and_rotor)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped'
          % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
