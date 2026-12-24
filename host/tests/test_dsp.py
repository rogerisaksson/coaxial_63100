"""The ortho-DSP suite on the robot's loop (`machine.texts.dsp`, `machine.texts.voicing`). The suite's modules read and evaluated
as written, a patch voiced on the robot's walk by its changes, what the robot cannot do refused by name, the
runway's dialect read alike, a take converted to a modifier it reads (`tools/sim/identify.py`)."""
import math
import sys

from tools.dev.focus import chosen
from gynoid_kit import Report, robot_frame, near, suite_read


def test_the_suite_reads_as_written(report):
    """The suite's patches' params as their stages compute them, in their order: the catwalk's track
    0.44 of the sneaker's foot and its bow clear of it, a clamp on a sidechain none had its bound;
    the ice's track clamped above the foot, its roll clamped under; the boot's track clamped,
    then the pack's added; the stairs' riser the step's; the schedule's nine segments."""
    from machine.texts import dsp
    got = suite_read()
    run, ice, snow, down = (got['patch-' + k] for k in ('sneaker-runway', 'stealth-crouch-on-ice',
                                                        'loaded-boot-snow-ascent', 'barefoot-stair-descent'))
    side = run['com-dynamics']['sidechain']
    report.check('the runway: track 0.44 of 96.5 mm, bow its gap and 7.5, 110 BPM x 1.03636, duty 0.58',
                 near(run['tarsal-coronal']['track-width-mm'], 0.44 * 96.5)
                 and near(run['tarsal-coronal']['swing-circumduction-mm'], 96.5 - 0.44 * 96.5 + 7.5)
                 and near(run['oscillator']['bpm'], 110.0 * 1.03636) and near(run['oscillator']['duty-factor-l'], 0.58),
                 str(run['tarsal-coronal']))
    report.check('its sidechain: attack at its clamp 105 ms, release 260 ms, depth -26 mm (pitch 0.035 under 0.3)',
                 (side['attack-ms'], side['release-ms'], side['modulation-depth-mm']) == (105.0, 260.0, -26.0), str(side))
    report.check('the crouch on ice: 920 - 165 - 45 mm high, track 96.5 + 18 mm, roll 0.055, mu 0.08 unsplayed',
                 near(ice['com-dynamics']['base-height-z-mm'], 710.0) and near(ice['tarsal-coronal']['track-width-mm'], 114.5)
                 and near(ice['iliac-coronal']['lfo-amplitude-rad'], 0.055) and near(ice['wrench-cone']['mu-static'], 0.08),
                 str(ice['com-dynamics']))
    report.check('the snow ascent: duty 0.62 + 0.08/3, track 118.5 + 35/3, stride and clearance as its stages scale them',
                 near(snow['oscillator']['duty-factor-l'], 0.62 + 0.08 * 25.0 / 75.0)
                 and near(snow['tarsal-coronal']['track-width-mm'], 118.5 + 35.0 * 25.0 / 75.0)
                 and near(snow['tarsal-sagittal']['stride-length-mm'], 640.0 * (1.0 - 0.8 * 0.21) * 0.82)
                 and near(snow['tarsal-sagittal']['swing-clearance-z-mm'], 38.0 + 18.0 + 1.35 * 75.0),
                 str(snow['tarsal-sagittal']))
    report.check('the stair descent: a -175 mm step, 207 mm clearance, 102 BPM',
                 (down['tarsal-sagittal']['step-elevation-z-mm'], down['tarsal-sagittal']['swing-clearance-z-mm'],
                  down['oscillator']['bpm']) == (-175.0, 207.0, 102.0), str(down['tarsal-sagittal']))
    plan = dsp.schedule(got['compile-omnidirectional-suite'])
    report.check('its schedule: 9 segments over 32 bars, its morphs of 2 bars each',
                 len(plan) == 9 and plan[-1][1] == 32.0
                 and [b1 - b0 for b0, b1, x in plan if isinstance(x, dsp.Morph)] == [2.0] * 4,
                 str([(b0, b1, type(x).__name__) for b0, b1, x in plan]))


def test_the_maneuvers_read_as_written(report):
    """A patch of a gait threads its stages and transitions in order, a maneuver's acts in theirs:
    the chair's pivot with its stagger and overlap, its envelope at 450 + 18 mm, the contact that
    releases the cross-fade, the wavefront 26 dB down; the bed's -inf, high-Z; the lifecycle's
    oneshots and dwell, its dock braking the runway's clock to 0, its re-ignition shifting 0.45 of
    the runway's track."""
    from machine.texts import dsp
    got = suite_read()

    def patched(name):
        g = dsp.value([name, 'nominal-biped-manifold'], got)
        assert isinstance(g, dict), g
        return g

    chair = patched('patch-confident-chair-sit')
    pivot = chair['_trace'][1][1]
    (env, at), release = chair['_events'][:2], chair['_events'][2][1]
    report.check('the chair: gaze, pivot, hand-over, release; the pivot a bar, 95 mm staggered, 0.785 rad overlapped',
                 [t[0] for t in chair['_trace']][:4] == ['lock-horizon-gaze', 'pivot-single-anchor-arc',
                                                         'handover-staggered-vertical-chair', 'release-impedance-wavefront']
                 and pivot.bars == 1.0 and pivot.target is None
                 and pivot.acts[0][1]['terminal-footprint']['sagittal-stagger-mm'] == 95.0
                 and pivot.acts[1][1]['fire-below-rad'] == 0.785, str(pivot.acts))
    report.check('its envelope at 468 mm, the trunk 0.14; the seat at 0.15 g releases 240 ms of cross-fade; -26 dB',
                 env[0] == 'trigger-one-shot-envelope' and env[1]['apex-deceleration-height-mm'] == 468.0
                 and env[1]['joint-targets'][0] == (':tibiofemoral', 1.54)
                 and env[1]['axial-counterweight']['dc-offset-rad'] == 0.14
                 and at[0] == 'on-contact-threshold' and at[1]['trigger-fz-ratio'] == 0.15
                 and at[2][0][0] == 'crossfade-support-manifold' and at[2][0][1]['transfer-time-ms'] == 240.0
                 and release['stiffness-atten-db'] == -26.0, str(chair['_events']))
    bed = patched('patch-confident-bed-roll')['_events'][-1][1]
    report.check('the bed: -inf dB, high-Z', bed['stiffness-atten-db'] == -math.inf
                 and bed['inverter-gate-mode'] == ':high-z-passive-bypass', str(bed))
    plan = dsp.schedule(got['compile-full-lifecycle-soa'])
    dock = next(m for name, m in plan[1][1]['_trace'] if name == 'dock-terminal-stance')
    wake = next(m for name, m in plan[3][1]['_trace'] if name == 'ignite-cyclic-clock')
    report.check('the lifecycle: 6 bars, a oneshot, 10 s, a oneshot, 8 bars; 114 BPM braked to 0, duty to 1; '
                 'the walk re-ignited, 0.45 of its 42.5 mm track shifted',
                 [p[0] for p in plan] == [0.0, 'oneshot', 'dwell', 'oneshot', 0.0] and plan[2][1] == 10.0
                 and near(dock.clock['bpm-ramp'][0], 110.0 * 1.03636) and dock.clock['bpm-ramp'][1] == 0.0
                 and dock.clock['duty-ramp'] == (0.58, 1.0) and wake.target is plan[0][2]
                 and near(wake.acts[0][1]['coronal-com-shift-mm'], 0.45 * 0.44 * 96.5), str(wake.acts))


def test_a_patch_moves_the_robots_walk_by_its_changes(report):
    """The nominal manifold voiced on itself moves no slot of the robot's walk and tells its walk's
    speed; the runway moves each voiced slot by its change off the nominal, relative to the robot's walk."""
    from machine.texts import ortho, voicing
    from machine.law import modal, se2
    got, fr = suite_read(), robot_frame()
    dry = got['nominal-biped-manifold']
    row, told = voicing.voiced(dry, dry, fr)
    report.check('the nominal is the robot\'s walk: no slot moved, its walk speed told', not row and told['twist'] == (
        se2.WALK_SPEED, 0.0, 0.0), '%s %s' % (row, told))
    walk = voicing.walk(fr)
    row, told = voicing.voiced(got['patch-sneaker-runway'], dry, fr)
    want = {ortho.HZ: walk[ortho.HZ] * 110.0 * 1.03636 / 110.0, ortho.Z + modal.WIDTH: 0.44 * 96.5 / 103.0 - 1.0,
            ortho.AMP + modal.LIST: walk[ortho.AMP + modal.LIST] * 1.92,
            ortho.Z + modal.PITCH: (0.20 - 0.04) / fr[modal.UNIT][modal.PITCH],
            ortho.AMP + modal.ARMS: walk[ortho.AMP + modal.ARMS] * 10.0 ** (-1.5 / 20.0),
            ortho.PHASE + modal.ARMS: walk[ortho.PHASE + modal.ARMS] - 0.25,
            ortho.DUCK.start: -0.026, ortho.DUCK.start + 1: 0.105, ortho.DUCK.start + 2: 0.26}
    report.check('the runway: its clock, track, roll, lean, arms and duck on the robot\'s voices, nothing else',
                 set(row) == set(want) and all(near(row[k], v) for k, v in want.items()),
                 str({k: (round(row.get(k, math.nan), 4), round(v, 4)) for k, v in want.items()}))
    report.check('its twist the robot\'s walk speed by its tempo, its grip its cone', near(told['twist'][0], se2.WALK_SPEED * 1.03636)
                 and told['grip'] == 0.85, str(told))


def test_what_the_robot_cannot_do_is_refused_by_name(report):
    """A gallop by its phase, a sprint by its flight, a carioca by its crossing, a param in no
    table by its name; a sidestep's way and a retro's are told the robot as a twist."""
    from machine.texts import dsp, voicing
    from machine.errors import MachineError
    got, fr = suite_read(), robot_frame()
    dry = got['nominal-biped-manifold']

    def refusal(g):
        try:
            voicing.voiced(g, dry, fr)
        except MachineError as error:
            return str(error)
        return ''
    weave = dsp.value(['->', 'nominal-biped-manifold', ['topology-coronal-sidestep', ':carioca-weave', True]], got)
    odd = dsp.value(['->', 'nominal-biped-manifold', ['modulate-node', ':glenohumeral', ':wrist-flick-hz', 3.0]], got)
    found = {k: refusal(g) for k, g in (('gallop', got['patch-asymmetric-gallop-trail']), ('sprint', got['patch-ballistic-sprint']),
                                       ('carioca', weave), ('wrist', odd))}
    report.check('refused by name: the gallop its phase, the sprint its flight, the carioca its crossing, a wrist flick unknown',
                 'inter-limb-phase-rad' in found['gallop'] and 'flight' in found['sprint']
                 and 'crossover-weave' in found['carioca'] and 'glenohumeral.wrist-flick-hz' in found['wrist'], str(found))
    side = dsp.value(['->', 'nominal-biped-manifold', ['topology-coronal-sidestep']], got)
    back = dsp.value(['->', 'nominal-biped-manifold', ['topology-retro-locomotion']], got)
    told = [voicing.voiced(g, dry, fr)[1]['twist'] for g in (side, back)]
    report.check('a sidestep told the robot leftward, a retro walk backward', told[0][1] > 100.0 * abs(told[0][0])
                 and told[1][0] < 0.0, str(told))


def test_the_insert_is_every_patch_last(report):
    """Every patch ends in the anti-spasm insert, its params named on the robot's loop, another number
    refused."""
    import copy
    from machine.texts import dsp, voicing
    from machine.law import supervisor
    from machine.errors import MachineError
    got = suite_read()
    def last(name):
        v = got[name]
        p = v if isinstance(v, dict) else dsp.value([name] + ['nominal-biped-manifold'] * len(v.params), got)
        assert isinstance(p, dict), p
        trace = [step for step, _info in p['_trace']]
        return trace[-2] if trace[-1] == name else trace[-1]
    ends = {n: last(n) for n in got if n.startswith(('patch-', 'clean-'))}
    stream = got['clean-runtime-stream']
    unnamed = sorted('%s.%s' % k for k in voicing.flat(stream) if k[0] in dsp.GUARDS.values() and not supervisor.named(*k))
    bad = copy.deepcopy(stream)
    bad['zero-crossing']['co-contraction-bias-nm'] = 2.4
    try:
        supervisor.checked(bad)
        refusal = ''
    except MachineError as error:
        refusal = str(error)
    report.check('every patch of %d ends in it, its params named, another preload refused' % len(ends),
                 set(ends.values()) == {'master-anti-spasm-insert'} and not unnamed and 'co-contraction-bias-nm' in refusal,
                 '%s %s %s' % (unnamed, refusal, ends))


def test_the_runway_reads_in_its_own_dialect(report):
    """lisp/humanoid/runway.lisp through the same reader: its dry plays the robot's walk, its wet narrows the
    robot's track by its own ratio, its morph lays a curve row every sixteenth of two bars."""
    import os
    from machine.texts import dsp, ortho, patch, voicing
    from machine.body import mechatronics
    from machine.law import modal
    got = dsp.read([os.path.join(mechatronics.LISP, 'humanoid', 'runway.lisp')])
    m, fr = got['morph-dry-to-catwalk'], robot_frame()
    dry_row, _told = voicing.voiced(m.source, m.source, fr)
    wet_row, _told = voicing.voiced(m.target, m.source, fr)
    wire, span = voicing.morphed(m, m.source, fr)
    rows = [ortho.ROW.unpack_from(wire, k) for k in range(0, len(wire), ortho.ROW.size)]
    report.check('its dry moves nothing, its wet the robot\'s width by 42 over 115 mm', not dry_row and near(
        wet_row[ortho.Z + modal.WIDTH], 42.0 / 115.0 - 1.0), str(wet_row))
    report.check('its morph: 33 rows, every one but the last a curve sample, %.2f s' % span,
                 len(rows) == 2 * patch.GRID + 1 and all(r[3] == ortho.CURVE for r in rows[:-1]) and rows[-1][3] == 0,
                 '%d rows' % len(rows))


def test_a_take_converts_to_a_modifier_the_robot_reads(report):
    """The robot's walk as approved against itself: the converter emits the nominal, read back it moves
    the robot's walk's slots no further than its text's four places and tells the robot no duck.
    `identify.peaks` and `identify.welch` read a known signal as scipy's do."""
    import os
    import numpy as np
    from machine.texts import dsp, ortho, voicing
    from tools.sim import identify
    from tools.sim.fbx import take
    peaks = identify.peaks([0.0, 1.0, 0.0, 2.0, 0.0, 1.5, 0.0], 1, 0.5)
    spaced = identify.peaks([0.0, 1.0, 0.0, 2.0, 0.0, 1.5, 0.0], 3, 0.5)
    f, power = identify.welch(np.sin(math.tau * 2.0 * np.arange(1000) / 100.0), 100.0, 256)
    report.check('peaks at 1, 3, 5; 3 apart the highest alone; a 2 Hz sine peaks at 2 Hz',
                 list(peaks) == [1, 3, 5] and list(spaced) == [3] and abs(f[int(np.argmax(power))] - 2.0) < f[1],
                 '%s %s %.2f Hz' % (list(peaks), list(spaced), f[int(np.argmax(power))]))
    got = identify.identified(identify.soa(*take(identify.REFERENCE)))
    text = identify.emitted('take-itself', got, got)
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'build', 'patches')
    os.makedirs(path, exist_ok=True)
    path = os.path.join(path, 'take-itself.lisp')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    suite = dsp.read(dsp.SUITE + [path])
    g = dsp.value(['->', 'nominal-biped-manifold', ['take-itself']], suite)
    fr = robot_frame()
    row, told = voicing.voiced(g, suite['nominal-biped-manifold'], fr)
    walk = voicing.walk(fr)
    report.check('the robot\'s walk converted against itself: its slots within 1e-4, no duck, ahead',
                 all(abs(v - walk[k]) <= 1e-4 * max(1.0, abs(walk[k])) for k, v in row.items())
                 and ortho.DUCK.start not in row and told['twist'][1] == 0.0, '%s %s' % (row, told))


def test_the_side_lie_reads_and_is_refused_by_name(report):
    """The side-lie (side_lie.lisp): docked, the mattress's edge sat on, the pendulum on the robot's right
    trochanter to 1.57 rad along the bed; played, refused by name - its list mode reaches 0.9 rad -;
    a lean of 0.6 rad on its left plays: one contact phase on its trochanter, its ZMP let go, its
    legs' free modes at the mattress's -36 dB, its pelvis listed and turned 0.6 rad in its modes' own units."""
    import os
    from unittest import mock
    from machine.texts import acts, dsp, maneuver
    from machine.body import mechatronics
    from machine.errors import MachineError
    got, (rest, _body) = suite_read(), maneuver.manifest()
    g = dsp.value(['patch-bed-side-lie', 'nominal-biped-manifold'], got)
    at = next(e for e in g['_events'] if e[0] == 'on-contact-threshold' and e[2] and e[2][0][0] == 'stage-coupled-pendulum')
    swing = at[2][0][1]
    report.check('read: the pendulum on the robot\'s right trochanter, 1 550 ms, listed to 1.5708 rad, yawed to the bed\'s axis',
                 swing['fulcrum-node'] == ':greater-trochanter-r' and swing['total-duration-ms'] == 1550.0
                 and swing['coupled-lever-dynamics']['torso-list-slew-rad'][-1] == 1.5708
                 and swing['coupled-lever-dynamics']['pelvic-yaw-slew-rad'][-1] == 1.5708
                 and swing['contact-wavefront'] == (':greater-trochanter-r',), str(swing))
    path = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), 'build', 'patches')
    os.makedirs(path, exist_ok=True)
    path = os.path.join(path, 'side-lean.lisp')
    with open(os.path.join(mechatronics.LISP, 'humanoid', 'suite', 'side_lie.lisp'), encoding='utf-8') as fh:
        lean = fh.read().replace('side-lie', 'side-lean').replace('[0.0 -> 1.5708]', '[0.0 -> 0.6]')
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(lean.replace('(bed-axis-yaw-rad 1.5708)', '(bed-axis-yaw-rad 0.6)').replace('trochanter-r', 'trochanter-l'))
    suite = dsp.read(dsp.SUITE + [path])
    played = {'side_lie': ('patch-bed-side-lie', None, {'descent': 'sit_edge', 'contact': 'side_lie', 'rest': 'bed_rest'}),
              'side_lean': ('patch-bed-side-lean', None, {'descent': 'sit_edge', 'contact': 'side_lie', 'rest': 'bed_rest'})}
    with mock.patch.dict(maneuver.PLAYED, played):
        try:
            maneuver.phases('side_lie', got=suite)
            refusal = ''
        except MachineError as error:
            refusal = str(error)
        swung = next(p for p in maneuver.phases('side_lean', got=suite) if p.what == 'pendulum')
    report.check('played: refused by name, 1.5708 rad on the robot\'s list mode past its reach',
                 'refused' in refusal and 'mode_pelvis_list' in refusal and '1.5708' in refusal and 'REACH' in refusal, refusal)
    listed, turned = (0.6 / rest[mode][0] for mode in ('mode_pelvis_list', 'mode_pelvis_turn'))
    report.check('a 0.6 rad lean on the robot\'s left: a contact phase on its trochanter, ZMP 0, the free leg modes -36 dB, '
                 'the list at rest, listed %.1f units, turned %.1f' % (listed, turned),
                 swung.stage == 'contact' and swung.weighs == (0.0, 0.0, 1.0, 0.0, 0.0) and swung.zmp == acts.NONE
                 and swung.ms == 1550.0 and near(swung.targets['mode_pelvis_list'], listed)
                 and near(swung.targets['mode_pelvis_turn'], turned) and swung.targets['mode_axial_compression'] > 0.0
                 and near(swung.springs['mode_limb_lift'][0], rest['mode_limb_lift'][1] * 10.0 ** (-36.0 / 20.0))
                 and swung.springs['mode_pelvis_list'][0] == rest['mode_pelvis_list'][1], str(swung))


ROSTER = (test_the_suite_reads_as_written, test_the_maneuvers_read_as_written,
          test_a_patch_moves_the_robots_walk_by_its_changes, test_what_the_robot_cannot_do_is_refused_by_name,
          test_the_insert_is_every_patch_last, test_the_runway_reads_in_its_own_dialect,
          test_a_take_converts_to_a_modifier_the_robot_reads, test_the_side_lie_reads_and_is_refused_by_name)


def main(argv=None):
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
