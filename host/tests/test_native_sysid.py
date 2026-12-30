#!/usr/bin/env python3
"""Identification on native:// boards: one drive by its own loop, the robot's boards on five buses.

On STM32H753 boards: a single drive swung by its own board loop (`coaxial.control.identify`) and the full
humanoid tree campaign, a board a drive, across all five extremity buses (`machine.identify.sysid`,
`machine.identify.identified`, `World.wire_native`)."""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from tools.dev.job_limit import watchdog
from gynoid_kit import Report

#: The limb's world and the board on it; the campaign, s; each parameter within this of the
#: world's: over seven campaigns the hip read J 1.87 to 2.39e-4 for 2.13e-4, gravity 0.339 to
#: 0.355 for 0.327 N m, b 1.35 to 1.42e-3 for 1.19e-3 (identification.md).
PORT, UNIT, SECONDS = 'native://?nodes=1&world=humanoid_leg', 1, 16.0
WITHIN = {'J': 0.15, 'gravity': 0.15, 'b': 0.30}
#: The suite's time, s: the board's library built, 11 s to open, single-drive + a board a drive tree campaign.
GCOV = bool(os.environ.get('COAXIAL_GCOV'))
SUITE_S = 240
#: Full-tree native:// campaign duration (s), row stride, drive tolerances and residual ceiling.
TREE_SECONDS = 6.0 if GCOV else 24.0
TREE_EVERY = 10
TREE_FRICTION, TREE_VISCOUS, TREE_RESIDUAL = 0.15, 0.20, 1.5
TREE_ARMATURES = ('knee', 'ankle', 'elbow')


def test_the_hips_drive_is_read_off_its_board(report):
    """The hip's board commissioned as its motor (the profile's drive part), its campaign on the
    world's leg: J, b and the gravity within WITHIN of the world's, the torque left over under a
    third of it."""
    from coaxial import EMULATED, Coaxial63100
    from coaxial.control import identify
    from coaxial.devices.drive import PROFILES
    from tools.cores import native
    rig = Coaxial63100(port=PORT, unit=UNIT, execution_mode=EMULATED).open()
    try:
        node = native.limb_for(PORT).world.spec['nodes'][UNIT - 1]
        with open(os.path.join(PROFILES, node['motor'] + '.json'), encoding='utf-8') as f:
            profile = json.load(f)
        rig.drive.configure(**profile['drive'])
        load, model = node['load'], profile['model']
        got = identify.fitted(identify.campaign(rig, SECONDS), load['gear'])
    finally:
        rig.close()
    world = {'J': model['j'] + load['inertia'] / load['gear'] ** 2, 'b': model['b'] + load['damping'] / load['gear'] ** 2,
             'gravity': load['mass'] * 9.81 * load['arm'] / load['gear']}
    for name, tol in WITHIN.items():
        report.check('%s %.3e for the world\'s %.3e, within %.0f %%' % (name, got[name], world[name], 100 * tol),
                     abs(got[name] - world[name]) <= tol * abs(world[name]))
    report.check('the torque left over %.4f of %.4f N m rms, under a third' % (got['residual'], got['rms']),
                 got['residual'] < got['rms'] / 3.0, 'f %.2e offset %.2e, %d rows by gaps' % (got['f'], got['offset'], got['gaps']))


def test_the_trees_campaign_on_native_boards(report):
    """The full tree campaign, a board a drive, on emulated native:// STM32H753 boards across five extremity
    buses (`World.wire_native()`): zero comm errors, faults or overruns across all Modbus RTU frames;
    every drive's Coulomb friction, viscous damping, identifiable armatures and trusted base
    parameters read back cleanly; `identified.correction` lays back a strictly realizable model."""
    import numpy as np
    from machine.body import mjcf
    from machine.body.drives import kind
    from machine.identify import campaign, identified, sysid
    from machine.stack import rounds, wbc
    from machine.world import physics

    was_stand = mjcf.STAND
    mjcf.STAND = 1.0
    try:
        body = wbc.Body(identified=False)
        lay = sysid.laid(body)
        world = physics.World()
        world.wire_native()
        try:
            world.reset(campaign.pose(), where=(0.0, mjcf.STAND_M, 0.0))
            ref = campaign.setpoints(world, TREE_SECONDS, np.random.default_rng(1))
            ys, taus, touched = campaign.excite(world, ref)
            st = world.native_body.stats()
            model = world.model
        finally:
            world.close()
    finally:
        mjcf.STAND = was_stand

    steps = len(ys) - 1
    # Every board has its turn each pass, round its limb at the bus's rate: told and answering in one FC23.
    n = len(rounds.DRIVEN)
    report.check('native:// drives all %d boards across 5 buses with zero comm errors, faults or overruns' % n,
                 st['boards'] == n and st['buses'] == 5 and st['frames'] == steps * n
                 and st['comm_errors'] == 0 and st['armed'] == n and st['faults'] == 0
                 and st['overruns'] == 0 and touched == 0,
                 '%d frames, %d errs, %d armed, %d faults, %d overruns, %d touched, max NTC %.1f C'
                 % (st['frames'], st['comm_errors'], st['armed'], st['faults'], st['overruns'],
                    touched, st['max_ntc_c']))
    Y, tau = sysid.rows(lay, body, ys, taus, physics.STEP_S, TREE_EVERY)
    if GCOV:
        deltas = identified.correction(lay, body, Y, tau)
        fresh = wbc.Body(identified=False)
        identified.correct(fresh, deltas)
        links = identified.links_of(lay, fresh.m, sysid.truth(lay, fresh.m))
        report.check('gcov short campaign lays back a strictly realizable body model',
                     all(row[5] for row in links))
        return
    base = sysid.base(lay, Y)
    got = sysid.identify(base, Y, tau)
    true = sysid.projected(base, sysid.truth(lay, model))
    names = got['names']
    report.check('%d base parameters of %d columns, condition %.1e' % (
        len(base['ind']), len(lay['names']), got['condition']),
        got['condition'] > 1e-6)
    off = {}
    for p, tol in (('f', TREE_FRICTION), ('b', TREE_VISCOUS)):
        for k, name in [(k, name) for k, name in enumerate(names) if name.endswith('.' + p)]:
            err = abs(got['theta'][k] - true[k]) / (max(abs(true[k]), TREE_VISCOUS) if p == 'f' else 1.0)
            if err > tol:
                off[name] = '%.3f for %.3f' % (got['theta'][k], true[k])
    report.check('every drive\'s Coulomb friction within %.0f %% on native:// boards' % (100 * TREE_FRICTION),
                 not [n for n in off if n.endswith('.f')],
                 '; '.join('%s %s' % kv for kv in off.items() if kv[0].endswith('.f')))
    report.check('every drive\'s viscous friction within %.2f N m s/rad on native:// boards' % TREE_VISCOUS,
                 not [n for n in off if n.endswith('.b')],
                 '; '.join('%s %s' % kv for kv in off.items() if kv[0].endswith('.b')))
    arm = {name: abs(got['theta'][k] - true[k]) / abs(true[k]) for k, name in enumerate(names)
           if name.endswith('.J') and kind(name[:-2]) in TREE_ARMATURES}
    report.check('identifiable armatures within %.0f %% on native:// boards' % (100 * TREE_FRICTION),
                 bool(arm) and max(arm.values()) < TREE_FRICTION,
                 'worst %.1f %%' % (100 * max(arm.values())))
    report.check('every drive\'s residual under %.1f N m on native:// boards' % TREE_RESIDUAL,
                 got['residual'].max() < TREE_RESIDUAL,
                 'worst %.2f N m, mean %.3f N m' % (got['residual'].max(), got['residual'].mean()))
    rel = np.abs(got['theta'] - true) / np.maximum(np.abs(true), 1e-9)
    tr = got['trusted']
    report.check('of %d trusted base parameters, two in three within 20 %%' % int(tr.sum()),
                 int((rel[tr] < 0.2).sum()) >= 2.0 * int(tr.sum()) / 3.0,
                 '%d within 5 %%, %d within 20 %%' % (int((rel[tr] < 0.05).sum()), int((rel[tr] < 0.2).sum())))
    deltas = identified.correction(lay, body, Y, tau)
    fresh = wbc.Body(identified=False)
    identified.correct(fresh, deltas)
    links = identified.links_of(lay, fresh.m, sysid.truth(lay, fresh.m))
    report.check('identified.correction on native:// boards lays back a strictly realizable body model',
                 all(row[5] for row in links))


ROSTER = (test_the_hips_drive_is_read_off_its_board, test_the_trees_campaign_on_native_boards)


def main(argv=None):
    from tools.cores.build import find_cc
    report = Report()
    if find_cc() is None:
        print('no C compiler: the board layer cannot be built for this host')
        print('\n0 passed, 0 failed')
        return 0
    watchdog(SUITE_S)
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed' % (report.passed, report.failed))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
