"""The robot's build as sketched: a joint's mount holds its loads, turns its travel and keeps its hose."""
import sys
from typing import Any

from tools.dev.focus import chosen
from views_built_kit import _told
from views_kit import Report


def _check_prints(report, label, names_expr, rows_expr):
    """Verify every piece in `names_expr` closes its shell, hangs <= NOISE_CM2 and fits on plates (`rows_expr`)."""
    got: Any = _told('from tools.render import prints as p, solids as s; names = %s; '
                     'told = {n: s.told(n) for n in names}; '
                     'print(json.dumps({"n": len(names), "noise": s.NOISE_CM2, "told": told, '
                     '"fit": p.fitted(%s)}))' % (names_expr, rows_expr))
    told = got.get('told') or {}
    noise = got.get('noise', 0.0)
    over = {n: row['over'] for n, row in told.items() if row['over'] > noise}
    open_ = {n: row['shell'] for n, row in told.items() if row['shell'] >= 0.9}
    report.check('every %s print stands on its bed within 45 degrees and closes its shell' % label,
                 'failed' not in got and len(told) == got.get('n', -1) and not over and not open_,
                 got.get('failed') or {'over': over, 'open': open_})
    fit: Any = got.get('fit') or {'over': ['none told']}
    report.check('every %s print fits within the printer plates' % label,
                 fit.get('over') == [] and fit.get('pieces', 0) > 0, fit)


def test_the_shoulder_holds_turns_and_keeps_its_coil(report):
    """The coaxial shoulder (`tools.render.shoulder_mount`, `shoulder_laid`): loads at margin, clearance, bus coil,
    human pitch travel, pectoral abduction past T (`shoulder_checked`), front/back clasps, bus and arm guards."""
    from coaxial.graphics import likeness
    got: Any = _told('from coaxial.graphics import likeness; '
                     'from tools.render import arm_worn as a, robot_built as b, shoulder_hosed as h, '
                     'shoulder_mount as s, shoulder_checked as r; '
                     'print(json.dumps({"mount": s.checked(), "raised": r.checked(), "bus": h.checked(), '
                     '"capped": {"crossing": a.capped()} if likeness.FOUND else None, '
                     '"clasp": b.clasped() if likeness.FOUND else None, '
                     '"tpose": b.t_posed() if likeness.FOUND else None}))')
    told: Any = got.get('mount') or got
    report.check("every member holds the shoulder's loads at the margin", (told.get('held') or 0.0) >= 1.0,
                 got.get('failed') or told.get('held'))
    report.check('what turns keeps a millimetre off what stays through the travel, and crosses none of it hanging',
                 (told.get('air') or 0.0) >= 1.0 and told.get('crossing') == 0, (told.get('air'), told.get('crossing')))
    bend, own = told.get('bend') or (0.0, 1.0)
    report.check("the coil bends no tighter than the hose's own least radius and crosses no part at five turns",
                 bend >= own and told.get('coil') == 0, (told.get('bend'), told.get('coil')))
    (lo, hi), (back, ahead) = told.get('travel') or (0.0, 0.0), told.get('asked') or (-1.0, 1.0)
    report.check("the travel takes a human's swing back, and the farthest the robot swung an arm ahead short of a fall",
                 lo <= back and hi >= ahead, (told.get('travel'), told.get('asked')))
    raised: Any = got.get('raised') or {}
    report.check("the abduction holds at the margin, clears what stays, and never crosses across its travel",
                 (raised.get('held') or 0.0) >= 1.0 and (raised.get('air') or 0.0) >= 1.0
                 and raised.get('crossing') == 0,
                 got.get('failed') or (raised.get('held'), raised.get('air'), raised.get('crossing')))
    bend, own = raised.get('bend') or (0.0, 1.0)
    report.check("the arm rises past a T on its abduction, the bus's span across it no tighter than the hose's own",
                 (raised.get('reaches') or 0.0) >= 90.0 and bend >= own, (raised.get('reaches'), raised.get('bend')))
    bus: Any = got.get('bus') or {}
    (bend, own), (free, most) = bus.get('bend') or (0.0, 1.0), bus.get('free') or (1.0, 0.0)
    report.check("the bus's hoses through the shoulder bend no tighter than their own, held, a millimetre off what "
                 "turns by them", bend >= own and free <= most and (bus.get('air') or 0.0) >= 1.0, got.get('failed') or bus)
    if not likeness.FOUND:                               # the guards are laid on the figure's body beside the tree
        report.skip("the arm's guards cross nothing of the shoulder's mount", 'no likeness beside the tree')
        return
    capped: Any = got.get('capped') or {}
    report.check("the arm's guards cross nothing of the shoulder's mount", capped.get('crossing') == 0, capped)
    clasp: Any = got.get('clasp') or {}
    report.check('turning the shoulders ahead or back and drawing the pectoral drives brings the hands together cleanly',
                 bool(clasp.get('in_travel')) and clasp.get('front_gap', 9.0) <= 2.0
                 and clasp.get('back_gap', 9.0) <= 2.0 and clasp.get('front_lap', 9.0) <= 5.0
                 and clasp.get('back_lap', 9.0) <= 5.0 and clasp.get('crossing') == 0, clasp)
    tpose: Any = got.get('tpose') or {}
    report.check('T-pose aligns upper arm, elbow and coaxial hand horizontal within 15 mm with zero pectoral crossing',
                 tpose.get('dy', 9.0) < 0.002 and tpose.get('hand_dy', 9.0) < 0.015
                 and tpose.get('hand_x', 0.0) > 0.70 and tpose.get('pec_cross') == 0, tpose)


def test_the_neck_holds_clears_and_keeps_its_hose(report):
    """The coaxial build's neck and head as sketched (`tools.render.neck_mount`, sized by `neck_laid`; their
    motors' leads `neck_hosed`): every member holds the neck's and the head's loads at the margin by its hand
    checks - the two hubs' screws, the yoke's carbon plate, its crown's floor, the shoe under the head's thrust,
    the three bands' screws and the spine's foot among them; what nods keeps a millimetre off what stays through
    the neck's travel and crosses none of it upright; the hose that takes the head's motor's leads across the
    neck's joint bends no tighter than its own least radius, hung through that travel and where it is laid still;
    hung, it keeps a millimetre off the mount's parts, laid, no stretch of it lies free longer than a hose may, and
    it, the neck's leads' sleeve and their pipes cross no part; and what nods or turns keeps a printed wall inside
    the likeness's head's outer skin - the skin turned through the head's travel past what does not turn with it -,
    with no likeness beside the tree there is no skin to keep inside."""
    told: Any = _told('from tools.render import knee_loads as k, neck_hosed as h, neck_mount as n; '
                      'print(json.dumps({"mount": n.checked(), "hose": h.checked(), "wall": k.WALL}))')
    mount, hose = told.get('mount') or {}, told.get('hose') or {}
    report.check("every member holds the neck's and the head's loads at the margin", (mount.get('held') or 0.0) >= 1.0,
                 told.get('failed') or mount.get('held'))
    report.check('what nods keeps a millimetre off what stays through the travel, and crosses none of it upright',
                 (mount.get('air') or 0.0) >= 1.0 and mount.get('crossing') == 0, (mount.get('air'), mount.get('crossing')))
    bend, own = hose.get('bend') or (0.0, 1.0)
    report.check("the hose across the neck's joint bends no tighter than its own least radius, hung and laid",
                 bend >= own and (hose.get('laid') or 0.0) >= own, (hose.get('bend'), hose.get('laid')))
    free, most = hose.get('free') or (1.0, 0.0)
    report.check('hung, the hose keeps a millimetre clear; laid, no stretch lies free too long; nothing crosses',
                 (hose.get('air') or 0.0) >= 1.0 and free <= most and hose.get('crossing') == 0,
                 (hose.get('air'), hose.get('free'), hose.get('crossing')))
    if mount.get('skin') is None or hose.get('skin') is None:     # the skin is the likeness's, beside the tree
        report.skip("what nods or turns keeps a printed wall inside the head's outer skin", 'no likeness beside the tree')
        return
    report.check("what nods or turns keeps a printed wall inside the head's outer skin",
                 min(list(mount['skin']) + [hose['skin']]) >= told.get('wall', 1e9), (mount['skin'], hose['skin']))


def test_a_mount_is_sized_for_what_it_bore_not_for_a_peak(report):
    """The rule the sketches' loads are read by (`tools.sim.legload.table`, `knee_loads.MEASURED`), on rows made
    up: a load counts by its mean over MEAN_S on end - a steady one in full, a blow of a millisecond by its
    impulse, never by its peak -; a joint that kept for KEPT_S more than the robot's weight at its limb's far end
    explains is wedged, and nothing it bore in that scenario counts, whichever of its six told; what a fall
    loaded it with is told apart, and so is the highest peak of the scenarios it stood."""
    import numpy as np
    from tools.sim import legload as ll, legload_borne as lb
    t = np.arange(0.0, 3.0, 0.001)
    v = np.zeros((len(t), 6))
    v[:, 0], v[1500, 1] = 100.0, 2000.0  # a steady 100 N; a 2000 N blow of a millisecond: 2 N s
    mean, kept = lb.over(t, v, ll.MEAN_S, np.mean), lb.over(t, v, ll.KEPT_S, np.min)
    report.check('a steady load counts in full, a blow of a millisecond by its impulse, and is not kept',
                 abs(mean[0] - 100.0) < 1e-9 and abs(mean[1] - 2.0 / (ll.MEAN_S + 0.001)) < 1.0 and kept[1] == 0.0
                 and abs(kept[0] - 100.0) < 1e-9, (mean[:2].round(1).tolist(), kept[:2].tolist()))

    def row(name, stood, mean, kept, most):
        joint = {'force': most[:3], 'moment': most[3:], 'mean': mean, 'kept': kept, 'reach': 0.4, 'at': [1.0] * 6,
                 'lasted': [0.01] * 6, 'crash': most, 'pinned': kept}
        return dict({'name': name, 'stood': stood, 'weight': 280.0}, **{j: joint for j in ll.OUTER})
    walked = [50.0, 300.0, 40.0, 60.0, 5.0, 20.0]
    rows = [row('walk', True, walked, [10.0, 250.0, 5.0, 5.0, 1.0, 2.0], [80.0, 600.0, 70.0, 90.0, 9.0, 40.0]),
            row('wedge', True, [900.0, 100.0, 50.0, 30.0, 5.0, 300.0], [10.0, 20.0, 5.0, 5.0, 1.0, 200.0], [1000.0] * 6),
            row('fall', False, [500.0] * 6, [0.0] * 6, [3000.0] * 6)]
    got: Any = ll.table(rows)['elbow']
    report.check('a wedged joint counts for nothing in its scenario, whichever of its six told',
                 got['mean'] == walked and got['in'] == ['walk'] * 6 and [w[:2] for w in got['wedged']] == [[5, 'wedge']],
                 (got['mean'], got['wedged']))
    report.check("a fall's loads, its crash and the highest peak stood through are told apart from what a mount is sized for",
                 got['fell'] == [3000.0] * 6 and got['spike'][1][:2] == [600.0, 'walk'] and got['crash'] == [3000.0] * 6
                 and got['fallen'] == ['fall'] * 6, (got['fell'], got['spike'][1], got['crash']))


def test_the_trunk_reaches_its_travel_and_prints_standing(report):
    """The coaxial build's trunk as first drafted (`tools.render.trunk_laid`, `trunk_clamped`): the calf's drive
    pair on the chest over one cardan joint low by the hips, a rod each down to the pelvis's pins. The pair
    reaches every pose of the build's own travel - its roll's ends with its pitch's - with no rod pulling nearer
    its crank's dead centre than the layout holds; a rod's crosses, forks and swivel (`trunk_rods`) hold the most
    a rod is asked, and the chest's carbon yokes (`trunk_yokes`) the most the cross pushes them with; each of its
    solid printed parts stands on its bed with nothing hung over it, and all its prints fit a plate; the legs' trunks
    keep clear; and its guards - the page's cups, sternum, belly slats and back (`trunk_worn`) - are laid, cross
    nothing the chest carries and keep clear: with no likeness beside the tree there is no figure to lay them on."""
    told: Any = _told('from tools.render import prints as p, solids as s, trunk_laid as t, trunk_rods as r, '
                      'trunk_yokes as y; got = list(t.reached().values()); '
                      'print(json.dumps({"reached": [v is not None for v in got], "least": t.LEVER, '
                      '"lever": min([v["lever"] for v in got if v] or [0.0]), "held": r.held(), "yokes": y.held(), '
                      '"hung": s.hung(s.TRUNK), "noise": s.NOISE_CM2, "fit": p.fitted(p.trunk())}))')
    reached = told.get('reached') or [False]
    report.check("the pair reaches every pose of the build's travel, no rod nearer its crank's dead centre than held",
                 all(reached) and (told.get('lever') or 0.0) >= told.get('least', 1.0) - 1e-9,
                 told.get('failed') or (sum(reached), len(reached), told.get('lever')))
    held = told.get('held') or {'none told': 0.0}
    report.check("a rod's crosses, forks and swivel hold the most a rod is asked", min(held.values()) >= 1.0, held)
    yokes = told.get('yokes') or {'none told': 0.0}
    report.check("the chest's carbon yokes hold the most the cross pushes them with", min(yokes.values()) >= 1.0, yokes)
    hung = told.get('hung') or {'none told': 1e9}
    report.check("each of the trunk's solid prints stands on its bed with nothing hung over it",
                 max(hung.values()) <= told.get('noise', 0.0), hung)
    fit: Any = told.get('fit') or {'over': ['none told']}
    report.check("the trunk's prints fit a plate", fit['over'] == [] and fit.get('pieces', 0) > 0, fit)
    bus: Any = _told('from tools.render import trunk_worn as w; print(json.dumps(w.cleared()))')
    report.check("the legs' trunks and the guards keep clear", bus.get('held') is True, bus.get('failed') or bus)
    from coaxial.graphics import likeness
    if not likeness.FOUND:                               # the guards are laid on the figure's body beside the tree
        report.skip("the trunk's guards are laid and cross nothing the chest carries", 'no likeness beside the tree')
        return
    worn: Any = _told('from tools.render import trunk_worn as w; '
                      'print(json.dumps({"laid": len(w.guards()), "crossing": w.crossing()}))')
    report.check("the trunk's guards are laid and cross nothing the chest carries",
                 (worn.get('laid') or 0) > 0 and worn.get('crossing') == 0, worn)


def test_every_limb_print_stands_and_fits_a_plate(report):
    """Every printed PAHT-CF piece of the legs (`solids.STANDING`) closes its shell, stands <=45 deg and fits plates."""
    _check_prints(report, 'leg', 's.STANDING', 'p.PIECES')


def test_every_upper_print_stands_and_fits_a_plate(report):
    """Every printed PAHT-CF piece of the arms, shoulders, neck and bay (`solids.UPPER`) stands <=45 deg and fits plates."""
    _check_prints(report, 'upper-body', 's.UPPER', 'p.upper_printed.rows()')


def test_every_print_down_the_back_stands_and_fits_a_plate(report):
    """The plates and the blades down the back (`solids.BACK`), each on its foot, stand <=45 deg and fit plates."""
    _check_prints(report, 'back', 's.BACK', 'p.back()')


def test_the_build_wears_symbolic_parts_clothes_and_neck_skin(report):
    """Robot 2.0 keeps Robot 1.0 shoes, seat nets, sleeves and C1 neck skin."""
    g: Any = _told('from tools.render import robot_worn as w; print(json.dumps(w.checked()))')
    report.check('neck skin, shoes, seat nets, sleeves and dress hold', bool(g.get('ok')), g.get('failed') or g)


def test_a_guard_lies_on_what_it_covers(report):
    """The built robot standing, each of its guards against its mechanism (`tools.render.stood.worn`): none crosses it, its own
    limb's or another's; and the name's plate lies behind the boards' bay, level with the plates either side of it."""
    got: Any = _told('from tools.render import stood as s; print(json.dumps(s.worn()))')
    report.check('no guard crosses the mechanism as the robot stands', (got.get('laid') or 0) >= 9 and got.get('crossed') == {},
                 got.get('failed') or got)
    report.check("the name's plate stands within 35 mm behind what it covers", 0.0 < (got.get('behind') or 0.0) < 0.035,
                 got.get('failed') or got.get('behind'))


ROSTER = (test_the_shoulder_holds_turns_and_keeps_its_coil,
          test_a_guard_lies_on_what_it_covers,
          test_the_neck_holds_clears_and_keeps_its_hose,
          test_a_mount_is_sized_for_what_it_bore_not_for_a_peak,
          test_the_trunk_reaches_its_travel_and_prints_standing,
          test_every_limb_print_stands_and_fits_a_plate,
          test_every_upper_print_stands_and_fits_a_plate,
          test_every_print_down_the_back_stands_and_fits_a_plate,
          test_the_build_wears_symbolic_parts_clothes_and_neck_skin)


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
