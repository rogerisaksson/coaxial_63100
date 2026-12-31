"""The heliquad's solids: built, weighed against its plant, held still, drawn on its page."""
import argparse
import re
import sys

from tools.dev.focus import chosen
from views_kit import Report, run_view

#: How near the solids' mass and their inertia are to what the plant flies, shares.
KG, KG_M2 = 0.02, 0.05
#: How much of the way round a bearing its seat stands at the least, a share: what is left is the slot its lever swings in.
SEATED = 0.85
#: The page's picture: its cells, and the least of them the craft fills in each layer.
WIDE, HIGH, FILLS = 96, 40, 60
#: The escapes a terminal's text is drawn with.
ESCAPES = re.compile(r'\x1b\[[0-9;?]*[a-zA-Z]')


def test_its_parts_are_built_once_and_kept(report):
    """What the page's strip makes: each part told as it comes, nothing left to make after, and nothing made twice."""
    from coaxial.graphics import heliquad
    told = []
    heliquad.warm_meshes(lambda share, what: told.append((share, what)))
    report.check('every part is kept', heliquad.meshes_current(), str(told[-1:]))
    report.check('each told as it came, the last at the whole', told == sorted(told) and (not told or told[-1][0] == 1.0), str(told))
    told.clear()
    heliquad.warm_meshes(lambda share, what: told.append((share, what)))
    report.check('and none is made twice', told == [], str(told))


def test_what_is_built_weighs_what_is_flown(report):
    """The solids by their materials and the bought parts by their makers, against the rigid body the plant flies."""
    from machine.aircraft.heliquad import airframe
    from tools.render import heliquad_weighed
    kg, middle, inertia = heliquad_weighed.weighed()
    report.check('it weighs what it flies at', abs(kg / airframe.MASS_KG - 1.0) < KG, '%.2f kg of %.2f' % (kg, airframe.MASS_KG))
    apart = [abs(a / b - 1.0) for a, b in zip(inertia, airframe.INERTIA)]
    report.check('and turns as it flies', max(apart) < KG_M2, '%s kg m^2 of %s' % ([round(v, 3) for v in inertia], list(airframe.INERTIA)))
    report.check('its middle is over its middle', abs(middle[0]) < 0.003 and abs(middle[2]) < 0.012, '%.0f mm aside, %.0f ahead' % (1e3 * middle[0], 1e3 * middle[2]))


def test_it_holds_still(report):
    """No part in another at rest or at the ends of its ways, no print that hangs, no bare pole by another's, a frame that bears its rotors (`tools.render.heliquad_held`)."""
    from tools.render import heliquad_held
    for name in heliquad_held.CHECKS:
        wrong = heliquad_held.faults(checks=(name,))
        report.check('%s: nothing found wrong' % name, wrong == [], '; '.join(wrong)[:300])


def test_no_part_is_lost_as_its_pieces_are_joined(report):
    """The housings' unions and cuts by their volumes (`tools.render.summed`), made anew: with a ramp that ended on its tower's own round the kernel left the tower out, and called what was left a valid solid."""
    from tools.render import heliquad_housing as housing, summed
    lost = summed.lost(lambda: (housing._whole.__wrapped__(), housing.cowl.__wrapped__(), housing.lid.__wrapped__()))
    report.check('every union and cut of a housing adds up', lost == [], '; '.join(lost)[:300])
    seat = housing.TOWER[1] - 0.5 * housing.BEARING[1]
    ring = housing.on(seat - 0.5).circle(housing.BEARING[0] + 2.0).circle(housing.BEARING[0] + 0.5).extrude(1.0)
    held = sum(v.Volume() for v in housing.cowl().intersect(ring).solids().vals()) / ring.val().Volume()
    report.check("and the shaft's upper bearing has its seat round it", held > SEATED, '%.0f %% of the way round' % (100.0 * held))


def test_no_finite_element_is_run_before_every_part_is_a_closed_solid(report):
    """With one body that is open the frame is not solved, and the held check says so; the frame's own elements are not so much as laid."""
    from tools.render import heliquad_frame, heliquad_held
    was, laid = (heliquad_held._closed, heliquad_frame.laid), []
    heliquad_held._closed, heliquad_frame.laid = lambda: ['refused: body 0 of a plate is open'], lambda *_a, **_k: laid.append(1)
    try:
        said = heliquad_held.bearing()
    finally:
        heliquad_held._closed, heliquad_frame.laid = was
    report.check('one open body stops the finite elements', len(said) == 1 and 'no finite elements are run' in said[0] and not laid, str(said))


def _small_off():
    """[how far the box round the front page's few faces is from that round the solids they are told of, m], a side each."""
    import numpy as np
    from coaxial.graphics import told_rows
    from machine.aircraft import heliquad_small_rows
    from tools.render import heliquad_small, heliquad_solid
    solids = np.concatenate([row[3] for row in heliquad_solid.told() if row[1] in heliquad_small.SEEN])
    few = np.concatenate([corners for _name, _ink, corners, _faces in told_rows.parts(heliquad_small_rows)])
    return [float(abs(v)) for side in (np.min, np.max) for v in side(few, axis=0) - side(solids, axis=0)]


def test_its_page_draws_it(report):
    """The craft in every layer of the drawing, its page by itself and by the menu's choice for two frames, the front page's own small picture of it."""
    import numpy as np
    from coaxial.graphics import heliquad
    from terminal import loader, menu_hover
    from tools.render import heliquad_small
    pose, rotors = {'turn': np.eye(3), 'at': np.array([0.0, 1.0, 0.0])}, [(0.3 * k, 1.0, 40.0, 40.0) for k in range(4)]
    for see in ('shell', 'sheer', 'frame', 'pack', 'bare'):
        lines = heliquad.render(pose, rotors, WIDE, HIGH, see=see, world=False)
        drawn = sum(0x2800 < ord(c) <= 0x28FF for line in lines for c in ESCAPES.sub('', line))
        report.check('the layer %s shows it' % see, drawn > FILLS, '%d cells' % drawn)
    done = run_view('show_heliquad.py')
    report.check('show_heliquad.py exits 0 simulated', done.returncode == 0, (done.stdout + done.stderr)[-300:])
    page, name = loader.by_name('heliquad')
    got = loader.run_page(page, name, argparse.Namespace(port='COM4', simulated=True, frames=2))
    report.check("the menu's choice of a quad runs it for two frames and answers 0", got == 0, 'answered %r' % (got,))
    report.check('its parts kept, the menu draws it ahead', not menu_hover.unmade('coaxial.graphics.heliquad'), '')
    off = _small_off()
    report.check("the front page's few faces stand where its solids do (tools/render/heliquad_small.py --write)", max(off) < 1e-3 * heliquad_small.CELL_MM, '%.1f mm at the most' % (1e3 * max(off)))


ROSTER = (test_its_parts_are_built_once_and_kept, test_what_is_built_weighs_what_is_flown, test_it_holds_still, test_no_part_is_lost_as_its_pieces_are_joined,
          test_no_finite_element_is_run_before_every_part_is_a_closed_solid,
          test_its_page_draws_it)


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
