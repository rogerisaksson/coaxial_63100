"""The coaxial board's heatsink, drawn and as a solid, on a board of its own parts."""
import sys

from tools.dev.focus import chosen
from views_kit import Report

#: The laminate's faces over the board's bare side, m, and the full height its fins go up to.
LAMINATE, SLOT = (0.0023, 0.0039), 0.015
MM = 1e-3


def _box(across, up, wide, long, low, high):
    """A box's eight corners, (over the bare side, across, up), m."""
    import numpy as np
    return np.array([(x, across + a * wide, up + b * long) for x in (low, high) for a in (-0.5, 0.5) for b in (-0.5, 0.5)])


def _board():
    """(the model `board_sink` is handed, its phases' terminals' corners, its supply's, its parts' points): the board's own parts
    (`board_parts`), each a box."""
    import numpy as np
    from tools.render import board_parts as b
    turn, top = np.linspace(0.0, 2.0 * np.pi, 180, endpoint=False), LAMINATE[1]
    laminate = np.concatenate([np.stack([np.full_like(turn, x), MM * r * np.cos(turn), MM * r * np.sin(turn)], 1) for x in LAMINATE for r in (b.BORE, b.RADIUS)])
    side, high = b.TERMINAL
    phases, supply = ([_box(MM * x, -MM * z, MM * side, MM * side, top, top + MM * high) for x, z in at] for at in (b.PHASES, b.SUPPLY))
    grid = np.linspace(-0.5, 0.5, 24)
    parts = [np.array([(top + MM * tall, MM * (x + p * wide), -MM * (z + q * long)) for p in grid for q in grid]) for x, z, wide, long, tall in b.rows()]
    corners = np.concatenate([laminate, *phases, *supply])
    return (corners, [((34, 36, 40), np.arange(len(laminate)).reshape(-1, 3))], 0, top), phases, supply, np.concatenate(parts)


def _off(points, corners):
    """The least of the `points`' (across, up) way to a terminal's box, m."""
    import numpy as np
    lo, hi = corners[:, 1:].min(axis=0), corners[:, 1:].max(axis=0)
    return float(np.hypot(*np.maximum(np.maximum(lo - points, points - hi), 0.0).T).min())


def test_the_sink_keeps_off_the_terminals_and_is_what_the_library_weighs(report):
    """The drawn metal, its blocks' too, CLEAR_M off every screw terminal, inside the rim, whole over the capacitors; the mass the
    library's."""
    import numpy as np
    from machine.body import mechatronics
    from tools.render import board_sink
    model, phases, supply, parts = _board()
    kept, _at, base, _phi, (bulk, face, skin) = board_sink.cut(SLOT, model, phases, parts)
    drawn = np.array([tri for tri, _ink in board_sink.laid(SLOT, model, phases, parts)[0]])
    points = drawn.reshape(-1, 3)[:, 1:]
    least = min(_off(points, q) for q in (*phases, *supply))
    report.check('the drawn metal keeps %.0f mm off every phase\'s and supply terminal' % (1e3 * board_sink.CLEAR_M),
                 least >= board_sink.CLEAR_M - 1e-9, '%.2f mm' % (1e3 * least))
    report.check('and a millimetre inside the rim, round the hole', float(np.hypot(*points.T).max()) < 0.049 and float(np.hypot(*points.T).min()) > 0.0055,
                 '%.1f to %.1f mm' % (1e3 * float(np.hypot(*points.T).min()), 1e3 * float(np.hypot(*points.T).max())))
    under = 1e3 * (base - LAMINATE[1])
    report.check('the plate lies whole over the capacitors, clear of them', abs(under - 3.2) < 0.05, '%.2f mm' % under)
    volume = abs(float(np.einsum('ij,ij->i', drawn[:, 0], np.cross(drawn[:, 1], drawn[:, 2])).sum()) / 6.0)
    kg = volume * float(mechatronics.materials()['aluminium_kg_m3'])
    said = float(mechatronics.library()['inverters']['coaxial_63100']['heatsink']['sink_mass_kg'])
    report.check('what is drawn is what is told: its bulk, its face and its skin', abs(volume / bulk - 1.0) < 1e-9
                 and abs(face - kept.sum() * board_sink.CELL_M ** 2) < 1e-12 and 5.0 * face < skin < 7.0 * face, '%.2f cm3, %.1f and %.0f cm2' % (1e6 * bulk, 1e4 * face, 1e4 * skin))
    report.check('and weighs what the library has to a twentieth', abs(kg / said - 1.0) < 0.05, '%.1f of %.1f g' % (1e3 * kg, 1e3 * said))


def test_its_solid_is_the_same_plate(report):
    """The CAD solid (`board_solid`): one piece as heavy as the drawn one, as far off what stands through it and the lugs on it, stood
    on blocks a glue's line off the parts under them."""
    import cadquery as cq
    from tools.render import board_parts, board_sink, board_solid
    model, phases, _supply, parts = _board()
    bulk, board = board_sink.cut(SLOT, model, phases, parts)[4][0], board_solid.board()
    lugs = [board_solid.lug(at)[0] for at in board_parts.PHASES] + [board_solid.lug(at, (1.0, 0.0))[0] for at in board_parts.SUPPLY]

    def least(a, b):
        """The least air from one of the board's pieces `a` to another, or to solids."""
        return float(cq.Compound.makeCompound(board[a].vals()).distance(cq.Compound.makeCompound(board[b].vals() if isinstance(b, str) else b)))
    clear, bare = 1e3 * board_sink.CLEAR_M - 1e-3, [v for lug in lugs for v in lug.vals()]
    air = {name: round(least('sink', name), 3) for name in ('terminals', 'coils', 'plugs')}
    air['lugs'], air['blocks to terminals'], air['blocks to lugs'] = least('sink', bare), least('blocks', 'terminals'), least('blocks', bare)
    report.check('the solid and its blocks keep 3 mm off every terminal, every lug on them, coil and plug', min(air.values()) >= clear, str(air))
    glue, gap = 1e3 * board_sink.GLUE_M, 1e3 * board_sink.AIR_M
    stood = [least('blocks', 'chips'), least('blocks', 'sink'), least('sink', 'capacitors')]
    report.check('it stands on its blocks, a glue\'s line under and over each, and touches no capacitor',
                 abs(stood[0] - glue) < 1e-3 and abs(stood[1] - glue) < 1e-3 and abs(stood[2] - gap) < 1e-3, str(stood))
    mass = 1e-9 * (board['sink'].val().Volume() + sum(v.Volume() for v in board['blocks'].vals()))
    report.check('one piece, as heavy as the drawn one to a twentieth', len(board['sink'].solids().vals()) == 1 and abs(mass / bulk - 1.0) < 0.05,
                 '%.2f of %.2f cm3' % (1e6 * mass, 1e6 * bulk))


ROSTER = (test_the_sink_keeps_off_the_terminals_and_is_what_the_library_weighs, test_its_solid_is_the_same_plate)


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    report = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(report)
    print('\n%d passed, %d failed, %d skipped' % (report.passed, report.failed, getattr(report, 'skipped', 0)))
    return 1 if report.failed else 0


if __name__ == '__main__':
    sys.exit(main())
