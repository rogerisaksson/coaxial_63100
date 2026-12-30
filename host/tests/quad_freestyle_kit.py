"""The quad's card over its airs: the floor kept, a line ending itself, a pass with no clause."""
import ast
import inspect
import math

#: The seeds an air is flown from, and a knock down as a figure begins, m/s: an impulse of the frame's mass by it, where
#: the line is lowest at speed and as the axis begins to go over.
FLOOR_SEEDS, KNOCK_M_S, KNOCKS = (1, 2, 3), 1.0, ('sprint', 'roll')
#: The rows that rise off the pad or come down onto it, the floor under them.
GROUNDED = ('idle', 'spool', 'punch', 'burn', 'descend', 'land')


def test_its_figures_keep_the_floor(report):
    """The card in every air from FLOOR_SEEDS on its instruments (`tools.sim.decked`), a process a flight: nothing
    struck and every flight landed; no point of the frame - a disc's rim as it is turned - under the floor's mark in
    a figure; and the same knocked KNOCK_M_S down at its lowest at speed and as a turn begins."""
    from machine.aircraft import quad, weather
    from tools.sim import decked
    plain = [('quad', air, seed) for air in weather.AIR for seed in FLOOR_SEEDS]
    hard = [('quad', 'gusty', seed, name, 1, KNOCK_M_S) for name in KNOCKS for seed in FLOOR_SEEDS[:2]]
    got = decked.flights(plain + hard)
    flown, knocked, mark = got[:len(plain)], got[len(plain):], quad.FLOOR_M
    bad = [(f['air'], f['seed'], f['hit'] or 'not landed') for f in got if f['hit'] or not f['landed']]
    report.check('%d flights in %d airs, %d of them knocked %.0f m/s down: nothing struck, every one landed'
                 % (len(got), len(weather.AIR), len(knocked), KNOCK_M_S), not bad, str(bad[:4]) if bad else 'all')

    def least(flights):
        return min((row['low'] for f in flights for row in f['rows'] if row['name'] not in GROUNDED), default=math.nan)
    report.check("no point of the frame under the floor's mark, %.2f m, in a figure, knocked down or not" % mark,
                 least(flown) >= mark and least(knocked) >= mark,
                 'the lowest %.3f m, %.3f m knocked' % (least(flown), least(knocked)))


def test_a_line_ends_itself(report):
    """A routine's card with a row that gives its own (`aerobatics.fly`): spent, a figure's row
    leaves for its flight's way down - not the card's first, nor on it the next flight's -; the
    line's row stays its own until it holds what it waits for."""
    from machine.aircraft import aerobatics

    def line(route, _now):
        if route.get('done'):
            route['holds'] = ('lapped',)
        return dict(aerobatics.HOVER, speed=2.0)

    card = (('idle', aerobatics.DOWN, 0.0, 0.0, 'fit'), ('hover', aerobatics.HOVER, 9.0, 0.0, ''),
            ('descend', aerobatics.OVER, 0.0, 0.0, 'held'),
            ('idle', aerobatics.DOWN, 0.0, 0.0, 'fit'), ('lift', aerobatics.HOVER, 9.0, 0.0, ''),
            ('lap', line, 0.0, 0.0, 'lapped'), ('descend', aerobatics.OVER, 0.0, 0.0, 'held'))
    went = []
    for row in (1, 2, 4, 5):
        route = dict(aerobatics.routine(card), row=row)
        went.append(aerobatics.fly(route, 1.0, ('spent',))[0])
        went.append(route['row'])
    report.check("spent: the first flight's hover to its own way down and no further from "
                 "there, the second's lift to the second's, the line's row its own",
                 went == ['descend', 2, 'descend', 2, 'descend', 6, 'lap', 5], str(went))
    route = dict(aerobatics.routine(card), row=5)
    first = aerobatics.fly(route, 1.0, ('fit',))
    route['done'] = True
    aerobatics.fly(route, 2.0, ('fit',))
    after = aerobatics.fly(route, 3.0, ('fit',))
    report.check('the line gives its row, and holding what it waits for it is left',
                 first[0] == 'lap' and first[1]['speed'] == 2.0 and after[0] == 'descend'
                 and route['row'] == 6,
                 '%s at %.1f m/s, then %s' % (first[0], first[1]['speed'], after[0]))


def test_a_pass_above_the_core_has_no_clause(report):
    """What makes a pass's payload above the core - a card's step and its figures' easing
    (`aircraft.aerobatics`), a line by its time (`aircraft.planned`, `aircraft.raced`), the lap's plan
    (`aircraft.course`), a row's kinematics (`aircraft.aerokin`), the action space (`aircraft.pull`) - holds no `if`, no conditional expression, no `while`,
    `match` or `try`, no `and` or `or`, no filter in a comprehension: a choice is a number of
    0 or 1. What lays a table once - a card's, the line's, a frame's size - is no pass."""
    from machine.aircraft import aerobatics, aerokin, course, planned, pull, raced

    once = ('sized', 'laid', '_way_down', '_upright', '_caught', '_off_pad', '_lapped', 'track', '_bows', '_crossed')
    clauses = (ast.If, ast.IfExp, ast.While, ast.Match, ast.Try, ast.BoolOp)
    found, counted = [], 0
    for module in (aerobatics, aerokin, course, planned, pull, raced):
        for node in ast.parse(inspect.getsource(module)).body:
            if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name not in once:
                counted += 1
                found += ['%s.%s' % (module.__name__.split('.')[-1], node.name)
                          for sub in ast.walk(node) if isinstance(sub, clauses)
                          or (isinstance(sub, ast.comprehension) and sub.ifs)]
    report.check('no clause in the %d functions of a pass above the core' % counted,
                 counted >= 30 and not found, ', '.join(found[:6]) or 'none')
