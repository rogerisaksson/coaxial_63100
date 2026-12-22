"""Freestyle figure, catch, card-routing, and branchless-pass checks for quad suites."""
import ast
import inspect
import math


def _figure_span(flight, first):
    """Return the consecutive flight spans starting at `first` (5 for cube-roll, 3 for flick/split-S)."""
    at = next((i for i, (name, _rows) in enumerate(flight) if name == first), None)
    if at is None:
        return []
    return flight[at:at + (5 if first == 'cube-roll' else 3)]


def check_freestyle_figures(report, flight, high, deck_h):
    """Verify Sbang/Juicy cube-roll, flick-rewind, and split-S figures snap half turns and catch level."""
    cube = _figure_span(flight, 'cube-roll')
    flick = _figure_span(flight, 'flick')
    split = _figure_span(flight, 'split-roll')
    cube_ends = [rows[-1]['tilt'] for _name, rows in cube]
    cube_ok = (len(cube_ends) == 5 and cube_ends[0] >= 170.0 and cube_ends[1] <= 10.0
               and cube_ends[2] >= 170.0 and cube_ends[3] <= 10.0 and cube_ends[4] <= 5.0
               and abs(cube[4][1][-1]['h'] - high) <= 0.15)
    flick_ok = (len(flick) == 3 and flick[0][1][-1]['tilt'] >= 170.0 and flick[1][1][-1]['tilt'] <= 10.0
                and flick[2][1][-1]['tilt'] <= 5.0 and abs(flick[2][1][-1]['h'] - high) <= 0.15
                and min(r['h'] for _name, rows in flick for r in rows) >= high - 0.1)
    split_ok = (len(split) == 3 and split[0][1][-1]['tilt'] >= 170.0
                and split[2][1][-1]['tilt'] <= 5.0 and abs(split[2][1][-1]['h'] - deck_h) <= 0.15)
    report.check('Rubik cube, flick-rewind, and split-S snap half turns and catch level',
                 cube_ok and flick_ok and split_ok,
                 'cube ends %s, flick ok %s, split-S ok %s (deck %.2f m)'
                 % ([round(v, 1) for v in cube_ends], flick_ok, split_ok, deck_h))


def check_routine_catches(report, got, high, deck_h):
    """Verify every inverted freestyle figure in `aerobatics.CARD` catches level over the spot at target height."""
    targets = [high] * 4 + [deck_h]
    for name, catch, mark in zip(('flick', 'cube-roll', 'roll', 'flip', 'split-s'), got['catch'], targets):
        over = got[name][0]
        off_spot = math.hypot(float(catch[4]['at'][0]), float(catch[4]['at'][2]))
        report.check("the %s: over the quad's back, caught level over its spot at %.1f m" % (name, mark),
                     max(over[1]) > 170.0 and catch[1][-1] < 2.0 and max(catch[1]) < 60.0
                     and abs(catch[4]['h'] - mark) < 0.05 and off_spot < 0.3,
                     '%.0f deg off at the most; catch peak %.1f, end %.1f off, %.2f m up, %.2f m from the quad\'s spot'
                     % (max(over[1]), max(catch[1]), catch[1][-1], catch[4]['h'], off_spot))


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
    (`aircraft.aerobatics`), the lap's plan (`aircraft.course`), a row's kinematics (`aircraft.aerokin`),
    the action space (`aircraft.pull`) - holds no `if`, no conditional expression, no `while`,
    `match` or `try`, no `and` or `or`, no filter in a comprehension: a choice is a number of
    0 or 1. What lays a table once - a card's, the line's, a frame's size - is no pass."""
    from machine.aircraft import aerobatics, aerokin, course, pull

    once = ('sized', 'laid', '_way_down', 'track')
    clauses = (ast.If, ast.IfExp, ast.While, ast.Match, ast.Try, ast.BoolOp)
    found, counted = [], 0
    for module in (aerobatics, aerokin, course, pull):
        for node in ast.parse(inspect.getsource(module)).body:
            if isinstance(node, (ast.FunctionDef, ast.ClassDef)) and node.name not in once:
                counted += 1
                found += ['%s.%s' % (module.__name__.split('.')[-1], node.name)
                          for sub in ast.walk(node) if isinstance(sub, clauses)
                          or (isinstance(sub, ast.comprehension) and sub.ifs)]
    report.check('no clause in the %d functions of a pass above the core' % counted,
                 counted >= 30 and not found, ', '.join(found[:6]) or 'none')
