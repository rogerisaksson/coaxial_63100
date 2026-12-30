"""The crafts told what to fly (`repertoire`): their words, where each takes them, their flights."""
import importlib
import sys
import types

from tools.dev.focus import chosen
from views_kit import Report

#: The flights a word can be told: every page's, and the first helicopter's.
KINDS = ('quad', 'heli700', 'helicopter', 'ornithopter', 'aerobat')
#: The figures that turn a craft right over, and how far that leans its frame at the least, degrees: past it, no hover has been.
OVER, OVER_DEG = ('flip', 'roll', 'double-flip', 'double-roll', 'snap-roll', 'waterfall', 'pop-top', 'loop', 'inverted'), 135.0
#: The air the words are flown in, by turns.
AIRS = (('gusty', 1), ('turbulent', 2))
#: The most a craft takes from the word to its figure, s, in that: its rotors started, off its pad and out to where the figure begins.
SOON_S = {'quad': 9.0, 'heli700': 22.0, 'ornithopter': 9.0, 'aerobat': 27.0}


def _told(kind):
    """The `Repertoire` of the flights of `kind`."""
    from machine.aircraft import repertoire
    return repertoire.of(importlib.import_module('terminal.views.%s.flight' % kind))


def test_a_craft_is_told_the_figures_of_its_show(report):
    """Each craft's words are its own show's: every piece of a show has one, a helicopter's funnel is no aerobat's, the help tells
    just those, and no word is told that no craft flies; nothing told, the card is the program itself."""
    from machine.aircraft import aerobatics, repertoire
    reps, mute = {kind: _told(kind) for kind in KINDS}, []
    for kind, rep in reps.items():
        show = rep.program[:aerobatics.pads(rep.program)[1]]
        mute += ['%s: %s' % (kind, ', '.join(names)) for names, _rows in repertoire.cut(show) if not set(names) & set(rep.acts)]
    words = {word for rep in reps.values() for word in rep.acts}
    report.check('every piece of every show can be told, and every word is some craft\'s', not mute and words == set(repertoire.SAID),
                 'mute %s, no craft\'s %s' % (mute, sorted(set(repertoire.SAID) - words)))
    helps = {kind: [word for said in repertoire.offers(rep.acts).values() for word in said] for kind, rep in reps.items()}
    report.check('the help tells each craft\'s own words, and those alone',
                 all(sorted(helps[kind]) == sorted(rep.acts) for kind, rep in reps.items())
                 and 'funnel' in helps['heli700'] and 'funnel' not in helps['aerobat'] and 'knife pass' in helps['aerobat'],
                 {kind: len(said) for kind, said in helps.items()})
    halves = {}
    for kind, rep in reps.items():
        flown = importlib.import_module('terminal.views.%s.flight' % kind)
        for card in (rep.program[:aerobatics.pads(rep.program)[1]], rep.program[aerobatics.pads(rep.program)[1]:]):
            own = types.SimpleNamespace(**{name: getattr(flown, name) for name in ('ALONE', 'ROUNDS') if hasattr(flown, name)}, CARD=card, NEEDS=rep.needs[:1])
            half = repertoire.of(own)
            halves[kind, len(halves)] = repertoire.COURSE not in half.acts and repertoire.laid(half, None) == (card, 0, rep.needs[:1])
    report.check('a card of its show alone, or its course, is read and flown as it is', all(halves.values()), [half for half, holds in halves.items() if not holds])
    report.check('told nothing, a craft flies its program', all(repertoire.laid(rep, None) == (rep.program, 0, rep.needs) for rep in reps.values()))


def _on(rep, told, row):
    """A route on `row` of the card of a craft told `told`."""
    from machine.aircraft import aerobatics, repertoire
    card, again, _needs = repertoire.laid(rep, told)
    return dict(aerobatics.routine(card, again), row=row)


def _faults(rep, told, row, word, landed=0):
    """(where a craft told `told` is on `row` of its card, what is wrong with where `word` takes it)."""
    from machine.aircraft import repertoire as r
    route = dict(_on(rep, told, row), landed=landed)
    move, place, figure = r.heard(rep, told, route, word), r.place(rep, told, route), bool(rep.acts[word].rows)
    now, _again, needs = r.laid(rep, move.told)
    laws = (
        ('another jump than its place\'s', move.how == r.JUMPS[place][int(not figure)] or (place == r.LEAVING and move.how == r.ON)),
        ('a figure dropped', not figure or move.told.queue == (*told.queue, word)),
        ('the course after more than the figure under way', figure or move.told is None or move.told.queue == told.queue[:1]),
        ('on, and on another row', move.how != r.ON or now[move.row] is route['card'][row]),
        ('back, and not over its pad or off the runway', move.how != r.BACK or now[move.row][0] in (r.OVER_PAD, r.LIFT)),
        ('the scene cut under a craft in the air', move.how != r.CUT or place in (r.RISING, r.DOWN)),
        ('needs of another count than its flights', len(needs) == sum('fit' in waits for *_row, waits in now)))
    return place, [what for what, holds in laws if not holds]


def test_a_word_does_what_its_place_asks(report):
    """Every word in every row of every craft's flight of two figures: a figure is flown after those before it and never cuts the
    scene of a craft off its pad; as it flies on it is on the row it was on; called back it goes over its pad or off the runway
    again; the course ends the queue at the figure under way. In its program the scene is cut, on its pad it goes up again."""
    from machine.aircraft import repertoire as r
    wrong, count, places = [], 0, set()
    for kind in KINDS:
        rep = _told(kind)
        a, b, c = [word for word, act in rep.acts.items() if act.rows][:3]
        for told in (r.Told((a, b)), r.Told((a,)), r.Told(), r.Told((a,), rep.acts[r.COURSE].at, False)):
            card, again, _needs = r.laid(rep, told)
            first = len(rep.acts[told.queue[0]].rows) if told.queue else 0
            met = [row for row in range(again) for part, k in (r.within(rep, told, row),) if part != r.FIGURES or k <= first]     # a figure flown is off the queue
            down = r.row_at(rep, told, r.HOMEWARD, len(rep.down) - 1)                                    # let go of there, its rotors running down
            for (row, landed), word in ((at, word) for at in [(row, 0) for row in met] + [(down, 1)] for word in (c, r.COURSE)):
                place, faults = _faults(rep, told, row, word, landed)
                count, places = count + 1, places | {(kind, place)}
                wrong += ['%s told %s in %s: %s' % (kind, word, card[row][0], fault) for fault in faults]
        away = r.heard(rep, None, _on(rep, None, 3), c), r.heard(rep, None, _on(rep, None, 3), r.COURSE)
        wrong += [] if away == (r.Move(r.Told((c,)), r.CUT, 0), r.Move(None, r.CUT, rep.acts[r.COURSE].at)) else ['%s in its program: %s' % (kind, away)]
    unmet = {(kind, place) for kind in KINDS for place in r.JUMPS if place != r.AWAY} - places
    report.check('%d words told, each where its place says, each craft at every place' % count, not wrong and not unmet, wrong[:4] or sorted(unmet) or 'none wrong')


def test_every_told_row_that_waits_is_all_in(report):
    """A row of a told flight that waits for its craft to be held is eased in by its seconds, as its show's are."""
    from machine.aircraft import repertoire as r
    late, count = [], 0
    for kind in KINDS:
        rep = _told(kind)
        for word, act in rep.acts.items():
            card, again, _needs = r.laid(rep, r.Told((word,)) if act.rows else None)
            held = [(kind, word, name, seconds, over) for name, _row, seconds, over, waits in card[:again] if 'held' in waits.split()]
            count, late = count + len(held), late + [row for row in held if row[4] > row[3]]
    report.check('each of %d such rows is all in by then' % count, count > 200 and not late, late[:3] or 'none left in its ramp')


def _round(report, kind):
    """A craft of `kind` told every figure it has in moving air, in an order and at moments of their own (`tools.sim.told_flights.dealt`): all flown
    in the order told and the craft in its program again, nothing struck; its frame turned right over where the figure turns it, not hovered
    through; the first of a flight begun soon."""
    from tools.sim import told_flights
    got = told_flights.flights(told_flights.dealt(kind, 1, AIRS))
    said = [(f, word) for f in got for _s, word in f['said']]
    bad = ['%s: %s in %s, flown %s of %s' % (f['air'], f['hit'], f['stages'][-1][0], f['done'], f['said']) for f in got if not f['whole']]
    report.check('%s: %d words told at any moment, each flown, in their order' % (kind, len(said)), not bad and len(said) == len(told_flights.figures(kind)), bad[:2] or 'all')
    tilts = {word: told_flights.begun(f, word)[1] for f, word in said if word in OVER}
    report.check('%s: what turns the craft over has turned it over' % kind, bool(tilts) and all(tilt >= OVER_DEG for tilt in tilts.values()), tilts)
    soon = {f['said'][0][1]: told_flights.begun(f)[0] for f in got}
    report.check('%s: a flight\'s first figure is begun soon after its word' % kind, all(at <= SOON_S[kind] for at in soon.values()), soon)


def test_the_quad_flies_each_of_its_words(report):
    """The quad's, each a line of its own (`machine.aircraft.line_rows`)."""
    _round(report, 'quad')


def test_the_helicopter_flies_each_of_its_words(report):
    """The 700's, cut out of its show."""
    _round(report, 'heli700')


def test_the_ornithopter_flies_each_of_its_words(report):
    """The ornithopter's, cut out of its show."""
    _round(report, 'ornithopter')


def test_the_aerobat_flies_each_of_its_words(report):
    """The aerobat's, its waits rounds of its runway."""
    _round(report, 'aerobat')


ROSTER = (test_a_craft_is_told_the_figures_of_its_show, test_a_word_does_what_its_place_asks, test_every_told_row_that_waits_is_all_in,
          test_the_quad_flies_each_of_its_words, test_the_helicopter_flies_each_of_its_words, test_the_ornithopter_flies_each_of_its_words,
          test_the_aerobat_flies_each_of_its_words)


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
