#!/usr/bin/env python3
"""The heliquad's show solved, kept, and flown: a line a figure.

    python -X utf8 tools/sim/heliquad_lines.py                    # the kept show: what each figure asks, and whether it still comes where it goes
    python -X utf8 tools/sim/heliquad_lines.py --write            # its figures (`heliquad_figures`) solved anew on this plant, and kept
    python -X utf8 tools/sim/heliquad_lines.py --fly turbulent 3  # ... flown by its law in that air from so many seeds: how far off its line each figure is

A figure is laid by what the craft can do, so a kept show is the plant's it was solved on: a craft that weighs more, or turns its rotors slower, does not come where these
pieces have it. `faults` tells that, and what else a line may not do: ask for more than the rotors give, turn quicker than its parts are made for, or go into the floor.
"""
import argparse
import os
import pprint
import sys
from typing import Any

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import numpy as np  # noqa: E402

from machine import blas  # noqa: E402
from machine.aircraft import aerokin, heliquad, heliquad_form as form, senses, weather  # noqa: E402
from machine.aircraft.heliquad import line, line_rows  # noqa: E402
from machine.aircraft.heliquad.airframe import GOV_RAD_S, GRAVITY, GRAZE_M, ROTOR_AT, ROTOR_R, SHAFTS  # noqa: E402
from machine.aircraft.touched import RUB_S  # noqa: E402
from tools.sim import flights  # noqa: E402

PATH = os.path.join(os.path.dirname(os.path.abspath(line.__file__)), 'line_rows.py')
#: What a kept line may break: how far from its own end it may come, m; the lowest its rotors' rims may go by the floor; how much more than a figure's own turning, a share.
ENDS_M, CLEARS_M, OVER = 0.05, 0.1, 1.05
#: The figures whose blades' tips are meant to go down to the floor and into it, and how deep, of what a tip bears (`airframe.GRAZE_M`).
SCRAPES, INTO = ('settle', 'kiss', 'scrape', 'rocket'), 0.5
#: The most of the pull that a stand has the line may ask of its thrust, and how near a digit a piece is kept.
PULLS, DIGITS = 1.0, 9


def table():
    """The kept show laid out (`line.laid`)."""
    return line.laid([line.Piece(*row) for row in line_rows.LINES['show']], line.START, line.NOSE)


def told(laid):
    """[(a figure's name, when it begins, its seconds, its most thrust, g, its quickest turning in roll and pitch, rad/s, its fastest, m/s, its rims' lowest, m)] of a line."""
    ends, out, begins = [int(round(end / line.TICK_S)) for _name, end in laid['ends']], [], 0
    turned = np.sqrt(laid['spin'][:, 0] ** 2 + laid['spin'][:, 2] ** 2)
    rims = rimmed(laid)
    speed = np.sqrt((laid['vel'] ** 2).sum(1))
    for (name, _end), end in zip(laid['ends'], ends):
        part = slice(begins, end)
        out.append((name, begins * line.TICK_S, (end - begins) * line.TICK_S, float(np.abs(laid['lift'][part]).max()) / GRAVITY, float(turned[part].max()),
                    float(speed[part].max()), float(rims[part].min())))
        begins = end
    return out


def rimmed(laid):
    """How high the lowest rim of its four discs is, a row a tick, m: each disc leant on its own boom."""
    up = laid['turn'][:, 1]                                             # the world's up in the frame's own axes
    return np.min([laid['at'][:, 1] + blas.mm(up, np.array(hub)) - ROTOR_R * np.sqrt(np.maximum(0.0, 1.0 - blas.mm(up, np.array(shaft)) ** 2)) for hub, shaft in zip(ROTOR_AT, SHAFTS)], axis=0)


def faults(laid=None):
    """[a line]: what the kept show breaks."""
    laid = table() if laid is None else laid
    off = [abs(a - b) for a, b in zip(laid['at'][-1], (laid['at'][0][0], None, laid['at'][0][2])) if b is not None]
    out = ['it ends %.2f m off its pad: solve it anew (--write)' % max(off)] if max(off) > ENDS_M else []
    for name, begins, _seconds, pull, turning, _fast, low in told(laid):
        if pull > PULLS * line.STICK * line.PULL / GRAVITY + 1e-6:
            out.append('%s at %.1f s asks %.1f g' % (name, begins, pull))
        if turning > OVER * form.TURNED:
            out.append('%s at %.1f s turns at %.0f rad/s, %.0f at the most' % (name, begins, turning, form.TURNED))
        if low < (-INTO * GRAZE_M if name in SCRAPES else CLEARS_M) and begins > 0.0:
            out.append('%s at %.1f s has a rim %.2f m over the floor' % (name, begins, low))
    return out


def flown(laid, air=None, seed=1, things=(), clock=None):
    """([(a figure's name, how far off its line it is at the most, m, how long its blades' tips are on the floor in it, s)], what it struck) of a line flown by its law in
    `air`, on its instruments there, among the `things` that stand: the show's own, no gate, unless told. `clock` puts the line's clock to the craft after each pass (`laps.clocked`)."""
    rows = line.told(laid)
    sky, core, law = heliquad.Sky(things), heliquad.Core(), aerokin.fresh()
    sky.stand(bool(things))
    blowing, eyes = (weather.air(seed, air), senses.eyes(seed)) if air else (None, None)
    at, rubs, k, t = [], [], 0, 0.0
    sky.reset((float(rows[0, 0]), float(rows[0, 2])))
    sky.turning((GOV_RAD_S,) * len(heliquad.DRIVES))
    while k < len(rows) and sky.hit is None:
        row = dict(heliquad.STUNTS['hover'], told={'rows': rows, 'k': k})
        begins = k
        for state, _ans in flights.stepped(sky, core, law, row, heliquad.PULL_MAX, blowing, eyes=eyes):
            if k < len(rows):
                at.append([a - b for a, b in zip(state['at'], rows[k, :3])])
                rubs.append(bool(state['scrapes']) and state['scrapes'][-1][0] <= RUB_S)
            k += 1
        t += (k - begins) * line.TICK_S
        t = clock(laid, t, {'at': sky.state()['at'], 'dt': (k - begins) * line.TICK_S}) if clock else t
        k = int(round(t / line.TICK_S))
    off, out, begins = np.sqrt((np.array(at) ** 2).sum(1)), [], 0
    for name, end in laid['ends']:
        part = slice(begins, int(round(end / line.TICK_S)))
        out += [(name, float(off[part].max()), line.TICK_S * sum(rubs[part]))] if len(off[part]) else []
        begins = part.stop
    return out, sky.hit


def solved():
    """The show's figures solved on this plant as `line_rows` keeps them, and how near each came."""
    from tools.sim import heliquad_figures
    laying = heliquad_figures.show()

    def kept(value):
        return tuple(kept(v) for v in value) if isinstance(value, tuple) else round(float(value), DIGITS) if isinstance(value, (int, float)) else value
    return tuple(kept(tuple(piece)) for piece in laying.pieces), laying.misses


def written(pieces):
    """`line_rows` with the show of `pieces`."""
    said = pprint.pformat(pieces, width=150, compact=True).replace('\n', '\n ')
    with open(PATH, 'w', encoding='utf-8', newline='\n') as f:
        f.write('"""The heliquad\'s lines as they are kept: written by host/tools/sim/heliquad_lines.py, not by hand."""\nfrom typing import Any\n\n'
                "#: A line by its name: its pieces, each a `heliquad.line.Piece`'s own fields in their order.\nLINES: dict[str, Any] = {}\nLINES['show'] = %s\n" % said)
    line_rows.LINES['show'] = pieces


def _solved_anew():
    """[a line]: the pieces that miss where they go, none kept then: what comes after one starts from there, and so is wrong with it; else all are, solved anew."""
    got: Any = solved()
    pieces, misses = got
    far = ['not kept: %s, the %dth piece, comes %.2f m off where it goes' % (piece[0], k + 1, miss) for k, (piece, miss) in enumerate(zip(pieces, misses)) if miss > ENDS_M]
    if not far:
        written(pieces)
        print('%d pieces solved, the farthest %.4f off where it goes' % (len(pieces), max(misses)))
    return far


def _flown_in(laid, air, seeds):
    """[what the show `laid` struck], told flight by flight, in that `air` from so many `seeds`."""
    struck = []
    for seed in range(1, seeds + 1):
        off, hit = flown(laid, None if air == 'still' else air, seed)
        name, most, _rubs = max(off, key=lambda row: row[1])
        print('%s %d: %.2f m off its line at the most, in %s; %.2f in the middle of its figures; its tips on the floor %.1f s, in %s; hit %s' % (
            air, seed, most, name, sorted(row[1] for row in off)[len(off) // 2], sum(row[2] for row in off), ', '.join(dict.fromkeys(row[0] for row in off if row[2])) or 'none', hit))
        struck += [hit] if hit else []
    return struck


def main(argv=None):
    parser = argparse.ArgumentParser(description=(__doc__ or '').splitlines()[0])
    parser.add_argument('--write', action='store_true', help='the figures solved anew on this plant, and kept')
    parser.add_argument('--fly', nargs=2, metavar=('AIR', 'SEEDS'), help='flown in that air (still, or a kind of `weather`) from so many seeds')
    args = parser.parse_args(argv)
    far = _solved_anew() if args.write else []
    if far:
        print('\n'.join(far))
        return 1
    laid: Any = table()
    for name, begins, seconds, pull, turning, fast, low in told(laid):
        print('%-11s %6.2f s %5.2f s  %4.1f g  %4.1f rad/s  %4.1f m/s  rims %5.2f m' % (name, begins, seconds, pull, turning, fast, low))
    wrong = faults(laid)
    print('\n'.join(wrong) or 'nothing found wrong, %.1f s' % (len(laid['lift']) * line.TICK_S))
    wrong += _flown_in(laid, args.fly[0], int(args.fly[1])) if args.fly else []
    return int(bool(wrong))


if __name__ == '__main__':
    sys.exit(main())
