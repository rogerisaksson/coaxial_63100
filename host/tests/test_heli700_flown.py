#!/usr/bin/env python3
"""The 700 helicopter flown: its show, its laps, its tips on the ground, its head's and tail's room.

The card of the helicopter's page (`terminal.views.heli700.flight.CARD`) from its pad to its landing on its law, pass by pass, on its instruments in the airs of
`weather.AIR`; its laps on its page's stand-in board, whose amps and heat bound its head. What its head does with a turn is held to its blades' own
equation of motion, and how fast its text has it turn over to the most its cyclic gives.
"""
import math
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from tools.dev.focus import chosen
from structure_kit import Report
import budget_kit
import scraped_kit
from crash_kit import test_a_helicopter_that_strikes_clatters

#: The airs the show is flown in, their seeds, a process of the relay each; the laps' own, that a drive short of its amps struck in; the long tic-toc's, whose
#: gusts ask the most of its tail.
SHOWS, LAPS, ROUGH = (('gusty', 4), ('turbulent', 2)), (('gusty', 1), ('turbulent', 1)), (('gusty', 3), ('turbulent', 1))
#: The most of the tail's pitch a show asks, and how long a figure may stand the cyclic at its stop, a share of it: a half turn over is laid on eight tenths of
#: the cyclic, and what the air asks besides is short.
TAIL_MOST, AT_STOP = 0.85, 0.10
#: How often a run along the runway has a tip down at the least, times; how much of its ring on the pad, a share; how far off the pad's middle a tip may
#: scrape, m; the climb on its back, m in its second; what the last fall is stopped over the pad by at the least, m.
TOUCHES, RINGED, PAD_HALF_M, CLIMBED_M, STOPPED_M = 3, 0.4, 1.2, 10.0, 0.05
#: What of a cyclic or a tail its law may come to think it has more or less than it has, a share.
LEARNT = 0.15
#: How far each figure flown past the spectator bends its tone at the least, coming and going, cents - a halftone is a hundred -, and how near them it may
#: come, m.
BENDS, NEAR_M = {'hurricane': (95.0, 95.0), 'funnel': (95.0, 95.0), 'tic-toc pass': (80.0, 55.0), 'dash': (90.0, 55.0)}, 4.5


def _shown(air, seed):
    """The rows (`scraped_kit.flown`) of the page's show in an air to its landing, each with the moment on the mast, N m, the cyclic asked, a share, and what the
    law has learnt its actuators give; and what the helicopter struck."""
    from machine.aircraft import heli700
    from terminal.views.heli700 import flight
    show = flight.CARD[:len(flight.CARD) - len(heli700.COURSE_CARD)]
    return scraped_kit.flown(heli700, (*show, ('end', heli700.STUNTS['hover'], 9.0, 0.0, 'held')), air, seed, 'end', flight.fresh()['top'],
                             more=lambda sky, core, ans: (math.hypot(*sky.mast), math.hypot(*ans.controls[1:3]), tuple(core.learnt[:3])), most_s=165.0)


def _bent(run):
    """(how far the tone of a figure's `run` of rows is bent up and down to the spectator, cents, how near them it comes, m): a pass is 2 ms, read every tenth."""
    from coaxial.audio.laws import C
    from machine.aircraft.heli700 import wide
    far = [math.dist(row[1:3], wide.SPOT_AT) for row in run[::10]]
    cents = [-1200.0 * math.log2(1.0 + (b - a) / (0.02 * C)) for a, b in zip(far, far[1:])]
    return max(cents), -min(cents), min(far)


def _show(r, air, seed):
    """One show: whole, its blades clear of its own boom, its tail and its cyclic with room left, its tips where they are to be."""
    from machine.aircraft import runway
    from machine.aircraft.heli700 import airframe, scraped
    rows, hit = _shown(air, seed)
    at = {}
    for row in rows:
        at.setdefault(row[0], []).append(row)
    said = '%s air' % air
    r.check('%s: the show from the pad and back onto it, nothing struck' % said, hit is None and rows[-1][0] == 'land', (hit, rows[-1][0]))
    tail = max((abs(row[5]), row[0]) for row in rows)
    stood = max((sum(row[7] >= 0.999 for row in run) / len(run), name) for name, run in at.items())
    r.check('the tail and the cyclic have some over in every figure', tail[0] < TAIL_MOST and stood[0] < AT_STOP, 'tail %.2f in %s; cyclic at its stop %.1f %% of %s' % (*tail, 100.0 * stood[0], stood[1]))
    bent = max((row[6], row[0]) for row in rows)
    r.check('no figure bends the mast past what its law lets it', bent[0] <= 1.02 * airframe.BENDS_NM, '%.0f N m in %s' % bent)
    learnt = max(max(map(abs, row[8])) for row in rows)
    r.check('its law thinks of its cyclic and its tail as they are', learnt < LEARNT, '%.2f off at the most' % learnt)
    downs = {name: sum(b[4] and not a[4] for a, b in zip(at[name], at[name][1:])) for name in ('tic-toc run', 'blade scrape')}
    ring = at['pad scrape'][round(scraped.RINGED_S / 0.002):]
    deep = -min(row[3] for row in rows if row[0] not in ('idle', 'spool', 'lift', 'land'))
    on = sum(row[4] for row in ring) / len(ring)
    off = max(math.hypot(row[1] - runway.PAD_AT[0], row[2] - runway.PAD_AT[1]) for row in ring)
    r.check("its tips are on the runway in both runs and round the pad's ring, no deeper than they give",
            min(downs.values()) >= TOUCHES and on >= RINGED and off < PAD_HALF_M and 0.0 < deep < airframe.GRAZE_M,
            '%s times, %.0f %% of the ring %.2f m out at the most, %.0f mm deep' % (tuple(downs.values()), 100.0 * on, off, 1e3 * deep))
    bends = {name: _bent(at[name]) for name in BENDS}
    r.check('its rings, its long tic-toc and its dash bend its tone past the spectator, and none comes too near them',
            all(came >= BENDS[name][0] and went >= BENDS[name][1] and near > NEAR_M for name, (came, went, near) in bends.items()),
            ', '.join('%s +%.0f -%.0f cents, %.1f m off' % (name, *row) for name, row in bends.items()))
    up = at['rocket'][-1][3] - at['rocket'][0][3]
    r.check('it climbs on its back and falls to a stop over the pad', up > CLIMBED_M and min(row[3] for row in at['hold']) > STOPPED_M,
            '%.1f m in %.1f s; %.2f m over the pad' % (up, scraped.ROCKET_S, min(row[3] for row in at['hold'])))


def test_the_show_in_a_gusty_air(r):
    _show(r, *SHOWS[0])


def test_the_show_in_a_turbulent_air(r):
    _show(r, *SHOWS[1])


def test_the_long_tic_toc_in_rough_airs(r):
    """The show as far as its long tic-toc in two airs that work the tail harder than the show's own: nothing struck, and the tail with some over."""
    from machine.aircraft import heli700
    from terminal.views.heli700 import flight
    for air, seed in ROUGH:
        rows, hit = scraped_kit.flown(heli700, flight.CARD, air, seed, 'dash', flight.fresh()['top'])
        tail = max(abs(row[5]) for row in rows if row[0] == 'tic-toc pass')
        r.check('%s air: the tail has some over in the long tic-toc' % air, hit is None and tail < TAIL_MOST, 'struck %s; tail %.2f' % (hit, tail))


def test_the_laps_on_the_pages_board(r):
    """The course on the page's stand-in board: its two laps whole, its head never slowed to where its blades' beat is the frame's own swing."""
    from machine.aircraft import heli700, senses, weather
    from machine.aircraft.heli700 import airframe
    from terminal.views.heli700 import flight
    from terminal.views.quad import flying
    was, flight.CARD = flight.CARD, heli700.COURSE_CARD
    try:
        for air, seed in LAPS:
            f, slow, lapped = flying.Flight(heli700, flight, len(flight.ROTORS)), math.inf, 0.0
            try:
                f.flight.update(air=weather.air(seed, air), eyes=senses.eyes(seed))
                while f.t < 60.0 and f.flight['stage'] != 'crashed' and not (lapped and f.flight['stage'] != 'lap'):
                    f.step()
                    on = f.flight['stage'] == 'lap'
                    lapped += on * 0.02
                    slow = min(slow, f.rotors[0]['w'] if on else math.inf)
                struck = f.flight['wreck']
            finally:
                f.close()
            r.check('%s air: two laps whole on the board' % air, struck is None and 15.0 < lapped < 26.0 and slow > (1.0 - 2.5 * airframe.SLOWED) * airframe.GOV_RAD_S,
                    '%.1f s, struck %s, the head at %.0f %% of its speed at the least' % (lapped, struck, 100.0 * slow / airframe.GOV_RAD_S))
    finally:
        flight.CARD = was


def _blades(over, eighth, cyclic, turns, steps=720, rounds=40):
    """What two hingeless blades' flapping is, (about x, about z), a rad, held on a hub that turns at `turns` (about x, about z), a share of the head's speed, on a
    `cyclic` pitch (about x, about z), rad: each blade's own equation of motion stepped round by round, `over` its flap stiffness over one a turn, `eighth` an
    eighth of its Lock number. The head goes from x toward z."""
    dt, flap, rate, out = math.tau / steps, 0.0, 0.0, [0.0, 0.0]
    for k in range(rounds * steps):
        a = k * dt                                      # the blade is at (cos a, sin a), its tip going to (-sin a, cos a)
        c, s = math.cos(a), math.sin(a)
        # up of the blade is about the axis across it; a hub turned about x and z carries it so
        pitch = cyclic[0] * c + cyclic[1] * s
        sweeps, holds = turns[0] * c + turns[1] * s, turns[0] * s - turns[1] * c
        lift = eighth * (pitch - rate) + eighth * holds
        acc = lift - (1.0 + over) * flap - 2.0 * sweeps
        rate += dt * acc
        flap += dt * rate
        if k >= (rounds - 1) * steps:
            out[0] += 2.0 * flap * s / steps
            out[1] -= 2.0 * flap * c / steps
    return out


def test_its_head_goes_as_its_blades_do(r):
    """`solver.aero.disc_held` beside the blades' own equation of motion: how much of its hub's stiffness a hingeless head resists a turn of its frame by,
    against it and across it, and how far its disc leans for a cyclic (`leant`)."""
    from machine.aircraft.heli700 import airframe
    from machine.solver import aero
    over, eighth = airframe.AERO['main_rotor']['flap_over'], airframe.AERO['main_rotor']['lock_eighth']
    leans = math.hypot(*_blades(over, eighth, (0.1, 0.0), (0.0, 0.0))) / 0.1
    r.check('its disc leans for its cyclic as its blades flap', abs(leans / aero.leant(over, eighth) - 1.0) < 0.02, '%.3f, the solver %.3f' % (leans, aero.leant(over, eighth)))
    turned = math.hypot(*_blades(over, eighth, (0.0, 0.0), (0.05, 0.0))) / 0.05
    _comes, _round, against, across = aero.disc_held(over, eighth)
    r.check("it resists its frame's turning as its blades do", abs(turned / math.hypot(against, across) - 1.0) < 0.02, '%.3f, the solver %.3f' % (turned, math.hypot(against, across)))


def test_its_figures_turn_no_faster_than_its_cyclic_gives(r):
    """`solver.tumbles`: a figure's half turn over asks its share of the cyclic and no more, a longer one less; and the text's own figures are laid by it."""
    from machine.aircraft import design, heli700, solved
    from machine.aircraft.heli700 import airframe
    from machine.solver import tumbles
    on = solved.tumbled(airframe.AERO['main_rotor'], airframe.DYNAMICS['rigid_body'], airframe.GOV_RAD_S)
    half = tumbles.over_s(on, 0.0, design.HELI_OVER_SHARE)
    r.check('half a turn over is snapped on its share of the cyclic', abs(tumbles._asked(on, 0.0, half) / (design.HELI_OVER_SHARE * on.most) - 1.0) < 1e-6
            and tumbles._asked(on, 0.0, 1.2 * half) < tumbles._asked(on, 0.0, half) and tumbles.over_s(on, math.radians(design.HELI_PIRO_DEG_S), design.HELI_OVER_SHARE) > half,
            '%.3f s' % half)
    stage = {row[0]: row[2] for row in heli700.CARD}
    r.check('and the card flies it so', abs(stage['flip-in'] / half - 1.0) < 1e-3 and abs(stage['double-flip'] / (4.0 * half) - 1.0) < 1e-3, (stage['flip-in'], half))


def test_its_figures_are_weighed_against_what_it_has(r):
    """`budget_kit`: what the governor may ask of the pack, the budget walked, where a figure broken off is caught."""
    budget_kit.the_governor_asks_what_its_pack_carries(r)
    budget_kit.the_budget_is_walked(r)
    budget_kit.a_figure_broken_off_is_caught(r)


def test_its_rounds_are_begun_on_fresh_packs(r):
    budget_kit.its_rounds_are_begun_on_fresh_packs(r)


def test_throttled_it_flies_on(r):
    budget_kit.throttled_it_flies_on(r)


#: How long that may take, every part built anew, s.
COMPILES_S = 600.0
#: What a process of its own prints that has compiled one craft's control system as the terminal's start does: how many of its parts are not done.
COMPILED = """
import sys
from tools.sim import warmed
steps = warmed.compiled(sys.argv[1])
try:
    while True:
        next(steps)
except StopIteration as end:
    print('under way', end.value[2])
"""


def test_the_terminals_start_leaves_no_part_under_way(r):
    """Every part of the craft's control system, its drawing's with them, is held once the terminal's start has compiled it: one met once and not again was under way for ever, and the terminal
    said so and ended."""
    said = subprocess.run((sys.executable, '-X', 'utf8', '-c', COMPILED, 'heli700'), capture_output=True, text=True, timeout=COMPILES_S, check=False)
    r.check('no part is left under way', said.stdout.strip().endswith('under way 0'), (said.stdout + said.stderr)[-200:])


ROSTER = [test_the_terminals_start_leaves_no_part_under_way, test_the_show_in_a_gusty_air, test_the_show_in_a_turbulent_air, test_the_long_tic_toc_in_rough_airs,
          test_the_laps_on_the_pages_board, test_its_rounds_are_begun_on_fresh_packs, test_throttled_it_flies_on, test_a_helicopter_that_strikes_clatters,
          test_its_head_goes_as_its_blades_do, test_its_figures_turn_no_faster_than_its_cyclic_gives, test_its_figures_are_weighed_against_what_it_has]


def main(argv=None):
    """Every test, or those the command line's words name, or its --shard k/n (tools.dev.focus)."""
    r = Report()
    for test in chosen(ROSTER, sys.argv[1:] if argv is None else argv):
        print('\n-- %s --' % test.__name__[5:].replace('_', ' '))
        test(r)
    print('\n%d passed, %d failed, %d skipped' % (r.passed, r.failed, r.skipped))
    return 1 if r.failed else 0


if __name__ == '__main__':
    sys.exit(main())
