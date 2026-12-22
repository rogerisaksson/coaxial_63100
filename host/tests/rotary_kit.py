"""The rotary crafts' shared tests: turn exits, the hold, and the cards flown on their decks."""
import math

#: The seeds an air is flown from, and the stages outside a card's figures: the floor's own and its stop over it.
DECK_SEEDS = (1, 2)
FLOOR = ('idle', 'spool', 'lift', 'descend', 'land')
STOPS = ('burn', 'hold')


def test_rotary_overshoot_and_speed(report):
    """Quad, helicopter and ornithopter exit turns, brake and reverse with minimal overshoot and full speed."""
    from aero_kit import check_rotary_overshoot_and_speed
    check_rotary_overshoot_and_speed(report)


def test_rotary_lqr_step_and_gust(report):
    """CARE LQR hold drives fast overshoot-free 4 m steps and holds gusty hover tightly across rotary crafts."""
    from aero_kit import check_rotary_lqr_hold
    check_rotary_lqr_hold(report)


def test_the_cards_keep_their_decks(report):
    """The helicopter's and the ornithopter's cards in every air from DECK_SEEDS (`tools.sim.decked`), a process a
    flight: nothing struck and every flight landed; no point of the craft - the disc's tip or the tail as the frame
    is turned, a wing's tip at the bottom of its stroke - under the floor's mark in a figure, nor on the floor in the
    burn's stop; every catch ended on the height its text asks."""
    from machine.aircraft import helicopter, ornithopter, weather
    from tools.sim import decked
    crafts = (('helicopter', helicopter), ('ornithopter', ornithopter))
    got = decked.flights([(kind, air, seed) for kind, _craft in crafts for air in weather.AIR for seed in DECK_SEEDS])
    for kind, craft in crafts:
        flown = [f for f in got if f['kind'] == kind]
        rows = [row for f in flown for row in f['rows']]
        bad = [(f['air'], f['seed'], f['hit'] or 'not landed') for f in flown if f['hit'] or not f['landed']]
        low = min((row['low'] for row in rows if row['name'] not in FLOOR + STOPS), default=math.nan)
        stop = min((row['low'] for row in rows if row['name'] in STOPS), default=math.nan)
        off = max((abs(row['hend'] - row['ask']) for row in rows if row['name'] == 'catch'), default=math.nan)
        report.check("the %s's card, %d flights in %d airs: nothing struck, every one landed; no point of it under "
                     "the floor's mark, %.2f m, in a figure, the burn's stop half of it clear; every catch within "
                     '5 cm of its height' % (kind, len(flown), len(weather.AIR), craft.FLOOR_M),
                     not bad and low >= craft.FLOOR_M and stop >= 0.5 * craft.FLOOR_M and off <= 0.05,
                     '%s; the lowest %.3f m in a figure, %.3f m in the stop; a catch %.3f m off at the most' % (
                         bad[:3] or 'all landed', low, stop, off))
