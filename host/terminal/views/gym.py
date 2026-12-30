"""The HUMANOID page's gym: its verbs, its latent loop's moves said by digit, its modes shown.

    gym.said(state, verb)        # a verb, what an agent sends; the page's keys bind them (`humanoid_keys`)
    gym.offered(state)           # what F offers now, keyed: the balloons, the plate, the prompt
    gym.boxes(now)               # the side column's LATENT and SAY boxes
    gym.status(now)              # what the robot is doing, in a line

The robot stands on the loop (`machine.process.sprung`); the keys that move it are a twist (`humanoid_keys`).
A hop, a crouch, a balloon's offer are verbs, each an agent would send. F offers only what the robot
has identified, a balloon on it: rising from what bears the robot, else each thing and its
verb; from the floor alone the robot's rise, no thing and no balloon. A gym entry is said by its place in
the gym's text (`sprung.entries`), the other text (`sprung.GYMS`) read anew each time; scenes are
stepped through, shoves sent along the view, and LATENT shows each mode, its reading, and its spring.
"""
import math

from rich.text import Text

from coaxial.draw import gauges
from coaxial.graphics import balloons, gynoid
from machine.body import mechatronics
from machine.way import errand
from machine.eyes import sight
from machine.process import sprung
from terminal.ui.stage import hud
from terminal.views import fkeys, gym_chat as _chat, scanner, viewpoint

#: A digit says the gym's entry of its place: 1 the first, 0 the tenth.
DIGITS = '1234567890'
#: P and N shove the robot along the view, the bench's 80 N it parries and 200 N it falls to
#: (`tools/sim/scenarios.py`, SHOVES), sprung.SHOVE_S long.
SHOVES_N = {'P': 80.0, 'N': 200.0}
#: Each scene's objective (`machine.world.floor.SCENARIOS`).
SCENARIO_DESC = {
    'flat': 'level ground // stand and go',
    'lodge': 'the lodge // the deck, stair and steps',
    'chair': 'chair // F sit, Space hop',
    'chair_low': 'low chair // F sit, knee high',
    'bed': 'soft bed // F lies and rises',
    'mattress': 'floor mattress // F lies and rises',
    'slope': 'ramp // walk up 10 deg',
    'slope_down': 'ramp // walk down 10 deg',
    'cross_slope': 'camber // walk across 10 deg',
    'stairs': 'stairs // walk up',
    'stairs_down': 'stairs // walk down',
    'stairs_take': "the takes' stairs // walk up",
    'ice': 'ice // walk on, slick',
    'snow': 'snow // walk on, yielding',
    'asphalt': 'asphalt // walk on, rough',
    'slip': 'slick patch // walk over',
    'obstacle': 'wall and tree // walk into',
    'wall': 'wall // walk into, stand',
    'tree': 'tree // walk into, stand',
    'sill': 'door sill // trip, walk on',
    'hole': '10 cm hole // step in, walk on',
    'rug': 'loose rug // walk over',
    'edge_behind': "step's edge behind // back off the edge",
}
#: A thing near enough for a verb the robot does where it stands, m from its pelvis over the floor; a
#: chair it hops onto, m ahead and within a quarter turn of its heading; its pelvis over this, m,
#: on a chair's seat.
REACH_M, ONTO_M, ON_CHAIR_M = 1.2, 0.7, 1.12
#: The robot's trunk where a state says none, m.
TRUNK_AT = (0.0, 0.90, 0.0)
#: The crouch's phase (`postures_base.lisp`).
CROUCHED = 'down'
#: Each mode's name in the box; each stream payload's name on the page.
SHORT = ('axial', 'lateral', 'drive', 'pitch', 'sagittal', 'lift', 'width', 'list', 'turn', 'arms', 'rock', 'reach', 'fold')
NAMED = {
    'stand': 'stand', 'sway': 'sway', 'step': 'step', 'walk': 'walk', 'walk_back': 'walk back',
    'weight_shift': 'weight shift', 'bow': 'bow', 'ballistic_walk': 'ballistic walk',
    'sit_chair': 'sit chair', 'rise_chair': 'rise chair', 'lie_bed': 'lie bed', 'rise_bed': 'rise bed',
    'lie_floor': 'lie floor', 'rise_floor': 'rise floor', 'hop_down_chair': 'hop down chair',
    'hop_up_chair': 'hop up chair', 'strafe_left': 'sidestep left', 'strafe_right': 'sidestep right',
    'turn_left': 'turn left', 'turn_right': 'turn right', 'spin_left': 'spin left', 'spin_right': 'spin right',
    'turn_back_left': 'turn back left', 'turn_back_right': 'turn back right', 'exit_door': 'exit door',
}

_RISE_TABLE = (
    (('seat_land', 'hop_up_chair'), None, 'hop_down_chair'),
    (('bed_rest', 'lie_bed', 'sit_edge', 'recline'), None, 'rise_bed'),
    (('approach', 'lower'), ('bed',), 'rise_bed'),
    (('floor_rest', 'lie_floor', 'kneel'), None, 'rise_floor'),
    (('approach', 'lower', 'recline', 'cushion', 'land'), ('mattress', 'floor'), 'rise_floor'),
    (('seated', 'sit_chair'), None, 'rise_chair'),
    (('cushion', 'land'), ('chair',), 'rise_chair'),
    (('approach', 'lower'), None, 'rise_chair'),
    (('cushion',), None, 'rise_floor'),
)
#: The thing a rise takes the robot up from, by the verb that put it there (`scanner.AFFORDANCES`).
_BEARS = {'hop_down_chair': 'sit_chair', 'rise_chair': 'sit_chair', 'rise_bed': 'lie_bed', 'rise_floor': 'lie_floor'}
#: Active rise and leap phases during which room errand balloons stay hidden until the robot stands again.
_TRANSITING = ('sit_up', 'swing_out', 'plant', 'lean', 'lean_forward', 'thrust', 'push_arms', 'half_kneel', 'tip',
               'step_off', 'drop', 'absorb', 'crouch_load', 'propulsion', 'flight_tuck', 'descent')


def _on_seat(now):
    """Whether the robot stands on a chair's seat: its pelvis over one's height, a seat under it where its things are
    told."""
    x, y, z = now.get('where') or TRUNK_AT
    src = now.get('things') if now.get('things') is not None else now.get('props')
    return y > ON_CHAIR_M and (src is None or any(
        t[0] in ('chair', 'armchair', 'stool', 'bench', 'sofa')
        and math.hypot(t[1][0] - x, t[1][2] - z) <= max(t[2][0], t[2][2]) + ONTO_M for t in src))


def _propped(now, scenario=None):
    """The verb taking the robot up from a thing (`_RISE_TABLE`); None on its feet or floor."""
    if _on_seat(now):
        return 'hop_down_chair'
    doing, scen = now.get('doing', ''), scenario or now.get('scenario') or 'open'
    return next((move for phases, scens, move in _RISE_TABLE
                 if any(doing == p or doing.startswith(p + '_') for p in phases)
                 and (scens is None or scen in scens)), None)


def _floored(now):
    """The verb that takes the robot up from the floor alone - down, fallen, crouched -; None else."""
    if now.get('stage') in ('down', 'fallen', 'floor'):
        return 'rise_floor'
    return 'stand' if (now.get('doing') == CROUCHED or now.get('fallen')) else None


def contextual_rise(now, scenario=None):
    """The verb that takes the robot up from what bears it - a thing (`_propped`), else the floor
    (`_floored`) -; None standing."""
    return (_propped(now, scenario) or _floored(now)) if now else None


def hop(now, seen):
    """What Space says now: down from a chair's seat, up onto a chair close ahead (`seen`,
    `scanner.scan`'s), else a hop; None before the robot's first state."""
    if not now:
        return None
    x, _y, z = now.get('where') or TRUNK_AT
    heading = float(now.get('heading') or 0.0)
    ahead = [d for d in seen if d['kind'] == 'chair' and d['dist'] < ONTO_M
             and (d['pos'][0] - x) * math.sin(heading) + (d['pos'][2] - z) * math.cos(heading) > 0.5 * d['dist']]
    return 'hop_down_chair' if contextual_rise(now) == 'hop_down_chair' else ('hop_up_chair' if ahead else 'hop')


def _meeting(things, kind, lo, hi):
    """Those of `things` the box `lo` to `hi` of `kind` is of: of its verb, or its kind where it has none, within their
    stereo cluster margin."""
    verb = scanner.AFFORDANCES.get
    aff = verb(kind)
    pad = 2.5 * sight.CELL_M if aff is not None else sight.CELL_M
    return [t for t in things if (verb(t[0]) == aff if aff is not None else t[0] == kind)
            and all(a <= y + pad and x <= b + pad for a, b, x, y in zip(lo, hi, t[2], t[3]))]


def _things(seen):
    """`seen` (`scanner.scan`'s) joined into things: boxes of the same kind or affordance verb within
    their stereo cluster margin - a chair's seat and back, or two halves of a bed -; each (kind, its
    nearest box's dist, lo, hi), its bounds."""
    things = []
    for d in seen:
        kind = d['kind']
        lo = [p - e for p, e in zip(d['pos'], d['extent'])]
        hi = [p + e for p, e in zip(d['pos'], d['extent'])]
        met = _meeting(things, kind, lo, hi)
        if scanner.AFFORDANCES.get(kind) == ('sit_chair', 'sit') and any(t[0] == 'chair' for t in met):
            kind = 'chair'
        for _kind, _dist, a, b in met:
            lo, hi = [min(u, v) for u, v in zip(lo, a)], [max(u, v) for u, v in zip(hi, b)]
        things = [t for t in things if t not in met] + [(kind, min([d['dist']] + [t[1] for t in met]), lo, hi)]
    return things


def _turn(now, at):
    """How far the robot turns to face `at` (x, y, z), rad."""
    x, _y, z = now.get('where') or TRUNK_AT
    off = math.atan2(at[0] - x, at[2] - z) - float(now.get('heading') or 0.0)
    return abs((off + math.pi) % math.tau - math.pi)


def _middle(lo, hi):
    """A box's middle, (x, y, z)."""
    return tuple((a + b) / 2.0 for a, b in zip(lo, hi))


def _rising(now, things, propped):
    """The rise `propped` alone, at the nearest of `things` that bears the robot - at the robot where its eyes tell none."""
    word = NAMED.get(propped, propped)
    bearing = sorted((dist, kind, lo, hi) for kind, dist, lo, hi in things
                     if scanner.AFFORDANCES[kind][0] == _BEARS[propped])
    if not bearing and now.get('eyes'):
        where = now.get('where') or (0.0, 0.5, 0.0)
        kind = 'bed' if propped == 'rise_bed' else 'chair'
        return [(propped, word, tuple(float(v) for v in where), '%s 0.0m' % kind, None, 0.0)]
    return [(propped, word, _middle(lo, hi), '%s %.1fm' % (kind, dist), None, dist) for dist, kind, lo, hi in bearing[:1]]


def _offers_raw(now, seen):
    """`offers` carrying continuous float distance in element 5 so `fkeys.slotted` can deadband tenths."""
    if not now:
        return []
    things = [thing for thing in _things(seen) if thing[0] in scanner.AFFORDANCES]
    propped, floored, doing = _propped(now), _floored(now), str(now.get('doing') or '')
    if propped:
        return _rising(now, things, propped)
    if floored:
        return [(floored, NAMED.get(floored, floored), None, 'robot', None, 0.0)]
    if any(doing == p or doing.startswith(p + '_') for p in _TRANSITING):
        return []
    walked = errand.errands()
    got = [(verb, word, _middle(lo, hi), '%s %.1fm' % (kind, dist), (lo, hi), dist) for kind, dist, lo, hi in things
           for verb, word in (scanner.AFFORDANCES[kind],) if verb in walked or dist < REACH_M]
    return sorted(got, key=lambda o: (_turn(now, o[2]), o[5]))


def offers(now, seen):
    """[(verb, word, at (x, y, z) or None, thing, its footprint (lo, hi) or None)] F offers now from
    things the robot has identified (`scanner.identified`): on a prop its rise alone within REACH_M; on the
    floor its rise at none; on its feet each reachable or walked-to affordance, nearest to heading first."""
    return [offer[:5] for offer in _offers_raw(now, seen)]


def keyed(n):
    """The keys of `n` offers: F and each's digit (`DIGITS`), one alone F1 too."""
    return ['F' + d for d in DIGITS[:n]]


def offered(state):
    """[(key, verb, word, at, thing)] F offers as the page shows them: what the robot has identified
    (`offers`), a rise F1, a thing at its own key while the robot keeps it (`fkeys.slotted`)."""
    now, sc = state.get('now'), state.get('scanner')
    tag = (sc, (now or {}).get('scenario'), (now or {}).get('epoch'))
    if state.get('slots') is not None and state['slots']['of'] != tag:
        state.pop('slots', None)
        state.pop('_balloon_cells', None)
    got = _offers_raw(now, sc.identified(now) if sc is not None and now else [])
    if not got or got[0][4] is None:
        return [(key,) + offer[:4] for key, offer in zip(keyed(len(got)), got)]
    return [('F' + DIGITS[s],) + offer[:4] for s, offer in fkeys.slotted(state, now, got, _turn)]


def prompt(state):
    """What F and Space would say, as the page offers it: '[F1] sit chair  [F2] exit door  [SPC]
    hop up', a plain hop unsaid; '' with nothing to offer."""
    now, sc = state.get('now'), state.get('scanner')
    words = ([(key, verb) for key, verb, *_rest in offered(state)]
             + [('SPC', hop(now, sc.scan(now) if sc is not None and now else []) or '')])
    return '  '.join('[%s] %s' % (k, NAMED.get(v, v).replace('_', ' ')) for k, v in words if v and v != 'hop')


def _dock_anchor(offer, bounds):
    """3D world anchor for an un-docked balloon at the surface level `peek.level` uses (`bottom` for a door,
    `top` for a seat or bed) so the balloon does not jump rows when foreseen dock rings arrive."""
    key, verb, _word, at = offer[:4]
    idx = DIGITS.find(key[1:]) if (isinstance(key, str) and key.startswith('F') and len(key) == 2) else -1
    lh = bounds[idx] if (bounds and 0 <= idx < len(bounds)) else None
    if lh is None or at is None:
        return at
    y = float(lh[0][1]) if verb == 'exit_door' else float(lh[1][1])
    return (float(at[0]), y, float(at[2]))


def _steadied(state, on, places, spoked):
    """The balloons' `places` held a cell's step where each thing of `on` was the frame before, but one whose dock's
    spokes lead to it (`spoked`); kept for the next (`_balloon_cells`)."""
    held, out = state.setdefault('_balloon_cells', {}), list(places)
    for k in set(held) - {o[0] for o in on}:
        del held[k]
    for i, o in enumerate(on):
        p, prev = out[i], held.get(o[0])
        if p is None:
            continue
        if prev is not None and i not in spoked and abs(p[0] - prev[0]) <= 1 and abs(p[1] - prev[1]) <= 1:
            out[i] = p = prev
        held[o[0]] = p
    return out


def _dock_points(docks):
    """(the points of `docks`' rings, each ring's middle, the first 16 of the ways between them), (x, y, z) each."""
    return ([at for d in docks for at in d['at']],
            [tuple(sum(float(p[k]) for p in d['at']) / len(d['at']) for k in range(3)) for d in docks],
            [pt for d in docks for pt in (d.get('way') or ())][:16])


def ballooned(state, offer, width, height, travel, docked=()):
    """The viewport's balloons: each of `offer` (`offered`'s) at a thing its key and word on it, on
    a drawing `width` by `height` of the page's view over `travel`, out of the `docked` picture's
    cells; framed lit while F's choice is open; the robot's errand's between its docks (`dock.shown`,
    `spokes`)."""
    now = state.get('now') or {}
    on = fkeys.shown(state, offer, _propped(now))
    if not on and state.get('_balloon_cells'):
        state['_balloon_cells'].clear()
    if not on:
        return {}
    docks = fkeys.paired(on, now.get('docks') or [], REACH_M, ONTO_M)
    bounds = (state.get('slots') or {}).get('bounds')
    anchors = [_dock_anchor(o, bounds) for o in on]
    ring_pts, centres_3d, way_pts = _dock_points(docks)
    cells = gynoid.cells(anchors + ring_pts + centres_3d + way_pts, width, height, yaw=state['yaw'],
                         pitch=state['pitch'], zoom=state['zoom'], travel=travel, pan=viewpoint.panned(state))
    rings, centres = len(on), len(on) + len(ring_pts)
    places = _steadied(state, on, cells[:rings], {d['for'] for d in docks if 'for' in d})
    return balloons.docked(places + cells[rings:centres], [o[:3] for o in on], docks, width, height,
                           state.get('choosing') is not None, frozenset(docked),
                           centres=cells[centres:centres + len(centres_3d)], trail=cells[centres + len(centres_3d):])


def touring(state):
    """Whether the tour (`machine.way.tour`) is commanding the robot."""
    tour = state.get('tour')
    return tour is not None and not tour.done


def cancel_tour(state):
    """The tour ended by a key that acts on the robot; the keys' twist sent again on the next frame."""
    if touring(state):
        state['tour'] = None
        state.setdefault('pad', {})['setpoint'] = None


def said(state, verb, **where):
    """`verb` said, the tour and any held pad keys ended: a gym entry's name or place; `where`
    its thing's place (`at`, x z)."""
    cancel_tour(state)
    pad = state.get('pad')
    if isinstance(pad, dict) and verb != 'hop':
        pad['keys'] = dict.fromkeys(pad.get('keys') or ('w', 's', 'a', 'd', 'q', 'e', 'shift'), False)
        pad['last_seen'], pad['setpoint'] = {}, (0.0, 0.0, 0.0)
    if verb is not None:
        state['body'].send(say=verb, **where)


def hopped(state):
    """A hop, what it is now (`hop`): the verb said."""
    now, sc = state.get('now'), state.get('scanner')
    verb = hop(now, sc.scan(now) if sc is not None and now else [])
    said(state, verb)
    return verb


def chose(state, k=None):
    """The offer keyed F and `k`'s digit said, or the one the robot faces when `k` is None: its verb at its thing (`at`, x z)."""
    got, now = offered(state), state.get('now')
    if k is None:
        pick = [min(got, key=lambda o: _turn(now, o[3]) if (now and o[3] is not None) else -1.0)] if got else []
    else:
        pick = [o for o in got if o[0] == 'F' + DIGITS[k]][:1]
    for _key, verb, _word, at, _thing in pick:
        said(state, verb, **({} if at is None else {'at': (at[0], at[2])}))


def crouched(state):
    """A crouch, or up from one."""
    now = state.get('now') or {}
    said(state, 'stand' if now.get('doing') == CROUCHED else 'crouch')


def run_scenario(state, scen=None):
    """Scene `scen` laid round the robot, the one it is in again with none."""
    cancel_tour(state)
    scen = scen or state.get('scenario', 'flat')
    state['scenario'] = scen
    state['body'].send(scenario=scen)
    state.setdefault('pad', {})['setpoint'] = None


def next_text(state):
    """The gym's other text (`sprung.GYMS`)."""
    state['gym'] = sprung.GYMS[(sprung.GYMS.index(state.get('gym', sprung.GYMS[0])) + 1) % len(sprung.GYMS)]
    state['body'].send(gym=state['gym'])


def step_scenario(state, delta):
    """The scene `delta` on through `floor.SCENARIOS` laid, the one the robot is in with 0."""
    from machine.world import floor
    scens = floor.SCENARIOS
    cur = state.get('scenario', 'flat')
    run_scenario(state, scens[(scens.index(cur) + delta) % len(scens)] if cur in scens else scens[0])


def shoved(state, n):
    """A shove of `n` N along the view, sprung.SHOVE_S long."""
    cancel_tour(state)
    state['body'].send(push=tuple(n * a for a in viewpoint.along(state)), seconds=sprung.SHOVE_S)


def toggle_tour(state):
    """The tour from its start, or ended."""
    from machine.way.tour import HouseTour
    if touring(state):
        cancel_tour(state)
        return
    tr = state['tour'] = HouseTour(loop=True)
    state['llm_last'] = (tr.last_thought, tr.last_cmd)
    state['llm_feed'] = (state.get('llm_feed', []) + [(tr.last_thought, tr.last_cmd)])[-8:]
    rows: list = list(state.get('chat_rows') or ())
    rows.extend([('value', '> start tour'), ('label', '  cmd: ' + tr.last_cmd), (None, tr.last_thought)])
    state['chat_rows'] = rows[-24:]


DOCK, warm, _warmed, release = _chat.DOCK, _chat.warm, _chat.warmed, _chat.release
open_prompt, submit_prompt, _asked = _chat.open_prompt, _chat.submit_prompt, _chat.asked
drain_plan, _dispatch, refused_told = _chat.drain_plan, _chat.dispatch, _chat.refused_told


def status(now):
    """The robot's status: what it is doing; down, counting to its landing again; a text or a command
    refused, why."""
    if now is None:
        return 'STARTING'
    if now['fallen']:
        return 'UP in %.0f s' % max(0.0, now['recover'])
    if now.get('refused'):
        return 'REFUSED  %s' % now['refused']
    return 'LATENT  %s' % NAMED.get(now['doing'], now['doing'])


def _mode_row(name, row):
    ref, z, k, _d = float(row[1]), float(row[2]), float(row[3]), float(row[4])
    s_ref = 0.5 + 0.5 * max(-1.0, min(1.0, ref))
    s_act = 0.5 + 0.5 * max(-1.0, min(1.0, z))
    bar = gauges.gauge(s_act, 8, centre=0.5, marks=((s_ref, gauges.MARK),))
    return (name.rjust(10), Text.from_ansi('%+5.2f %s %+5.2f %4.0f' % (ref, bar, z, k)))


def boxes(now, tour=None):
    """The side column's boxes: each mode asked and as the robot is, its spring's N/m; the scene, what
    each digit says (the keys' bar and help say the rest, `humanoid_keys`)."""
    if not now:
        return []
    says = now.get('says') or (mechatronics.ROBOT,)
    gym_name, entries = says[0], says[1:]
    scen = str(now.get('scenario') or 'flat')
    say_rows = [
        ('control'.rjust(10), '[TOUR] ' + tour.current_label()[:18] if tour is not None and not tour.done
         else 'keys or an agent'),
        ('scenario'.rjust(10), scen[:25]),
        ('situation'.rjust(10), str(now.get('situation') or 'open')[:25]),
        ('objective'.rjust(10), SCENARIO_DESC.get(scen, scen).split('//')[-1].strip()[:25]),
    ]
    items = [(DIGITS[i], NAMED.get(s, str(s)).replace('_', ' '))
             for i, s in enumerate(entries[:len(DIGITS)])]
    for idx in range(0, len(items), 2):
        (k1, n1), rest = items[idx], items[idx + 1:idx + 2]
        say_rows.append((('%s / %s' % (k1, rest[0][0]) if rest else k1).rjust(10),
                         ('%-12s %-12s' % (n1[:12], rest[0][1][:12]) if rest else n1[:25]).rstrip()))
    return [hud('LATENT', [_mode_row(name, row) for name, row in zip(SHORT, now.get('modes') or ())]),
            hud('SAY  ' + gym_name.upper(), say_rows)]


CHAT_ROWS, SPIN_HZ, CHAT_GREETING = _chat.CHAT_ROWS, _chat.SPIN_HZ, _chat.CHAT_GREETING
drawer, chat_box = _chat.drawer, _chat.chat_box
