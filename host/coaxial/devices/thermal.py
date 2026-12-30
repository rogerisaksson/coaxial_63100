"""The board's thermal observer, behind `0x6E` device 8."""
import random
from typing import Any, Optional

from coaxial.comm import protocol
from coaxial.comm.protocol import ThermalOp
from coaxial.comm.wire import Reader, label, micro, milli, pack, pages
from coaxial.devices.subsystem import Device
from coaxial.errors import RigError
from coaxial.model import rooms
from coaxial.model.thermal import ALL_NODES, IDENT_SCALES, IDENT_STATES, PHASES
from coaxial.model.thermal_app import APPLICATIONS
from machine.rig.roles import Input

#: Where derating starts, a fraction of a node's ceiling: the record's
#: `soa_throttle_ppm` default (from 0.85: that took a sixth of every burst).
THROTTLE_AT = 0.90

#: The step the board trims its margin in (THERMAL_MARGIN_STEP): the margin it reports stands
#: within this of the cap it follows, the wire's ppm beside.
MARGIN_STEP = 0.001
#: Default settling time after changing thermal observer sample period, s.
SAMPLE_SETTLE_S = 0.3


def at_trip_cap(margin, cap):
    """Whether the margin the envelope acts on is the trip's cap: within a step and a half of
    it. Asked equal to 1e-6, a board said so one poll in sixty."""
    return cap is not None and cap < 1.0 and abs(margin - cap) < 1.5 * MARGIN_STEP

#: `since_save_s` on the wire when the record was never written this boot
#: - always, since MINOR 16: the board keeps nothing it identified.
_NEVER_SAVED = 0xFFFFFFFF

#: An edge's K/W on the wire when the edge is open.
OPEN_EDGE = -1

#: Minimum protocol minors and counted reply shapes for ThermalOp.STATE, BUDGET and IDENT.
STATE_MINOR, BUDGET_MINOR, IDENT_MINOR = 13, 32, 26
STATE_SHAPE = {'at': 5, 'head': 6, 'stride': 4, 'tail': 55}
BUDGET_SHAPE = {'at': 0, 'head': 1, 'stride': 5, 'tail': 41}
IDENT_SHAPE = {'at': 2, 'head': 3, 'stride': 8, 'tail': 37}


def application(name):
    """An application's index on the wire, or a raise naming them."""
    if name not in APPLICATIONS:
        raise RigError('an application is one of %s' % ', '.join(APPLICATIONS))
    return APPLICATIONS.index(name)


def _node(index):
    return label(ALL_NODES, index, 'node')


def _index(node):
    """A node by name or by index, as the wire wants it."""
    return ALL_NODES.index(node) if isinstance(node, str) else int(node)


def _thermometer(r):
    """A flag and a centi-degree value, both always on the wire; the value
    counts only when the flag says it was measured.
    """
    measured = bool(r.u8())
    value = r.centi()
    return value if measured else None


def _node_row(page):
    return {'capacity': page.milli(),
            'to_ambient': page.milli(),
            'area_share': page.micro(),
            'rth_die': page.milli(),
            'forced': page.milli()}


def _edge(r):
    a, b = r.u8(), r.u8()
    return (_node(a), _node(b), r.milli())


class ThermalControl(Input):

    """The thermal observer's verbs, once, over what the board and the stand-in implement.

    read()      the estimate, `state()`
    reset()     forget what was identified: scales to one, UNCERTAIN, the margin at the floor
    configure(**settings)   the record's thermal fields in SI; what each took:
        sample_every_s, sample_settle_s                   how often the NTC borrows AFE_ON
        clock                                             thermal s per wall s, whole
        margin_floor                                      (0, 1] of every span
        application                                       what it is mounted in, APPLICATIONS
        board_to_ambient, board_capacity                  the bulk: K/W, J/K
        winding_limit_c, winding_k_per_w, winding_j_per_k  0 C disables it
        node=, to_board, capacity                         a node's first path out, J/K
        node=, limit_c, throttle_at                       a node's ceiling, derating from
        edge=, k_per_w                                    an edge by index; None opens it
    wep(seconds)  war emergency power: the clamp's thermal derate held at one that long, 2 s at the most,
        the trip standing: a host's last resort where a wreck is near (WEP); 0 ends it
    """

    # What the class this mixes into brings.
    _reset_identification: Any
    _wep: Any

    #: setting -> (its keys, the primitive, defaults)
    SETTINGS = {
        'sample': (('sample_every_s', 'sample_settle_s'), '_set_sample',
                   {'sample_settle_s': 0.3}),
        'margin_floor': (('margin_floor',), '_set_margin_floor', {}),
        'application': (('application',), '_set_application', {}),
        'clock': (('clock',), '_set_clock', {}),
        'board': (('board_to_ambient', 'board_capacity'), '_set_board', {}),
        'winding': (('winding_limit_c', 'winding_k_per_w', 'winding_j_per_k'), '_set_winding',
                    {}),
        'node': (('node', 'to_board', 'capacity'), '_set_node', {}),
        'limit': (('node', 'limit_c', 'throttle_at'), '_set_limit', {'throttle_at': THROTTLE_AT}),
        'edge': (('edge', 'k_per_w'), '_set_edge', {}),
    }
    _WHERE = ('node', 'edge')

    def read(self, count=None, timeout=None):
        return self.state()

    def wep(self, seconds):
        return self._wep(seconds)

    def reset(self):
        return self._reset_identification()

    def _chosen(self, settings):
        """[(a setting's name, its row of SETTINGS)] of those `settings` name; refused where one is none of them, or
        says where and not what."""
        known = {k for keys, _, _ in self.SETTINGS.values() for k in keys}
        unknown = sorted(set(settings) - known)
        if unknown:
            raise RigError('no thermal setting %s - there are %s'
                           % (', '.join(unknown), ', '.join(sorted(known))))
        chosen = [(name, spec) for name, spec in self.SETTINGS.items()
                  if any(k in settings for k in spec[0] if k not in self._WHERE)]
        if settings and not chosen:
            raise RigError('%s names where, not what: to_board and capacity, limit_c, or '
                           'k_per_w' % ' and '.join(sorted(settings)))
        return chosen

    def configure(self, **settings):
        done = {}
        for name, (keys, primitive, defaults) in self._chosen(settings):
            missing = [k for k in keys if k not in settings and k not in defaults]
            if missing:
                raise RigError('%s needs %s' % (name, ', '.join(missing)))
            done[name] = getattr(self, primitive)(*[settings.get(k, defaults.get(k))
                                                    for k in keys])
        return done


class Thermal(Device, ThermalControl, device=protocol.DEVICE_THERMAL):

    """What each region of the board is at: one measurement, the rest model."""

    #: The room an emulated board's world is laid in and its tour, None until one is.
    _room: Optional[dict] = None

    def state(self):
        """The thermal observer's state."""
        r = Reader(self._op(ThermalOp.STATE,
                            reply_shape=self._shape(STATE_MINOR, STATE_SHAPE)))
        ntc = _thermometer(r)
        nodes = {_node(i): r.centi() for i in range(r.u8())}

        got = {
            'ntc': ntc,
            'nodes': nodes,
            'ambient': r.centi(),
            'expected_ntc': r.centi(),
            'seconds': r.u32(),
            'settled': bool(r.u8()),
            'sample_every_s': r.milli('u32'),
            'sample_settle_s': r.milli('u32'),
        }

        # The other two thermometers.
        for name in ('afe', 'mcu'):
            got[name] = _thermometer(r)

        got['seen_s_ago'] = r.milli('u32')
        got['steps'] = r.u32()
        got['error'] = ((got['expected_ntc'] - ntc)
                        if ntc is not None else None)
        # MINOR 13: each leg's FET junction over its node - half the node's
        # watts through R_th,JC - and the rotor speed the air paths were
        # evaluated at.
        if r.remaining >= 16:
            got['junction_over'] = [r.centi() for _ in PHASES]
            got['speed_rpm'] = r.i32()
        return got

    def network(self):
        """The graph the board runs: every node's capacity, air path, share
        of the face, junction-per-watt and forced-convection gain, and
        every edge's two nodes and K/W - what the record overlays on the
        core's defaults, as the observer holds it now.
        """
        nodes = {_node(i): _node_row(page)
                 for page in pages(self._nodes_from) for i in page.indices()}
        r = Reader(self._op(ThermalOp.EDGES))
        edges = [_edge(r) for _ in range(r.u8())]
        return {'nodes': nodes, 'edges': edges}

    def _nodes_from(self, first):
        return self._op(ThermalOp.NODES, pack(('u8', first)))

    def _set_edge(self, edge, k_per_w):
        on_wire = OPEN_EDGE if k_per_w is None else milli(k_per_w)
        return self._ack(ThermalOp.SET_EDGE,
                         pack(('u8', int(edge)), ('i32', on_wire)))

    def budget(self):
        """What is left of the thermal budget, per node."""
        r = Reader(self._op(ThermalOp.BUDGET,
                            reply_shape=self._shape(BUDGET_MINOR, BUDGET_SHAPE)))
        used = {_node(i): r.fraction() for i in range(r.u8())}

        worst = r.fraction()
        index = r.u8()
        millis = r.i32()
        got = {
            'used': used,
            'worst': worst,
            'worst_node': _node(index),
            'seconds_to_limit': (millis / 1000.0) if millis >= 0 else None,
            'throttling': bool(r.u8()),
            'tripped': bool(r.u8()),
            'trips': r.u32(),
        }
        # MINOR 11 appended the three below.
        if r.remaining >= 4:
            got['derate'] = r.micro()
            got['soak_j'] = {_node(i): r.milli() for i in range(len(used))}
            got['duty'] = [r.micro() for _ in PHASES]
        # MINOR 12: the winding - the one node that is not on the board.
        if r.remaining >= 9:
            got['winding_c'] = r.centi()
            got['winding_used'] = r.fraction()
            got['winding_derate'] = r.micro()
        # MINOR 32: the current the stage may carry now, every node the clamp reaches
        # keeping its reaction window to its throttle point.
        if r.remaining >= 4:
            got['hold_amps'] = r.milli()
        return got

    def identification(self, **kwargs):
        """The online identification beside the observer (MINOR 14)."""
        shape = self._shape(IDENT_MINOR, IDENT_SHAPE)
        if shape is not None:
            kwargs.setdefault('reply_shape', shape)
        r = Reader(self._op(ThermalOp.IDENT, **kwargs))
        state = label(IDENT_STATES, r.u8(), 'state')
        mask = r.u8()
        names = [label(IDENT_SCALES, k, 'scale') for k in range(r.u8())]
        scales, sigma = {}, {}
        for name in names:
            scales[name] = r.milli()
            sigma[name] = r.milli()
        got = {'state': state, 'scales': scales, 'sigma': sigma,
               'online': [n for k, n in enumerate(names) if (mask >> k) & 1],
               'innovation_k': r.milli(),
               'margin': r.micro(),
               'updates': r.u32(), 'saves': r.u32()}
        since = r.u32()
        got['since_save_s'] = None if since == _NEVER_SAVED else since
        # MINOR 15: the room as identified beside the scales, and how sure -
        # the board has no ambient sensor.
        if r.remaining >= 8:
            got['ambient'] = r.centi()
            got['ambient_sigma'] = r.centi()
        # MINOR 16: the floor the margin rises from.
        if r.remaining >= 4:
            got['margin_floor'] = r.micro()
        # MINOR 17: the trip cap as it stands, one with no trip in hand.
        if r.remaining >= 4:
            got['trip_cap'] = r.micro()
        # MINOR 26: what it is mounted in.
        if r.remaining >= 1:
            got['application'] = label(APPLICATIONS, r.u8(), 'application')
        if self._room is not None:
            got['truth'] = self._toured(self._room, got['state'] == 'STABLE')
        return got

    def _reset_identification(self):
        return self._ack(ThermalOp.IDENT_RESET)

    def _set_margin_floor(self, floor):
        return self._ack(ThermalOp.SET_MARGIN, pack(('i32', micro(floor))))

    def _set_application(self, name):
        """Op 15; an emulated board's world laid so as well, as the stand-in lays its truth."""
        took = self._ack(ThermalOp.APPLICATION, pack(('u8', application(name))))
        mount = getattr(getattr(self.board.transport, 'serial', None), 'mount', None)
        if mount is not None:
            mount(application(name))
        return took

    def airspeed(self, m_s, truth=None):
        """The frame's airspeed across the board, m/s, as the host knows it: its observer's
        beside the rotor's wash in the airstream, held a second (op 16). `truth`, the air an
        emulated board's world flies in - native's, Renode's - as the stand-in's truth; a board
        has its own."""
        flown = getattr(getattr(self.board.transport, 'serial', None), 'airspeed', None)
        if truth is not None and flown is None:
            raise RigError('a board flies in its own air - an emulated board\'s world and the '
                           'stand-in\'s truth are told one')
        took = self._ack(ThermalOp.AIRSPEED, pack(('u32', milli(m_s))))
        if truth is not None and flown is not None:
            flown(float(truth))
        return took

    def _world(self):
        """The room hook of the world under an emulated board - native's, Renode's - or None."""
        return getattr(getattr(self.board.transport, 'serial', None), 'room', None)

    def situation(self, name=None, switching=None):
        """An emulated board's world laid in a room - `rooms.SITUATIONS` by name, 'random' for
        another, 'tour' for `rooms.TOUR`, moved on by the identification's own STABLE - as the
        stand-in lays its truth (`SimulatedThermal.situation`). A board has no truth to lay."""
        if self._world() is None or switching:
            raise RigError('a board has no ground truth to put in a situation - the stand-in '
                           '(simulated=True) and an emulated board\'s world have: %s, random, '
                           'or tour' % ', '.join(rooms.SITUATIONS))
        if name is not None:
            self._lay(name)
        return self.truth()

    def _lay(self, name):
        """The world into `name`'s room, the tour's next for 'tour', stood from now on the
        observer's clock: the room laid."""
        world, was = self._world(), self._room or {}
        if world is None:
            raise RigError('a board has no world to lay a room in')
        if name == 'tour':
            stop = rooms.next_stop(was.get('situation'))
        elif name == 'random':
            stop = random.choice([n for n in rooms.SITUATIONS if n != was.get('situation')])
        elif name in rooms.SITUATIONS:
            stop = name
        else:
            raise RigError('a situation is one of %s, random, or tour'
                           % ', '.join(rooms.SITUATIONS))
        laid = rooms.SITUATIONS[stop]
        world(laid['ambient'], laid['air'], laid['capacity'])
        now = self.state()['seconds']
        self._room = {'situation': stop, 'tour': name == 'tour', 'earned_s': 0.0,
                      'since_s': now, 'read_s': now, 'switches': was.get('switches', -1) + 1}
        return self._room

    def _toured(self, room, stable):
        """`room`'s truth, the tour stepped on the observer's clock since the last read: the gap
        STABLE when both its reads were - the one before the first counted whole, the room moved
        61 s after STABLE where it is earned at 100."""
        now = self.state()['seconds']
        stop = False
        if room['tour']:
            room['earned_s'], stop = rooms.step(
                room['earned_s'], stable and room.get('stable', False), now - room['read_s'],
                now - room['since_s'], room['situation'])
        if stop:
            room = self._lay('tour')
        room['read_s'], room['stable'] = now, stable
        return self.truth()

    def load_cycle(self, amps=None, on_s=None, off_s=None):
        """A board's load is the drive's and the bench's to put through it -
        `tools/bench/switch.py`, `tools/bench/pulse.py`, the drive - not the
        observer's to lay on from here: that is the stand-in's
        (`SimulatedThermal.load_cycle`), where a page in simulated mode
        cycles 30 A on and off so the map's regions warm and cool.
        """
        raise RigError('a board has no load to lay on from the observer - '
                       'the drive and tools/bench/switch.py put current through '
                       'it; the stand-in (simulated=True) cycles one')

    def fast_forward(self, model_seconds, seen=None, live=False):
        """A board runs on the wall clock: taking a model ahead is the
        stand-in's (`SimulatedThermal.fast_forward`).
        """
        raise RigError('a board runs on the wall clock and cannot be run ahead - '
                       'the stand-in (simulated=True) can')

    def truth(self):
        """The room an emulated board's world was laid in, as the stand-in tells its truth
        (`SimulatedThermal.truth`); a board has none beside its estimate."""
        room = self._room
        if room is None:
            raise RigError('a board has no ground truth to tell - state() is its estimate; '
                           'the stand-in (simulated=True) has one, and an emulated board\'s '
                           'world once situation() lays its room')
        laid = rooms.SITUATIONS[room['situation']]
        return {'situation': room['situation'], 'air': laid['air'],
                'capacity': laid['capacity'], 'ambient': laid['ambient'],
                'switches': room['switches'], 'since_s': room['read_s'] - room['since_s'],
                'switching': False, 'tour': room['tour'], 'load_a': None}

    @property
    def SITUATIONS(self):
        """The rooms an emulated board's world takes (coaxial.model.rooms); a board is in the
        one it is in."""
        if self._world() is None:
            raise RigError('a board has no situations to name - it is in the room it is in; '
                           'the stand-in (simulated=True) and an emulated board have them')
        return rooms.SITUATIONS

    @property
    def TOUR(self):
        """The round of rooms an emulated board's world takes (coaxial.model.rooms)."""
        if self._world() is None:
            raise RigError('a board takes no tour of rooms - the stand-in (simulated=True) and '
                           'an emulated board do')
        return rooms.TOUR

    def _set_winding(self, limit_c, k_per_w, j_per_k):
        return self._ack(ThermalOp.SET_WINDING, pack(
            ('i32', milli(limit_c)), ('i32', milli(k_per_w)),
            ('i32', milli(j_per_k))))

    def _set_limit(self, node, limit_c, throttle_at=THROTTLE_AT):
        return self._ack(ThermalOp.SET_LIMIT, pack(
            ('u8', _index(node)), ('i32', milli(limit_c)),
            ('i32', micro(throttle_at))))

    def _wep(self, seconds):
        return self._ack(ThermalOp.WEP, pack(('u32', milli(seconds))))

    def _set_clock(self, haste):
        if haste != int(haste):
            raise RigError('the thermal clock is whole thermal seconds a second, not %r' % haste)
        return self._ack(ThermalOp.SET_CLOCK, pack(('u32', int(haste))))

    def _set_sample(self, every_s, settle_s=SAMPLE_SETTLE_S):
        return self._ack(ThermalOp.SET_SAMPLE, pack(
            ('u32', milli(every_s)), ('u32', milli(settle_s))))

    def _set_node(self, node, to_board, capacity):
        return self._ack(ThermalOp.SET_NODE, pack(
            ('u8', _index(node)), ('i32', milli(to_board)),
            ('i32', milli(capacity))))

    def _set_board(self, to_ambient, capacity):
        return self._ack(ThermalOp.SET_BOARD, pack(
            ('i32', milli(to_ambient)), ('i32', milli(capacity))))
