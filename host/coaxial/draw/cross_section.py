"""The motor in cross-section: stator teeth inside, magnets outside."""
import itertools
import math

from coaxial.draw import cross_frame as _cf, shutter, smooth
from coaxial.draw.ascii3d import CELL_ASPECT
from coaxial.graphics.raster import DOTS_X, DOTS_Y, table

BAR_GAP, BORE, CAN, CAN_WEIGHT = _cf.BAR_GAP, _cf.BORE, _cf.CAN, _cf.CAN_WEIGHT
BRAILLE, BRAILLE_BITS = _cf.BRAILLE, _cf.BRAILLE_BITS
FLOOR_AIR, FLOOR_INSET, GAUGE_INSET = _cf.FLOOR_AIR, _cf.FLOOR_INSET, _cf.GAUGE_INSET
F_BORE, F_CAN_INNER, F_FIT, F_LINE = _cf.F_BORE, _cf.F_CAN_INNER, _cf.F_FIT, _cf.F_LINE
F_MAGNET_IN, F_MAGNET_OUT = _cf.F_MAGNET_IN, _cf.F_MAGNET_OUT
F_TOOTH_IN, F_TOOTH_OUT, LINE_MAX = _cf.F_TOOTH_IN, _cf.F_TOOTH_OUT, _cf.LINE_MAX
Frame, _Radii = _cf.Frame, _cf.Radii
GAUGE_Y, HOLLOW, INK, LEADER_GREY = _cf.GAUGE_Y, _cf.HOLLOW, _cf.INK, _cf.LEADER_GREY
LED_PITCH, LINES, MARK, MARKS = _cf.LED_PITCH, _cf.LINES, _cf.MARK, _cf.MARKS
NORTH, NTC_RAMP, PHASE_CLASS = _cf.NORTH, _cf.NTC_RAMP, _cf.PHASE_CLASS
PHASE_NAMES, PHASE_RAMP = _cf.PHASE_NAMES, _cf.PHASE_RAMP
POINTER, POINTER_GLYPH, POINTER_SEAT = _cf.POINTER, _cf.POINTER_GLYPH, _cf.POINTER_SEAT
RULE_Y, SOA_CLASS = _cf.RULE_Y, _cf.SOA_CLASS
SOA_FLASH, SOA_OK, SOA_TRIP, SOA_WARN = _cf.SOA_FLASH, _cf.SOA_OK, _cf.SOA_TRIP, _cf.SOA_WARN
SOUTH, TEETH, TOOTH_FILL = _cf.SOUTH, _cf.TEETH, _cf.TOOTH_FILL
TOOTH_U, TOOTH_V, TOOTH_W = _cf.TOOTH_U, _cf.TOOTH_V, _cf.TOOTH_W
TRACK, TRAIL, TRAIL_STEPS, TRUTH, WATTS, YOKE = (
    _cf.TRACK, _cf.TRAIL, _cf.TRAIL_STEPS, _cf.TRUTH, _cf.WATTS, _cf.YOKE)
gutters, layout, phase_ink, span = _cf.gutters, _cf.layout, _cf.phase_ink, _cf.span
_bars, _gauge, level, mark, _overlay, tube = (
    _cf.bars, _cf.gauge, _cf.level, _cf.mark, _cf.overlay, _cf.tube)


def drive_shares(amps, full=None):
    """The three phase currents as shares of full scale, or None."""
    if not amps:
        return None
    scale = full or max(abs(a) for a in amps) or 1.0
    return tuple(max(-1.0, min(1.0, a / scale)) for a in amps)


#: What a sample in a seat's table is: a vote a ring casts with its
#: coverage, a tooth-band sample the drive decides, a magnet-band sample
#: the rotor decides.
_FIXED, _TOOTH, _MAGNET = 0, 1, 2

#: Each seat's sample table, by the numbers that place the motor in
#: its box - one per size and cell aspect a page draws at.
_SEATS = {}


def _samples(frame, seat):
    """Every dot the motor reaches, with its four samples in `SUBDOT`
    order, each `(kind, a, b)`: a fixed vote `(class, coverage)`, or the
    `(radius, angle)` of a sample in the tooth band or the magnet band.
    """
    r = seat.radii
    key = (frame.width, frame.height, seat.cx, seat.cy, seat.stretch,
           r.can, r.line)
    return table(_SEATS, key, lambda: _sampled(frame, seat))


def _met(r, radius, phi):
    """What a sample `radius` from the seat's centre at `phi` meets of its rings and bands `r`, None where nothing."""
    if abs(radius - r.bore) <= r.line:
        return _FIXED, BORE, 1.0
    if abs(radius - r.tooth_in) <= r.line:
        return _FIXED, YOKE, 1.0
    if r.tooth_in <= radius <= r.tooth_out:
        return _TOOTH, radius, phi
    if radius <= r.tooth_out:
        return None                              # the gap inside the teeth
    if r.magnet_in <= radius <= r.magnet_out:
        return _MAGNET, radius, phi
    if abs(radius - r.can) <= r.line * CAN_WEIGHT or abs(radius - r.can_inner) <= r.line:
        return _FIXED, CAN, 1.0
    return None


def _sampled(frame, seat):
    """The table `_samples` keeps, built by walking every dot's samples
    through the seat's rings and bands."""
    made, r = [], seat.radii
    for y, x in itertools.product(range(frame.height * DOTS_Y), range(frame.width * DOTS_X)):
        off = [(x + ox - seat.cx, (seat.cy - y - oy) * seat.stretch) for ox, oy in smooth.ROOKS_16]
        met = [_met(r, math.hypot(dx, dy), math.atan2(dy, dx)) for dx, dy in off]
        samples = tuple(one for one in met if one is not None)
        if samples:
            made.append((x, y, samples))
    return made


class Seat:

    """Where the motor sits in its box, and what is left around it."""

    def __init__(self, width, height, left, right, top, bottom,
                 labels, *, leaders, aspect):
        self.floors = max(1, len(list(bottom or ())))
        # A label's row is written on, a leader's `to_row` is past its last:
        # the two are one column of arithmetic with different ends, and the can
        # has to start under both.
        written = [row + 1 for row, _col, _said, _ink in list(labels or [])]
        written += [entry[2] for entry in list(leaders or [])
                    if entry[0] == 0]
        self.reserve = max(written) if written else 0
        self.band = max(1, height - self.floors - self.reserve)
        # A dot is square only when a cell is two by one.
        self.stretch = aspect / DOTS_Y * DOTS_X
        self.cx, self.radii, _, _ = layout(
            width, height, len(left or ()), len(right or ()), rows=self.band,
            stretch=self.stretch)
        # Seated at the top of that band, its first dot in the first row
        # under the reserve.
        self.cy = (self.reserve * DOTS_Y + 0.5
                   + self.radii.can / self.stretch)


#: `_samples` as numpy arrays by the same key: what a frame votes at once.
SEAT_ARRAYS = {}


def _seat_arrays(frame, seat):
    """The seat's samples as arrays, a row a dot and a column a sample in
    `_samples`' order, padded to SUBDOT's four: `kind` (-1 none), `a` and `b`
    as `_samples` has them; and each dot's `x` and `y`."""
    r = seat.radii
    key = (frame.width, frame.height, seat.cx, seat.cy, seat.stretch, r.can, r.line)
    return table(SEAT_ARRAYS, key, lambda: _seat_arrayed(frame, seat))


def _seat_arrayed(frame, seat):
    from tools.cores import raster_draw
    got = raster_draw.csec_seat(frame.width, frame.height, seat)
    if got is not None:
        return got
    from coaxial.model.blocks import numpy as np      # behind the OpenBLAS cap
    made = _samples(frame, seat)
    kind = np.full((len(made), len(smooth.ROOKS_16)), -1, dtype=np.int8)
    a, b = np.zeros(kind.shape), np.zeros(kind.shape)
    for i, (_x, _y, samples) in enumerate(made):
        for j, (k, sa, sb) in enumerate(samples):
            kind[i, j], a[i, j], b[i, j] = k, sa, sb
    return {'kind': kind, 'a': a, 'b': b,
            'x': [x for x, _y, _s in made], 'y': [y for _x, y, _s in made]}


#: Under this share of full scale on every phase the bridge carries nothing: the windings go.
WINDINGS_OFF = 0.02


def _votes(s, r, rotor, slots, poles, drive, blur=0.0):
    """Every 16x sub-dot sample's class (-1 none) this frame."""
    from coaxial.model.blocks import numpy as np
    kind, a, b = s['kind'], s['a'], s['b']
    cls = np.where(kind == _FIXED, a, -1.0).astype(int)

    tooth = kind == _TOOTH
    radius, place = a[tooth], (b[tooth] % math.tau) / (math.tau / slots)
    whole = np.floor(place)
    inside = ((r.tooth_in <= radius) & (radius <= r.tooth_out)
              & ~(place - whole > TOOTH_FILL))
    phase = whole.astype(int) % 3
    got = np.array(PHASE_CLASS)[phase]
    if drive is not None and max(abs(d) for d in drive) < WINDINGS_OFF:
        inside = inside & False
    cls[tooth] = np.where(inside, got, -1)

    magnet = kind == _MAGNET
    radius, place = a[magnet], ((b[magnet] - rotor) % math.tau) / (math.tau / poles)
    x = np.broadcast_to(np.asarray(s['x'], int)[:, None], kind.shape)[magnet]
    y = np.broadcast_to(np.asarray(s['y'], int)[:, None], kind.shape)[magnet]
    threshold = shutter.threshold(x, y)
    north = shutter.exposed(place, blur, 0) > threshold
    south = (~north & (abs(radius - (r.magnet_in + r.magnet_out) / 2.0) <= r.line)
             & (shutter.exposed(place, blur, 1) > threshold))
    cls[magnet] = np.where(north, NORTH, np.where(south, SOUTH, -1))
    return cls


def _body(frame, seat, rotor_deg, slots, poles, drive, blur=0.0):
    """The motor itself, 16x Super-RGSS resolved with L2-optimal Braille."""
    from tools.cores import raster_draw
    s = _seat_arrays(frame, seat)
    if raster_draw.csec_body(frame, s, seat.radii, rotor_deg, slots, poles, drive, blur=blur):
        return
    cls = _votes(s, seat.radii, math.radians(rotor_deg), slots, poles, drive, blur)
    smooth.csec_resolve(frame, s['x'], s['y'], cls)


def rotor_bead(frame, seat, pointer_deg, glyph=None, sweep=0.0):
    """The mark on the rotor, riding the can's rim: its glyph where the shutter's `sweep`,
    degrees, leaves it one, and its streak through the sweep."""
    phi = math.radians(pointer_deg)
    # In the wall, between the can's two edges, so the rings stay whole and the
    # bead runs in the race between them.
    seat_r = seat.radii.can * POINTER_SEAT
    at_x = seat.cx + seat_r * math.cos(phi)
    at_y = seat.cy - seat_r * math.sin(phi) / seat.stretch
    # The nearest cell, measured from its centre.
    col = int(math.floor((at_x - (DOTS_X - 1) / 2.0) / DOTS_X + 0.5))
    row = int(math.floor((at_y - (DOTS_Y - 1) / 2.0) / DOTS_Y + 0.5))
    if abs(sweep) < GLYPH_SWEEP_DEG:
        frame.claim(row, col, POINTER, glyph or POINTER_GLYPH)
    if sweep:
        _wake(frame, seat, phi, seat_r, sweep, (row, col))


#: The sweep past which the mark is its streak alone, degrees: a glyph drawn further on would
#: jump about the can a frame at a time. The streak's dots a dot apart, and the sweep its shade
#: dims from: a mark the length of its streak lights it as much as it lit its own place.
GLYPH_SWEEP_DEG = 30.0
TRAIL_PITCH = 1.0
STREAK_FULL_DEG = 10.0


def _wake(frame, seat, phi, seat_r, sweep, bead_cell):
    """The mark's streak: the `sweep`, degrees, it made in the exposure, on the side it came
    from, a turn at most - dots along the race, and every cell of the can wall in that span in
    one shade of `TRAIL`, dimmer the longer the streak, as a mark smeared over it is.
    """
    length = math.radians(min(360.0, abs(sweep)))
    if length <= 0.0:
        return
    back = -1.0 if sweep > 0.0 else 1.0
    lit = min(1.0, STREAK_FULL_DEG / abs(sweep))
    shade = TRAIL[min(len(TRAIL) - 1, int((1.0 - lit) * len(TRAIL)))]
    steps = max(2, int(seat_r * length / TRAIL_PITCH) + 1)
    for i in range(1, steps + 1):
        a = phi + back * length * i / float(steps)
        frame.put(seat.cx + seat_r * math.cos(a), seat.cy - seat_r * math.sin(a) / seat.stretch,
                  None)
    r = seat.radii
    lo, hi = r.can_inner - r.line - 0.5, r.can + r.line + 0.5
    for row in range(frame.height):
        for col in range(frame.width):
            if not frame.dots[row][col] or (row, col) == bead_cell:
                continue
            dx = col * DOTS_X + (DOTS_X - 1) / 2.0 - seat.cx
            dy = (seat.cy - row * DOTS_Y - (DOTS_Y - 1) / 2.0) * seat.stretch
            if not lo <= math.hypot(dx, dy) <= hi:
                continue
            behind = ((phi - math.atan2(dy, dx)) * -back) % math.tau
            if 0.0 < behind <= length:
                frame.claim(row, col, shade)


def _truth(frame, seat, truth_deg):
    """The angle a shaft sensor says, as a tick in the air gap."""
    phi = math.radians(truth_deg)
    r = seat.radii
    # Through the magnet band, which is the thing it is read against.
    inner, outer = r.magnet_in + 1.5, r.magnet_out - 0.5
    for step in range(int((outer - inner) * 4) + 1):
        radius = inner + step * 0.25
        frame.put(seat.cx + radius * math.cos(phi),
                  seat.cy - radius * math.sin(phi) / seat.stretch, TRUTH)


def _motor(frame, seat, rotor_deg, slots, poles, drive,
             truth_deg=None, *, pointer_deg=None, bead=None, sweep=0.0, blur=0.0):
    """The motor and nothing else: the cross-section, the bench's mark on
    the rim, and the tick a shaft sensor claims; `blur` the pitches the can
    turns in the exposure.
    """
    _body(frame, seat, rotor_deg, slots, poles, drive, blur)
    if truth_deg is not None:
        _truth(frame, seat, truth_deg)
    if pointer_deg is not None:
        rotor_bead(frame, seat, pointer_deg, bead, sweep)


def _instruments(frame, seat, left, right, top, bottom):
    """The gutters and the gauges: everything measured against the motor
    rather than part of it.
    """
    floor = list(bottom or ())
    _bars(frame.dots, frame.owner, frame.width, frame.height, left, right,
          seat.radii, floors=len(floor), reserve=seat.reserve, has_top=bool(top))
    for index, gauge in enumerate(list(top or ())):
        _gauge(frame.dots, frame.owner, frame.width, frame.height,
               GAUGE_INSET, gauge[0], gauge[1],
               n_left=len(left or ()), n_right=len(right or ()), part=(index, len(top)))
    for index, gauge in enumerate(floor):
        _gauge(frame.dots, frame.owner, frame.width, frame.height,
               frame.height - FLOOR_INSET - len(floor) + index,
               gauge[0], gauge[1], n_left=len(left or ()), n_right=len(right or ()),
               peak=gauge[2] if len(gauge) > 2 else None)


def motor(rotor_deg, slots=24, poles=28, width=40, height=22, drive=None,
          truth_deg=None, *, pointer_deg=None, aspect=CELL_ASPECT,
          colour=False, bead=None, sweep=0.0):
    """The motor alone, as text rows - no gutters, no gauges, no legend."""
    frame = Frame(width, height)
    seat = Seat(width, height, None, None, None, None, None, leaders=None, aspect=aspect)
    _motor(frame, seat, rotor_deg, slots, poles, drive,
             truth_deg=truth_deg, pointer_deg=pointer_deg, bead=bead,
             sweep=sweep)
    return frame.lines(phase_ink(drive), colour=colour)


def raster(rotor_deg, slots, poles, width, height, truth_deg, drive,
            *, pointer_deg, left, right, top, bottom, aspect, labels=None,
            leaders=None, rules=None, bead=None, sweep=0.0, blur=0.0):
    """The whole page: the motor, its instruments, and the legend over
    both.
    """
    frame = Frame(width, height)
    seat = Seat(width, height, left, right, top, bottom, labels, leaders=leaders,
                aspect=aspect)
    _motor(frame, seat, rotor_deg, slots, poles, drive,
             truth_deg=truth_deg, pointer_deg=pointer_deg, bead=bead,
             sweep=sweep, blur=blur)
    _instruments(frame, seat, left, right, top, bottom)
    lit = _overlay(frame.dots, frame.text, width, height, labels, leaders,
                   rules)
    return frame, lit



def render(rotor_deg, slots=24, poles=28, width=40, height=22,
           truth_deg=None, amps=None, *, full=None, pointer_deg=None,
           left=None, right=None, top=None, bottom=None,
           aspect=CELL_ASPECT, colour=False, labels=None, leaders=None,
           rules=None, bead=None, sweep=0.0, blur=0.0):
    """The cross-section, `rotor_deg` being how far the can has turned; `blur` the
    magnet pitches it turns in the exposure, signed: sharp at 0, a band past one."""
    poles = max(2, int(poles) - int(poles) % 2)
    slots = max(3, int(slots))
    drive = drive_shares(amps, full)
    frame, lit = raster(rotor_deg, slots, poles, width, height,
                         truth_deg, drive, pointer_deg=pointer_deg, left=left, right=right,
                         top=top, bottom=bottom, aspect=aspect, labels=labels, leaders=leaders, rules=rules,
                         bead=bead, sweep=sweep, blur=blur)
    # The only thing left here is who gets which colour.
    at = {}
    for row, col, said, said_ink in list(labels or []):
        for step in range(len(said)):
            at[(row, col + step)] = said_ink
    for row, col, shade in lit:
        at.setdefault((row, col), shade)
    return '\n'.join(frame.lines(phase_ink(drive), colour=colour, tint=at))


def caption(slots, poles, rotor_deg, slipped=None):
    """One line naming the motor drawn and where the can is."""
    text = '%dN%dP  can %5.1f deg' % (slots, poles, rotor_deg % 360.0)
    if slipped:
        text += '  %+d magnets' % slipped
    return text
