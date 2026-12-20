"""Static protractor face geometry, sub-dial scales, and 16x sub-dot sample arrays."""
import math

from coaxial.draw import smooth
from coaxial.graphics.raster import DOTS_X, DOTS_Y, table
from machine.rig import ansi, hud_locale

#: Dots between the rim and the ring the numbers stand on, and the room
#: their own row needs beyond that. The face is sized to whatever is left
#: - a protractor whose numbers fall off the frame is not a reference.
LABEL_GAP = 7

#: The graduations, in dots inward from the rim. Every 6 degrees like the
#: reference face, heavier every 30. The minor tick is short enough that
#: sixty of them read as a scale rather than as a second ring. On a rim of
#: MICRO_RIM dots or more, a micro tick each 3 degrees.
MINOR_TICK, MAJOR_TICK = 2.5, 6.0
MICRO_TICK, MICRO_RIM = 1.2, 60.0
#: Degrees between the major ticks.
MAJOR_STEP = 30

#: The bezel: a ring BEZEL_GAP dots outside the rim.
BEZEL_GAP = 3.0
#: Half the bezel's width, a share of the face's line; half a notch's, in dots.
BEZEL_HALF, NOTCH_HALF = 0.6, 0.6

#: The crosshair: dotted along the axes, a dot each CROSS_PITCH, from the hub
#: to the sweep band; its horizontal arm alone where the sub-dials stand.
CROSS_PITCH = 3

#: Dials in the dial: on a rim of SUB_RIM dots or more, the field in the face's upper
#: half and the die in its lower - each SUB_R of the rim across, its centre SUB_OFF of
#: the rim off the hub. SEGMENTS LED segments round SUB_ARC degrees, SEG_DEPTH dots
#: deep, SEG_FILL of their pitch lit and dark teal off; lit to the reading in the
#: phosphor of the band it is in (BAND_INK: cool under, cyan in, red past), the leading one
#: white-hot; a notch NOTCH long outside the arc at each band edge; the reading and its
#: kana name (SUB_NAMES) at the centre (hands and arcs read as a watch's).
SUB_RIM = 30.0
SUB_R, SUB_OFF = 0.27, 0.44
SUB_ARC = 270.0
SEGMENTS = 24
SEG_DEPTH, SEG_FILL = 3.0, 0.68
NOTCH = 1.5
SUB_NAMES = hud_locale.pack()['sub_names']

#: How wide a major tick is at the rim, in dots across. A tick one dot
#: wide is a tick one dot wide wherever it points; two make the difference
#: between the thirties and the sixes visible without a second colour.
MAJOR_WIDE = 1.2
#: A face line's width in dots: its share of the rim's radius, and the least that still draws.
LINE_OF_RIM, LINE_MIN = 0.020, 0.8

#: The reading's band, swept from zero inside the scale: radii in dots from
#: the rim. Two deep: at four it outweighed the needle.
SWEEP_OUT, SWEEP_IN = 9.0, 11.0

#: The sweep fades behind the needle - bright where it has just been, to black,
#: not grey; at one weight it outshouted the
#: needle. In SWEEP_STEPS steps. SWEEP_FADE is how far back a still shows it,
#: having no history to decay.
SWEEP_FADE = math.radians(70.0)
SWEEP_STEPS = 8

#: The phosphor: where the needle has been, decaying wherever it is not (bins
#: round the dial, seconds brightness takes to halve), trailing whichever way
#: the needle turns.
TRAIL_BINS = 720
TRAIL_HALF_S = 0.55

#: The needle: its stop short of the graduations and its half width at hub
#: and tip - a crisp line, tapering to the reading end.
NEEDLE_CLEAR = 3.0
NEEDLE_ROOT, NEEDLE_TIP = 0.75, 0.35

#: The hub, a ring HUB_R across and RING thick: hollow - a filled disc read as a
#: watch's. No ball at the needle's tip.
HUB_R, RING = 2.6, 0.7

#: No magnet below this: the angle is noise (2 G with nothing mounted, the
#: heading wandering 27 degrees). One constant for the needle and caption.
WEAK_GAUSS = 30

#: Cell classes; the highest present wins. The hub outranks the needle (it
#: passes under), and the needle passes under the sub-dials: none of it inside
#: their discs. The tail is one class per fade step, SWEEP[-1] nearest the
#: needle, so a shared cell takes the newer.
(CROSS, BEZEL, FACE, MICRO, MINOR, MAJOR, SEG_OFF, NOTCH_MARK) = range(8)
SWEEP = tuple(range(NOTCH_MARK + 1, NOTCH_MARK + 1 + SWEEP_STEPS))
(NEEDLE, SEG_LOW, SEG_OK, SEG_HOT, SEG_LEAD, HUB) = range(SWEEP[-1] + 1, SWEEP[-1] + 7)

#: The bands' phosphor: under, in, past - the side scales' and the sub-dials'.
BAND_INK = ((70, 130, 235), (40, 225, 200), (255, 64, 48))

#: One light: the instrument (rim, graduations, hub) in `cross_section`'s deep teal
#: 23, the thirties brighter, the reading the only warm thing - five colours
#: read as a party. The tail's ramp is the needle's amber from 0.8 of it down
#: to near black, so it reads as where the needle has been, fading out.
SWEEP_RAMP = tuple(tuple(int(ch * (0.1 + 0.7 * i / (SWEEP_STEPS - 1)))
                         for ch in (255, 176, 0)) for i in range(SWEEP_STEPS))

#: Each part's ink: a colour of three bytes, or the terminal's palette's number.
INK = dict([(CROSS, (20, 52, 58)), (BEZEL, 23), (FACE, 30), (MICRO, 23), (MINOR, 30),
            (MAJOR, 44), (SEG_OFF, (16, 46, 50)), (NOTCH_MARK, 44),
            (SEG_LOW, BAND_INK[0]), (SEG_OK, BAND_INK[1]), (SEG_HOT, BAND_INK[2]),
            (SEG_LEAD, (220, 255, 250)), (NEEDLE, ansi.AMBER), (HUB, 44)]
           + list(zip(SWEEP, SWEEP_RAMP)))
#: A sub-dial's kana name.
NAME_INK = (40, 120, 130)

#: The graduation numbers. Ash, like every other caption here: they name
#: the scale and the reading is what the eye is meant to find.
LABEL_INK = ansi.ASH


#: The scales: the die -40 to 150 C (A1335 datasheet), the field 0-1200 G.
#: Each in three bands, blue under normal, green, red past: the die's normal is where this board works, 15-65 C (the
#: thermal ramp read a room-temperature die as cold); the field's is the
#: datasheet's recommended 300-1000 G - weak or absent under, too close past.
DIE_RANGE = (-40.0, 150.0)
DIE_TICKS = (-40, 0, 50, 100, 150)
DIE_BAND = (15.0, 65.0)
FIELD_RANGE = (0.0, 1200.0)
FIELD_TICKS = (0, 300, 600, 900, 1200)
FIELD_BAND = (300.0, 1000.0)
#: (range, band, ticks) of each, as a sub-dial takes them.
FIELD = (FIELD_RANGE, FIELD_BAND, FIELD_TICKS)
DIE = (DIE_RANGE, DIE_BAND, DIE_TICKS)


class Geometry:

    """Where everything on one face goes, in dots."""

    def __init__(self, width, height):
        self.cx = width * DOTS_X / 2.0 - 0.5
        self.cy = height * DOTS_Y / 2.0 - 0.5
        # Bounded by whichever way round the box is tighter, less the room the
        # numbers need outside the rim.
        self.rim = (min(width * DOTS_X, height * DOTS_Y) / 2.0
                    - LABEL_GAP - DOTS_Y - 1.0)
        # A dot at most: grown with the rim it made the rim a fuzzy band.
        self.line = max(LINE_MIN, min(1.0, self.rim * LINE_OF_RIM))
        self.label = self.rim + LABEL_GAP + DOTS_Y / 2.0
        self.needle = self.rim - MAJOR_TICK - NEEDLE_CLEAR
        # The sub-dials, (centre's height, radius, range, band, ticks), or none.
        r, off = self.rim * SUB_R, self.rim * SUB_OFF
        self.subs: tuple = (((off, r) + FIELD, (-off, r) + DIE) if self.rim >= SUB_RIM else ())


def sweep_span(degrees):
    """The reading as a span from zero, counter-clockwise, in radians."""
    return math.radians(degrees % 360.0)


#: A sample in the band the sweep may light, decided per reading.
_SWEEP_BAND = object()
#: A sample in a sub-dial's disc that nothing of its own lights: air the needle
#: passes under.
_UNDER = object()

#: The face's sample tables by (width, height, aspect) - one per size
#: a page draws at.
FACES = {}


def _ticked(radius, phi, geom):
    """The class of the graduation a sample stands on, or None."""
    ticks = ((MAJOR_STEP, MAJOR_TICK, MAJOR_WIDE, MAJOR), (6, MINOR_TICK, 0.0, MINOR))
    if geom.rim >= MICRO_RIM:
        ticks += ((3, MICRO_TICK, 0.0, MICRO),)
    for step, depth, wide, cls in ticks:
        pitch = math.radians(step)
        off = abs(((phi + pitch / 2.0) % pitch) - pitch / 2.0)
        if (off * radius <= max(wide, geom.line) / 2.0
                and geom.rim - depth <= radius <= geom.rim):
            return cls
    return None


def _fixed(radius, phi, geom):
    """What the face alone puts at a sample, in the order the drawing layers
    them: the hub, a graduation, the rim, the band the sweep may light,
    or nothing.
    """
    if radius <= HUB_R:
        return HUB if radius >= HUB_R - RING else None
    ticked = _ticked(radius, phi, geom)
    if ticked is not None:
        return ticked
    if abs(radius - geom.rim) <= geom.line:
        return FACE
    if abs(radius - geom.rim - BEZEL_GAP) <= geom.line * BEZEL_HALF:
        return BEZEL
    if geom.rim - SWEEP_IN <= radius <= geom.rim - SWEEP_OUT:
        return _SWEEP_BAND
    dx, dy = radius * math.cos(phi), radius * math.sin(phi)
    for which, (oy, r, span, band, _ticks) in enumerate(geom.subs):
        cls = _sub_fixed(dx, dy - oy, r, span, band, which)
        if cls is not None:
            return cls
    if HUB_R + 2.0 < radius < geom.rim - SWEEP_IN - 2.0 and int(radius) % CROSS_PITCH == 0:
        if abs(dy) <= 0.5 or (not geom.subs and abs(dx) <= 0.5):
            return CROSS
    return None


def sub_share(value, span):
    return max(0.0, min(1.0, (value - span[0]) / (span[1] - span[0])))


def _sub_fixed(sx, sy, r, span, band, which):
    """What sub-dial `which` puts at (sx, sy) off its centre: ('seg', which, k)
    for its k-th segment - lit or not is the reading's - a notch at a band edge,
    _UNDER for the rest of its disc, which the needle passes under, or None off
    it. The sub-dial's scale runs SUB_ARC clockwise from its lower left."""
    sr = math.hypot(sx, sy)
    if sr > r + 1.0 + NOTCH:
        return None
    turned = (90.0 + SUB_ARC / 2.0 - math.degrees(math.atan2(sy, sx))) % 360.0
    if sr < r - SEG_DEPTH or turned > SUB_ARC:
        return _UNDER
    if sr > r:
        for value in band:
            off = math.radians(abs(turned - SUB_ARC * sub_share(value, span)))
            if off * sr <= NOTCH_HALF and sr >= r + 1.0:
                return NOTCH_MARK
        return _UNDER
    pitch = SUB_ARC / SEGMENTS
    k = min(SEGMENTS - 1, int(turned / pitch))
    return ('seg', which, k) if turned - k * pitch <= SEG_FILL * pitch else _UNDER


def dot_samples(width, height, aspect):
    """Every dot within the face, with its samples in `SUBDOT` order - `(dx,
    dy, radius, angle, what the face alone puts there)`.
    """
    return table(FACES, (width, height, aspect),
                 lambda: _sampled(width, height, aspect))


def _sampled(width, height, aspect):
    """The table `dot_samples` keeps, built by walking every dot's samples
    over the face."""
    geom = Geometry(width, height)
    stretch = aspect / DOTS_Y * DOTS_X
    made = []
    for y in range(height * DOTS_Y):
        for x in range(width * DOTS_X):
            samples = []
            for ox, oy in smooth.ROOKS_16:
                dx, dy = x + ox - geom.cx, (geom.cy - y - oy) * stretch
                radius = math.hypot(dx, dy)
                if radius > geom.rim + BEZEL_GAP + geom.line + 1.0:
                    continue
                phi = math.atan2(dy, dx) % math.tau
                samples.append((dx, dy, radius, phi,
                                _fixed(radius, phi, geom)))
            if samples:
                made.append((x, y, tuple(samples)))
    return made


#: `dot_samples` as numpy arrays by the same key: what a frame classifies at once.
ARRAYS = {}


def arrays(width, height, aspect):
    """The face's samples as arrays, one entry a sample - `dot` its dot's index,
    `dx dy phi`, `base` what it is past the needle and the sweep (-1 air),
    `needle` whether the needle may take it, `sweep` in the band, `seg` its
    sub-dial segment (which * SEGMENTS + k, else -1) - and one a dot: `cell`
    (-1 off the frame) and `bit`."""
    return table(ARRAYS, (width, height, aspect), lambda: _arrayed(width, height, aspect))


def _classed(fixed):
    """(segment or -1, the class alone or -1, whether the needle may take it, whether in the sweep's band) of what the
    face alone puts at a sample."""
    seg = fixed[1] * SEGMENTS + fixed[2] if isinstance(fixed, tuple) else -1
    plain = not (seg >= 0 or fixed is _UNDER or fixed is _SWEEP_BAND or fixed is None)
    return seg, fixed if plain else -1, seg < 0 and fixed is not _UNDER and fixed not in (HUB, NOTCH_MARK), (
        fixed is _SWEEP_BAND)


def _arrayed(width, height, aspect):
    from tools.cores import raster_draw
    got = raster_draw.dial_arrays(width, height, aspect)
    if got is not None:
        return got
    from coaxial.model.blocks import numpy as np      # behind the OpenBLAS cap
    cols = {k: [] for k in ('dot', 'dx', 'dy', 'phi', 'base', 'needle', 'sweep', 'seg', 'cell', 'didx')}
    for i, (x, y, samples) in enumerate(dot_samples(width, height, aspect)):
        col, row = x // DOTS_X, y // DOTS_Y
        cols['cell'].append(row * width + col if 0 <= row < height and 0 <= col < width else -1)
        cols['didx'].append((x % DOTS_X) * DOTS_Y + (y % DOTS_Y))
        for dx, dy, _radius, phi, fixed in samples:
            for key, value in zip(('dot', 'dx', 'dy', 'phi', 'seg', 'base', 'needle', 'sweep'),
                                  (i, dx, dy, phi, *_classed(fixed))):
                cols[key].append(value)
    return {k: np.array(v) for k, v in cols.items()}
