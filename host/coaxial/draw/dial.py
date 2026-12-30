"""The shaft angle, drawn as a protractor in the dot matrix."""
import math
import time

from coaxial.devices import angle
from coaxial.devices.scaling import KELVIN_AT_ZERO_C
from coaxial.draw import dial_face as _df, smooth
from coaxial.draw.ascii3d import CELL_ASPECT
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, cell, DOTS_X, DOTS_Y
from machine.rig import ansi, hud_locale

BAND_INK = _df.BAND_INK
BEZEL, BEZEL_GAP, CROSS, CROSS_PITCH = _df.BEZEL, _df.BEZEL_GAP, _df.CROSS, _df.CROSS_PITCH
DIE, DIE_BAND, DIE_RANGE, DIE_TICKS = _df.DIE, _df.DIE_BAND, _df.DIE_RANGE, _df.DIE_TICKS
FACE, HUB, HUB_R, RING = _df.FACE, _df.HUB, _df.HUB_R, _df.RING
FIELD, FIELD_BAND, FIELD_RANGE, FIELD_TICKS = _df.FIELD, _df.FIELD_BAND, _df.FIELD_RANGE, _df.FIELD_TICKS
INK, LABEL_GAP, LABEL_INK, NAME_INK = _df.INK, _df.LABEL_GAP, _df.LABEL_INK, _df.NAME_INK
MAJOR, MAJOR_TICK, MAJOR_WIDE = _df.MAJOR, _df.MAJOR_TICK, _df.MAJOR_WIDE
MICRO, MICRO_RIM, MICRO_TICK = _df.MICRO, _df.MICRO_RIM, _df.MICRO_TICK
MINOR, MINOR_TICK = _df.MINOR, _df.MINOR_TICK
NEEDLE, NEEDLE_CLEAR, NEEDLE_ROOT, NEEDLE_TIP = _df.NEEDLE, _df.NEEDLE_CLEAR, _df.NEEDLE_ROOT, _df.NEEDLE_TIP
NOTCH, NOTCH_MARK, SEGMENTS = _df.NOTCH, _df.NOTCH_MARK, _df.SEGMENTS
SEG_DEPTH, SEG_FILL = _df.SEG_DEPTH, _df.SEG_FILL
SEG_HOT, SEG_LEAD, SEG_LOW, SEG_OFF, SEG_OK = _df.SEG_HOT, _df.SEG_LEAD, _df.SEG_LOW, _df.SEG_OFF, _df.SEG_OK
SUB_ARC, SUB_NAMES, SUB_OFF, SUB_R, SUB_RIM = _df.SUB_ARC, _df.SUB_NAMES, _df.SUB_OFF, _df.SUB_R, _df.SUB_RIM
SWEEP, SWEEP_FADE, SWEEP_IN, SWEEP_OUT = _df.SWEEP, _df.SWEEP_FADE, _df.SWEEP_IN, _df.SWEEP_OUT
SWEEP_RAMP, SWEEP_STEPS = _df.SWEEP_RAMP, _df.SWEEP_STEPS
TRAIL_BINS, TRAIL_HALF_S, WEAK_GAUSS = _df.TRAIL_BINS, _df.TRAIL_HALF_S, _df.WEAK_GAUSS
ARRAYS, _FACES = _df.ARRAYS, _df.FACES
_Geometry, _arrays, _samples = _df.Geometry, _df.arrays, _df.dot_samples
#: Degrees between the numbers round the rim: one at each major tick.
LABEL_STEP = 30
_sub_share, _sweep_span = _df.sub_share, _df.sweep_span


def trail():
    """A phosphor for the sweep, stepped once a frame by the view that owns it."""
    from coaxial.model.blocks import numpy as np
    return {'glow': np.zeros(TRAIL_BINS), 'span': None, 'at': None}


def glowed(state, span, now):
    """The phosphor stepped to `now`: decayed by its half-life, then the arc the
    needle swept since the last frame lit - the short way round, so a sweep that
    crosses zero leaves no gap and a jump does not paint the whole dial."""
    from coaxial.model.blocks import numpy as np
    was, then = state['span'], state['at']
    if then is not None and now > then:
        state['glow'] *= 0.5 ** ((now - then) / TRAIL_HALF_S)
    if span is None:
        state['span'], state['at'] = None, now
        return state['glow']
    here = int(span / (2.0 * math.pi) * TRAIL_BINS) % TRAIL_BINS
    if was is None:
        state['glow'][here] = 1.0
    else:
        # The bins between the two readings, the way the needle actually went.
        step = (span - was + math.pi) % (2.0 * math.pi) - math.pi
        crossed = int(abs(step) / (2.0 * math.pi) * TRAIL_BINS) + 1
        first = int(was / (2.0 * math.pi) * TRAIL_BINS) % TRAIL_BINS
        way = 1 if step >= 0 else -1
        state['glow'][(first + way * np.arange(crossed + 1)) % TRAIL_BINS] = 1.0
    state['span'], state['at'] = span, now
    return state['glow']


def _swept_classes(a, glow, hit, span, np, cls):
    """The sweep's classes into `cls`: a still's arc faded back from its reading, or the phosphor's, a sample as
    bright as its bin."""
    phi = a['phi']
    if glow is None:
        # A still: the reading's own arc, SWEEP_FADE back from it, to black.
        tail = a['sweep'] & ~hit & (0.0 < phi) & (phi <= span) & (span - phi < SWEEP_FADE)
        behind = (span - phi[tail]) / SWEEP_FADE
        bright = 1.0 - behind
    else:
        # The phosphor: each sample as bright as its bin, wherever the needle has been.
        at = glow[(phi / (2.0 * math.pi) * TRAIL_BINS).astype(int) % TRAIL_BINS]
        tail = a['sweep'] & ~hit & (at > 0.0)
        bright = at[tail]
    cls[tail] = np.array(SWEEP)[(bright * (SWEEP_STEPS - 1) + 0.5).astype(int)]


def _classes(a, geom, span, needle, lit, glow=None):
    """What is at every sample this reading, a class each, -1 for air; `lit` each
    sub-dial's segments lit and their classes, or None where it has no reading.
    The hub, a notch and a sub-dial's disc outrank the needle; the needle the
    sweep. `glow` is the phosphor's brightness per bin where a view keeps one;
    a still has no history, and shows the sweep SWEEP_FADE back from the
    reading instead."""
    from coaxial.model.blocks import numpy as np
    cls = a['base'].copy()
    hit = np.zeros(len(cls), bool)
    if needle is not None:
        # On the needle's tapered shaft: `along` how far out, `across` how far
        # off the line, the half width a function of the first.
        c, s, _tip_x, _tip_y = needle
        along = a['dx'] * c + a['dy'] * s
        across = abs(-a['dx'] * s + a['dy'] * c)
        share = along / max(1e-6, geom.needle)
        hit = (a['needle'] & (0.0 <= along) & (along <= geom.needle)
               & (across <= NEEDLE_ROOT + (NEEDLE_TIP - NEEDLE_ROOT) * share))
        cls[hit] = NEEDLE
    if span is not None:
        _swept_classes(a, glow, hit, span, np, cls)
    segs = a['seg'] >= 0
    if segs.any():
        flat = []
        for which in range(len(geom.subs)):
            on = lit[which] if which < len(lit) else None
            flat += [on[k] if on and k < len(on) else SEG_OFF for k in range(SEGMENTS)]
        cls[segs] = np.array(flat)[a['seg'][segs]]
    return cls


def _needle(geom, at):
    """The needle at `at` radians, laid out once a frame: its direction
    as a cosine and a sine, and its tip, where the bead sits."""
    c, s = math.cos(at), math.sin(at)
    return c, s, geom.needle * c, geom.needle * s


def _numbered(text, dots, geom, width, height, stretch):
    """The rim's numbers, only onto cells no dot reached."""
    for mark in range(0, 360, LABEL_STEP):
        phi = math.radians(mark)
        label = str(mark)
        lx = geom.cx + geom.label * math.cos(phi) - (len(label) - 1) * DOTS_X / 2.0
        ly = geom.cy - geom.label * math.sin(phi) / stretch
        row = cell(ly / DOTS_Y - 0.5)
        for index, digit in enumerate(label):
            col = cell((lx + index * DOTS_X) / DOTS_X - 0.5)
            if 0 <= row < height and 0 <= col < width and not dots[row][col]:
                text[row][col] = digit


def _told(text, inks, dots, geom, readings, stretch):
    """Each sub-dial's name and its reading at its centre, in the band's ink."""
    sub_names = hud_locale.pack()['sub_names']
    for which, ((oy, _r, _scale_span, band, _ticks), value) in enumerate(readings):
        if value is None:
            said, ink = '--', NAME_INK
        else:
            said = ('%d G' % value) if band == FIELD_BAND else ('%.1f C' % value)
            ink = _band_ink(value, band)
        centre = cell((geom.cy - oy / stretch) / DOTS_Y - 0.5)
        for row, words, shade in ((centre - 1, sub_names[which], NAME_INK), (centre, said, ink)):
            hud_locale.place_centered(text, inks, dots, row, geom.cx, words, shade, dots_x=DOTS_X, cell_fn=cell)


def _raster_full(degrees, width, height, weak, aspect, field=None, kelvin=None,
                 *, trail=None):
    """Dots, owners, text, geometry, label inks, and L2 coverage alpha per cell."""
    text = [[None] * width for _ in range(height)]
    inks = {}
    geom = _Geometry(width, height)
    span = None if weak else _sweep_span(degrees)
    needle = None if weak else _needle(geom, math.radians(degrees))
    celsius = None if kelvin is None else kelvin - KELVIN_AT_ZERO_C
    readings = list(zip(geom.subs, (field, celsius)))
    lit = [_segments(value, scale_span, band) if value is not None else None
           for (_oy, _r, scale_span, band, _ticks), value in readings]

    stretch = aspect / DOTS_Y * DOTS_X
    from tools.cores import raster_draw
    a = _arrays(width, height, aspect)
    glow = None if trail is None else glowed(trail, span, time.monotonic())
    c_got = raster_draw.dial_frame(a, geom, span, needle, lit, glow, width, height=height)
    if c_got is not None:
        dots, owner, alpha = c_got
    else:
        cls = _classes(a, geom, span, needle, lit, glow)
        dots, owner, alpha = smooth.dial_resolve(a, cls, width, height)

    _numbered(text, dots, geom, width, height, stretch)
    _told(text, inks, dots, geom, readings, stretch)
    return dots, owner, text, geom, inks, alpha


def raster(degrees, width, height, weak, aspect, field=None, kelvin=None,
            *, trail=None):
    """Dots, their owners, the label overlay and its inks, one entry per cell."""
    return _raster_full(degrees, width, height, weak, aspect, field, kelvin, trail=trail)[:5]


def _segments(value, span, band):
    """A sub-dial's lit segments' classes, in order, for `value`: all in the band
    the reading is in - the bar says the state, the notches where it turns - the
    leading one white-hot."""
    count = max(1, int(_sub_share(value, span) * SEGMENTS + 0.5))
    lit = SEG_LOW if value < band[0] else SEG_OK if value <= band[1] else SEG_HOT
    return [lit] * (count - 1) + [SEG_LEAD]


_BRAILLE_CHARS = tuple(chr(BRAILLE + i) for i in range(256))
_TONE_CACHE: dict = {}


def _scaled_owner_tone(owner, alpha: int):
    if owner < 0:
        return None
    rgb = INK.get(owner)
    if rgb is None:
        return None
    key = (rgb, alpha)
    got = _TONE_CACHE.get(key)
    if got is not None:
        return got
    if len(_TONE_CACHE) >= 2048:
        _TONE_CACHE.clear()
    got = _TONE_CACHE[key] = smooth.scale_tone(rgb, alpha)
    return got


def render(degrees, width=64, height=23, field=None, aspect=CELL_ASPECT,
           colour=False, kelvin=None, *, trail=None):
    """The face at `degrees`, with the sweep behind the needle; the field and
    the die (`kelvin`) on their sub-dials when there is room. `trail` is the
    phosphor a live view keeps (`dial.trail()`); without one the sweep is
    drawn from the reading alone, which is all a still can show."""
    weak = field is not None and field < WEAK_GAUSS
    dots, owner, text, _, inks, alpha = _raster_full(degrees, width, height, weak, aspect,
                                                     field, kelvin, trail=trail)
    bchars, tone_fn, run_row = _BRAILLE_CHARS, _scaled_owner_tone, ansi.run_row
    lines = []
    for r in range(height):
        tr, dr = text[r], dots[r]
        ch = [bchars[dr[c]] if tr[c] is None else tr[c] for c in range(width)]
        if colour:
            owr, alr = owner[r], alpha[r]
            lines.append(run_row(
                ch, [tone_fn(owr[c], alr[c]) if tr[c] is None else inks.get((r, c), LABEL_INK)
                     for c in range(width)]))
        else:
            lines.append(''.join(ch))
    return '\n'.join(lines)


def caption(degrees, field=None, gauss=True):
    """One line naming the reading, for the row under the face."""
    if field is not None and field < WEAK_GAUSS:
        return '--.-- deg   no magnet, %d gauss' % field
    text = '%.2f deg' % (degrees % 360.0)
    return (text if field is None or not gauss
            else '%s   %d gauss' % (text, field))


#: A side scale's width in cells: four for a graduation's number, one for
#: its mark, two for the tube, one of air against the face.
SCALE_W = 8
#: The tube: two cells wide, solid - the reading's ink to the reading, ash
#: glass above (one dotted column read as a stray line).
TUBE_W = 2


def _band_ink(value, band):
    """BAND_INK's: cool under `band`, cyan inside it, red past it."""
    return BAND_INK[0 if value < band[0] else 1 if value <= band[1] else 2]


def field_ink(gauss):
    """The field tube's ink: blue under the recommended band - a weak
    magnet, or none - green inside it, red past it."""
    return _band_ink(gauss, FIELD_BAND)


def die_ink(celsius):
    """The die tube's ink: blue under the board's working range, green
    through it, red past it."""
    return _band_ink(celsius, DIE_BAND)


def _tube_row(r, dots_tall, marks, lit, ink, *, side):
    """[(text, ink)] of the scale's row `r` from the tube's top: the reading's fill, the glass over it in ash, a
    mark and its number where one stands."""
    label, mark_bits, full, glass = '', 0, 0, 0
    for dy in range(DOTS_Y):
        from_bottom = dots_tall - 1 - (r * DOTS_Y + dy)
        both = BRAILLE_BITS[0][dy] | BRAILLE_BITS[1][dy]
        if from_bottom in marks:
            label = marks[from_bottom]
            mark_bits |= both
        # Four dots wide the whole way.
        if from_bottom < lit:
            full |= both
        else:
            glass |= both
    cells = [(chr(BRAILLE + (full | glass)), ink if full else LABEL_INK)] * TUBE_W
    mark = (chr(BRAILLE + mark_bits) if mark_bits else ' ', LABEL_INK)
    if side == 'left':
        return [(label.rjust(4), LABEL_INK), mark] + cells + [(' ', None)]
    return [(' ', None)] + cells + [mark, (label.ljust(4), LABEL_INK)]


def scale(value, span, height, ticks, title, reading, ink_of, *, side='left',
          colour=False):
    """A vertical scale beside the face, `height + 1` lines of SCALE_W."""
    low, high = span
    rows = height - 2                        # the tube, rows 1..height-2
    dots_tall = rows * DOTS_Y
    ink = ink_of(value)

    def at(v, tall):
        """Dots of `tall` from the tube's bottom to `v`, clamped."""
        f = 0.0 if high == low else (float(v) - low) / (high - low)
        return int(round(max(0.0, min(1.0, f)) * tall))

    def said(text, shade):
        centred = text.center(SCALE_W)
        return ansi.paint(centred, shade) if colour else centred

    marks = {}
    for t in ticks:
        marks.setdefault(at(t, dots_tall - 1), str(t))
    lit = at(value, dots_tall)
    lines = [said(title, LABEL_INK)] if height > 0 else []
    for r in range(rows):
        parts = _tube_row(r, dots_tall, marks, lit, ink, side=side)
        lines.append(ansi.run(parts) if colour
                     else ''.join(t for t, _ in parts))
    return lines + [' ' * SCALE_W] * (height > 1) + [said(reading, ink)]


def beside(face, left, right):
    """The face between its two scales, line for line, one space of air
    each side; `face` is the dial's text with its caption already under
    it, the scales what `scale` returned."""
    rows = face.split('\n')
    if not len(rows) == len(left) == len(right):
        raise ValueError('the face and its scales differ in rows: %d, %d, %d'
                         % (len(rows), len(left), len(right)))
    return '\n'.join(l + ' ' + f + ' ' + r for l, f, r in zip(left, rows, right))


def instrument(degrees, field, kelvin, width=58, height=21,
               aspect=CELL_ASPECT, colour=False, *, trail=None):
    """The face with its caption, between the die's temperature and the
    field: what SHAFT ANGLE draws with its scales, and what a notebook
    shows.
    """
    text = caption(degrees, field, gauss=False)
    foot = (' ' * max(0, (width - len(text)) // 2) + text).ljust(width)
    face = '\n'.join([render(degrees, width, height, field, aspect=aspect,
                             colour=colour, kelvin=kelvin, trail=trail),
                      ansi.paint(foot, INK[NEEDLE]) if colour else foot])
    celsius = (kelvin or KELVIN_AT_ZERO_C) - KELVIN_AT_ZERO_C
    left = scale(celsius, DIE_RANGE, height, DIE_TICKS, 'DIE',
                 '%.1f C' % celsius, die_ink, side='left', colour=colour)
    right = scale(field or 0, FIELD_RANGE, height, FIELD_TICKS, 'FIELD',
                  '%d G' % (field or 0), field_ink, side='right', colour=colour)
    return beside(face, left, right)


def picture(state, width=64, height=23):
    """The drawing with the numbers it is a reading of, above it."""
    if state.get('value') is None:
        return ('angle: no reading - loop %s, %s'
                % (state.get('loop', '?'), state.get('error', '?')))

    counts = angle.counts(state['value'])
    degrees = state.get('degrees', counts * 360.0 / 4096.0)
    field = state.get('field')
    weak = field is not None and field < WEAK_GAUSS

    # With no magnet the counts are still what the part said - real data, and
    # worth showing.
    if weak:
        heading = 'angle      -- deg   %4d of 4096 counts   flags %X' % (
            counts, state['value'] >> 12)
    else:
        heading = 'angle %7.2f deg   %4d of 4096 counts   flags %X' % (
            degrees, counts, state['value'] >> 12)

    lines = [
        heading,
        'loop %-8s %d readings, %d errors'
        % (state.get('loop', '?'), state.get('updates', 0),
           state.get('errors', 0)),
    ]

    if field is not None:
        lines.append('field %4d gauss%s'
                     % (field, '   - no magnet in front of the sensor, so the '
                        'angle is noise' if weak else ''))

    lines += ['', render(degrees, width, height, field), '',
              'coaxial_63100 - A1335 on SPI4, below the shaft']

    return '\n'.join(lines)
