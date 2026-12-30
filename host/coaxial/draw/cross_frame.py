"""Motor cross-section palette, radii, layout gutters, gauges, margin tubes, and Braille frame."""
import math

from coaxial.draw import braille, smooth
from coaxial.graphics.raster import BRAILLE, BRAILLE_BITS, DOTS_X, DOTS_Y
from machine.rig import ansi

#: A cell's height in widths is `ascii3d.CELL_ASPECT`, one value for every
#: renderer: a taller font draws the circle an ellipse by exactly the ratio.

#: How much of its band the motor fills: one, since `layout` hands it
#: the columns the gutters leave (BAR_GAP is the air).
F_FIT = 1.0

#: Every radius as a fraction of the can's, which is sized to the box: at
#: 40x14 (25 dots, four a magnet) the curves stepped; more dots are the only
#: cure.
F_MAGNET_OUT = 0.78
F_MAGNET_IN = 0.64
F_TOOTH_OUT = 0.56
F_TOOTH_IN = 0.30
F_BORE = 0.20
#: The can is a wall: two edges with air between (one line read as a wire
#: hoop; at 0.94 and 1.9 line widths the edges merged into a band).
F_CAN_INNER = 0.88
#: The can's outer edge's weight against the other lines (at 1.5 the pointer
#: read as part of the can).
CAN_WEIGHT = 1.0
#: A line's thickness, a fraction of the can's radius. All but the magnets
#: and teeth are rings: filled areas read as texture at this resolution.
F_LINE = 0.032
#: The most a line's half-width grows to, in dots: uncapped it was 3.0 at
#: a 200x60 terminal's can of 95, every ring a band; 0.8 broke into dots.
LINE_MAX = 1.0
#: The least that half-width shrinks to on a small can, in dots.
LINE_MIN = 0.8

#: Rows between the frame and the top gauge, and the bottom one: none - the
#: caller's labels sit on the rows beside them, and a blank row divorced a
#: gauge from its name.
GAUGE_INSET = 0
FLOOR_INSET = 0

#: A blank row between the tubes' foot and the floor gauges: without it the leader
#: turning on the upper floor row sat right under a tube and read as its next segment
#: (a braille pixel too many in the WINDING pointer against POWER's).
FLOOR_AIR = 1

#: Where the bead rides, a fraction of the can's radius: in the can's wall,
#: between its two edges (a mark off the rotor indicates nothing).
POINTER_SEAT = (1.0 + F_CAN_INNER) / 2.0

#: The bead, U+0298: Consolas has it, so the terminal draws it in its own
#: metrics. U+29BF (asked for) is not in Consolas and came out squeezed by the
#: fallback font, three times. Narrow round marks: `U+25E6` `U+25CC` `U+2219` `U+0298`.
POINTER_GLYPH = chr(0x0298)

#: The bead takes one cell, the nearest by its centre: colouring every cell
#: it touched bled over four dot rows (ten cells at three o'clock).

#: How much of a slot pitch is tooth. The rest is the slot, and it stays
#: open or the teeth merge into a ring and the count cannot be read off
#: the picture, which is the only reason to draw the stator at all.
TOOTH_FILL = 0.5

#: The cell classes; a cell takes the highest present. The can outranks the
#: magnets: a silhouette cell holds some of each, and ranked below them the
#: outer ring went amber wherever a north pole passed.
(TRACK, BORE, YOKE, TOOTH_U, TOOTH_V, TOOTH_W, SOUTH, NORTH, CAN,
 TRUTH, POINTER, SOA_OK, SOA_WARN, SOA_TRIP, WATTS, SOA_FLASH) = range(16)

#: The thermistor's colours, cold to hot: it has no ceiling to take a
#: margin's colour from.
NTC_RAMP = tuple(range(SOA_FLASH + 1, SOA_FLASH + 6))
PHASE_CLASS = (TOOTH_U, TOOTH_V, TOOTH_W)

#: The classes drawn as lines (the rings), which keep a cell they share with
#: an area (`Frame.put`). Not the south arc: as a line it took 46 of 240
#: tooth cells over 48 poses.
LINES = frozenset((BORE, YOKE, CAN))

#: The teeth, which the truth stroke yields to. `Frame.put` has why.
TEETH = frozenset(PHASE_CLASS)
#: The phases' names, here so the drawing and the legend agree.
PHASE_NAMES = ('U', 'V', 'W')

#: The palette: the rotor warm, the three phases told apart by colour (a
#: cell carries one), the mark loudest; phosphor, no muted mid-tones
#: ("mossy").
INK: dict = {TRACK: 237, BORE: 240, CAN: 30, YOKE: 23,
             TOOTH_U: 45, TOOTH_V: 48, TOOTH_W: 135,
             SOUTH: 136, NORTH: ansi.AMBER, TRUTH: 255, POINTER: ansi.AMBER,
             SOA_OK: 41, SOA_WARN: 178, SOA_TRIP: 196,
             #: Not a margin against a ceiling like the rest of them, so
             #: not one of their colours: this one is a quantity.
             WATTS: 45,
             #: The alarm pulse's other half - a red level cannot get redder - in a
             #: lighter red: 231 white read as an emergency.
             SOA_FLASH: 210}

#: The legend's leaders, a notch lighter than TRACK (at its grey they
#: vanished).
LEADER_GREY = 243

#: The dot rows a gauge fills and the one a leader runs along: three tall, so
#: a leader lands in the middle; the column it meets runs the whole cell,
#: making the T the bench drew.
GAUGE_Y = (0, 1, 2)
RULE_Y = 1

#: Blue at the cold end, red at the hot. The steps are wide because a
#: tube one column across cannot carry a gradient - what it can carry is
#: which band it is in.
INK.update(dict(zip(NTC_RAMP, (33, 45, 41, 178, 196))))

#: A mark on a gauge (a burst's extreme, a held peak), above every level
#: class, in the orange every page gives the thing to be found.
MARK = NTC_RAMP[-1] + 1
INK[MARK] = ansi.AMBER

#: The bead's wake, nearest first: the can wall behind it glowing, TRAIL_STEPS
#: steps from the bead's amber to the can's teal (trail dots coloured
#: whole ring cells orange here and there - a broken, jagged tail).
TRAIL_STEPS = 6
TRAIL = tuple(range(MARK + 1, MARK + 1 + TRAIL_STEPS))
INK.update(dict(zip(TRAIL, (tuple(int(a + (b - a) * (i + 1) / (TRAIL_STEPS + 1))
                                  for a, b in zip((255, 175, 0), (0, 135, 135)))
                            for i in range(TRAIL_STEPS)))))
MARKS = frozenset((TRUTH,) + TRAIL)

#: The bar classes in the order a fraction picks one: below the
#: board's throttle point, past it, at the ceiling. Which fraction
#: means which is the caller's: the ceilings live in the
#: calibration record and the board is what acts on them.
SOA_CLASS = (SOA_OK, SOA_WARN, SOA_TRIP)

#: A filled tube or level is LED segments: every LED_PITCH-th dot along it dark.
LED_PITCH = 4

#: Air between the motor and the nearest bar, the same both sides (measured
#: off the can's edge): one column; none read as part of the drawing.
BAR_GAP = 1

#: A north magnet is drawn as its outline, a dot wide: filled, the eight of
#: them were amber blocks over everything else.
HOLLOW = frozenset(((1, 0), (-1, 0), (0, 1), (0, -1)))

#: A phase brightens with its current: one hue a phase, four steps, the
#: dimmest still lit.
PHASE_RAMP = {TOOTH_U: (24, 31, 45, 51),
              TOOTH_V: (22, 28, 41, 48),
              TOOTH_W: (54, 91, 135, 177)}


def phase_ink(drive):
    """`INK`, with each phase at the brightness its current earns."""
    ink = dict(INK)
    if drive:
        for phase, cls in enumerate(PHASE_CLASS):
            ramp = PHASE_RAMP[cls]
            step = int(abs(drive[phase]) * (len(ramp) - 1) + 0.5)
            ink[cls] = ramp[min(len(ramp) - 1, max(0, step))]
    return ink


class Radii:

    """The radii for one drawing, in dots, from the box it fits in."""

    def __init__(self, width, height, stretch=1.0):
        # The height is measured in the same units as the width.
        self.can = (min(width * DOTS_X, height * DOTS_Y * stretch) / 2.0
                    - 1.0) * F_FIT
        self.magnet_out = self.can * F_MAGNET_OUT
        self.magnet_in = self.can * F_MAGNET_IN
        # The teeth reach their full fraction.
        self.tooth_out = self.can * F_TOOTH_OUT
        self.tooth_in = self.can * F_TOOTH_IN
        self.bore = self.can * F_BORE
        self.can_inner = self.can * F_CAN_INNER
        self.line = min(LINE_MAX, max(LINE_MIN, self.can * F_LINE))

    def ring(self, radius, at, weight=1.0):
        """How much of a dot at `radius` the ring at `at` covers, 0 to 1."""
        edge = self.line * weight + 0.5 - abs(radius - at)
        return 0.0 if edge <= 0.0 else (1.0 if edge >= 1.0 else edge)


def layout(width, height, n_left=0, n_right=0, rows=None, stretch=1.0):
    """Where everything goes: `(centre_x, radii, left_cols, right_cols)`."""
    lead = (n_left + BAR_GAP) if n_left else 0
    trail = (n_right + BAR_GAP) if n_right else 0
    room = max(1, width - lead - trail)
    # The can is sized against its own band, not the whole box.
    r = Radii(room, rows if rows else height, stretch)
    cx = (lead + room / 2.0) * DOTS_X - 0.5
    left = [c for c in (lead - BAR_GAP - 1 - i for i in range(n_left))
            if 0 <= c < width]
    right = [c for c in (width - trail + BAR_GAP + i for i in range(n_right))
             if 0 <= c < width]
    return cx, r, left, right


def gutters(width, height, n_left, n_right):
    """Which columns the margin bars land in, `(left, right)`."""
    return layout(width, height, n_left, n_right)[2:]


def span(width, height, n_left=0, n_right=0, rows=None):
    """The columns the motor itself occupies, first and last."""
    cx, r, _, _ = layout(width, height, n_left, n_right, rows)
    return (int(math.floor((cx - r.can) / DOTS_X)),
            int(math.floor((cx + r.can) / DOTS_X)))


def gauge(dots, owner, width, height, row, share, cls,
           *, n_left=0, n_right=0, part=None, peak=None):
    """One horizontal level across the motor's width, from the left; a held `peak` its tick."""
    if row < 0 or row >= height:
        return
    first, last = span(width, height, n_left, n_right)
    if part is not None:
        # One of several across the same width.
        index, count = part
        step = (last - first + 1) / float(max(1, count))
        first, last = (int(first + index * step),
                       int(first + (index + 1) * step) - 1)
    lo, hi = max(0, first) * DOTS_X, min(width - 1, last) * DOTS_X + DOTS_X
    filled = int(max(0.0, min(1.0, share)) * (hi - lo) + 0.5)
    level(dots, owner, row, lo, hi, lo, lo + filled, cls=cls)
    if peak is not None:
        mark(dots, owner, row, lo + int(max(0.0, min(1.0, peak)) * (hi - lo - 1) + 0.5), MARK)


def level(dots, owner, row, lo, hi, start, end, *, cls):
    """A horizontal level on `row`, in dot columns: the scale runs `lo` to
    `hi` (exclusive) and the level fills `start` to `end` in `cls`; the
    rest of the scale is track.
    """
    ends = ({start // DOTS_X, (end - 1) // DOTS_X} if end > start
            else set())
    for x in range(lo, hi):
        col = x // DOTS_X
        if start <= x < end and (x - start) % LED_PITCH == LED_PITCH - 1:
            continue
        if start <= x < end:
            for y in GAUGE_Y:
                dots[row][col] |= BRAILLE_BITS[x % DOTS_X][y]
            owner[row][col] = max(owner[row][col], cls)
        elif x % DOTS_X == 0 and col not in ends:
            for y in GAUGE_Y:
                dots[row][col] |= BRAILLE_BITS[x % DOTS_X][y]
            owner[row][col] = max(owner[row][col], TRACK)


def mark(dots, owner, row, x, cls, ys=GAUGE_Y):
    """A tick at dot column `x`, on dot rows `ys`."""
    col = x // DOTS_X
    if 0 <= row < len(dots) and 0 <= col < len(dots[row]):
        for y in ys:
            dots[row][col] |= BRAILLE_BITS[x % DOTS_X][y]
        owner[row][col] = cls


def bars(dots, owner, width, height, left, right, r, *, floors=1, reserve=0,
          has_top=True):
    """Vertical margin bars, filled from the bottom, one cell wide."""
    # The first row and the last few belong to the gauges.
    top_row = GAUGE_INSET + (1 if has_top else 0) + reserve
    tall = max(1, height - GAUGE_INSET - FLOOR_INSET - reserve
               - (1 if has_top else 0) - max(1, floors) - FLOOR_AIR) * DOTS_Y
    # Floor one side and ceil the other inside `gutters`: the centre sits
    # between two columns, so flooring both put the motor's right edge half a
    # column further out than its left and the gaps came out 1 and 0.
    _, _, at_left, at_right = layout(width, height,
                                     len(left or ()), len(right or ()))
    for bars, columns in ((left, at_left), (right, at_right)):
        for index, entry in enumerate(bars or []):
            if index >= len(columns) or entry is None:
                # A None is a spacer: it takes a column and draws nothing,
                # which is how a caller puts air between two groups of bars
                # that measure different things.
                continue
            share, cls = entry
            tube(dots, owner, columns[index], top_row * DOTS_Y, tall,
                  share, cls)


def tube(dots, owner, col, top, tall, share, cls):
    """One thermometer in cell column `col`: a tube `tall` dots high from
    dot row `top`, the mercury `share` of it from the bottom in `cls`,
    the rest track.
    """
    filled = int(max(0.0, min(1.0, share)) * tall + 0.5)
    edge = (top + tall - filled) // DOTS_Y if filled else -1
    for step in range(tall):
        y = top + tall - 1 - step
        row = y // DOTS_Y
        if not (0 <= row < len(dots)):
            continue
        if step < filled and step % LED_PITCH == LED_PITCH - 1:
            continue
        if step < filled:
            for lane in range(DOTS_X):
                dots[row][col] |= BRAILLE_BITS[lane][y % DOTS_Y]
            owner[row][col] = max(owner[row][col], cls)
        elif y % DOTS_Y in (1, 3) and row != edge:
            for lane in range(DOTS_X):
                dots[row][col] |= BRAILLE_BITS[lane][y % DOTS_Y]
            owner[row][col] = max(owner[row][col], TRACK)


def _fallen(dots, width, height, leaders, rules):
    """The leaders falling, in dots: [(row, col, shade)] of the cells whose colour is a leader's alone."""
    lit, met = [], {}
    for row, from_col, to_col, _shade in rules:
        met.setdefault(row, []).append((min(from_col, to_col), max(from_col, to_col)))
    for from_row, col, to_row, shade, *half in leaders:
        lane = half[0] if half else 0                    # which half of the cell it falls down
        for row in range(max(0, from_row), min(to_row, height) if 0 <= col < width else 0):
            # A corner where it meets a rule, not a bar through it, and a
            # stroke where it does not; how far down the corner reaches
            # depends on whether the line carries on.
            if any(lo <= col <= hi for lo, hi in met.get(row, ())):
                dots[row][col] |= braille.mask(braille.lit(
                    braille.corner(RULE_Y, lane,
                                   through=row + 1 < to_row)))
            else:
                dots[row][col] |= braille.mask(
                    (lane, y) for y in range(DOTS_Y))
                lit.append((row, col, shade))
    return lit


def _ruled(dots, width, height, rules):
    """The rules, the leaders' horizontal half, in dots: [(row, col, shade)] of their cells."""
    lit = []
    for row, from_col, to_col, shade in rules:
        for col in range(min(from_col, to_col), max(from_col, to_col) + 1):
            if 0 <= row < height and 0 <= col < width:
                for x in range(DOTS_X):
                    dots[row][col] |= BRAILLE_BITS[x][RULE_Y]
                lit.append((row, col, shade))
    return lit


def overlay(dots, text, width, height, labels, leaders, rules):
    """Leaders in dots and names in text, over cells no drawing reached."""
    rules = list(rules or [])
    lit = _fallen(dots, width, height, list(leaders or []), rules) + _ruled(dots, width, height, rules)
    # The overlay last, and only where no dot went.
    for row, col, said, _ink in list(labels or []):
        for here, ch in enumerate(said, col):
            if 0 <= row < height and 0 <= here < width and not dots[row][here]:
                text[row][here] = ch
    return lit


class Frame:

    """The grid a drawing is built in: dots, who owns each cell, and the
    text laid over them.
    """

    def __init__(self, width, height):
        self.width, self.height = width, height
        self.dots = [[0] * width for _ in range(height)]
        self.owner = [[-1] * width for _ in range(height)]
        self.alpha = [[255] * width for _ in range(height)]
        self.text = [[None] * width for _ in range(height)]
        #: How many dots each class has lit in each cell, so a cell can
        #: belong to what is mostly in it.
        self.tally: list = [[None] * width for _ in range(height)]

    def put(self, x, y, cls):
        """Light one dot, in dot coordinates."""
        col, row = int(x) // DOTS_X, int(y) // DOTS_Y
        if not (0 <= row < self.height and 0 <= col < self.width):
            return
        self.dots[row][col] |= BRAILLE_BITS[int(x) % DOTS_X][int(y) % DOTS_Y]
        self.alpha[row][col] = 255
        if cls is None:
            return
        tally = self.tally[row][col]
        if tally is None:
            tally = self.tally[row][col] = {}
        tally[cls] = tally.get(cls, 0) + 1
        # The truth stroke first, the one thing drawn to be found: yielding to
        # the rings it owned no cell at all in some poses, so at its own angle
        # a ring cell goes white and it reads as reaching the rim.
        running = ([c for c in tally if c != TRUTH]
                   if set(tally) & TEETH else tally)
        self.owner[row][col] = max(
            running, key=lambda c: (c in MARKS, c in LINES,
                                    tally[c], c))

    def claim(self, row, col, cls, said=None):
        """Give a cell to `cls`, and a character with it where the mark
        cannot be made of dots."""
        if not (0 <= row < self.height and 0 <= col < self.width):
            return
        self.owner[row][col] = cls
        self.alpha[row][col] = 255
        if said is not None:
            self.text[row][col] = said

    def lines(self, ink, colour=False, tint=None):
        """The one place this becomes terminal output."""
        at = dict(tint or {})
        out = []
        for r in range(self.height):
            ch = [self.text[r][c] or chr(BRAILLE + self.dots[r][c]) for c in range(self.width)]
            out.append(ansi.run_row(
                ch, [smooth.cell_tone(at.get((r, c)), ink.get(self.owner[r][c]),
                                      self.alpha[r][c])
                     for c in range(self.width)]) if colour else ''.join(ch))
        return out
