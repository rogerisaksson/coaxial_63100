"""What the terminal's mouse reports come to: the wheel, the drags, the clicks (`console.Keys`).

xterm's SGR reports (1002 button-drag, 1006 wide terminals) as `\\033[<button;column;row` and M or m, a press or
a drag and a release; the numbers of the buttons are known(xterm's mouse reports, SGR 1006), named here.
"""

#: The buttons as a report tells them: pressed, dragged (32 on), the wheel; the bits of the keys held beside.
LEFT, RIGHT, DRAG, WHEEL_UP, WHEEL_DOWN, MODIFIERS = 0, 2, 32, 64, 65, 28
#: A report's button bits, and what they say where it names none: every button let go.
BUTTON, NO_BUTTON = 3, 3
LEFT_DRAG, RIGHT_DRAG = LEFT + DRAG, RIGHT + DRAG
#: What a notch of the wheel and a row of a right drag zoom by, of the zoom.
WHEEL_STEP, DRAG_STEP = 0.12, 0.02


class Mouse:

    """A view's mouse: what its reports came to since the last frame, drained by the view."""

    reports: int
    _pan: bool
    #: The buttons held: RIGHT where it was told last, LEFT (where it was told last, where it was pressed while it has not
    #: moved from there, else None).
    _held: dict
    _unreleased: int
    _clicked: list
    _spun: tuple[float, float]
    _panned: tuple[float, float]

    def _rearm(self):
        """The terminal's reporting off and on, `console.Keys`'s."""

    def _mouse(self, button, col, row, kind):
        """What one mouse report is worth, as a zoom fraction."""
        self.reports += 1
        button &= ~MODIFIERS
        if button in (WHEEL_UP, WHEEL_DOWN):
            return WHEEL_STEP if button == WHEEL_UP else -WHEEL_STEP
        if kind == 'M' and button < 3:
            self._pressed_now(button)
        if kind == 'M':
            return self._moved(button, col, row)
        if kind == 'm':
            self._unreleased &= ~(1 << (button & BUTTON))
            self._let_go(button)
        return 0.0

    def _pressed_now(self, button):
        """A press told, owed a release."""
        if not self._unreleased:
            self._unreleased = 1 << button
            return
        # A press told while another is not let go - a chord of two buttons, or a release lost: VS
        # Code's xterm.js lays its listeners for drags and releases anew at each press, the same
        # handler, so the new one is no listener and the old one's removal takes the only one; it
        # told presses and the wheel and never a drag or a release again - a chord froze the atlas's
        # tree. The terminal's reporting off and on clears them, and it tells none of these let go.
        self._rearm()
        self._unreleased = 0

    def _let_go(self, button):
        """A button's release: the right's, the left's, or every button's where the report names none. The middle's
        lets go of neither: taken for every button's, it dropped a left button held, its press still owed a release."""
        if button in (RIGHT, RIGHT_DRAG):
            self._held.pop(RIGHT, None)
        elif button in (LEFT, LEFT_DRAG):
            # a click is a press let go where it was: on the press, every look round the view
            # said F's first offer, and that offer is what the view faces
            _at, pressed = self._held.pop(LEFT, (None, None))
            self._clicked += [pressed] if pressed is not None else []
        elif button & BUTTON == NO_BUTTON:
            self._held.clear()
            self._unreleased = 0

    def _moved(self, button, col, row):
        """A press or a drag at (`col`, `row`): what it zooms by, a right drag's where it does not pan."""
        at = (col, row)
        if button == RIGHT:
            self._held[RIGHT] = at
        elif button == LEFT:
            self._held[LEFT] = at, at
        elif button == LEFT_DRAG:
            self._left_dragged(at)
        return self._right_dragged(at) if button == RIGHT_DRAG else 0.0

    def _left_dragged(self, at):
        """The left button dragged to `at`: the view spun by the cells passed since the last report, no click any more."""
        (last, pressed), (dx, dy) = self._held.get(LEFT, (at, None)), self._spun
        self._spun = (dx + (at[0] - last[0]), dy + (at[1] - last[1]))
        self._held[LEFT] = at, pressed if at == pressed else None

    def _right_dragged(self, at):
        """The right button dragged to `at`: the view panned, else what the rows moved zoom by."""
        (col, row), (dx, dy), was = at, self._panned, self._held.get(RIGHT, at)
        self._held[RIGHT] = at
        if self._pan:
            self._panned = (dx + col - was[0], dy + row - was[1])
            return 0.0
        return -(row - was[1]) * DRAG_STEP

    def dragged(self):
        """Left-drag cell deltas (dx, dy) since the last call, drained."""
        out, self._spun = self._spun, (0.0, 0.0)
        return out

    def panned(self):
        """Right-drag cell deltas (dx, dy) since the last call, drained, `pan` set."""
        out, self._panned = self._panned, (0.0, 0.0)
        return out

    def clicked(self):
        """Left clicks - a press let go where it was - as (column, row) since the last call."""
        out, self._clicked = self._clicked, []
        return out
