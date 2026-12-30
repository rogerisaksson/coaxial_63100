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
    _dragging: bool
    _holding: bool
    _unreleased: int
    _last_row: int | None
    _grip: tuple[int, int] | None
    _pressed: tuple[int, int] | None
    _pan_at: tuple[int, int] | None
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
            self._right_up()
        elif button in (LEFT, LEFT_DRAG):
            # a click is a press let go where it was: on the press, every look round the view
            # said F's first offer, and that offer is what the view faces
            self._clicked += [self._pressed] if self._pressed is not None else []
            self._left_up()
        elif button & BUTTON == NO_BUTTON:
            self._right_up()
            self._left_up()
            self._unreleased = 0

    def _right_up(self):
        self._dragging = False

    def _left_up(self):
        self._holding, self._pressed = False, None

    def _moved(self, button, col, row):
        """A press or a drag at (`col`, `row`): what it zooms by, a right drag's where it does not pan."""
        at = (col, row)
        if button == RIGHT:
            return self._right_down(at)
        if button == RIGHT_DRAG:
            return self._right_dragged(at)
        if button == LEFT:
            return self._left_down(at)
        return self._left_dragged(at) if button == LEFT_DRAG else 0.0

    def _right_down(self, at):
        self._dragging, self._last_row, self._pan_at = True, at[1], at
        return 0.0

    def _left_down(self, at):
        self._holding, self._grip, self._pressed = True, at, at
        return 0.0

    def _left_dragged(self, at):
        """The left button dragged to `at`: the view spun by the cells passed since the last report, no click any more."""
        last = self._grip if self._holding and self._grip is not None else at
        dx, dy = self._spun
        self._spun = (dx + (at[0] - last[0]), dy + (at[1] - last[1]))
        self._holding, self._grip = True, at
        self._pressed = self._pressed if at == self._pressed else None
        return 0.0

    def _right_dragged(self, at):
        """The right button dragged to `at`: the view panned, else what the rows moved zoom by."""
        if not self._dragging or self._pan_at is None:
            self._right_down(at)
        (col, row), (dx, dy), was = at, self._panned, self._pan_at or at
        if self._pan:
            self._panned = (dx + col - was[0], dy + row - was[1])
            self._pan_at = at
            return 0.0
        moved = row - (self._last_row if self._last_row is not None else row)
        self._last_row = row
        return -moved * DRAG_STEP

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
