"""How far something has come, one step after another and never back: one value for a flag a step."""
import threading


class Forward:

    """A stage told by its place among those it goes through, `at`: any thread moves it on (`come`), none back. Kept as a flag
    a step, two threads' flags spelt stages nobody had thought of."""

    def __init__(self, at=0):
        self.at, self._moving = at, threading.Lock()

    def come(self, to):
        """As far as `to`: whether that was a step on."""
        with self._moving:
            was, self.at = self.at, max(self.at, to)
        return was < to
