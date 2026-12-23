"""The rotor page on its stand-in's own seconds, a frame's beat told each frame (test_views_demo)."""
from coaxial.comm.hostclock import Told


class Beaten(Told):
    """A stand-in's seconds (`Told`) from `at`, where the page's clock stood at its first frame, told a frame's
    `period` at each `beat`: a frame begins on its own beat whatever the frame before read of the clock - a read is a
    STEP on, and 1215 frames ran 0.9 s past their beats."""

    def __init__(self, paced, at, period):
        super().__init__(paced)
        self._at = self.began = at
        self.period, self.frames = period, 0

    @property
    def at(self):
        """The seconds told so far, read without a STEP."""
        return self._at

    def beat(self):
        """The clock brought to the next frame's beat."""
        self.frames += 1
        self.sleep(max(0.0, self.began + self.frames * self.period - self._at))


class Framed:
    """The rotor page (`terminal.views.show_rotor_observer`) drawn on its stand-in's own seconds while held: each
    frame's beat told its drive (`Beaten`) and its thermal pair run as long (`fast_forward`, at the pair's haste),
    its feed read once a frame on the frame's thread (`Fed`). On the wall's a loaded host drew 20 frames a second,
    the demo's loop on its feed sampled that seldom, the stand-in ran the wall's seconds under its setpoints and the
    first spin-up went by unseen."""

    def __init__(self, page, fps):
        self.page, self.period, self.clock, self.feeds, self.owed, self.feed = page, 1.0 / fps, None, [], 0.0, None

    def __enter__(self):
        self.feed, self.page.Feed = self.page.Feed, self._fed
        return self

    def __exit__(self, *_exc):
        self.page.Feed = self.feed
        return False

    def _fed(self, read, period=0.0):
        feed = Fed(read, period)
        self.feeds.append(feed)
        return feed

    def at(self):
        """The seconds told so far, 0 before the first frame."""
        return 0.0 if self.clock is None else self.clock.at

    def frame(self, rig, view):
        """The next frame's beat, before the page composes it: the clock made at the first, from the page's own."""
        board = rig.board
        if self.clock is None:
            drive = board.drive.paced

            def paced(seconds):
                drive(seconds)
                self.owed += seconds
            self.clock = Beaten(paced, view['clock'].now(), self.period)
            board.host_clock = view['clock'] = self.clock
        self.clock.beat()
        board.thermal.fast_forward(self.owed * board.thermal.haste, live=True)
        self.owed = 0.0
        if self.feeds:
            self.feeds[-1].read()


class Fed:
    """The page's feed (`screen.Feed`) read by the frame, on its thread: on its own at 20 Hz of the wall it read
    the board as the host's load had it."""

    def __init__(self, read, period=0.0):
        self.read, self.period, self.stopping = read, period, False

    def start(self):
        return self

    def stop(self, wait=0.0):
        self.stopping = True
        return self
