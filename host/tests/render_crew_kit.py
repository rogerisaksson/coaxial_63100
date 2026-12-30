"""A crew whose collect is cut short is closed: the next frame is not handed the one before's strips."""
from coaxial.errors import RigError
from coaxial.graphics import crew

#: A frame two rows high: a band a worker.
CAM = {'height': 2}


class Pipe:

    """A worker's pipe, the worker with it: each band sent answered by a strip that names its frame; `cut`, the next
    strip's reading is interrupted."""

    def __init__(self, name):
        self.name, self.asked, self.cut, self.closed = name, [], False, False

    def send(self, job):
        if job is not None:
            self.asked.append(job)

    def poll(self, _seconds):
        return True

    def recv(self):
        if self.cut:
            self.cut = False
            raise KeyboardInterrupt
        return (['%s, frame %s' % (self.name, self.asked.pop(0)[1])],)

    def close(self):
        self.closed = True


class Ended:

    """A worker's process that has ended."""

    def join(self, timeout=None):
        pass

    def is_alive(self):
        return False

    def close(self):
        pass


def crew_of_two():
    """A crew of two on pipes of the kit's own: its frames' bookkeeping, no process."""
    made = crew.Crew.__new__(crew.Crew)
    made.workers, made.solids, made.hands, made.flight = 2, ('solid',), [(Pipe('a'), Ended()), (Pipe('b'), Ended())], []
    return made


def test_a_collect_cut_short_closes_the_crew(report):
    """A frame collected whole is its own two strips; a collect interrupted at its first strip closes the crew, and the
    next frame is refused by name. Left open with nothing in flight, the crew handed the next frame the strips of the one
    before, and every frame after it one late."""
    whole = crew_of_two()
    whole.submit('solid', 1, CAM, None, 0.0, None)
    first = whole.collect()
    cut = crew_of_two()
    pipes = [pipe for pipe, _process in cut.hands]
    cut.submit('solid', 1, CAM, None, 0.0, None)
    pipes[0].cut = True
    try:
        cut.collect()
        stopped = False
    except KeyboardInterrupt:
        stopped = True
    try:
        cut.submit('solid', 2, CAM, None, 0.0, None)
        after = cut.collect()
    except RigError as refused:
        after = str(refused)
    report.check('a frame collected whole is its own strips, a worker each',
                 first == (['a, frame 1', 'b, frame 1'],), first)
    report.check('a collect cut short closes the crew, and the next frame is refused: none is handed the one before',
                 stopped and not cut.hands and all(pipe.closed for pipe in pipes) and after == 'the crew is closed',
                 (stopped, not cut.hands, after))
