"""A compiled part walked whole on a three-line law: called paced and not, its build ended."""
import contextlib
import io
import types

import numpy as np

from tools.cores import bodied, kept
from tools.cores.bodied import SPREAD_S, Compiled
from tools.cores.orders import same
from walked_kit import Replayed, walked

#: The constants a part is traced on and another a call may give, s; how long a build may take, s.
DT, OTHER_DT, BUILD_S = 0.003, 0.004, 120.0


def _carried(x, v, dt):
    """A state carried on in place, its sum halved."""
    x += v * dt
    return x.sum() * 0.5


class _Job:

    """A part's build as the part reads it, ended where the kit says: the real one's library or its why."""

    def __init__(self, real):
        self.real, self.ended = real, False

    def __getitem__(self, key):
        return types.SimpleNamespace(is_set=lambda: self.ended, wait=self.wait) if key == 'done' else self.real[key]

    def __contains__(self, key):
        return key in self.real

    def wait(self):
        if not self.real['done'].wait(BUILD_S):
            raise RuntimeError('a build of %.0f s' % BUILD_S)
        self.ended = True


class Parted(Replayed):

    """`bodied.Compiled` as a law calls it, the store's answer and the clock the kit's own: each call's result and state
    held against numpy's on a twin."""

    WORDS = {
        'called': lambda p: p.called(DT),
        'called unpaced': lambda p: p.called(DT, paced=False),
        'called on another constant': lambda p: p.called(OTHER_DT),
        'a spread passes': lambda p: p.later(),
        'its build ends': lambda p: p.built(),
        'waited for': lambda p: p.waited(),
        'a kept library of its kind loads': lambda p: p.kept(True),
        'the kept library is not its own': lambda p: p.kept(False),
    }
    STANDS = (
        ("a call's result or its state not numpy's own, bit for bit", lambda s: not s['apart']),
        ('its C held, and no build of it ended or a why said', lambda s: not s['c'] or (s['job'] == 'ended' and s['why'] is None)),
    )
    AFTER = {
        **{word: (('a part that said why it stays numpy took its C up again',
                   lambda was, now, _no: was['why'] is None or (now['why'], now['c']) == (was['why'], False)),)
           for word in WORDS},
        'called': (('a part that said why it stays numpy took its C up again',
                    lambda was, now, _no: was['why'] is None or (now['why'], now['c']) == (was['why'], False)),
                   ('paced and no spread on, and a trace or a hold begun all the same',
                    lambda was, now, _no: was['due'] or (now['made'], now['c']) == (was['made'], was['c'])),),
        'waited for': (('waited for, and neither its C held nor a why said',
                        lambda _was, now, no: no is not None or now['c'] or now['why'] is not None),),
    }

    def fresh(self):
        self.now, self.loading, self.apart = 100.0, False, False
        self.x, self.twin, self.v = np.arange(4.0), np.arange(4.0), np.linspace(0.5, 2.0, 4)
        bodied._LAST[0] = self.now - 2.0 * SPREAD_S
        with self.told():
            self.part = Compiled(_carried, 'walked_carried', [0, 1], None, 2, 1)

    @contextlib.contextmanager
    def told(self):
        """The store and the clock the kit's own while a word is told, what the part says of itself not the walk's."""
        real = bodied.kept, bodied.time
        store = types.SimpleNamespace(LOADING=kept.LOADING, warm=lambda _part: None, store=lambda *_a, **_k: None, ready=lambda _part: False,
                                      taken=lambda _part, _args, _bound, waited=True: kept.LOADING if self.loading and not waited else None)
        setattr(bodied, 'kept', store)
        setattr(bodied, 'time', types.SimpleNamespace(perf_counter=lambda: self.now))
        try:
            with contextlib.redirect_stderr(io.StringIO()):
                yield
        finally:
            setattr(bodied, 'kept', real[0])
            setattr(bodied, 'time', real[1])
            job = getattr(self, 'part', None) and self.part.job
            if job is not None and not isinstance(job, _Job):
                self.part.stage = self.part.stage._replace(job=_Job(job))

    def called(self, dt, paced=True):
        with self.told():
            got = self.part(self.x, self.v, dt, paced=paced)
        self.apart = self.apart or not same(got, _carried(self.twin, self.v, dt)) or not same(self.x, self.twin)
        return None

    def later(self):
        if self.now - bodied._LAST[0] >= SPREAD_S:
            return 'a spread has passed already'
        self.now += 2.0 * SPREAD_S
        return None

    def built(self):
        job = self.part.job
        if job is None or job.ended:
            return 'no build is under way'
        job.wait()
        return None

    def waited(self):
        if self.loading:
            return 'a kept library loads: its part waits for that, the store its own'
        with self.told():
            try:
                self.part.wait(self.x.copy(), self.v, DT)
            except Exception as why:        # why it stays numpy, raised: the part's own word
                if why is not self.part.why:
                    raise
        if self.part.job is not None:
            self.part.job.ended = True          # waited for inside the part's own wait
        return None

    def kept(self, loading):
        if loading == self.loading or self.part.stage is not bodied.UNASKED:
            return 'the store was asked, or says so already'
        self.loading = loading
        return None

    def state(self):
        part = self.part
        return {'made': part.made is not None, 'job': None if part.job is None else 'ended' if part.job.ended else 'under way',
                'c': part.c is not None, 'why': None if part.why is None else type(part.why).__name__, 'looked': part.stage is not bodied.UNASKED,
                'due': self.now - bodied._LAST[0] >= SPREAD_S, 'loading': self.loading, 'apart': self.apart}


def test_a_compiled_part_in_every_order(report):
    """A part called paced and unpaced, on the constant it was traced on and on another, a spread passed, its build
    ended, the part waited for, a kept library of its kind loading or not its own, in every order: each call's
    result and state are numpy's own bit for bit; its C is held only once a build of it ended; paced and no spread
    on, no trace or hold begins; and a part that said why it stays numpy stays so."""
    last = bodied._LAST[0]
    try:
        walk = walked(Parted())
    finally:
        bodied._LAST[0] = last
    report.check('a compiled part told anything in any order answers as numpy and holds its C on a build ended alone',
                 walk.right, walk.said())


TESTS = (test_a_compiled_part_in_every_order,)
