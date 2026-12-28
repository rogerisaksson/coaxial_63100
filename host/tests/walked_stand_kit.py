"""The front page's stand walked whole: a warming, a page, a close - `stand`'s STAGE[]."""
import contextlib
import threading
from typing import Any

from coaxial.graphics import card, gpu, head_coax, shading
from terminal import compiling, stand
from walked_kit import Replayed, walked

#: Where a warming parks in the kit: in the board's drawing, in its wait alone, in the robot's drawing and the quad's;
#: the two where it has a raster of its own in hand.
BOARD, ALONE, ROBOT, QUAD = "the board's drawing", 'the wait alone', "the robot's drawing", "the quad's drawing"
IN_HAND = (ROBOT, QUAD)
#: A menu as the kit knows it: up, or left with the stand as it was.
UP, LEFT = 'a menu up', 'the menu left'
#: How long a warming is waited for to park or end, s; the warmings the kit lets stand at once.
PARK_S, WARMINGS = 20.0, 2


class _Broke(Exception):

    """A drawing that fails."""


class _Gone(BaseException):

    """A warming the kit ends where it stands."""


class _Made:

    """A thing on the card, which counts its closes."""

    def __init__(self, made):
        self.closed = 0
        made.append(self)

    def close(self):
        self.closed += 1


class _Warming:

    """A warming on its thread: where it is parked, None once it has ended; whether the stand was closed under it."""

    def __init__(self):
        self.at: Any = ''
        self.void, self.how = False, None
        self.go, self.turn = threading.Event(), threading.Event()


class _Stop:

    """A menu's stop, a wait on it parked in the kit: its time passes as the kit lets the warming go on."""

    def __init__(self, park):
        self.park, self.flag = park, False

    def is_set(self):
        return self.flag

    def set(self):
        self.flag = True

    def wait(self, _seconds=None):
        if not self.flag:
            self.park(ALONE)
        return self.flag


def _none_up(s):
    return not (s['ready'] or s['acts'] or s['crew'] or s['lit'])


def _makes_no_more(which):
    """A warming whose stand was closed under it, gone on: nothing more made on the card."""
    return lambda was, now, _no: not (was['void'] and was['void'][which]) or not now['_made']


class Stage(Replayed):

    """`stand.warm` on threads the kit parks in each drawing and in the wait alone, on a card that counts what is made
    and closed: STAGE[] told a menu opened and left, a page entered, the stand closed, a warming gone on or broken.
    `stops` False, no menu can stop a warming, as a front page drawn so many frames has it."""

    WORDS = {
        'a menu opens': lambda m: m.opens(),
        'the menu is left': lambda m: m.leaves(),
        'a page is entered': lambda m: m.enters(),
        'the stand is closed': lambda m: m.closes(),
        'the oldest warming goes on': lambda m: m.goes(0),
        'the newest warming goes on': lambda m: m.goes(-1),
        'a drawing breaks': lambda m: m.breaks(),
        'the warmings run out': lambda m: m.run_out(),
    }
    ONCE = ('the stand is closed', 'the warmings run out')
    STANDS = (
        ('a thing on the card closed twice', lambda s: not s['twice']),
        ('a thing on the stage that is closed', lambda s: not s['shut']),
        ('a thing made on the card that neither the stage nor a warming holds',
         lambda s: s['adrift'] == sum(at in IN_HAND for at in s['at'])),
        ('the crew up and the board not said to be', lambda s: s['ready'] or not s['crew']),
        ('the acts said to be up with no raster, or a raster up and they not', lambda s: s['acts'] == s['lit']),
        ('the stand closed, and something of it up', lambda s: s['menu'] is not None or _none_up(s)),
        ('a page runs, and the raster is up', lambda s: not (s['page'] and s['lit'])),
        ('a menu up with no warming at it, and the stand not warm',
         lambda s: s['menu'] != UP or bool(s['at']) or s['broke'] or (s['ready'] and s['acts'])),
        ('a warming ended on an error of its own', lambda s: not s['erred']),
    )
    AFTER = {
        'the stand is closed': (('the stand closed, and something of it up', lambda _was, now, _no: _none_up(now)),),
        'a page is entered': (
            ("a page entered, and the board's crew let go or the board no longer said to be up",
             lambda was, now, no: no is not None or (now['crew'], now['ready']) == (was['crew'], was['ready'])),),
        'the oldest warming goes on': (('the stand closed, and its warming makes more', _makes_no_more(0)),),
        'the newest warming goes on': (('the stand closed, and its warming makes more', _makes_no_more(-1)),),
    }
    HOME = ('the stand is closed', 'the warmings run out')
    REST = ('ready', 'acts', 'crew', 'lit', 'at', 'adrift', 'twice')

    def __init__(self, stops=True):
        self.stops, self.local = stops, threading.local()
        self.at_it: list[_Warming] = []
        self.made: list[_Made] = []
        self.errs: list[str] = []
        self.stop: Any = None
        self.menu: Any = None
        self.page = self.broke = False
        self.before = 0
        super().__init__()

    def fresh(self):
        for warming in list(self.at_it):
            self._on(warming, _Gone())
        with stand.LOCK:
            stand.STAGE.clear()
            stand.STAGE['ready'] = False
        self.at_it, self.made, self.errs = [], [], []
        self.stop, self.menu, self.page, self.broke, self.before = None, None, False, False, 0

    def park(self, where):
        """The warming of this thread stood at `where` till the kit lets it go on, or ends it there."""
        warming = self.local.warming
        warming.at = where
        warming.turn.set()
        warming.go.wait()
        warming.go.clear()
        how, warming.how = warming.how, None
        if how is not None:
            raise how

    def _run(self, warming, stop):
        self.local.warming = warming
        try:
            stand.warm(stop)
        except (_Broke, _Gone):
            pass
        except BaseException as exc:
            self.errs.append(repr(exc))
        finally:
            warming.at = None
            warming.turn.set()

    def _awaited(self, warming):
        """`warming` waited for till it parks or ends."""
        if not warming.turn.wait(PARK_S):
            raise RuntimeError('a warming neither parks nor ends')
        if warming.at is None and warming in self.at_it:
            self.at_it.remove(warming)

    def _on(self, warming, how=None):
        """`warming` let go on from where it is parked, to where it parks next or ends: `how`, what its wait raises."""
        warming.how = how
        warming.turn.clear()
        warming.go.set()
        self._awaited(warming)

    def _left(self):
        """The menu's stop set as a menu's end sets it, the warmings that wait on it woken."""
        if self.stop is not None and not self.stop.is_set():
            self.stop.set()
            for warming in [w for w in self.at_it if w.at == ALONE]:
                self._on(warming)

    def opens(self):
        if len(self.at_it) >= WARMINGS:
            return 'so many warmings stand'
        self.stop = _Stop(self.park) if self.stops else None
        self.menu, self.page, self.broke = UP, False, False
        warming = _Warming()
        self.at_it.append(warming)
        threading.Thread(target=self._run, args=(warming, self.stop), daemon=True).start()
        self._awaited(warming)
        return None

    def leaves(self):
        if self.menu != UP:
            return 'no menu is up'
        self._left()
        self.menu = LEFT
        return None

    def enters(self):
        """A page picked from the menu: the menu ended, then the raster let go (`loader._visited`)."""
        if self.menu != UP:
            return 'no menu is up'
        self._left()
        self.menu, self.page = LEFT, True
        stand.release_lit()
        return None

    def closes(self):
        """The front page done with: its menu ended where one is up, then the stand closed (`menu.main`)."""
        self._left()
        self.menu, self.page, self.broke = None, False, False
        stand.close()
        for warming in self.at_it:
            warming.void = True
        return None

    def goes(self, which):
        if not self.at_it:
            return 'no warming stands'
        self._on(self.at_it[which])
        return None

    def breaks(self):
        if not self.at_it or self.at_it[-1].at == ALONE:
            return 'no drawing is under way'
        self.broke = self.broke or not self.at_it[-1].void
        self._on(self.at_it[-1], _Broke('a drawing failed'))
        return None

    def run_out(self):
        for _ in range(8 * WARMINGS):
            if not self.at_it:
                break
            self._on(self.at_it[0])
        return None if not self.at_it else 'a warming goes on and on'

    def tell(self, word):
        self.before = len(self.made)
        return super().tell(word)

    def state(self):
        with stand.LOCK:
            stage = dict(stand.STAGE)
        up = [thing for thing in (stage.get('crew'), stage.get('lit')) if thing is not None]
        return {'ready': bool(stage.get('ready')), 'acts': bool(stage.get('acts_ready')), 'crew': stage.get('crew') is not None,
                'lit': stage.get('lit') is not None, 'menu': self.menu, 'page': self.page, 'broke': self.broke,
                'at': tuple(w.at for w in self.at_it), 'void': tuple(w.void for w in self.at_it),
                'adrift': sum(not thing.closed for thing in self.made) - sum(not thing.closed for thing in up),
                'twice': any(thing.closed > 1 for thing in self.made), 'shut': any(thing.closed for thing in up),
                'erred': bool(self.errs), '_made': len(self.made) - self.before}


@contextlib.contextmanager
def _carded(kit):
    """The stand's drawings parked in `kit`, its card `kit`'s and no compile under way: all put back after."""
    kept = (dict(stand.STAGE), stand.draw, stand.robot, stand.quad, gpu.card_crew, gpu.LitRaster, card.adapter,
            head_coax.robot_meshes_current, shading.face_art, compiling.STATE)
    stand.draw = lambda _view, _width, _height, crew=None: kit.park(BOARD) or ''
    stand.robot = lambda _view, _width, _height, lit=None: kit.park(ROBOT) or ''
    stand.quad = lambda _view, _width, _height, lit=None: kit.park(QUAD) or ''
    gpu.card_crew = lambda solids=(), art=None: _Made(kit.made)
    gpu.LitRaster = lambda found=None: _Made(kit.made)
    card.adapter = lambda: 'a card'
    head_coax.robot_meshes_current = lambda: True
    shading.face_art = lambda: None
    compiling.STATE = {}
    try:
        yield kit
    finally:
        kit.fresh()
        (stage, stand.draw, stand.robot, stand.quad, gpu.card_crew, gpu.LitRaster, card.adapter,
         head_coax.robot_meshes_current, shading.face_art, compiling.STATE) = kept
        with stand.LOCK:
            stand.STAGE.clear()
            stand.STAGE.update(stage)


def _let_go_alone():
    """A page's release that lets the raster go and leaves the stage with the warming at it."""
    with stand.LOCK:
        stand.STAGE['acts_ready'] = False
        lit = stand.STAGE.pop('lit', None)
    if lit is not None:
        lit.close()


def test_the_stand_in_every_order(report):
    """A menu opened and left, a page entered, the stand closed and a warming gone on, broken or run out, in every
    order: nothing made on the card is lost or closed twice, a closed stand has nothing up and its warming makes no
    more, no raster is up while a page runs, and a menu that is up is warmed. Kept as a flag and a count of closes, a
    raster was put up after its page's release where the pick fell in the quad's drawing, and a menu opened while a
    closed stand's warming still drew was never warmed."""
    for stops, said in ((True, 'a menu that can stop its warming'), (False, 'a front page drawn so many frames')):
        with _carded(Stage(stops)) as kit:
            walk = walked(kit)
        report.check('the stand told anything in any order, %s: nothing lost, none up while a page runs, a menu warmed' % said,
                     walk.right, walk.said())
    kept = stand.release_lit
    stand.release_lit = _let_go_alone
    try:
        with _carded(Stage()) as kit:
            blind = walked(kit)
    finally:
        stand.release_lit = kept
    report.check("a page's release that leaves the stage to its warming is told by the walk", not blind.right, blind.said())


TESTS = (test_the_stand_in_every_order,)
