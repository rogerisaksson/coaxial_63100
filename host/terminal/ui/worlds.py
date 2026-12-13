"""A page's world started ahead of it, parked till the page takes it: the front page's hover keeps one.

    worlds.keep('humanoid', spec, make)     # `make()` started now, kept as the robot's page's - one a name
    world = worlds.take('humanoid', spec)   # the page's, where alive and made of `spec`; None: it makes its own
    worlds.let_go_except('humanoid')        # the others closed (a page picked, the cursor gone on)
    worlds.let_go()                         # all closed (the terminal on its way out)

The robot's page waited 5.7 s on its world as it opened - its process laid, MuJoCo built, its first state said - while
its drawing, kept as the cursor rested on it (`terminal.ui.ahead`), was up already. A world kept is held at what its
page has shown, none yet: laid and standing, it waits without stepping on.
"""
import threading

_KEPT: dict = {}
_LOCK = threading.Lock()


def keep(name, spec, make):
    """`make()` started now and kept as `name`'s page's world, `spec` the arguments it was made of - kept already,
    alive and of `spec`: left as it is; one of other arguments or gone: let go for it."""
    with _LOCK:
        got = _KEPT.get(name)
        if got is not None and got[0] == spec and got[1].alive():
            return got[1]
    world = make()
    with _LOCK:
        old = _KEPT.pop(name, None)
        _KEPT[name] = (spec, world)
    if old is not None:
        old[1].close()
    return world


def take(name, spec):
    """The world kept as `name`'s page's, given up to it where alive and made of `spec`; None else - one of other
    arguments let go -, and the page makes its own."""
    with _LOCK:
        got = _KEPT.pop(name, None)
    if got is None:
        return None
    if got[0] == spec and got[1].alive():
        return got[1]
    got[1].close()
    return None


def let_go_except(name=None):
    """Every kept world but `name`'s closed."""
    with _LOCK:
        gone = [world for kept, (_spec, world) in _KEPT.items() if kept != name]
        for kept in [k for k in _KEPT if k != name]:
            del _KEPT[kept]
    for world in gone:
        world.close()


def let_go():
    """Every kept world closed."""
    let_go_except(None)
