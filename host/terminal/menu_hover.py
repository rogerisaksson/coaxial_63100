"""Front-page hover `Ahead` pre-warmer, second-question layout, and non-TTY choice helpers."""
import threading

from rich.console import Group
from rich.text import Text

from machine.aircraft import CRAFTS
from terminal.loader import FIRST
from terminal.ui import ahead, worlds

#: Menu hover debounce (s) before starting a single background 3D `Ahead` worker for the focused entry.
HOVER_DELAY_S = 0.35
#: The most rows the readout takes, frame included.
READOUT_MOST = 26
_HOVER_LOCK = threading.Lock()


def _robot_world(args=None):
    """The robot's world kept for local loopback FuSta hover when compiled under sources."""
    from machine.process import fusta_net, page
    from tools.sim import warmed
    spec = page.world_spec({'fusta': getattr(args, 'fusta', None)})
    if not fusta_net.is_local(str(spec['fusta'])):
        return
    if warmed.current(warmed.ROBOT):
        worlds.keep('humanoid', spec, lambda: page.made_world(spec))


def craft_flight(name, args):
    """A craft's flight kept for its page (`worlds`), where its page names one (its FLIGHT) and its parts are compiled
    under their sources: stand-in flights alone - EMU Renodes start only when the user opens the page, never on hover."""
    import importlib
    from terminal import loader
    from terminal.views.quad import craft_hud, flying
    from tools.sim import warmed
    try:
        page = loader.by_name(name)[0]
        flight, machine = getattr(page, 'FLIGHT', None), getattr(page, 'COMPILED', name)
    except KeyError:
        flight, machine = None, name
    if flight is None or not warmed.current(machine):
        return
    craft, flown = flight
    count = len(getattr(importlib.import_module(flown), 'ROTORS', None) or craft_hud.ROTORS)
    spec = flying.flight_spec(craft, flown, count, args)
    if spec[3] is not None:
        return
    worlds.keep(name, spec, lambda: flying.made_flight(spec))


#: The pages whose world the hover keeps beside their drawing, by name: the robot's, 5.7 s laid before it says its
#: first state; each craft's flight (its page's FLIGHT).
WORLDS = {'humanoid': lambda _name, args: _robot_world(args), **dict.fromkeys(CRAFTS, craft_flight)}


def unmade(module):
    """Whether the solids the drawing `module` draws its craft of are still to be made (its `meshes_current`): its page makes them, on its strip."""
    import importlib
    current = getattr(importlib.import_module(module), 'meshes_current', None)
    return current is not None and not current()


class HoverWarmer:
    """Serialized single-worker `Ahead` pre-warmer triggered when the menu cursor rests on a 3D page."""

    def __init__(self, stop: threading.Event, args=None):
        self._stop, self._args = stop, args
        self._spec = None
        self._gen = 0

    def cancel(self):
        """Invalidate any queued hover pre-warm so leaving the menu never spawns a stale worker."""
        self._gen += 1

    def maybe_start(self, spec, name=None):
        """Start pre-warming `spec` `(module, function, laid)` and page `name`'s world (WORLDS) once per settled
        cursor position; moving onto a non-world row releases any previously kept world."""
        if (spec, name) == self._spec:
            return
        self._spec = (spec, name)
        self._gen += 1
        gen = self._gen
        threading.Thread(target=self._run, args=(spec, name, gen), name='hover-ahead', daemon=True).start()

    def _gone(self, gen):
        """Whether the hover has moved on from what `gen` was begun for, or the menu is left."""
        return self._stop.is_set() or self._gen != gen

    def _kept_ahead(self, spec, gen):
        """What `spec` draws kept ahead, the rest let go: whether the hover stayed for it, and it is there to be drawn."""
        mod, fn, laid = spec
        ahead.let_go_except((mod, fn))
        if self._gone(gen) or unmade(mod):
            return False
        ahead.keep(mod, fn, laid=laid)
        return True

    def _run(self, spec, name, gen):
        with _HOVER_LOCK:
            if self._gone(gen) or (spec is not None and not self._kept_ahead(spec, gen)):
                return
            worlds.let_go_except(name if name in WORLDS else None)
            if name in WORLDS and not self._gone(gen):
                WORLDS[name](name, self._args)
            from terminal import menu_nodes
            menu_nodes.invalidate_capacity()


def asking(sub, entries, sub_map):
    """An entry's second question: the same quiet rows, only the pick lit."""
    entry, who = sub
    caption, options = sub_map[entry]
    lines = [Text(''),
             Text.assemble('   ', (entries[entry][1], 'name'),
                           ('   ' + caption, 'label')),
             Text('')]
    for i, (key, name, what, _code) in enumerate(options):
        style = 'value' if i == who else 'label'
        row = Text.assemble((' > ' if i == who else '   ', 'value'),
                            (key, style), ('  ', ''),
                            (name, style), ('   ' + what, 'label'))
        row.no_wrap, row.overflow = True, 'ellipsis'
        lines.append(row)
        lines.append(Text(''))
    return Group(*lines)


def readout_rows(tall):
    """Rows of the right column the readout takes, frame included: generous vertical room for the
    bottom topology panel (20 rows on 150x44, 25 rows on 180x54, max 26) matched with READOUT."""
    return max(8, min(READOUT_MOST, tall // 2))


def typed_choice(line, entries, sub_map):
    """The chooser's answer to a line typed with no terminal to page on: an entry's number or key,
    or a second question's option by name - for a line that cannot be asked twice."""
    numbered = {str(i + 1): FIRST + i for i in range(len(entries))}
    keyed = {key.lower(): FIRST + i for i, (key, _name, _what) in enumerate(entries)}
    named = {name.lower(): code for _caption, options in sub_map.values()
             for _key, name, _what, code in options}
    return numbered.get(line) or keyed.get(line) or named.get(line) or 0


def second_question(chosen, sub_map):
    """The second question an exit code opens - (entry, first option) - or None when final."""
    if chosen is None or (chosen - FIRST) not in sub_map:
        return None
    return (chosen - FIRST, 0)
