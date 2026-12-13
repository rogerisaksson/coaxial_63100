"""Front-page hover `Ahead` pre-warmer, second-question layout, and non-TTY choice helpers."""
import threading

from rich.console import Group
from rich.text import Text

from terminal.ui import ahead, worlds

#: Menu hover debounce (s) before starting a single background 3D `Ahead` worker for the focused entry.
HOVER_DELAY_S = 0.35
_HOVER_LOCK = threading.Lock()


def _robot_world():
    """The robot's world kept for its page (`worlds`) where its parts are compiled under their sources
    (`warmed.current`): one behind them would trace and build what the terminal's compile is for."""
    from machine.process import page
    from tools.sim import warmed
    if warmed.current(warmed.ROBOT):
        spec = page.world_spec({})
        worlds.keep('humanoid', spec, lambda: page.made_world(spec))


#: The pages whose world the hover keeps beside their drawing, by name: the robot's, 5.7 s laid before it says its
#: first state.
WORLDS = {'humanoid': _robot_world}


class HoverWarmer:
    """Serialized single-worker `Ahead` pre-warmer triggered when the menu cursor rests on a 3D page."""

    def __init__(self, stop: threading.Event):
        self._stop = stop
        self._spec = None
        self._gen = 0

    def cancel(self):
        """Invalidate any queued hover pre-warm so leaving the menu never spawns a stale worker."""
        self._gen += 1

    def maybe_start(self, spec, name=None):
        """Start pre-warming `spec` `(module, function, laid)` and page `name`'s world (WORLDS) once per settled
        cursor position; another entry's world let go."""
        if (spec is None and name not in WORLDS) or (spec, name) == self._spec:
            return
        self._spec = (spec, name)
        self._gen += 1
        gen = self._gen
        threading.Thread(target=self._run, args=(spec, name, gen), name='hover-ahead', daemon=True).start()

    def _run(self, spec, name, gen):
        with _HOVER_LOCK:
            if self._stop.is_set() or self._gen != gen:
                return
            if spec is not None:
                mod, fn, laid = spec
                ahead.let_go_except((mod, fn))
                if self._stop.is_set() or self._gen != gen:
                    return
                ahead.keep(mod, fn, laid=laid)
            worlds.let_go_except(name if name in WORLDS else None)
            if name in WORLDS and not self._stop.is_set() and self._gen == gen:
                WORLDS[name]()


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
    """Rows of the right column the readout takes, frame included: a third of the body, never under
    a status row and five lines, never over twelve lines - the model keeps the rest."""
    return max(8, min(14, tall // 3 + 2))


def typed_choice(line, entries, sub_map):
    """The chooser's answer to a line typed with no terminal to page on: an entry's number or key,
    or a second question's option by name - for a line that cannot be asked twice."""
    numbered = {str(i + 1): 101 + i for i in range(len(entries))}
    keyed = {key.lower(): 101 + i for i, (key, _name, _what) in enumerate(entries)}
    named = {name.lower(): code for _caption, options in sub_map.values()
             for _key, name, _what, code in options}
    return numbered.get(line) or keyed.get(line) or named.get(line) or 0


def second_question(chosen, sub_map):
    """The second question an exit code opens - (entry, first option) - or None when final."""
    if chosen is None or (chosen - 101) not in sub_map:
        return None
    return (chosen - 101, 0)
