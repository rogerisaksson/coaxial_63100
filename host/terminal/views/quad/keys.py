"""A flying page's keys: its rows of the terminal's one table (PAD) on its `held` state.

    run_view(.., pad=keys.PAD, state=held)     # held['zoomed'], ['record'], ['send'] its own

The quad's, the helicopter's, the ornithopter's and the aerobat's alike (`show_quad.run_craft_view`):
the view's zoom (`zoomed`, k), R's recording (`record`), the flight's commands (`send`,
`flying.Flight.apply`; B's and Y's the heliquad's alone, BREAKS), its prompt (`dock`, `prompted.Dock`), open taking every key; every other key kept for the
recording's next row (`show_quad.flown_row`).
"""
from coaxial.graphics import quadcopter
from terminal.ui import bindings

#: A key's zoom on the view, the wheel's a notch (`show_quad.wheeled`).
ZOOM_STEP = 1.15


def _keyed(held, key, _now):
    """A key typed: into the open prompt, else kept for the recording's next row, and its row acts on it."""
    dock = held.get('dock')
    if dock is not None and dock.is_open(held):
        return dock.typed(held, key)
    if held.get('recording') is not None or key in ('r', 'R'):
        held['keyed'] = held.get('keyed', '') + key
    return bindings.PASS


def _toggled(name):
    """The act that turns `held[name]` on, or off."""
    return bindings.did(lambda held: held.update({name: not held[name]}))


def _undressed(held, key, _now):
    """A layer of the craft off, or its last back on by the key in upper case (`quadcopter.LAYERS`)."""
    held.update(see=(held['see'] + (1 if key.islower() else -1)) % len(quadcopter.LAYERS))


_did, _cased = bindings.did, bindings.cased
ROWS = (
    ('VIEW', '+ -', 'nearer, farther - the wheel too', (('+ -', 'ZOOM'),),
     dict.fromkeys('+=-_', lambda held, key, _now: held['zoomed'](ZOOM_STEP if key in '+=' else 1.0 / ZOOM_STEP))),
    ('FLIGHT', '/', 'say in your own words what to fly; help there lists all that can be told', (('/', 'TELL'),),
     dict.fromkeys('/:', _did(lambda held: held['dock'].open(held)))),
    ('FLIGHT', 'W', 'the wind blowing, or still', (('W', 'WIND'),), _cased('w', _did(lambda held: held['send'](wind=True)))),
    ('VIEW', 'T', "the rotors' thrust drawn, or not", (('T', 'THRUST'),), _cased('t', _toggled('arrows'))),
    ('VIEW', 'U', 'undress a layer: whole, see-through, airframe, pack, bare; SHIFT+U one back on', (('U', 'UNDRESS'),), _cased('u', _undressed)),
    ('VIEW', 'L', "the course's line drawn, or not", (('L', 'LINE'),), _cased('l', _toggled('line'))),
    ('VIEW', 'C', "the carried camera's picture, or none", (('C', 'CAMERA'),), _cased('c', _toggled('carried'))),
    ('VIEW', 'F', 'Tektronix FOC vector scope, or none', (('F', 'FOC'),), _cased('f', _toggled('foc'))),
    ('VIEW', 'M', 'tactical gate radar, or none', (('M', 'RADAR'),), _cased('m', _toggled('radar'))),
    ('VIEW', 'V', "the drives' power on a VU needle, the ground speed and the climb, or none", (('V', 'VU'),),
     _cased('v', _toggled('vu'))),
    ('VIEW', 'X', 'MU/TH/UR raw hex telemetry bus strip, or none', (('X', 'HEX'),), _cased('x', _toggled('hex_bus'))),
    ('VIEW', 'I', 'FLIR thermal camera overdrive, or normal', (('I', 'FLIR'),), _cased('i', _toggled('flir'))),
    ('VIEW', 'H', 'artificial horizon pitch ladder, or none', (('H', 'HORIZON'),), _cased('h', _toggled('horizon'))),
    ('VIEW', 'J', 'Futaba Mode 2 RC transmitter sticks, or none', (('J', 'RC TX'),), _cased('j', _toggled('tx'))),
    ('FLIGHT', 'N', 'the craft heard, or silent', (('N', 'SOUND'),), _cased('n', _toggled('sound'))),
    ('FLIGHT', 'R', 'the flight recorded / saved', (('R', 'RECORD'),), _cased('r', _did(lambda held: held['record']()))),
    ('FLIGHT', 'A', 'the flight laid anew', (('A', 'RESET'),), _cased('a', _did(lambda held: held['send'](reset=True)))),
)
PAD = bindings.page(ROWS, take=_keyed)
#: What may break of the heliquad (`heliquad.flight.BREAKS`), of the 700 and of the aerobat (their `BREAKS`): each part, and the bar's word for it.
TAIL, WING = (('tail', 'THE TAIL'),), (('wing', 'A WING'),)
PARTS = (('drive', 'A DRIVE'), ('blades', 'BLADES'), ('rod', 'A ROD'), ('belt', 'A BELT'), ('sensor', 'A SENSOR'))


def _breaks(parts):
    """What B does on a page whose craft may lose `parts`."""
    def broken(held, key, _now):
        """The part chosen broken, or by the key in upper case the next one chosen."""
        chosen = held.get('part', 0)
        if key.isupper():
            held['part'] = (chosen + 1) % len(parts)
        else:
            held['send'](breaks=parts[chosen][0])
    return broken


def _breaking(parts, words):
    """B's row on such a page, its `words` the help's."""
    return ('FLIGHT', 'B', words, (('B', lambda held: 'BREAK ' + parts[held.get('part', 0)][1]),), _cased('b', _breaks(parts)))


#: The pads of the crafts that may break: the 700, the aerobat, and the heliquad, whose rotors are held in step besides.
TAILLESS = bindings.page((*ROWS, _breaking(TAIL, 'the tail rotor broken as the helicopter flies: the motor holds the nose, and the helicopter glides down on the head')), take=_keyed)
WINGLESS = bindings.page((*ROWS, _breaking(WING, 'half the wing torn off as the aerobat flies: home in knife-edge, the motor cut and scraped in on the side')), take=_keyed)
BREAKS = bindings.page((
    *ROWS,
    _breaking(PARTS, 'a rotor broken as the craft flies, SHIFT+B what of one: a drive, blades or a rod, and the craft limps home; a belt, and blades meet blades; a position sensor, and the count takes over'),
    ('FLIGHT', 'Y', "a side's two rotors held in step by their motors' position sensors, or not, and their blades meet", (('Y', 'SYNC'),), _cased('y', _did(lambda held: held['send'](sync=True)))),
), take=_keyed)
