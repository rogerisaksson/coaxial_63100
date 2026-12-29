"""The tools as MCP declares them, and each argument coerced to its schema."""
from typing import Any


# The nodes said as what they are: told only 'nodes', gemma4:e4b asked what a left shoulder was; told one joint as an
# example, it picked that one for another.
_NODES = ("The bus's nodes, the robot's joints. op=use name: left/right shoulder, elbow, wrist, "
          'gripper, hip, knee, ankle, foot; waist, neck, head.')
_PIN = {'type': 'string', 'description': 'Pin as PORT+NUMBER, e.g. B2 or E15'}

_PORT = {'type': 'string', 'description': 'Port letter A-K'}

# Which section of the map board_info answers with.
BOARD_INFO_KINDS = ('all', 'analog', 'digital', 'reserved', 'identity',
                    'subsystems', 'parts')

TOOLS: list[dict[str, Any]] = [
    {
        'name': 'board_info',
        'description': "Identity, clock, the channels the board reports with their directions, and what is fitted on it. kind narrows it to one section.",
        'description_terse': "Identity, clock, channels, fitted parts. kind: analog|digital|reserved|identity|subsystems|parts|all.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'refresh': {'type': 'boolean'},
                'kind': {'type': 'string',
                         'enum': list(BOARD_INFO_KINDS),
                         'description': 'which section; omit for all'},
            },
        },
    },
    {
        'name': 'analog_read',
        'description': "Sample the board's ADC channels: mean raw, pin volts, plus degC for the NTC and volts for the DC bus. Needs the AFE on. Not the IMU.",
        'description_terse': "The board's ADC channels: mean raw, pin volts, NTC degC, bus volts. Not the IMU.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'ch': {'type': 'array', 'items': {'type': 'string'},
                       'description': 'Channel indices or short names; omit for all'},
                'samples': {'type': 'integer'},
                'rate_hz': {'type': 'number'},
                'ntc_beta': {'type': 'number', 'description': 'Override thermistor B'},
                'ntc_r25': {'type': 'number'},
                'vref': {'type': 'number', 'description': 'Measured reference, default 3.3'},
            },
        },
    },
    {
        'name': 'docs',
        'description': "This board's own documents: background, not a live reading. find=TEXT to answer a question; doc= alone returns headings, not answers.",
        'description_terse': "This board's documents, not a reading. find=TEXT answers; doc= alone lists headings.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'doc': {'type': 'string',
                        'description': 'README|CLAUDE|ARCHITECTURE|PROTOCOL|HARDWARE|FINDINGS|MODELS'},
                'section': {'type': 'string', 'description': 'A heading from that document'},
                'find': {'type': 'string', 'description': 'Search all of them instead'},
            },
        },
    },
    {
        'name': 'self_test',
        'description': 'What the board can prove about itself: clocks, calibration, firmware checksum. Pass/fail only where no external reference is needed.',
        'description_terse': 'What the board proves about itself: clocks, calibration, checksum.',
        'inputSchema': {
            'type': 'object',
            'properties': {'failures_only': {'type': 'boolean'}},
        },
    },
    {
        'name': 'imu',
        'description': "The IMU (BNO08X): accelerometer, gyro, magnetometer readings, not the ADC channels. op='read' values, 'id' the part, 'feature' enable.",
        'description_terse': "The IMU's readings - accelerometer, gyro, magnetometer. Not the ADC channels. op='read' values, 'id' the part, 'feature' enable.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'type': 'string', 'enum': ['id', 'read', 'feature']},
                'report_id': {'type': 'integer'},
                'interval_us': {'type': 'integer'},
            },
        },
    },
    {
        'name': 'angle',
        'description': "The angle sensor (A1335) on SPI4: shaft angle in degrees, its die temperature, the field it sees. Not the IMU, not an ADC channel.",
        'description_terse': "The angle sensor (A1335): shaft angle, die temperature, field strength. Not the IMU.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'type': 'string', 'enum': ['read', 'registers']},
            },
        },
    },
    {
        'name': 'orientation',
        'description': "How the board is turned or oriented, drawn as a picture from the IMU's rotation vector. op='show' opens a terminal that redraws it live.",
        'description_terse': "How the board is turned or oriented, as a picture. op='show' opens a terminal that redraws it live.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'type': 'string', 'enum': ['once', 'show']},
            },
        },
    },
    {
        'name': 'afe_power',
        'description': 'Analog front end switch. The switch also powers the ADC reference, so readings are meaningless with it off.',
        'description_terse': 'Front end switch. The switch also powers the ADC reference.',
        'inputSchema': {
            'type': 'object',
            'properties': {'action': {'enum': ['on', 'off', 'toggle', 'read']}},
            'required': ['action'],
        },
    },
    {
        'name': 'devices',
        'description': _NODES,
        'description_terse': _NODES,
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'enum': ['list', 'buses', 'use']},
                'unit': {'type': 'integer'},
                'name': {'type': 'string',
                         'description': 'what a node calls itself'},
                'bus': {'type': 'string', 'description': 'segment, e.g. RL'},
            },
        },
    },
    {
        'name': 'digital_read',
        'description': 'Read the digital channels: the value, 0 or 1, of every one, now. Values, not the list - board_info lists them.',
        'description_terse': 'Values of every digital channel, 0 or 1, now. Not the list.',
        'inputSchema': {'type': 'object', 'properties': {}},
    },
    {
        'name': 'gpio_pin',
        'description': 'Read, drive or configure one pin. Writing and configuring need test_gate open.',
        'description_terse': 'Read, drive or configure one pin. Write and mode need test_gate.',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'enum': ['read', 'write', 'mode']},
                'pin': _PIN,
                'level': {'type': 'boolean'},
                'mode': {'enum': ['input', 'output', 'output_od', 'analog']},
                'pull': {'enum': ['none', 'up', 'down']},
            },
            'required': ['op', 'pin'],
        },
    },
    {
        'name': 'gpio_port',
        'description': 'Read a whole 16-bit port, or drive a masked set of its pins atomically. Writing needs test_gate open.',
        'description_terse': 'Read a 16-bit port, or drive masked pins. Write needs test_gate.',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'enum': ['read', 'write']},
                'port': _PORT,
                'mask': {'type': 'integer'},
                'value': {'type': 'integer'},
            },
            'required': ['op', 'port'],
        },
    },
    {
        'name': 'test_gate',
        'description': 'Open or close raw pin access. Reads work without it; writes do not.',
        'description_terse': 'Open or close raw pin access. Reads work without it.',
        'inputSchema': {
            'type': 'object',
            'properties': {'enable': {'type': 'boolean'}},
            'required': ['enable'],
        },
    },
    {
        'name': 'thermal',
        'description': "Thermal observer: op=state NTC and each node's estimated degC, op=budget SOA spend and clamp, op=ident identification and margin.",
        'description_terse': "Thermal observer: op=state NTC and every node's estimate, op=budget SOA spend and clamp, op=ident the identification and the margin.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'enum': ['state', 'budget', 'ident']},
            },
        },
    },
    {
        'name': 'program',
        'description': "Move the machine: card (grammar, joints), run `text` whole, or live: start, send `text`, wait (one line), now, stop.",
        'description_terse': "card: grammar and joints. run: `text` whole. Live: start, send `text`, wait (one line back), now, stop.",
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'enum': ['card', 'run', 'start', 'send', 'wait', 'now', 'stop']},
                'text': {'type': 'string'},
                'machine': {'enum': ['humanoid', 'quad', 'fixed_wing', 'ebike']},
            },
            'required': ['op'],
        },
    },
    {
        'name': 'link',
        'description': 'echo tests the wire, state returns frame counters, release hands the UART back to the text console.',
        'description_terse': 'echo tests the wire, state returns counters, release hands back the console.',
        'inputSchema': {
            'type': 'object',
            'properties': {
                'op': {'enum': ['echo', 'state', 'release']},
                'text': {'type': 'string'},
            },
            'required': ['op'],
        },
    },
]

SCHEMAS = {spec['name']: spec['inputSchema'].get('properties', {})
           for spec in TOOLS}

TRUE = ('1', 'true', 'yes', 'on')

#: The ops that move the machine, by tool: on a real board a person says yes to each (the MCP server has its
#: client ask, `server.build`; the local model's toolbox its operator, `coaxial_ollama.tools.Toolbox`).
MOVES = {'program': ('run', 'start', 'send')}
#: The tools that drive the board's pins raw - the STO keepalive and the bus's drivers among them.
RAW = ('gpio_pin', 'gpio_port', 'test_gate')


def moves(name, arguments):
    """Whether a call of the tool `name` with `arguments` moves the machine (MOVES)."""
    return str((arguments or {}).get('op', '')).strip().lower() in MOVES.get(name, ())


def unasked():
    """The tools a client may let a model call with no person asked each time: none that moves the machine or
    drives a pin raw (MOVES, RAW)."""
    return tuple(spec['name'] for spec in TOOLS if spec['name'] not in MOVES and spec['name'] not in RAW)


def coerce(name, arguments):
    """The arguments as the schema declares them, whatever the model sent: a value of a declared `enum` its
    member, a word's case and spaces aside, and one outside it refused - a handler's last branch took any op it
    did not name (`program` ran a whole program for op='go', `gpio_port` wrote for op='set')."""
    properties = SCHEMAS.get(name) or {}
    coerced = {}
    for key, value in (arguments or {}).items():
        declared = properties.get(key) or {}
        kind = declared.get('type')
        if value is None:
            coerced[key] = value
            continue
        try:
            coerced[key] = value if kind is None else _as(kind, value)
        except (TypeError, ValueError):
            raise ValueError('%s: %s should be %s, got %r'
                             % (name, key, kind, value))
        if 'enum' in declared:
            coerced[key] = _member(name, key, declared['enum'], coerced[key])
    return coerced


def _member(name, key, members, value):
    """`value` as one of `members`, a word's case and spaces aside; refused, the members named, where none."""
    if value in members:
        return value
    word = value.strip().lower() if isinstance(value, str) else value
    if word in members:
        return word
    raise ValueError('%s: %s is one of %s, not %r'
                     % (name, key, ', '.join(str(m) for m in members), value))


def _boolean(value):
    """A flag, from a bool or from the words a model spells one with."""
    if isinstance(value, str):
        return value.strip().lower() in TRUE
    return bool(value)


def _coercer(kind):
    """How a declared type takes a value; anything else passes as it came."""
    return {'array': names, 'boolean': _boolean,
            'integer': lambda value: int(float(value)),
            'number': float}.get(kind, lambda same: same)


def _as(kind, value):
    """One value as one declared type. Raises for anything that will not go."""
    if kind not in ('array', 'boolean') and isinstance(value, bool):
        # A bool is an int in python, and a model that sent one where a number
        # belongs has made a mistake worth reporting.
        raise ValueError('not a number')
    return _coercer(kind)(value)


def names(wanted):
    """Whatever a model spelled a list as, as a list of names."""
    if isinstance(wanted, str):
        wanted = wanted.strip().strip('[]').split(',')
    quotes = '"' + "'"
    return [str(item).strip().strip(quotes) for item in wanted if str(item).strip()]
