"""The relays' settings, turned from outside while they run: width, reserve, youth.

    python -X utf8 tools/dev/run_tests.py --tune                       # what each stands at, and between what
    python -X utf8 tools/dev/run_tests.py --tune width=54 reserve=0.08
    python -X utf8 tools/dev/run_tests.py --tune reset                 # each at its own again

Kept in a file beside the machine's ledger and read at every ask of it (tools.dev.bookings): every relay on the machine
goes by a value the second after it is set, one that runs already too. Held between limits that leave the desk's cores
and some commit free whatever is asked.
"""
import json
import os
import time
from contextlib import suppress

#: Where every relay on the machine books its running jobs (`tools.dev.bookings`), and the file of what is set there.
LEDGER = os.path.join(os.environ.get('LOCALAPPDATA') or os.path.expanduser('~'), 'coaxial_63100', 'relay')
FILE = '.tuned.json'
#: The share of a desk's threads its batch fills: 28 jobs of 64 threads, a core each, left the processor at 44 % at the
#: most; a core's second thread does 5-18 % more work in all, and a page stayed smooth beside 56 batch threads.
WIDE = 0.8
#: The share of the commit's limit kept free: `tools.dev.bookings.reserve_gb`.
RESERVE = 0.1
#: How long a job is young, s: its growth to come is counted whole, an old one's as one of many that peak apart
#: (`tools.dev.bookings.owed_gb`). Of 151 jobs weighed each 2 s, eight tenths of the peak was held at 16-20 s.
YOUNG_S = 20.0
WIDTH_KEY, RESERVE_KEY, YOUNG_KEY, RESET = 'width', 'reserve', 'young', 'reset'
#: The least and the most each may be set to: a reserve under a twentieth leaves the floor, half of it, less than a job
#: grows between two looks.
LIMITS = {RESERVE_KEY: (0.05, 0.5), YOUNG_KEY: (0.0, 600.0)}


def held(ledger=LEDGER):
    """{setting: its value} as set from outside, beside `ledger`; none where nothing is."""
    with suppress(OSError, ValueError), open(os.path.join(ledger, FILE), encoding='utf-8') as f:
        told = json.load(f)
        if isinstance(told, dict):
            return told
    return {}


def value(name, own, ledger=LEDGER):
    """The setting `name`: as set from outside, else its `own`."""
    return held(ledger).get(name, own)


def limits(most_wide):
    """{setting: (least, most)}; the width's most is the threads left beside the desk's cores, `most_wide`."""
    return dict(LIMITS, **{WIDTH_KEY: (1, most_wide)})


def put(words, most_wide, ledger=LEDGER):
    """The settings `words` ('name=value' each, or RESET) set beside `ledger`; what is wrong with them, '' where nothing is
    - then all are set, else none."""
    told, bounds = {} if RESET in words else held(ledger), limits(most_wide)
    for word in words:
        name, _, text = word.partition('=')
        if word == RESET:
            continue
        if name not in bounds:
            return '%s is none of %s' % (name, ', '.join(bounds))
        least, most = bounds[name]
        try:
            number = int(text) if name == WIDTH_KEY else float(text)
        except ValueError:
            return '%s takes a number, not %r' % (name, text)
        if not least <= number <= most:
            return '%s is from %g to %g' % (name, least, most)
        told[name] = number
    path = os.path.join(ledger, FILE)
    if not told:
        with suppress(FileNotFoundError):
            os.remove(path)
        return ''
    os.makedirs(ledger, exist_ok=True)
    told['since'] = time.time()
    with open(path + '.part', 'w', encoding='utf-8') as f:
        json.dump(told, f)
    os.replace(path + '.part', path)
    return ''


def said(ledger=LEDGER):
    """What is set from outside, in a line; '' where nothing is."""
    told = held(ledger)
    since = told.pop('since', None)
    if not told:
        return ''
    return 'tuned: %s, %.0f min ago (run_tests.py --tune reset)' % (
        ', '.join('%s=%g' % item for item in told.items()), (time.time() - (since or time.time())) / 60.0)
