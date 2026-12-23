"""The stand-in's and rig's clocks step on no system: the commit's rule and the tree (test_platform)."""
import pathlib
import time

from tools.dev import commit_rules, stepped

ROOT = pathlib.Path(__file__).resolve().parents[2]
#: A text of the stand-in or the rig that reads the stepping clocks - imported, read, bound, the wall's -, and one that
#: reads the fine clock and waits.
STEPS = 'import time\nfrom time import monotonic\nat = time.monotonic()\nclock = time.monotonic\nwall = time.time()\n'
HOLDS = 'import time\nat = time.perf_counter()\ntime.sleep(0.01)\n'
#: The longest step a clock may take for a wait of 10 ms between two looks to be seen, s.
SEEN_S = 0.001


def the_stand_in_reads_no_stepping_clock(report):
    """`tools.dev.stepped`: time.monotonic and time.time step 15.6 ms on Windows before Python 3.13, and a part of
    the stand-in stepped by one moved by no time between two looks 10 ms apart. The rule finds each read, bound and
    imported in the stand-in and the rig and nowhere else; their files read none; the clock they read steps finely
    here."""
    inside, rig = (folder + name for folder, name in zip(stepped.FOLDERS, ('sto.py', 'live.py')))
    outside = 'host/coaxial/comm/session.py'
    hits = [stepped.found(path, STEPS) for path in (inside, rig)]
    report.check("the rule finds time.monotonic imported, read and bound in the stand-in and the rig, and the wall's "
                 "time.time", hits == [[(path, 2, 'monotonic'), (path, 3, 'monotonic'), (path, 4, 'monotonic'),
                                       (path, 5, 'time')] for path in (inside, rig)], hits)
    spared = stepped.found(inside, HOLDS) + stepped.found(outside, STEPS) + stepped.found(inside + 'x', STEPS)
    report.check('and neither another clock there, nor that clock outside the stand-in, nor a file that is not Python',
                 spared == [], spared)
    bites = commit_rules.texts([(inside, 0, STEPS)], rules=(commit_rules._stepped,))
    passes = commit_rules.texts([(inside, 0, HOLDS)], rules=(commit_rules._stepped,))
    report.check("a commit staging it in the stand-in is stopped, one staging the fine clock is not",
                 (bites, passes) == (1, 0), (bites, passes))
    files = sorted(path for folder in stepped.FOLDERS for path in (ROOT / folder).rglob('*.py'))
    left = [hit for path in files
            for hit in stepped.found(path.relative_to(ROOT).as_posix(), path.read_text(encoding='utf-8'))]
    report.check("the stand-in's own files and the rig's read none", len(files) > 0 and left == [], left or len(files))
    fine = time.get_clock_info('perf_counter').resolution
    report.check('the clock the stand-in reads steps finely enough for a wait of 10 ms to be seen, on this system',
                 fine <= SEEN_S, fine)
