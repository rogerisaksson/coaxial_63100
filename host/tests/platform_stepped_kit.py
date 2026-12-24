"""The held paths' clocks step on no system: the commit's rule and the tree (test_platform)."""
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
    the stand-in stepped by one moved by no time between two looks 10 ms apart; FuSa's watchdog held the robot's limb
    a round late by it. The rule finds each read, bound and imported in the folders and the files it holds by name -
    in those that hand the wall on, time.monotonic alone - and nowhere else; their files read none; the clock they
    read steps finely here."""
    inside, rig = (folder + name for folder, name in zip(stepped.FOLDERS, ('sto.py', 'live.py')))
    named, walled = 'host/terminal/boards.py', 'host/coaxial/comm/hostclock.py'
    outside = 'host/terminal/menu.py'
    hits = [stepped.found(path, STEPS) for path in (inside, rig, named)]
    report.check("the rule finds time.monotonic imported, read and bound in the stand-in, the rig and a file held by "
                 "name, and the wall's time.time", hits == [[(path, 2, 'monotonic'), (path, 3, 'monotonic'),
                                                            (path, 4, 'monotonic'), (path, 5, 'time')]
                                                           for path in (inside, rig, named)], hits)
    walls = stepped.found(walled, STEPS)
    report.check('a file that hands the wall on is held from time.monotonic alone',
                 walls == [(walled, 2, 'monotonic'), (walled, 3, 'monotonic'), (walled, 4, 'monotonic')], walls)
    spared = stepped.found(inside, HOLDS) + stepped.found(outside, STEPS) + stepped.found(inside + 'x', STEPS)
    report.check('and neither another clock there, nor that clock outside what it holds, nor a file that is not Python',
                 spared == [], spared)
    bites = commit_rules.texts([(inside, 0, STEPS)], rules=(commit_rules._stepped,))
    passes = commit_rules.texts([(inside, 0, HOLDS)], rules=(commit_rules._stepped,))
    report.check("a commit staging it in the stand-in is stopped, one staging the fine clock is not",
                 (bites, passes) == (1, 0), (bites, passes))
    files = stepped.paths(str(ROOT))
    left = [hit for path in files for hit in stepped.found(path, (ROOT / path).read_text(encoding='utf-8'))]
    report.check("every file it holds reads none - the stand-in's, the rig's, the link's and the boards' supervisors'",
                 len(files) > len(stepped.FILES) and left == [], left or len(files))
    fine = time.get_clock_info('perf_counter').resolution
    report.check('the clock the stand-in reads steps finely enough for a wait of 10 ms to be seen, on this system',
                 fine <= SEEN_S, fine)
