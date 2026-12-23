"""A ported C step timed beside its python, its budget at the host's measured pace (test_ported)."""
import numpy as np

#: The share of a part's calls its step's time is read at: its fastest percent, what the code takes where the host
#: lets it run - a shared host's median took the host's own: the surety field's 7.7 us in a container baton beside a
#: loaded desk, its median 31.7 and its tenth slowest 45, where its python's median moved a tenth.
FAST = 0.01


def timed(report, name, spent, budget_us):
    """`name` checked: a C step's time (`spent`, [the C's, its python's] s a call) at FAST within `budget_us` as the
    reference's runner holds it, stated at this host's pace - the relay's kernel timed here (`machine_detector.work`)
    against the reference's (`spread.PLATFORMS[spread.REFERENCE].pace`): a host of half its pace given twice the
    microseconds."""
    from tools.dev import machine_detector, spread
    ref, pace = spread.PLATFORMS[spread.REFERENCE].pace, 1.0 / machine_detector.work()
    c, py = (1e6 * np.asarray(each, dtype=float) for each in spent)
    fast, bound = float(np.quantile(c, FAST)), budget_us * ref / pace
    report.check(name, fast < bound, "%.1f us its fastest percent, %.1f its median, its python's %.0f; %.1f us at this "
                 "host's %.2f kernels a second, %.0f at the reference's %.2f" % (
                     fast, float(np.median(c)), float(np.median(py)), bound, pace, budget_us, ref))
