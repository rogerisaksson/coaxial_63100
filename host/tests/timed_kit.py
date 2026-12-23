"""A step's time where the host let it run: the least of its batches of calls in a row.

A host takes the processor from a step for spells, and its load moves the median of all its calls: in a container's baton
beside the loaded desk the robot's surety field read 33.8 us as a whole and 8 where it was let run. A batch's mean carries
every one of its calls, so a slow path on one call in a hundred is in each batch, the least too (`least`); its median is
its typical call, a slow one now and then let by (`typical`). What a batch cannot tell is a host that let none run: the
walk goes on for another till one does (`timed`).
"""
import numpy as np

#: Calls in a row a batch holds, and the batches more a step is walked for at the most where none came within its budget.
BATCH, MORE = 100, 40


def _least(spent, batch, of):
    """The least `of` (a batch's mean or its median) over `spent`'s batches of `batch` calls in a row; the whole's under
    a batch."""
    xs = np.asarray(spent, dtype=float)
    n = len(xs) // batch
    return float(of(xs[:n * batch].reshape(n, batch), axis=1).min() if n else of(xs))


def least(spent, batch=BATCH):
    """The least of the means of `spent`'s batches: a step's time, each of a batch's calls in it."""
    return _least(spent, batch, np.mean)


def typical(spent, batch=BATCH):
    """The least of the medians of `spent`'s batches: the typical call, where one now and then may take longer."""
    return _least(spent, batch, np.median)


def walked_on(s):
    """The robot of session `s` walked on for a batch of its law's calls (BATCH), its law every third pass."""
    from machine.process import worker
    for _ in range(3 * BATCH):
        worker.stepped(s)


def timed(report, name, spent, budget_us, s):
    """`name` checked: a C step's least batch within `budget_us` as stated, `spent` its calls' s in the order they ran,
    [the C's, its python's], the robot of session `s` walked on for more; its whole median told, never judged."""
    for _ in range(MORE):
        if 1e6 * least(spent[0]) < budget_us:
            break
        walked_on(s)
    c, py = (1e6 * np.asarray(each, dtype=float) for each in spent)
    got = 1e6 * least(spent[0])
    report.check(name, got < budget_us, '%.1f us the least of %d batches of %d calls, %.1f its whole median; its python %.0f; '
                 'within %.0f us' % (got, max(1, len(c) // BATCH), BATCH, float(np.median(c)), float(np.median(py)), budget_us))


def test_a_steps_time_is_its_least_batchs(report, _c):
    """`least` on calls drawn as a step's: the host's spells off it leave its time, and a slow path on one call in a
    hundred is in it, as it is not in the typical call's (`typical`)."""
    calls = np.full(40 * BATCH, 8e-6)
    spells = calls.copy()
    spells[: 30 * BATCH] *= 4.0
    slow = calls.copy()
    slow[::100] = 2e-3
    report.check("a step's time is its least batch's: the host's spells leave it, a slow path on one call in a hundred does not",
                 abs(least(spells) - 8e-6) < 1e-9 and least(slow) > 20e-6 > typical(slow),
                 '%.1f, %.1f us, its typical call %.1f' % (1e6 * least(spells), 1e6 * least(slow), 1e6 * typical(slow)))
