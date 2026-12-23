"""A step's time as its typical call where the host let it run: the least of its batches' medians."""
import numpy as np

#: Calls in a row a batch holds. A batch's median is its typical call, and the least of them the typical call of
#: the stretch the host left the step alone: in a container baton beside the loaded desk the robot's surety field
#: in C read 8.5 to 44.5 us over its batches of a hundred, 33.8 as a whole, 7.9 at its fastest percent.
BATCH = 100


def typical(spent, batch=BATCH):
    """The least of the medians of `spent`'s batches of `batch` calls in a row, s; the whole's median where it holds
    fewer calls than a batch."""
    xs = np.asarray(spent, dtype=float)
    n = len(xs) // batch
    if n == 0:
        return float(np.median(xs))
    return float(np.median(xs[:n * batch].reshape(n, batch), axis=1).min())


def timed(report, name, spent, budget_us, batch=BATCH):
    """`name` checked: a C step's typical call (`typical`) within `budget_us` as stated, `spent` its calls' s in the
    order they ran, [the C's, its python's]; the whole's median and its fastest percent said, never judged."""
    c, py = (1e6 * np.asarray(each, dtype=float) for each in spent)
    least = 1e6 * typical(spent[0], batch)
    report.check(name, least < budget_us,
                 '%.1f us the least of %d batches of %d calls, its whole %.1f, its fastest percent %.1f; its python '
                 '%.0f; within %.0f us' % (least, max(1, len(c) // batch), batch, float(np.median(c)),
                                           float(np.quantile(c, 0.01)), float(np.median(py)), budget_us))
