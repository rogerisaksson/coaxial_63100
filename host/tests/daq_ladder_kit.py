"""The engine's ladder of rates: built from the bottom, climbed, and forgotten by a new task."""


def test_the_ladder(report, e):
    """Rungs are built from the bottom; the task climbs when the ring
    backs up and comes down only after a while at the low mark."""
    e.fresh(bytes_=16 * 10 + 8, fields=1, accumulate=1, adapt=1, start=False)
    stride = e.lib.daq_h_stride()
    capacity = e.lib.daq_h_capacity()
    e.lib.daq_h_ladder(6, 1, 8, 512, 3)
    said = [e.lib.daq_h_set_rung(2, 1, e.coeffs([]), 0, 1),
            e.lib.daq_h_set_rung(4, 1, e.coeffs([]), 0, 1),
            e.lib.daq_h_set_rung(0, 1, e.coeffs([]), 0, 1),
            e.lib.daq_h_set_rung(1, 2, e.coeffs([]), 0, 1)]
    report.check('rung 2 before 1 is refused, rung 4 does not exist, 0 then 1 take',
                 said[0] is not None and b'bottom' in said[0]
                 and said[1] is not None and b'four rungs' in said[1]
                 and said[2] is None and said[3] is None, str(said))
    assert e.lib.daq_h_start(0) == 1
    climb = capacity * 6 // 8
    e.feed_records(climb)
    report.check('at six eighths of the ring the task takes rung 1: '
                 'its boxcar is the accumulate now',
                 e.lib.daq_h_rung() == 1 and e.lib.daq_h_accumulate() == 2
                 and e.lib.daq_h_rung_changes() == 1,
                 'rung %d, accumulate %d, capacity %d' % (
                     e.lib.daq_h_rung(), e.lib.daq_h_accumulate(), capacity))
    e.take()
    e.feed_records(2 * 2)          # two records at boxcar 2, ring near empty
    report.check('one look at an empty ring is not enough to come down',
                 e.lib.daq_h_rung() == 1)
    e.take()
    e.feed_records(2 * 2)
    report.check('the third record at the low mark brings it down to rung 0',
                 e.lib.daq_h_rung() == 0 and e.lib.daq_h_accumulate() == 1
                 and e.lib.daq_h_rung_changes() == 2,
                 'rung %d after %d changes' % (e.lib.daq_h_rung(), e.lib.daq_h_rung_changes()))
    report.check('the stride never changed: a rung is a design, not a shape',
                 e.lib.daq_h_stride() == stride)


def test_a_new_task_forgets_the_ladder(report, e):
    """A task told anew stands on no rung and no rung's chain: the rung alone forgotten, the next task summed on the chain
    of the rung the last one had climbed to, twice its triggers a record."""
    e.fresh(bytes_=16 * 10 + 8, fields=1, accumulate=1, adapt=1, start=False)
    e.lib.daq_h_ladder(6, 1, 8, 512, 3)
    for rung, boxcar in ((0, 1), (1, 2)):
        assert e.lib.daq_h_set_rung(rung, boxcar, e.coeffs([]), 0, 2) is None
    assert e.lib.daq_h_start(0) == 1
    e.feed_records(2 * e.lib.daq_h_capacity())
    climbed = e.lib.daq_h_rung()
    e.lib.daq_h_stop()
    e.begin(1, accumulate=4)
    report.check('climbed a rung, then told a task of 4 triggers a record: rung 0, no chain, 4 triggers',
                 climbed == 1 and e.lib.daq_h_rung() == 0 and e.lib.daq_h_filtering() == 0
                 and e.lib.daq_h_triggers_per_record() == 4,
                 'climbed to %d; rung %d, filtering %d, %d triggers a record' % (
                     climbed, e.lib.daq_h_rung(), e.lib.daq_h_filtering(), e.lib.daq_h_triggers_per_record()))


TESTS = (test_the_ladder, test_a_new_task_forgets_the_ladder)
