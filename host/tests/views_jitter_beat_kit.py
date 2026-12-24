"""The page's beat under a slow terminal, its hand-off, its crew, a body kept (test_views_jitter)."""
import math


def fitted(costs, laid_s):
    """Whether a page's frames fit their period `laid_s`, s: their cost as the page measures it, ms (`rate.Rate.hist`:
    its draw, rich's update and its terminal's write), at the share the beat leads by and with its margin
    (`beat.Beat.lead`) - past it the beat is laid on the frames' work, not the period, by design."""
    from terminal.ui import beat
    ordered = sorted(costs)
    most = ordered[min(len(ordered) - 1, math.ceil(beat.LEAD_SHARE * (len(ordered) - 1)))] if ordered else 0.0
    return most + 1e3 * beat.LEAD_MARGIN_S <= 1e3 * laid_s, most


def beat_emit_no_double_count_hover_handoff_and_body_cache(report):
    """What test_views_jitter's test of the name tells: the beat on the period its screen's refresh lays, the
    hand-off, the crew kept, the body's cache to the bit. The beat is judged where the page's own frame fits its
    period (`fitted`) and the host wakes a bare sleeper beside it (`Sleeper.late`) within the two margins the page's
    wait ends ahead of a frame (`beat.Beat.wait`): told as too slow for the check where not - on an arm64 Windows
    runner with a core burnt each the sleeper woke 35 to 110 ms late and the page stood 82 to 103 ms apart for 46.9,
    both on their beat with none."""
    import io
    import statistics
    import tempfile
    import time
    import numpy as np
    from rich.console import Console
    from rich.text import Text
    from sleepers_kit import Sleeper
    from coaxial.graphics import gynoid, gynoid_cache, head_coax
    from terminal import loader, stand
    from terminal.ui import ahead, beat, rate, refresh, screen, stage

    writes, slots = [], []

    class _SlowSink(io.StringIO):
        def write(self, s):
            if len(s) > 200:
                writes.append((time.perf_counter(), len(s)))
                time.sleep(0.008)
            return len(s)

        def isatty(self):
            return True

    con = Console(file=_SlowSink(), force_terminal=True, width=90, height=20,
                  color_system='truecolor', theme=stage.THEME, highlight=False, legacy_windows=False)

    def _draw():
        slots.append(beat.drawn_at())
        return Text('emit %.5f' % slots[-1])

    asked = 1.0 / 30.0
    laid = refresh.laid(asked)
    with Sleeper(laid, 18 * laid) as sleeper:
        screen.run_view(con, False, asked, 18, _draw, scroll_keys=False)
        host_late_ms = sleeper.late(max(1, len(writes) - 6))
    gaps_ms = [(writes[i][0] - writes[i - 1][0]) * 1e3 for i in range(6, len(writes))]
    later_ms = (laid - asked) * 1e3        # what the screen's refresh adds to the period asked
    beat_ok = len(writes) == 18 and 31.0 + later_ms <= statistics.median(gaps_ms) <= 36.0 + later_ms
    fits, cost_ms = fitted(rate.rate_of(con).hist, laid)
    woken_ms = 2e3 * beat.LEAD_MARGIN_S
    timed = ('%d frames, %.2f ms apart at the median where %.1f to %.1f is asked; a frame %.1f ms at the beat\'s share, '
             'its margin %.0f; a bare sleeper beside woken %.2f past its slot, the wait\'s margins %.0f'
             % (len(writes), statistics.median(gaps_ms) if gaps_ms else 0.0, 31.0 + later_ms, 36.0 + later_ms, cost_ms,
                1e3 * beat.LEAD_MARGIN_S, host_late_ms, woken_ms))
    if fits and host_late_ms < woken_ms:
        report.check('the beat on its period, its write counted once', beat_ok, timed)
    else:
        report.skip('the beat on its period, its write counted once', 'too slow for this check here: ' + timed)

    ahead.keep('json', 'dumps', laid=False)
    first = ahead.KEPT.get(('json', 'dumps'))
    taken = ahead.take('json', 'dumps', waits=False, laid=False, grace_s=0.006)
    handoff_ok = (taken is first and taken.waits is False and abs(taken.grace_s - 0.006) < 1e-9
                  and loader.page_ahead(type('_P', (), {'NAME': 'quad'})()) == ('coaxial.graphics.quadcopter', 'render'))
    taken.close()

    with stand.LOCK:
        saved_stage = dict(stand.STAGE)
        closed_lit = []

        class _FakeRes:
            def close(self):
                closed_lit.append(True)

        stand.STAGE.update({'ready': True, 'acts_ready': True, 'crew': 'KEEP', 'lit': _FakeRes()})
    try:
        stand.release_lit()
        with stand.LOCK:
            lit_ok = (bool(closed_lit) and stand.STAGE.get('crew') == 'KEEP'
                      and stand.STAGE.get('ready') is True and stand.STAGE.get('lit') is None)
    finally:
        with stand.LOCK:
            stand.STAGE.clear()
            stand.STAGE.update(saved_stage)

    orig_dir = head_coax.CACHE_DIR
    with tempfile.TemporaryDirectory() as tmp:
        head_coax.CACHE_DIR = tmp
        try:
            body_a = gynoid.Body(dressed=False, see='mechanism', like=None, plates=False, own_head=False, built=False)
            key = ('test', False, 'mechanism', None, False, False, False)
            saved = gynoid_cache.save_body(body_a, key)
            body_b = gynoid_cache.load_body(gynoid.Body, key)
            cache_ok = (saved and body_b is not None
                        and np.array_equal(body_a.corners, body_b.corners)
                        and np.array_equal(body_a.normals, body_b.normals)
                        and np.array_equal(body_a.index, body_b.index))
        finally:
            head_coax.CACHE_DIR = orig_dir

    step = refresh.interval()
    report.check('Ahead hands off laid/grace_s, stand keeps crew, gynoid_cache bit-exact',
                 handoff_ok and lit_ok and cache_ok,
                 (handoff_ok, lit_ok, cache_ok, 'a refresh %s ms' % (round(step * 1e3, 3) if step else None)))
