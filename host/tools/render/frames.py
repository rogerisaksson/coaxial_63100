#!/usr/bin/env python3
"""A terminal page's frame tail: each hot frame's period, draw and update, collector passes, bytes.

    python tools/render/frames.py humanoid --frames 900      # live, as on a terminal
    python tools/render/frames.py menu --frames 300

The page runs live on a console of no terminal (`tools.render.page.frame`): its first third of frames is its
warm-up and left out (HOT_FROM). Each hot frame: its period - the wall from its update's start to the next's -,
the page's own draw and rich's update; the collector's passes (`gc.callbacks`) in the page's process, each with
its generation, wall and what it collected, and the frames whose period holds one - a page's loop collects in
its idle (`machine.process.collector`), so a pass in a frame's period is a hitch that loop did not plan -; the
characters written a frame, what a terminal would be sent.
"""
import argparse
import gc
import os
import sys
import time

if __package__ in (None, ''):
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

#: The share of frames left out as the page's warm-up; the slowest frames a run names.
HOT_FROM, WORST = 1.0 / 3.0, 8
#: A frame this long or longer is a hitch a viewer sees, ms.
HITCH_MS = (50.0, 100.0)
#: The percentiles a tail is told at.
TOLD_AT = (50, 90, 99)


def measured(page_name, frames, width=150, height=44):
    """`page_name` run live `frames` frames: ([(update start, update s, draw s)], [(start, s, gen, collected)],
    [(wall, characters)])."""
    from tools.render import page
    timed, passes, wrote, began = [], [], [], [0.0]

    def collected(phase, info):
        if phase == 'start':
            began[0] = time.perf_counter()
        else:
            passes.append((began[0], time.perf_counter() - began[0], info['generation'], info['collected']))
    gc.callbacks.append(collected)
    page.WROTE[0] = wrote
    try:
        page.frame(page_name, width, height, frames=frames, live=True, timed=timed)
    finally:
        page.WROTE[0] = None
        gc.callbacks.remove(collected)
    return timed, passes, wrote


def _tails(x):
    """`x`'s median, 90th and 99th percentiles and its most, one line."""
    import numpy as np
    marks = ' '.join('p%g %.1f' % (q, v) for q, v in zip(TOLD_AT, np.percentile(x, TOLD_AT)))
    return '%s max %.1f' % (marks, float(x.max()))


def _counted(passes, at, hot):
    """(the collector's passes [(when, wall, generation, collected)] between the hot frames' starts `at`, one line of them):
    the loop's, not its warm-up's nor its end's; those inside a `hot` frame's own work, its draw to its update's end."""
    import numpy as np
    kept = [p for p in passes if at[0] <= p[0] < at[-1]]
    walls = np.array([1e3 * s for _a, s, _g, _c in kept]) if kept else np.zeros(1)
    by = {g: sum(1 for p in kept if p[2] == g) for g in sorted({p[2] for p in kept})}
    inside = sum(1 for t, _s, _g, _c in kept if any(a - d <= t < a + u for a, u, d in hot))
    return kept, ('collector: %d passes in hot frames, p50 %.1f ms, max %.1f ms; by generation %s; %d inside a frame\'s '
                  'work (its draw to its update\'s end)' % (len(kept), float(np.median(walls)), float(walls.max()), by, inside))


def told(timed, passes, wrote):
    """The lines of a run `measured` returned."""
    import numpy as np
    hot = timed[int(len(timed) * HOT_FROM):]
    if len(hot) < 3:
        return ['frames: too few hot frames (%d)' % len(hot)]
    at = np.array([a for a, _u, _d in hot])
    period = np.diff(at) * 1e3
    draw, update = (np.array([row[k] for row in hot]) * 1e3 for k in (2, 1))
    hot_passes, collector = _counted(passes, at, hot)
    sent = np.array([sum(n for t, n in wrote if a <= t < b) for a, b in zip(at, at[1:])], float)
    lines = ['frames %d hot: period %s ms (%.1f fps); draw %s; update %s'
             % (len(hot), _tails(period), 1e3 / np.median(period), _tails(draw), _tails(update)),
             'hitches: %s' % ', '.join('%d over %g ms' % (int((period > h).sum()), h) for h in HITCH_MS),
             collector, 'sent: %s characters a frame' % _tails(sent)]
    for k in np.argsort(period)[::-1][:WORST]:
        a, b = at[k], at[k + 1]
        inside = ['g%d %.1f ms (%d)' % (g, 1e3 * s, c) for t, s, g, c in hot_passes if a <= t < b]
        lines.append('  frame %4d: period %.1f ms, draw %.1f, update %.1f, sent %d%s' % (
            k, period[k], draw[k + 1], update[k + 1], sent[k], '' if not inside else ', collector ' + ' '.join(inside)))
    return lines


def main(argv=None):
    p = argparse.ArgumentParser(description=(__doc__ or '').split('\n\n')[0])
    p.add_argument('page', help='a page of tools.render.page.PAGES')
    p.add_argument('--frames', type=int, default=900)
    p.add_argument('--size', type=int, nargs=2, default=(150, 44))
    args = p.parse_args(argv)
    timed, passes, wrote = measured(args.page, args.frames, *args.size)
    for line in told(timed, passes, wrote):
        print(line, flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
