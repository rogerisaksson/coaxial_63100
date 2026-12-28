"""A frame on the refresh its screen states, and a needle where its frame is seen (test_views_jitter)."""
import math


def test_a_thirtieth_is_two_refreshes_of_the_60_hz_dwm_states(report):
    """`refresh.stated`: DWM tells its period in the counter's whole ticks - 60 Hz is 166 666 of a 10 MHz counter's,
    a thirtieth of a second 2.000008 of them, laid as 3 refreshes: 20 frames a second on every page of a 60 Hz
    screen where 30 were asked. The refresh is the rate DWM states where the period is that rate's cut to whole
    ticks; the ticks' own where DWM states no rate, or one the period is not."""
    from terminal.ui import refresh
    cut, real, on = 166666 / 10_000_000, refresh.interval, {}
    try:
        for name, step in (('rate', refresh.stated(60, 1, 166666, 10_000_000)), ('ticks', cut)):
            refresh.interval = lambda step=step: step
            on[name] = refresh.laid(1.0 / 30.0)
    finally:
        refresh.interval = real
    report.check('a thirtieth on the 60 Hz DWM states is 2 refreshes, 3 by its ticks alone',
                 refresh.stated(60, 1, 166666, 10_000_000) == 1.0 / 60.0 and abs(on['rate'] - 1.0 / 30.0) < 1e-12
                 and abs(on['ticks'] - 3 * cut) < 1e-12 and refresh.stated(144, 1, 69444, 10_000_000) == 1.0 / 144.0,
                 on)
    report.check("its ticks' own where it states no rate or one its period is not, none where it states neither",
                 refresh.stated(0, 0, 166666, 10_000_000) == cut and refresh.stated(144, 1, 166666, 10_000_000) == cut
                 and refresh.stated(60, 1, 166667, 10_000_000) == 166667 / 10_000_000
                 and refresh.stated(0, 0, 0, 10_000_000) is None and refresh.stated(60, 1, 0, 0) is None,
                 (refresh.stated(0, 0, 166666, 10_000_000), refresh.stated(60, 1, 0, 0)))


def test_the_needle_stands_where_its_frame_is_seen(report):
    """SHAFT ANGLE's needle on its frame's instant (`show_angle.Shaft`): drawn as read, the newest reading of a
    feed on its own clock, the needle stood still a frame in three at 30 frames a second and took its step the
    next. Blended between the two readings a frame falls between it turns a frame's share each frame - through
    north the short way round -, and a reading that comes late holds it short of the newest: never back, no leap
    after."""
    from terminal.views import playback, show_angle as page

    rate, frame, read_s, lead = 18.0, 1.0 / 30.0, 0.002, 0.020

    def turned(late=()):
        """(the needle's steps from the 150th frame on, degrees a frame; where it stood each frame) over 12 s of
        frames `lead` before they are seen: a reading asked as each frame is drawn and taken 5 ms on, none in
        the frames `late`."""
        shaft, shown, newest = page.Shaft(), [], None
        for i in range(360):
            state = shaft.at(i * frame + lead, None)
            shown.append(None if state is None else state['degrees'])
            behind.append(None if state is None else newest - state['t'])
            if i not in late:
                at = i * frame + 0.005
                newest = shaft.took({'degrees': (350.0 + rate * (at + 0.5 * read_s)) % 360.0, 'updates': i},
                                    at, at + read_s)['t']
        return [math.remainder(b - a, 360.0) for a, b in zip(shown[150:], shown[151:])], shown

    behind: list = []
    steps, shown = turned()
    share = rate * frame
    report.check("a frame's share each frame: a shaft at 18 degrees a second turns 0.6 a frame, to a hundredth",
                 max(abs(s / share - 1.0) for s in steps) < 0.01,
                 '%.4f to %.4f of %.4f' % (min(steps), max(steps), share))
    # the lag's error taken before a frame's own advance, the needle stood LAG_S less a frame behind: 26.7 ms
    report.check("LAG_S behind the newest reading, to a millisecond: a reading a frame late is still ahead of it",
                 all(abs(b - playback.LAG_S) < 0.001 for b in behind[150:360]),
                 '%.1f to %.1f ms where %.0f' % (1e3 * min(behind[150:360]), 1e3 * max(behind[150:360]),
                                                 1e3 * playback.LAG_S))
    report.check('through north the short way round, on the face',
                 all(0.0 <= d < 360.0 for d in shown[1:]) and min(shown[1:]) < 1.0 and max(shown[1:]) > 359.0,
                 (min(shown[1:]), max(shown[1:])))
    held, _shown = turned(late=range(200, 204))
    report.check('a reading four frames late holds the needle short of the newest: never back, no leap after',
                 min(held) >= 0.0 and max(held) < 1.5 * share and min(held) < 0.5 * share,
                 '%.4f to %.4f of %.4f' % (min(held), max(held), share))
    report.check('blended the short way round; the later reading as read where either holds no angle',
                 page.blend_angle({'degrees': 350.0}, {'degrees': 10.0}, 0.5) == {'degrees': 0.0}
                 and page.blend_angle({'degrees': 10.0}, {'degrees': 350.0}, 0.25) == {'degrees': 5.0}
                 and page.blend_angle({}, {'degrees': 10.0}, 0.5) == {},
                 page.blend_angle({'degrees': 350.0}, {'degrees': 10.0}, 0.5))


TESTS = (test_a_thirtieth_is_two_refreshes_of_the_60_hz_dwm_states, test_the_needle_stands_where_its_frame_is_seen)
