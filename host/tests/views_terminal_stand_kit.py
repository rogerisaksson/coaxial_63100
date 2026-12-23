"""The stand's acts as the terminal shows them (test_views_terminal)."""


def test_the_stand_shows_its_acts(report):
    """The front page's stand through its cycle, its three pictures stood in for: the board,
    the robot, the quad and the board again, each torn into the next about its turn - and the board
    alone where no card lights the others. Then the quad as the stand draws it."""
    import time
    from terminal import stand
    was = dict(stand.STAGE), stand.draw, stand.robot, stand.quad, stand.time
    clock = {'now': 1000.0}

    class Clock:
        monotonic = staticmethod(lambda: clock['now'])

    def picture(letter):
        return lambda _view, width, height: '\n'.join([letter * width] * height)
    stand.draw, stand.robot, stand.quad = picture('B'), picture('H'), picture('Q')
    stand.time = Clock
    view = {'opened': 1000.0}
    cycle = stand.BOARD_S + stand.ROBOT_S + stand.QUAD_S

    def at(seconds):
        clock['now'] = 1000.0 + seconds
        return set(stand.turntable(view, 20, 6)) - set('\n')
    try:
        stand.STAGE.update(ready=True, lit=object())
        got = [at(1.0), at(stand.BOARD_S + 2.0), at(stand.BOARD_S + stand.ROBOT_S + 2.0),
               at(cycle + 2.0)]
        report.check('the stand: the board, the robot, the quad and the board again',
                     got == [{'B'}, {'H'}, {'Q'}, {'B'}], str(got))
        torn = [at(stand.BOARD_S), at(stand.BOARD_S + stand.ROBOT_S), at(cycle)]
        report.check('the stand: each torn into the next about its turn',
                     all(pair <= mix for pair, mix in zip(({'B', 'H'}, {'H', 'Q'}, {'Q', 'B'}),
                                                          torn)), str([sorted(m)[:6] for m in torn]))
        stand.STAGE.update(lit=None)
        alone = [at(stand.BOARD_S + 2.0), at(stand.BOARD_S + stand.ROBOT_S + 2.0)]
        report.check('the stand: the board alone where no card lights the others',
                     alone == [{'B'}, {'B'}], str(alone))
    finally:
        stand.draw, stand.robot, stand.quad, stand.time = was[1:]
        stand.STAGE.clear()
        stand.STAGE.update(was[0])
    # On the CPU where no card answers: its dots, as the QUAD page draws them.
    from coaxial.graphics import card, gpu
    found = card.adapter()
    lr = gpu.LitRaster(found=found) if found is not None else None
    stand.STAGE['lit'] = lr
    try:
        art = stand.quad({'opened': time.monotonic() - cycle + 1.0, 'spun': 1.0}, 52, 18)
    finally:
        if lr is not None:
            lr.close()
        stand.STAGE.clear()
        stand.STAGE.update(was[0])
    lines = art.split('\n')
    report.check('the stand: the quad drawn alone, 52 x 18 cells of it',
                 len(lines) == 18 and sum(0x2800 < ord(c) <= 0x28FF for c in art) >= 60,
                 '%d lines, %d braille cells' % (len(lines),
                                                sum(0x2800 < ord(c) <= 0x28FF for c in art)))
