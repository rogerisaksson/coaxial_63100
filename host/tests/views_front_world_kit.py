"""A page's world kept for it (test_views_front)."""


def test_a_page_s_world_is_kept_for_it(report):
    """The front page's hover keeps a page's world (`terminal.ui.worlds`): made once while kept, the page's where alive
    and of its arguments - one of others let go -, the rest let go as a page is picked; the robot's the hover's."""
    from terminal import menu_hover
    from terminal.ui import worlds

    class World:
        made = []

        def __init__(self):
            self.up, self.closed = True, False
            World.made.append(self)

        def alive(self):
            return self.up and not self.closed

        def close(self):
            self.closed = True
    worlds.let_go()
    first = worlds.keep('robot', 1, World)
    again = worlds.keep('robot', 1, World)
    taken = worlds.take('robot', 1)
    worlds.keep('robot', 1, World)
    other = worlds.take('robot', 2)
    kept = worlds.keep('quad', 1, World), worlds.keep('robot', 1, World)
    worlds.let_go_except('quad')
    report.check("a world kept once, the page's of its arguments, one of others let go, the rest let go on a pick",
                 first is again is taken and len(World.made) == 4 and other is None and World.made[1].closed
                 and not kept[0].closed and kept[1].closed and worlds.take('quad', 1) is kept[0]
                 and 'humanoid' in menu_hover.WORLDS, len(World.made))
    worlds.let_go()
