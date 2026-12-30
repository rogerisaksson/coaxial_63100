"""What the robot's skin bears, a pass at a time, for its page to hear: a step's blow is over in a few.

    kept = felt.Kept(world)           # an epoch's, once its edge is laid (`edge.laid`)
    kept.passed()                     # after each pass: each segment's force, as its contacts were read last
    kept.said(t)                      # since it was said last: (t, a row a pass, N a segment of `edge.SKIN`)
"""
#: The passes kept: more than lie between two states said, a power of two.
KEPT = 64


class Kept:

    """The last KEPT passes' forces on the robot's skin, a column a segment."""

    def __init__(self, world):
        import numpy as np
        self.bears = world.contacts[1]['felt_n']
        self.rows, self.passes, self.told = np.zeros((KEPT, len(self.bears)), np.float32), 0, 0

    def passed(self):
        """The pass that is over, kept."""
        self.rows[self.passes % KEPT] = self.bears
        self.passes += 1

    def said(self, t):
        """(the robot's time `t`, the rows since they were said last, the newest last)."""
        since = min(KEPT, self.passes - self.told)
        self.told = self.passes
        return t, self.rows[[n % KEPT for n in range(self.passes - since, self.passes)]]
