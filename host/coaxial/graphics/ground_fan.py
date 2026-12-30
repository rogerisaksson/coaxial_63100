"""The ground's lines laid once a size and a view: the fan to the horizon, and the bow of that."""

#: The ground plane's height under the board, model units.
GROUND = -1.3

#: The fan's pitch, and that of the rungs across it (`ground.GROUND_SPEED`): the floor is square. Model units.
RUNG_SPACING = 1.65

#: Fan lines each side of the centre: far enough out that the outer ones meet the
#: horizon past the frame's edges.
FAN_HALF = 11

#: THE HORIZON BOWS: a planet under the approach, BOW of the height lower at the frame's
#: edges than at its centre, a parabola; the floor stops at it.
BOW = 0.09

#: The stretch of ground drawn, world y south of the board and out to the horizon; how far down the frame the horizon and
#: the board's foot stand, shares of its height.
SOUTH, FAR, HORIZON_AT, FOOT_AT = 5.0, 30.0, 0.15, 1.08


def ground_static(width, height, distance, view):
    """The horizon, the camera and the fan's dots for a window size: own scale,
    own centre, cast once.
    """
    v0, v1, v2, v3, v4, v5, v6, v7, v8 = view
    south, far = -SOUTH, FAR

    def ray(wx, wy, wz=GROUND):
        tx = v0 * wx + v1 * wy + v2 * wz
        ty = v3 * wx + v4 * wy + v5 * wz
        tz = v6 * wx + v7 * wy + v8 * wz
        w = 1.0 / (distance - tz)
        return w * tx, w * ty, w

    hrow = max(1.0, height * HORIZON_AT)
    _x, top, _w = ray(0.0, far)
    _x, toe, _w = ray(0.0, 0.0)
    scale = (height * FOOT_AT - hrow) / (0.5 * (top - toe))
    cy = hrow + scale * 0.5 * top
    cx = width / 2.0

    def cast(wx, wy, wz=GROUND):
        # ray() already carries the perspective weight in its x and y.
        sx, sy, w = ray(wx, wy, wz)
        return cx + scale * sx, cy - scale * 0.5 * sy, w

    # The backdrop is BRAILLE, like the outline: a 2x4 dot matrix per cell.
    horizon = []
    _x, _y, w_far = ray(0.0, far)
    far_depth = 1.0 / w_far
    bow = BOW * height

    def sky(fx):
        """The horizon's row at column `fx`: hrow at the centre, `bow` lower at the edges."""
        return hrow + bow * ((fx - cx) / cx) ** 2

    for col in range(width + 1):
        horizon.append((float(col), sky(col), far_depth))
    def along(wx, depth):
        """How far out a fan dot is, world y, from its depth on the line at `wx`."""
        return (distance - depth - v6 * wx - v8 * GROUND) / v7

    static = {'horizon': horizon, 'cast': cast, 'along': along, 'hrow': hrow, 'sky': sky,
              'ground': GROUND, 'scale': scale, 'rows': 0.5 * scale,
              'south': south, 'far': far, 'far_depth': far_depth}
    static['fan'], static['near_depth'] = _fan(static, width, height)
    return static


def _fan(static, width, height):
    """The fan's lines as polylines, [(line, [(fx, fy, depth, world y)])], and the nearest
    depth in the frame. Wide enough that the outer lines meet the horizon past the frame's
    edges - the fan covers the WHOLE line, not a band in the middle."""
    cast, sky = static['cast'], static['sky']
    south, far = static['south'], static['far']
    # A world line is a straight screen line: the samples only carry depth for the haze
    # and the dashes their world y.
    samples = height * 2
    near_depth = static['far_depth']
    lines = []
    for k in range(-FAN_HALF, FAN_HALF + 1):
        fixed = k * RUNG_SPACING
        run = []
        for i in range(samples + 1):
            wy = south + (far - south) * (i / samples) ** 2
            fx, fy, w = cast(fixed, wy)
            gone = w <= 0.0 or w > 2.0 or fy < sky(fx)
            if gone and len(run) > 1:
                lines.append((k, run))
            if gone:
                run = []
                continue
            depth = 1.0 / w
            if run and fy < height:
                near_depth = min(near_depth, depth)
            run.append((fx, fy, depth, wy))
        if len(run) > 1:
            lines.append((k, run))
    return lines, near_depth
