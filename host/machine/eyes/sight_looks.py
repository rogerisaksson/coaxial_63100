"""Surface look palettes, class inks, MJCF assets, and ceiling lights for the robot's eyes."""
from machine.eyes import epipolar, ground
from machine.eyes.stereo import H, W, _EY

#: What the room's things are made to look like, for the eyes (`mjcf`): a kind's colour,
#: speckled with a darker shade, the speckles a cube's on every face and one scale in space,
#: the pattern SPECKLE_M long: a checker repeats, and so did speckles laid 12 a face - on the
#: door 7 cm apart, 4.5 px at 3.4 m - and block matching matched one to the next: a thing
#: 1.2 m high stood 1 m before it where nothing is. A lump's look is the kind nearest its
#: cells' chromaticity (`_chroma`), whatever the light on it.
SPECKLE_M = float(_EY['speckle_m'])
LOOKS = {'glass': ((0.55, 0.75, 1.0), (0.35, 0.5, 0.7)),
         'wood': ((0.6, 0.38, 0.2), (0.35, 0.2, 0.1)),
         'bed': ((0.3, 0.42, 0.85), (0.15, 0.22, 0.5)),
         'door': ((0.55, 0.2, 0.12), (0.3, 0.1, 0.06)),
         'lamp': ((0.95, 0.85, 0.3), (0.6, 0.52, 0.15)),
         'switch': ((1.0, 1.0, 1.0), (0.6, 0.6, 0.6)),
         'timber': ((0.27, 0.22, 0.20), (0.14, 0.11, 0.10)), 'roof': ((0.93, 0.95, 0.98), (0.75, 0.78, 0.82)),
         'stone': ((0.58, 0.56, 0.52), (0.36, 0.35, 0.33)), 'rail': ((0.72, 0.75, 0.80), (0.45, 0.47, 0.50))}
ALPHA = {'glass': 0.7}

#: Each class's ink for the page, (r, g, b) (`classes`); the classes under and over all else, one region each.
INK = {'wall': (120, 190, 255), 'window': (160, 235, 255), 'post': (140, 160, 210), 'door': (255, 120, 90),
       'railing': (175, 185, 205), 'roof': (235, 240, 250), 'ceiling': (210, 215, 235), 'floor': (150, 120, 90),
       'stairs': (215, 155, 95), 'step': (215, 155, 95), 'platform': (195, 145, 95), 'lamp': (255, 230, 90),
       'switch': (240, 240, 240), 'bed': (110, 140, 255), 'sofa': (200, 120, 160), 'table': (230, 170, 100),
       'chair': (255, 190, 120), 'bench': (245, 175, 115), 'stool': (255, 175, 140), 'cabinet': (180, 140, 110),
       'shelf': (205, 165, 125), 'veranda': (205, 160, 110), 'terrace': (185, 175, 160), 'ground': (125, 140, 115),
       'cabin': (255, 215, 170), 'house': (255, 215, 170), 'thing': (200, 200, 200)}
SPREAD = ('floor', 'ceiling', 'ground')


def assets():
    """The `<asset>` block, a speckled texture and a material a kind, and the model's extent
    set to the room: the cameras clip nearer than a hundredth of it, and the floor's parked
    patches made it 10 km."""
    out = ['<statistic extent="%g" center="0 1 1"/>' % _EY['extent_m'],
           '<visual><global offwidth="%d" offheight="%d"/></visual>' % (epipolar.FINE * W, epipolar.FINE * H),
           '<asset>']
    for kind, (a, b) in list(LOOKS.items()) + [('floor', ground.LOOK)]:
        out.append('<texture name="%s" type="cube" builtin="flat" rgb1="%g %g %g" mark="random" '
                   'markrgb="%g %g %g" random="%g" width="%d" height="%d"/>'
                   % ((kind,) + a + b + (_EY['speckle_random'], int(_EY['tex_px']), int(_EY['tex_px']))))
        out.append('<material name="%s" texture="%s" texuniform="true" texrepeat="%g %g" '
                   'rgba="1 1 1 %g"/>' % (kind, kind, 1.0 / SPECKLE_M, 1.0 / SPECKLE_M,
                                         ALPHA.get(kind, 1.0)))
    return out + ['</asset>']


def lights():
    """The room lit from its ceiling, for the eyes: the model has no light of its own."""
    ly = _EY['light_y_m']
    return ['<light pos="%g %g %g" dir="0 -1 0" diffuse="0.9 0.9 0.9" specular="0.2 0.2 0.2"/>'
            % (at[0], ly, at[1]) for at in ((-1.5, 0.0), (1.5, 0.0), (-1.5, 2.5), (1.5, 2.5))]
