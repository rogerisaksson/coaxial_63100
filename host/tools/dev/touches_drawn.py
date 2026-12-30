"""What a change to the robot as drawn reaches: its body's, its likeness's and its guards' modules."""
from tools.dev.suites import VIEWS
from tools.dev.suites_named import (BOARD_SINK, CRAFT_PARTS, CRAFTS_DRAWN, DUCTED, ERRANDS, FINGER, FLEXED, GYNOID, HAND_SOLIDS, HELIQUAD,
                                    HELIQUAD_BUILT, HELI700,
                                    RENDER, STRUCTURE, VIEWS_BACK, VIEWS_BARED, VIEWS_BUILT, VIEWS_CLIPPED, VIEWS_CLOTH, VIEWS_CLOTHES,
                                    VIEWS_CLOTH_CORE, VIEWS_FRONT, VIEWS_FACE, VIEWS_FLOOR, VIEWS_HUMANOID, VIEWS_LETTERING, VIEWS_LIKENESS,
                                    VIEWS_MARKS, VIEWS_SEAT)

_BARE = (VIEWS_BARED, VIEWS_SEAT, VIEWS_MARKS, VIEWS_LIKENESS,
         VIEWS_CLOTHES, VIEWS_LETTERING)
_DRESSED = (VIEWS_HUMANOID, VIEWS_LIKENESS, VIEWS_CLOTHES)
_CLOTH = (VIEWS_CLOTH, VIEWS_CLOTH_CORE, VIEWS_CLIPPED, VIEWS_HUMANOID, VIEWS_FACE)

#: The robot's drawing's rows of the path map (`touches.TOUCHES`), a module each: touches.py stood 6 characters
#: under its budget.
DRAWN = (
    # The board's own drawing and its CAD, that the crafts carry; a craft's frame's finite elements.
    ('host/tools/render/board_',               (BOARD_SINK, STRUCTURE, RENDER, *VIEWS)),
    ('host/tools/render/shells.py',            (FLEXED, STRUCTURE)),
    ('host/tools/render/ducted',               (DUCTED, STRUCTURE)),
    # The crafts' shared CAD parts and the checks they are held to.
    *((path, (CRAFT_PARTS, HELIQUAD_BUILT, HELI700, STRUCTURE)) for path in ('host/tools/render/gimbal_eyes.py', 'host/tools/render/domed.py', 'host/tools/render/craft_prints.py')),
    *((path, (CRAFT_PARTS, STRUCTURE)) for path in ('host/tools/render/%s.py' % name for name in (
        'faceted', 'scooped', 'eased', 'topo_rings', 'laid_by', 'craft_inks', 'craft_boxes'))),
    *(('host/tools/render/%s.py' % name, (CRAFT_PARTS, HAND_SOLIDS, HELIQUAD_BUILT, STRUCTURE)) for name in ('crossings', 'overhung', 'sketched')),
    # The robot's hand's; its strength is reckoned off its walls and its lids as they are drawn.
    ('host/tools/render/hand_',                (HAND_SOLIDS, FINGER, STRUCTURE)),
    ('host/tools/render/spur.py',              (HAND_SOLIDS, STRUCTURE)),
    ('host/coaxial/graphics/eyes_moved.py',    (CRAFT_PARTS, HELIQUAD_BUILT, STRUCTURE)),
    # The heliquad's solids, what moves of them, its page; the other crafts, drawn of primitives, held still.
    ('host/tools/render/heliquad_',            (HELIQUAD_BUILT, HELIQUAD, VIEWS_FRONT, STRUCTURE)),
    ('host/coaxial/graphics/heliquad',         (HELIQUAD, HELIQUAD_BUILT, VIEWS_FRONT, STRUCTURE)),
    ('host/tools/render/crafts_drawn.py',      (CRAFTS_DRAWN, STRUCTURE)),
    ('host/coaxial/graphics/gynoid.py',        (RENDER, *VIEWS, GYNOID)),
    ('host/coaxial/graphics/gynoid_form.py',   (RENDER, *VIEWS, GYNOID)),
    ('host/coaxial/graphics/shapes.py',        (RENDER, *VIEWS, GYNOID)),
    ('host/coaxial/graphics/lit.py',           (RENDER, *VIEWS, GYNOID)),
    ('host/coaxial/graphics/lit_cells.py',     (RENDER, *VIEWS, GYNOID)),
    ('host/coaxial/graphics/walkable.py',      (STRUCTURE, ERRANDS, VIEWS_FLOOR)),
    ('host/coaxial/graphics/callouts.py',      (RENDER, *VIEWS, GYNOID)),
    ('host/coaxial/graphics/panels.py',        (RENDER, *VIEWS, GYNOID)),
    ('host/coaxial/graphics/drape.py',         (STRUCTURE, *_DRESSED, VIEWS_SEAT)),
    ('host/coaxial/graphics/seat.py',          (STRUCTURE, *_BARE)),
    ('host/coaxial/graphics/likeness.py',      (STRUCTURE, *_DRESSED)),
    ('host/coaxial/graphics/likeness_fit.py',  (STRUCTURE, *_DRESSED)),
    ('host/coaxial/graphics/garment.py',       (STRUCTURE, VIEWS_LIKENESS, VIEWS_CLOTHES)),
    ('host/coaxial/graphics/fall.py',          (STRUCTURE, VIEWS_LIKENESS, VIEWS_CLOTHES)),
    ('host/coaxial/graphics/wavefront.py',     (STRUCTURE, VIEWS_LIKENESS)),
    ('host/coaxial/graphics/under.py',         (STRUCTURE, *_DRESSED)),
    ('host/coaxial/graphics/marks.py',         (STRUCTURE, VIEWS_LETTERING)),
    ('host/coaxial/graphics/lettering.py',     (STRUCTURE, VIEWS_LETTERING)),
    ('host/coaxial/graphics/plated.py',        (STRUCTURE, *_BARE)),
    ('host/coaxial/graphics/clothed.py',       (STRUCTURE, *_BARE, *_DRESSED)),
    ('host/coaxial/graphics/cloth_shells.py',  (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_cut.py',     (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_jeans.py',   (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_tee.py',     (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_world.py',   (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_skin.py',    (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_drawn.py',   (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_tucked.py',  (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/cloth_worn.py',    (STRUCTURE, *_CLOTH)),
    ('host/coaxial/graphics/guards.py',        (STRUCTURE, *_BARE, VIEWS_BACK)),
    ('host/coaxial/graphics/guard_slab.py',    (STRUCTURE, *_BARE, VIEWS_BACK)),
    ('host/coaxial/graphics/back_plates.py',   (STRUCTURE, *_BARE, *_CLOTH, VIEWS_BACK, VIEWS_BUILT)),
    ('host/coaxial/graphics/head_coax.py',     (STRUCTURE, *_BARE, VIEWS_BACK, VIEWS_FACE)),
    ('host/coaxial/graphics/livery.py',        (STRUCTURE, *_BARE)),
    ('host/coaxial/graphics/form.py',          (STRUCTURE, VIEWS_MARKS, VIEWS_BARED)),
    ('host/tools/render/heli_',                (STRUCTURE, HELI700)),
    ('host/tools/sim/alike.py',                (STRUCTURE, VIEWS_BARED)),
    ('host/tools/sim/shown.py',                (STRUCTURE, VIEWS_CLOTHES)),
    ('host/tools/sim/sewn.py',                 (STRUCTURE, VIEWS_LIKENESS, VIEWS_CLOTHES, VIEWS_MARKS)),
)
