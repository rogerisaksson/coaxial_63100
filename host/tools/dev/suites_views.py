"""The views' suites, a file a subject (`suites.VIEWS`): suites.py stood 8 characters over its budget."""

from tools.dev.suites_named import (AEROBAT, FUSTA, GROUND, GYNOID, HELICOPTER, RENDER, UNLOADER, VIEWS_AIR, VIEWS_APPS,
                                    VIEWS_ATLAS, VIEWS_BACK, VIEWS_BARED, VIEWS_BOUNDS, VIEWS_BUILT, VIEWS_CLAMPS, VIEWS_CLIPPED, VIEWS_CLOTH,
                                    VIEWS_CLOTH_CORE, VIEWS_CLOTHES, VIEWS_DEMO,
                                    VIEWS_DRAWING, VIEWS_FACE, VIEWS_FLOOR, VIEWS_FLYING, VIEWS_FRONT, VIEWS_GAUGES, VIEWS_GNARLY,
                                    VIEWS_GROVE, VIEWS_HOSES, VIEWS_HUMANOID, VIEWS_INSET, VIEWS_JITTER, VIEWS_KEYS, VIEWS_KITTY,
                                    VIEWS_LETTERING, VIEWS_LIKENESS, VIEWS_MARKS, VIEWS_MOTION, VIEWS_PASSED, VIEWS_PLANE,
                                    VIEWS_PROMPT, VIEWS_QUAD, VIEWS_QUAD_FLIGHT, VIEWS_RETRO, VIEWS_RIBBED, VIEWS_ROOMS,
                                    VIEWS_ROTOR, VIEWS_SEAT, VIEWS_SEGMENTS, VIEWS_SOFT, VIEWS_STUTTERS, VIEWS_TERMINAL,
                                    VIEWS_THERMAL, VIEWS_TIER, VIEWS_TUBE, VIEWS_WORN)

#: Every live view against the stand-in, by subject: a file a subject, each under the token
#: budget (tools/dev/token_budget.py); one 32 k-token file before.
VIEWS = (VIEWS_TERMINAL, VIEWS_FRONT, VIEWS_ROTOR,
         VIEWS_DRAWING, VIEWS_GAUGES, VIEWS_THERMAL,
         VIEWS_DEMO, VIEWS_SEGMENTS,
         VIEWS_QUAD, VIEWS_QUAD_FLIGHT, VIEWS_FLYING, HELICOPTER,
         AEROBAT,
         VIEWS_HUMANOID, VIEWS_PROMPT, VIEWS_FLOOR, VIEWS_INSET,
         VIEWS_KEYS, VIEWS_LETTERING, VIEWS_LIKENESS, VIEWS_CLOTHES, VIEWS_CLOTH, VIEWS_CLOTH_CORE,
         VIEWS_MARKS, VIEWS_MOTION, VIEWS_RETRO, VIEWS_GNARLY,
         VIEWS_BARED, VIEWS_BACK, VIEWS_HOSES, VIEWS_CLIPPED, VIEWS_SEAT, VIEWS_TUBE, VIEWS_ATLAS,
         VIEWS_APPS,
         VIEWS_GROVE, VIEWS_BUILT, VIEWS_ROOMS, VIEWS_RIBBED, VIEWS_SOFT, VIEWS_WORN, VIEWS_CLAMPS, VIEWS_PASSED, VIEWS_BOUNDS, VIEWS_FACE,
         VIEWS_STUTTERS, VIEWS_JITTER, VIEWS_PLANE,
         VIEWS_KITTY, VIEWS_TIER, VIEWS_AIR, FUSTA, UNLOADER)
#: The suites whose robot is drawn with the coaxial build's mechanism (`coaxial.graphics.mecha_coax`): CAD a
#: fresh tree takes minutes to build, past a suite's timeout (test_views_face cut at 300 s on a cold runner) -
#: built once before them on a relay (`run_tests`) and kept in `.cache`.
DRAWN = (GROUND, GYNOID, RENDER, VIEWS_BACK, VIEWS_BARED, VIEWS_HOSES, VIEWS_CLIPPED, VIEWS_CLOTHES, VIEWS_CLOTH, VIEWS_CLOTH_CORE,
         VIEWS_DRAWING, VIEWS_FACE, VIEWS_FRONT, VIEWS_HUMANOID,
         VIEWS_LETTERING, VIEWS_LIKENESS, VIEWS_MARKS, VIEWS_MOTION,
         VIEWS_PROMPT, VIEWS_SEAT)
#: Every suite that renders the coaxial robot or opens the front page (`run_tests._drawn` pre-warms meshes ahead of them).
WARM_DRAWN = DRAWN + (VIEWS_FLOOR, VIEWS_INSET, VIEWS_KITTY, VIEWS_STUTTERS, VIEWS_TERMINAL)
#: What draws the robot once before those, out of their timeouts: a host's relay runs it (`run_tests._drawn`), a
#: container pool's first baton (`linux_pool.Pool`).
DRAWING = 'from coaxial.graphics import head_coax; head_coax.warm_robot_meshes(head=False)'
#: The CAD kernel that draws the robot's pieces, as Python names it: none is made for an Intel Mac or an arm64 Windows
#: (host/requirements.txt, .github/withheld.txt).
CAD = 'cadquery'
