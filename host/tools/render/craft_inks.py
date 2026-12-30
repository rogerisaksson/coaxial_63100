"""The crafts' one theme: what ink each of their parts is drawn in: a filament, a metal, a paint.

    craft_inks.HULL                     # an ink, (r, g, b)
    craft_inks.FILAMENT['hull']         # (its ink, what it is printed of)

A print is of one filament from its first layer to its last: another colour is a part of its own glued on, or lies in its first or its last layer alone.
"""
#: The hull's skins; what is glued on them and the frame's prints; the panes, amber or clear; the marks; the soft strips.
HULL, PRINT, AMBER, CLEAR, ORANGE, SOFT = (138, 148, 158), (58, 61, 68), (232, 158, 44), (150, 176, 196), (255, 145, 26), (147, 147, 147)
#: What each of those is printed of.
FILAMENT = {'hull': (HULL, 'ASA, grey'), 'printed': (PRINT, 'PAHT-CF, black'), 'pane': (AMBER, 'Ultem 1010, natural'), 'clear': (CLEAR, 'PETG, clear'), 'mark': (ORANGE, 'PETG, orange'), 'soft': (SOFT, 'TPU 68D, grey')}
#: Carbon as sheet and tube; a shaft's steel, a screw's, an insert's brass, a spring's blued steel; anodised aluminium.
CARBON, STEEL, BRIGHT, BRASS, BLUED, ALUMINIUM = (44, 46, 52), (168, 174, 184), (226, 230, 236), (214, 172, 82), (64, 92, 150), (168, 172, 178)
#: A camera's glass, its visor's smoked plastic, the light round it.
LENS, SMOKE, LIT = (28, 44, 84), (18, 22, 30), (255, 62, 18)
