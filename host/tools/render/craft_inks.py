"""The crafts' one theme: what ink each of their parts is drawn in: a filament, a metal, a paint.

    craft_inks.HULL                     # an ink, (r, g, b)
    craft_inks.FILAMENT['hull']         # (its ink, what it is printed of)

A print is of one filament from its first layer to its last: another colour is a part of its own glued on, or lies in its first or its last layer alone.
"""
#: The hull's skins; what is glued on them and the frame's prints, a black filament as light has it, or a terminal's dark ground would take it; the glass, drawn in a jet's canopy's gold where it is bought clear, or as it is; the marks;
#: the soft strips.
HULL, PRINT, GOLD, CLEAR, ORANGE, SOFT = (138, 148, 158), (88, 93, 104), (236, 178, 52), (150, 176, 196), (255, 145, 26), (147, 147, 147)
#: A camera's glass, the light round it.
LENS, LIT = (28, 44, 84), (255, 62, 18)
#: What each of those is printed of.
FILAMENT = {'hull': (HULL, 'ASA, grey'), 'printed': (PRINT, 'PAHT-CF, black'), 'pane': (GOLD, 'PETG, clear'), 'clear': (CLEAR, 'PETG, clear'), 'mark': (ORANGE, 'PETG, orange'), 'soft': (SOFT, 'TPU 68D, grey')}
#: Carbon as sheet and tube; a shaft's steel, a screw's, an insert's brass, a spring's blued steel; anodised aluminium.
CARBON, STEEL, BRIGHT, BRASS, BLUED, ALUMINIUM = (70, 74, 84), (168, 174, 184), (226, 230, 236), (214, 172, 82), (64, 92, 150), (168, 172, 178)
