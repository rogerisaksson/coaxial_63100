"""The terminal's palette, named: the styles every view draws its words and frames in (`stage.THEME`)."""
from rich.theme import Theme

#: The palette, named. Blade Runner's teal and sodium over Alien's phosphor
#: green chip. Meaning colours (LIVE green, SIMULATED yellow, alarm red)
#: keep their meanings and are never reused for decoration.
THEME = Theme({
    'bar':        'bold color(51) on color(23)',   # the title band
    'bar.dim':    'color(44) on color(23)',
    'name':       'bold color(44)',                # what things are called
    'label':      'color(66)',                     # the street
    'value':      'color(214)',                    # the light source
    'value.flash': 'bold color(229)',              # transient phosphor pulse on discrete state shift
    'frame':      'color(23)',                     # the viewport's edge
    'frame.hud':  'color(66)',                     # an instrument's edge
    'rate':       '#2c5258',                       # the frame rate, in the background
    'rate.warn':  'color(214)',                    # frame budget warning tint
    'keys':       'color(242) on grey15',
    'keys.key':   'bold color(44) on grey15',
    'keys.lit':   'bold color(214) on color(23)',  # illuminated tactile console switch
    'menu.pick':  'bold color(214) on #0d2329',    # illuminated front-page active row
    'menu.pick.name': 'bold color(51) on #0d2329',
    'menu.pick.dim':  'color(109) on #0d2329',
    'menu.scan':  'color(30)',                     # understated CRT raster refresh phosphor line
    'led.warm':   'color(43)',                     # pre-warmed Ahead engine status LED
    'led.cold':   'color(239)',                    # cold / unstarted engine LED
    'chip.live':  'black on green3',
    'chip.sim':   'black on yellow3',
    'chip.emu':   'black on #3cafb9',
    'chip.nat':   'black on #6ea0ff',
    'chip.virtual': 'black on #a58cff',
    'chip.dynamic': 'black on #ff9f5a',
    'chip.tree':  'black on #c8d0d8',
    'chip.stand': 'black on #c8d0d8',
    'chip.sto':   'black on color(214)',         # the drivers supplied: the light source
    'chip.sto.off': 'color(66) on color(23)',   # the safe state, the band's own
    'alarm':      'bold black on red3',
    'progress.elapsed': 'color(66)',           # a boot strip's clock, a label's
    'greyed':     'color(239)',                # a choice not to be made yet: its machine compiling
})
