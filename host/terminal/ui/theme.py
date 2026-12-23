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
    'node.emu':       'bold #3cafb9',              # planned Renode MCU node on dark screen
    'node.sim':       'bold yellow3',              # planned host-simulated (SIL) node on dark screen
    'node.nat':       'bold #6ea0ff',              # planned hardware board node on dark screen
    'node.cap':       'color(239)',                # unused host Renode core slot on dark screen
    'node.emu.pick':  'bold #5ee6f0 on #0d2329',   # planned Renode node on active menu row
    'node.sim.pick':  'bold yellow1 on #0d2329',   # planned simulated node on active menu row
    'node.nat.pick':  'bold #8eb8ff on #0d2329',   # planned hardware node on active menu row
    'node.cap.pick':  'color(66) on #0d2329',      # unused slot on active menu row
    'node.emu.bar':   'bold color(51) on color(23)',  # planned Renode node on the title band
    'node.sim.bar':   'bold yellow3 on color(23)',    # planned simulated node on the title band
    'node.nat.bar':   'bold #6ea0ff on color(23)',    # planned hardware node on the title band
    'node.cap.bar':   'color(30) on color(23)',       # unused host core slot on the title band
    'node.emu.dim':   '#1f6f78',                      # EMU signal-path border and bus wire
    'node.sim.dim':   '#8f7219',                      # SIM signal-path border and bus wire
    'node.nat.dim':   '#3a5f9e',                      # NAT signal-path border and bus wire
    'node.emu.pulse': 'bold color(51)',               # EMU bus packet pulse highlight
    'node.sim.pulse': 'bold yellow1',                 # SIM bus packet pulse highlight
    'node.nat.pulse': 'bold #a8c8ff',                 # NAT bus packet pulse highlight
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
    'version.green':  'bold green3 on color(23)',     # what runs, on the band: the latest
    'version.yellow': 'bold yellow3 on color(23)',    # older, spoken
    'version.red':    'bold red3 on color(23)',       # ancient
    'tint.green':  'bold green3',              # the same, in the firmware question's rows
    'tint.yellow': 'bold yellow3',
    'tint.red':    'bold red3',
    'alarm':      'bold black on red3',
    'progress.elapsed': 'color(66)',           # a boot strip's clock, a label's
    'greyed':     'color(239)',                # a choice not to be made yet: its machine compiling
})
