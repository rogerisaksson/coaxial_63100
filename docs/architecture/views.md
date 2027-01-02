# Architecture: Views

The terminal and what the terminal draws with: the pages and live views,
the 3D renderers and the renderers' C kernels, the 2D drawings. Findings:
[pages](../findings/pages.md), [likeness](../findings/likeness.md).

```text
terminal/           python -m terminal: the loader (pages/ read, listed on the
                    front page, preloaded, the pick run in this process); the
                    front page (menu: the chooser, L the tier, F the mouse to
                    the turntable; menu_hover, menu_link, readout; stand: the
                    turntable - the board, the robot standing, the quad
                    hovering, torn one into the next); cold (what a start
                    finds behind its sources, a task a core) and warmup (their
                    progress before the front page); compiling
                    (the machines' control systems compiled behind the front
                    page, an entry greyed till the entry's machine is done);
                    tier (the boards the pages run on, kept from run to run:
                    SIM the firmware's C on this host, EMU the firmware's
                    image on Renode, NAT the board on a serial port); boards
                    (a bus of the robot's mirrored onto boards on Renode)
terminal/pages/     the front page's entries, a module each, in ORDER: SESSION,
                    BOARD ATTITUDE, SHAFT ANGLE, METER BRIDGE, MOTOR CONTROLLER
                    (GATE DRIVERS or ROTOR OBSERVER), THERMAL OBSERVER,
                    HUMANOID, HELIQUAD 3D FLYING, HELICOPTER 3D FLYING,
                    ORNITHOPTER DUNE FLYING, AIRCRAFT XE AEROBATICS, BOARD CHAT
                    (CCC, the local model; or the board's tools over MCP),
                    SYSTEM ATLAS
terminal/views/     the live views (show_*.py), each runnable alone: one a
                    page, and show_capture (the AFE, the pins and both SPI
                    parts at once, off the board's two rings) and show_render
                    (the engine watched live) off the front page; the
                    HUMANOID page's gym, humanoid_column, humanoid_keys,
                    viewpoint, scanner (the eyes' classes, the things'
                    affordances) and fkeys; prompted (every page's prompt,
                    its chat, its help) with the robot's own in gym_chat and
                    a craft's in quad/flight_chat; drawn (where BOARD ATTITUDE is
                    drawn); playback (a world run apart, drawn on a clock of
                    the page's own)
terminal/views/*/   a page's parts, a folder a page: aerobat, atlas, desk,
                    helicopter, ornithopter, quad (with what every craft's
                    page shares: the flight stepped apart, the HUD, the keys,
                    the boards on Renode), rotor, session, thermal
terminal/ui/        what the views draw with: the stage (stage, theme, screen,
                    laid, marquee, aspect); the tube and the tube's frames
                    (tube; refresh: a frame's period laid on whole refreshes;
                    rate, tty_out; tty_plane: the cells in C; frame_trace,
                    stalls); the house HUD (chrome: CRT snow, lock brackets, the
                    clock, the page's tags in the locale's script, katakana by
                    default; the CRT's optics: crt_fx, crt_coil, crt_retro,
                    phosphor; glitch: a frame torn between two pictures); input
                    (console, kitty); bindings (every page's keys, one table:
                    Esc the front page, Tab the instruments' column, ? the
                    page's keys, Q the terminal left); taskbar (the key bar, the
                    help, the folded column's rail); scroll; recorder (R: a
                    page's rows to a CSV, a counter on the page); ahead and
                    worlds (a page's drawing and world started ahead of the
                    page); demo (the motor turned on a board not a real one);
                    sto (the STO chain in a word)
coaxial/graphics/   the renderers, wireframe the pipeline and the map of the
                    rest: the staged engine (engine, raster; crew: row bands
                    drawn by processes; gpu, card: the raster on a card with
                    wgpu, the crew where none answers); the board's STL (mesh,
                    solids, creases, stereotype, preload), the board's light
                    (paint, shading, shadow, strokes) and the scene behind the
                    board (approach, ground; craft: a craft passing now and
                    then); the lit raster (lit, shapes, fsaa, gpu_lit;
                    gpu_motion: the motion blur); the robot (gynoid: the
                    figure's body, posed and lit; form, likeness, garments and
                    cloth, guards, livery, lettering, the coaxial build's
                    mechanism, linkages and drives, hoses, seat, sneaker,
                    head) and what the robot's page lays over the robot
                    (horizon, arrows, props); the crafts (quadcopter,
                    helicopter, ornithopter, aerobat; scenery: the quad's
                    course; onboard: the quad's camera); the HUD overlays
                    (avionics, reticle, sparks: where a craft scrapes; rc_tx,
                    retro_meters; foc_panel and quat_panel: the phosphor
                    scopes); callouts and balloons
                    (framed rows, leaders); inset (a picture in the
                    viewport's corner: the robot's eyes' view, a camera's)
coaxial/audio/      what is heard of a craft on the craft's page (N: off, on):
                    heard (a process of its own, told the flight's states and
                    the frames as they are seen; Depth: how much waits in the
                    card), score (what is played when: the craft after its
                    picture, what turns on it by the card's clock), voiced
                    (each craft's hubs, tones and noise off its airframe),
                    acoustics (the laws), speaker
                    (the system's standard output through WASAPI, ALSA or
                    AudioToolbox; no card or COAXIAL_SOUND=0: silent, and
                    nothing missing)
coaxial/draw/       2D drawings: braille, smooth (the 16x quantizer), dial,
                    gauges (every page's levels), desk (the meter bridge),
                    cross_section, thermalmap, orientation and easel (the
                    board's attitude in characters, and in the process
                    terminal.ui.ahead starts), farm (the renderer in bands
                    over processes), shutter, ascii3d, figures (the
                    notebooks')
tools/render/       the renderer held to the exporter (demo, oracle,
                    facecheck, lightfit, tonecheck, rendershow); frames to
                    PNG with no window (ansi2png; attitude: the view at a pose
                    and a moment; page: any page's last frame, simulated);
                    the terminal's frames (frames: a page's frame tail;
                    stalls; uibench: what each surface costs); bluenoise (the
                    halftone's mask); the robot's prints as CAD and FE (cad,
                    csg, a joint's sketches, topo, fe_prints; prints: the
                    printer's plates); the face rounds (face_round)
```

- The renderers' C11 kernels: `tools/cores/raster*.c` through ctypes - the
  3D transform, splat and triangles, the braille fold, the board's light,
  strokes, the 16x FSAA, cloth skinning, the 2D instruments, the CRT's and
  the retro effects, a tube's cell planes; `quick_crt.c`, `quick_tty.c` and
  `quick_tty_runs.c` the CRT's trail, the cell planes and a drawing's runs in
  the interpreter's C API.
- The sound's C11 kernel: `tools/cores/sound*.c`, a block of 10 ms at 96 kHz -
  what the page shows when and what a state sounds like, the ways to the ear, a
  stretch in rows, the blades' strips, the noise and the tones, the ear; its
  float sines in `sound_libm.h`. Findings: [sound](../findings/sound.md); the
  bench: `tools/sim/soundbench.py`; the crafts on a stand, one digest on every
  machine: `tools/sim/soundstand.py`.
- The room's own sound, a ship's cabin at night: a far radio, slow chords, a hull's
  rumble, rain (`coaxial/audio/radio.py` plans it, `spoken.py` and `tongues.py` what
  is said; `tools/cores/sound_radio.c` the set, `sound_hall.c` the room), in a process
  the loader begins and ends (`aired.py`). N on the front page turns it, kept for the
  next run; a page whose machine is heard has the room silent.
- `run_view` (`terminal/ui/screen.py`): at most 30 frames a second
  (`FPS_CAP`), a frame's period laid on whole refreshes of the screen.
- The repository's `render/`: `models/` (the board's STL and the cube's) and
  `render_demo.ps1` (`python -m tools.render.demo`); the repository's
  `terminal/`: a launcher a view - `adc.ps1`, `angle.ps1`,
  `gate_drivers.ps1`, `imu.ps1`, `rotor_observer.ps1`,
  `thermal_observer.ps1`; `system_terminal.ps1` and `.sh` the terminal.
- Suites: `test_render.py` the 3D engine stage by stage; `test_sound.py` the
  crafts' sound against benches' measurements, and what a page has played when
  on a card made up; the pages' in `VIEWS` (`tools/dev/suites_views.py`).
- Setup from the launcher: `system_terminal.ps1` (`.cmd` where PowerShell
  runs no script yet) and `system_terminal.sh` take in `env.ps1` or
  `env.sh`, whose `tools/dev/shell.py` says `COAXIAL_LAID` where all the
  terminal runs on is here and the record of what setup laid holds setup's
  inputs as they stand (`tools/setup/current.py`, a millisecond): the
  Python's tag, the lock and its recipe (`host/constraints.txt`,
  `host/requirements.txt`, `host/pyproject.toml`,
  `host/tools/dev/environment.py`), the bundles' pins
  (`.settings/bundles-lock.store.json`) and MuJoCo's own build
  (`host/tools/setup/physics.py`). A whole setup keeps the record in
  `.cache/setup/laid.json`. Unsaid, the launcher opens setup's page
  (`setup.ps1 -Page`, `setup.sh --page`, `tools/setup/page.py`), which asks
  setup's interpreter what is behind: a machine setup never laid is offered
  INSTALL; with nothing behind the record is kept anew and the terminal
  opens unasked; else UPDATE names what is behind - a distribution off the
  lock, host's own install, a bundle off its pin -, Enter's pick, beside the
  terminal as it is. A module installed here that fails to import as the
  terminal opens is named with why, and the same question follows
  (`terminal/__main__.py`): setup's packages step holds each distribution the
  lock pins to its own record of its files and lays anew, at the lock's
  version, one whose files went from under its metadata - `import rich` whole
  and `rich.console` gone, which pip's look does not see
  (`tools/setup/packages.py` broken). With no one there a line says
  what is behind and what to run, and the terminal opens where it does as it
  is. The host's C cores are no input: each library is kept by its sources'
  bytes, and the boot screen builds one that is not current.
- Setup by hand, below: `setup.ps1 -Check` only reports; `setup.sh --check`
  the same, `--yes` asks nothing, `--firmware`, `--containers`, `--ollama`
  and `--warm` add an area each, `--all` all. `./system_terminal.sh` holds a
  key as held in a terminal speaking the kitty keyboard protocol (VS Code's,
  kitty, WezTerm, foot, iTerm2, Ghostty).

```powershell
powershell -ExecutionPolicy Bypass -File .\setup.ps1   # pull, check, install, build, emulate, papers
. .\env.ps1                                           # each shell: PATH + aliases
.\system_terminal.ps1                                 # terminal front page
```

```bash
./setup.sh                  # check, install (apt, dnf, pacman, Homebrew), .venv, the C cores
source ./env.sh             # each shell: the environment active
./system_terminal.sh        # terminal front page
```
