# Bill of materials (written by host/tools/sim/bom.py, not by hand)

What the robot buys and prints, counted from its build
(`machine/humanoids/gynoid_mesomorph_medium_coax.toml`, `machine/library/`)
and its printed frame (`machine/body/prints/`); written by
`tools/sim/bom.py --write`.

| count | part |
| ---: | --- |
| 4 | bearing 18x14 mm, the hips' roll |
| 14 | bond, epoxy: a print on its bone |
| 6 | crank and horn, printed plates |
| 4 | crank, printed |
| 4.40 | filament paht_cf, kg |
| 19 | gearbox B, 1:30 |
| 4 | gearbox B45, 1:45 |
| 21 | inverter 100 mm |
| 2 | inverter 70 mm |
| 12 | motor MN6007 KV 160 |
| 11 | motor U8 KV 100 |
| 4 | pin 14 mm, the ankles' crosses |
| 4 | pin 14 mm, the hips' trunnions |
| 2 | pin 14 mm, the trunk's roll |
| 127 | print, paht_cf |
| 3 | rod 12 mm |
| 4 | rod 12 mm, bent |
| 14 | rod end |
| 2 | spur pair 1:1.67 |
| 12 | tube 12x1 mm |
| 0.61 | tube 12x1 mm, m |
| 22 | tube 20x1 mm |
| 0.62 | tube 20x1 mm, m |
| 1 | tube 20x2 mm |
| 0.09 | tube 20x2 mm, m |
| 6 | tube 25x1 mm |
| 0.10 | tube 25x1 mm, m |
| 9 | tube 30x2 mm |
| 0.62 | tube 30x2 mm, m |
| 14 | tube 35x2 mm |
| 0.77 | tube 35x2 mm, m |
| 7 | tube 40x2 mm |
| 1.15 | tube 40x2 mm, m |
| 1 | tube 50x2 mm |
| 0.11 | tube 50x2 mm, m |

## The frame, as it is put together

- The limbs' bones are carbon tubes cut from stock, never prints.
- Every printed piece is of `paht_cf`: 127 pieces, each with walls 1.26 mm
  deep round a gyroid core filled to 15 %; what a bearing piece needs past
  that is not yet in this count.
- A print that sits on a bone or on the foot's carbon plate is bonded there
  with epoxy: 14 of them.
- A drive's housing where a band grips it is taken as aluminium with a wall of
  2.0 mm: a guess on the low side, till the bought drive's own is measured.
