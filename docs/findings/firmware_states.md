# The firmware's flags

What the board's C keeps in a flag that more than one function sets and asks,
read one by one: 32 of them. The board's stage, its lease and its loop are in
[states.md](states.md), walked with the rest.

## Two machines nobody had written down

- **What a Modbus receiver has** (`mb_rtu_rx_t`): nothing, a frame coming in,
  one to be thrown away, one the UART lost bytes of - each past the one before
  it till the frame is taken. Three flags said it, set in four places, and an
  overrun had to set all three. One word now: the same answers and counts over
  3.8 million random bytes, 14 876 line errors among them.
- **A joint's setpoint**: none, new, or taken by the law. Two flags said it. The
  joint walked as before comes to the same 184 states.

## The rest hide none

- Alone in what holds them: a wire cursor's `bad`, a port's `faulted`, a link's
  `open`, a control part's `primed`, the loop's and the acquisition's `running`.
- A register's bits, or what a sensor told: a DMA's count, a timer's direction,
  the motion sensor's three `have`.
- Set by an interrupt and cleared by what it interrupts: the stage's next triple
  and its landing, the angle sensor's transfer done. Laid in one word, a write
  of the one would undo the other's.

No bench has seen the change.
