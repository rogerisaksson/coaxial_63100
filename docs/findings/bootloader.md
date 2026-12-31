# Findings: bootloader

Measured on the bench and in Renode (`boot/`, `host/coaxial/comm/transport.py`).

- On the board, the ST-Link's port: Debug 201 544 B, 900 chunks
  20.6 s, verify 0.28 s, seal with persist 2.6 s (2 sectors, 6 300 words),
  `go` to the application's answer 0.13 s; `open()` on another image 19.7 s.
  From D2 SRAM: conformance 110/110, 17 719 angle updates/s, 106 % of
  flash's.
- The bench's suite looked for a board, left the look's broker lingering with
  no session on it, and was refused the load as a shared board's: the board
  kept another build's image and the suite crashed. A broker's sessions are
  counted past the rig's own; Debug and Release each loaded from the suite.
- Flashed over SWD, a warm board ran the old image in RAM, named by the slot.
  `build_and_flash.py` clears the slot.
- The host streamed chunks 2 ms after each write; the probe's port shifts a
  232 B frame out in 20.1 ms: frames ran together, 0 of 634 held. A
  broadcast's settle counts from the frame's last bit (`Transport.on_wire`);
  Renode's adapter did the spacing.
- After `go` the application wakes as a console on the ST-Link's port:
  `from_bootloader` polled binary for 5 s and now hands the console over
  first.
- Unassigned, the bootloader handed over unit 247, the blank nodes': the
  application answered as a blank node and `open()` took the answer for a
  bootloader's; a warm reset renamed an assigned node. `boot_hand_over`: this
  run's assign, a warm slot's own, else unit 0 and the application's own.
- VOS1 was set with PWR_CR3 unwritten (RM0433 6.8.4: once after power-on,
  before VOS or the clock). Written now, the LDO; unproven - the bench read
  0x42, locked since power-on.
- On a bus the host looked for a blank node, and polled the application
  after `go`, at one rate: the bootloader listens at 10 Mbit, the
  application at the record's `link_baud`. Renode's rate-blind lines and a
  limb adapter apart from the host's port hid the mismatch. The port moves
  to 10 Mbit for the bootloader and back for the application; the emulated
  adapter follows the port.
