# Wire framing, Modbus map, and user function codes

Device operations under `0x6E DEVICE` (devices 0 .. 14) and protocol versioning:
[../PROTOCOL.md](../PROTOCOL.md).

## Framing

- Modbus RTU (V1.02): `unit, function, data, CRC-16/MODBUS` (CRC low first).
  Above 19 200 baud t1.5 = 750 us, t3.5 = 1.75 ms; a gap > t1.5 inside a
  frame discards the frame. Timing in raw CYCCNT ticks.
- Length oracle (`cmd_length.c`, MINOR 9): a request whose own bytes
  prove the shape is dispatched on the CRC, not after t3.5. Host mirror
  `host/coaxial/comm/protocol.py` (`request_length`); `test_modbus_core.py`
  sweeps every prefix.
- `MB_MAX_PDU` 253 bytes. Unit 0 = broadcast: all act, none answer.

## Ports

| dev | UART | Where | Baud |
| --- | --- | --- | --- |
| 0 | USART3, PB10/PB11 | the debug probe's virtual COM port | 115 200, fixed |
| 1 | USART2 | RS485 through a THVD1450 | `link_baud` from the calibration record |
| 2 | UART5 | RS485 through a THVD1450, termination on PE14 | `link_baud` from the calibration record |

- `link_baud` 9 600-921 600, default 115 200. RS485 RE tied low: each port
  hears the port's echo.
- Debug port: console at boot (`m` binary, `r` link status, `?` keys);
  back via 0x48 or holding reg 0x0001 = 1. No printf in binary mode.
- Commands may take 75 % of link time (`CMD_LINK_SHARE_PCT`). Host silent
  10 s: claims and armed stage dropped.

## Wire types

Big-endian integers, no floats (declared scales: mV, mA, uV, urad, mrad/s,
ppm, Q16.16, Q28). `str` = `u8 len` + ASCII. `dec` = `i32 m, i8 e`, the
value m x 10^e: a parameter of any size or unit. Short read -> `CMD_ERR_LENGTH`,
full writer -> `CMD_ERR_DEVICE`; never a truncated frame.

Every op taking parameters answers **`u8 took`**: `1`, or `0` + `str` with
the board's reason (`wr_took`). The host validates only what stops a
request being formed.

| Firmware status | Exception |
| --- | --- |
| `CMD_ERR_UNKNOWN`, no such command | 01 ILLEGAL FUNCTION |
| `CMD_ERR_LENGTH`, wrong payload length | 03 ILLEGAL DATA VALUE |
| `CMD_ERR_VALUE`, a field out of range | 03 ILLEGAL DATA VALUE |
| `CMD_ERR_DEVICE`, the board could not comply | 04 SERVER DEVICE FAILURE |

The host reads a `took` reply to the last byte, an exception as 5 bytes,
anything else until the line is quiet.

## Standard Modbus map

`comms/src/modbus_map.c`, function codes 01 to 06 and 16.

Input registers (04):

| Address | Contents |
| --- | --- |
| 0x0000 .. | raw ADC code per table row, in table order |
| 0x0010 | DC bus, mV |
| 0x0011 | NTC, centi-degrees C |
| 0x0020 / 0x0021 | SYSCLK Hz, high / low |
| 0x0022 / 0x0023 | HCLK Hz, high / low |
| 0x0030 .. 0x003B | the six RTU counters, u32 each |

Holding registers (03 / 06 / 16): 0x0000 the unit id, 0x0001 a command
word - 1 hands the port back to the console, 2 clears the counters.
Coil 0 (01 / 05) is AFE_ON. Discrete input 0 (02) is PE15.

## User function codes

0x41 .. 0x48 in `cmd_board.c`, 0x64 .. 0x6A in `cmd_test.c`, 0x6B ..
0x6D in `cmd_board.c`, 0x6E in `cmd_device.c`. A command with a fixed
request length is refused with 03 on any other length;
`CMD_LEN_VARIABLE` commands parse their own.

### 0x41 VERSION

Request: empty. Reply, append-only:

    u8 proto_major, u8 proto_minor,
    u8 fw_major, u8 fw_minor, u8 fw_patch,
    str device, str mcu, str build,
    u16 command_count,
    str description,          the device's one line, under 170 chars
    str type                  "bldc_inverter"

Append = MINOR; move, resize or repurpose = MAJOR.

### 0x42 ADC_TABLE

Request: empty, or `u8 first`. Reply: `u8 n`, then `n` rows of
`u8 adc_index, u8 channel, str pin, u8 differential, str signal,
i32 raw, i32 uV, u8 unit, i32 scaled`, then `u8 total` appended. Pages
(nine rows exceed a PDU). `scaled` uses the record, scaling's one home.

### 0x43 ADC_SCAN

Request: empty. Reply: `i32 u, i32 v, i32 w` raw, `i32 dc_raw,
i32 dc_mv, i32 ntc_raw, i32 ntc_centi_c, u8 afe_on, u8 pe15`, then
`u8 afe_users` appended. NTC field 0 when the AFE is off.

### 0x44 ADC_NOISE

Request: `u8 adc` (1 .. 3), `u16 samples` (1 .. 1000). Reply:
`u16 samples, i32 mean_uv, i32 min_raw, i32 max_raw, u32 span,
u32 sd_uv`.

### 0x45 CLOCK

Request: empty. Reply: `u32 sysclk_hz, u32 hclk_hz, u32 cycles,
u32 ticks_per_us, u8 sysclk_source`, then `u32 adc_hz` appended.

### 0x46 AFE

Request: `u8 op` - 0 read, 1 off, 2 on, 3 toggle. Reply:
`u8 afe_on, u8 pe15`, then `u8 users` appended. On/off go through the
reference count (`board_power.c`); `users` says who holds the rail.

### 0x47 LINK_STATS

Request: empty. Reply for the current port: `u8 unit_id,
u32 t15_ticks, u32 t35_ticks, u32 bus_message, u32 bus_comm_error,
u32 server_message, u32 server_exception, u32 server_no_response,
u32 char_overrun`.

### 0x48 CONSOLE

Request/reply empty; the UART then returns to the console. Read the reply
by length, not by silence.

### 0x64 TEST_GATE

Request: `u32 key, u8 open`; the key is 0x54455354, "TEST". Reply:
`u8 open`. The pin/port commands need the gate open.

### 0x65 ECHO

Request: up to 250 bytes. Reply: the same bytes.

### 0x66 .. 0x6A pins and ports

Addressing is `u8 port` as the ASCII letter and `u8 pin`.

| Code | Request | Reply |
| --- | --- | --- |
| 0x66 PIN_MODE | `port, pin, u8 mode, u8 pull` | empty |
| 0x67 PIN_READ | `port, pin` | `u8 level` |
| 0x68 PIN_WRITE | `port, pin, u8 level` | `u8 level` read back |
| 0x69 PORT_READ | `port` | `u16 idr` |
| 0x6A PORT_WRITE | `port, u16 mask, u16 value` | `u16 idr` read back |

PIN_WRITE reads the pin back. Reserved pins (link UART, JTAG/SWD, gate
lines) are refused with 03; `0x6D` kind 2 lists them.

### 0x6B ANALOG_BURST

Request: `u16 mask, u16 samples, u32 interval_us`; the mask non-zero,
samples 1 to 10 000, and `samples x interval` at most 5 s. Reply:
`u16 samples, u32 elapsed_us, u8 count`, then per channel
`u8 index, i32 mean_milliraw, i32 min_raw, i32 max_raw,
u32 sd_milliraw`, then `u16 locked`, unread under the drive. A timed-out
conversion is 04.

### 0x6C SELF_TEST

Request: empty. Reply: `u8 count`, then per check `str name,
u8 status, i32 value`. Pass/fail only from own registers/flash:
`hse_rdy, pll1_lock, clk_crystal, clk_agrees, cyccnt_runs,
vref_ext, adc_pcsel`; the rest are information.

### 0x6D CHANNELS

Request: `u8 kind [, u8 first]`. The board's own channel map.

| kind | Reply |
| --- | --- |
| 0 analog | `u8 n`, rows `u8 index, u8 adc_index, u8 channel, str pin, u8 dir, u8 differential, str signal, u8 unit` |
| 1 digital, drivable | `u8 matching, u8 first, u8 sent`, rows `str pin, u8 dir, str signal` |
| 2 reserved | the same shape as kind 1, for the pins a fixture may not drive |
| 3 subsystems | `u8 groups`, rows `str name, str what, u8 commands` - one per command table |
| 4 parts | `u8 total, u8 first, u8 sent`, rows `str name, str what, str where, str power, u8 state` |

Kinds 1, 2, 4 page from `first`. Part `state`: 0 unknown, 1 ready,
2 unpowered, 3 silent (probed).

### 0x6E DEVICE

Request: `u8 device, u8 op, parameters`. Devices 0 .. 14; unknown is 03.
