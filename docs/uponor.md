# Uponor Smatrix Wave

Uponor's wireless underfloor-heating system: T-166 room thermostats (and the other Wave
thermostats) and their controllers. Crate: `home-rf-uponor`. Command: `home-rf uponor`.

What is read from each thermostat: the **room temperature**, the **setpoint**, and the limits
the controller gives it (minimum and maximum setpoint, ECO setback).

These findings come from captures of one installation. Corrections are welcome.

## Radio

| | |
| --- | --- |
| Frequency | about 868.27–868.28 MHz |
| Modulation | 2-FSK, ±20 kHz deviation |
| Bit rate | 38.4 kbit/s |
| Preamble | 32 bits of `1010…` |
| Sync word | `D3 91 D3 91` |
| Packet | a length byte, the payload, then CRC-16 (poly `0x8005`, init `0xFFFF`) over the length byte and the payload |

These are the defaults of a TI CC1101 radio. There is no encryption and no whitening.

## Payload

The payload starts with a 5-byte header, `19 00 <controller id, 2 bytes> 11`.

Then come records. Each record is a key byte followed by a big-endian 16-bit value. The last
two bytes are a checksum over everything before them in the payload: CRC-16/MODBUS (poly
`0x8005` reflected, init `0xFFFF`), least significant byte first. It held for all of 99 packets.
There is no counter: the same readings make the same packet.

Temperatures are in **degrees Fahrenheit × 10**, as in Uponor's other interfaces. For example,
`0x02DE` is 734, which is 73.4 °F or 23.0 °C.

| Key | Meaning |
| --- | --- |
| `08` | thermostat id |
| `07`, `0a` | ids of other device kinds (not identified) |
| `40` | room temperature |
| `3b` | setpoint |
| `37` | minimum setpoint (5 °C seen) |
| `38` | maximum setpoint (35 °C seen) |
| `3c` | ECO setback, a temperature difference (4 °C seen) |
| `3d` | from the controller: bit `0040` = the room calls for heat (`heat_demand`) |
| `2d` | probably the outdoor temperature; `7fff` when there is no outdoor sensor |
| `3e`, `3f`, `0c`, `35` | not known yet |

The heat demand was checked on a live system: with the room at 22.7 °C, turning the
setpoint to 27 °C set bit `0040` of `3d` in the controller's next frame, about 2 s later, and
turning it to 18 °C cleared it again, also about 2 s later. `3e` and `3f` did not change.

## Exchange

A thermostat sends a short frame with its room temperature (`40`). When the setpoint has
changed, the frame also carries the new setpoint (`3b`). The controller answers about 120 ms
later with a 34-byte frame that repeats the setpoint and the limits (`37`, `38`, `3c`).

Controllers also send these frames for each thermostat on their own every so often. A
setpoint change shows up within 4–6 seconds.

There is also a short frame type, `11 08 <id> ff …`, that has not been decoded.

## Setting a setpoint

With a radio that can send ([a CC1101](cc1101.md)), a controller takes a new setpoint from the
frame its thermostat would have sent: the room temperature, `3e`, `3f`, `3c` and the setpoint
`3b`, with the checksum. `setpoint_frame` makes it from the thermostat's own last frame.

What was seen, twice, on one system:

1. The controller answered after 0.13 s with exactly the value sent.
2. The thermostat kept the old setpoint until it next sent its room temperature. The
   controller's answer to that carried the new one. Thermostats send about every four minutes,
   and also when a button is pressed. The display shows the room temperature; the first press of
   a button shows the setpoint.

Turning the thermostat afterwards works as before. A setpoint sent this way has been
watched to stay for ten hours.

Nothing in the protocol keeps you from setting a neighbour's heating. Don't: use only thermostat
and controller ids you have found by turning your own.

## Telling your own system apart

Every Uponor Wave system nearby shares the frequency, so in apartment blocks and terraced
houses you hear the neighbours' systems too. Each system has its own controller id
(`controller` in the log, `ctl` in the table).

To keep only your own:

1. Run `home-rf uponor`.
2. Change the setpoint on one of your thermostats. Within 4–6 seconds that thermostat and its
   controller show up with the new setpoint.
3. Pass that controller id to `--controllers`.

Find each room's thermostat id the same way, by changing the setpoint on one thermostat at a
time. Then name them with `--names`.
