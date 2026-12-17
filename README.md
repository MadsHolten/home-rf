# uponor-wave-rf

A receive-only decoder for the radio of **Uponor Smatrix Wave** underfloor-heating systems
(T-166 thermostats and their controllers), using a cheap RTL-SDR dongle.

It reads each thermostat's **room temperature** and **setpoint**, and the limits the controller
gives it. It logs every packet as JSON lines and keeps a live table of all thermostats:

```
thermostat   ctl    room    set   min   max  seen     pk
1a2b         2c     22.6   23.0   5.0  35.0  13:41:28 10
1a3c         2c     22.7   15.5   5.0  35.0  13:42:11 3
```

This is an independent project. It is not made, endorsed or supported by Uponor. It only
listens and never transmits.

It is written in Rust. It runs comfortably on a Raspberry Pi: four minutes of
2.4 Msps IQ decode in about 7 s on an Apple M-series machine. Live, it reads 1.024 Msps.

## Requirements

- An RTL-SDR dongle (tested with an RTL-SDR Blog V4).
- `rtl_sdr` from librtlsdr (`brew install librtlsdr` or `apt install rtl-sdr`). The decoder
  starts it and reads its output, so no USB library is linked in.
- Rust, to build.

## Build

```sh
cargo build --release          # binary: target/release/uponor-rf
cargo install --path .         # or install it
```

## Usage

```sh
uponor-rf                                        # live; logs to ./uponor.jsonl
uponor-rf --controllers 1e2c                     # only your own system
uponor-rf --names names.json --quiet             # room names, table only
uponor-rf --file capture.cu8 --fc 868000000 --fs 2400000   # decode a recording
```

Press Ctrl-C to stop. The final table is printed when the decoder exits.

`uponor-rf --help` lists every option.

### As a library

The crate is also a library, `uponor_wave_rf`. Use it to build the decoder into your own
program. Without default features it depends only on `serde_json`:

```toml
uponor-wave-rf = { git = "https://github.com/MadsHolten/uponor-wave-rf", tag = "v0.2.1", default-features = false }
```


```rust
use uponor_wave_rf::{Decoder, parse};

let mut dec = Decoder::new(868.2e6, 1.024e6);  // tuned frequency, sample rate
dec.feed(&iq_bytes, unix_time_of_last_sample, &mut |pk| {
    let r = parse(&pk.payload);
    println!("{:?} room {:?} set {:?}", r.thermostat, r.get("room_c"), r.get("setpoint_c"));
});
```

`Decoder::feed` takes raw `u8` IQ bytes as an RTL-SDR delivers them. `parse` reads a payload
into the controller id, the thermostat id and the fields.

### Keep only your own system

In apartment blocks and terraced houses you will hear the neighbours' systems as well, because
every Uponor Wave system shares the frequency. To keep only your own:

1. Run the decoder.
2. Change the setpoint on one of your thermostats.
3. Note the controller id (`ctl`) that shows up.
4. Pass that id to `--controllers`.

### Name the rooms

`--names` takes a JSON file that maps thermostat ids to names:

```json
{ "1a2b": "Living room", "1a3c": "Bedroom" }
```

Find each id the same way, by changing the setpoint on one thermostat at a time.

### Options

- `--gain` is in dB and defaults to 15. A controller close to the dongle can overload it at
  higher gain.
- `--ppm` corrects the dongle's frequency error.

## Output

One JSON object per line:

```json
{"time": "2026-12-17T13:39:04.170+01:00", "mhz": 868.2687, "snr_db": 58.1,
 "controller": "1e2c", "thermostat": "1a2b", "from": "thermostat",
 "room_c": 22.4, "setpoint_c": 23.0, "k3e": "0040", "k3f": "0c02",
 "raw": "19001e2c11081a2b4002d4...", "trailer": "5112"}
```

Exact repeats within 3 seconds are dropped.

## The protocol

These findings come from captures of one installation. Corrections are welcome.

### Radio

| | |
| --- | --- |
| Frequency | about 868.27–868.28 MHz |
| Modulation | 2-FSK, ±20 kHz deviation |
| Bit rate | 38.4 kbit/s |
| Preamble | 32 bits of `1010…` |
| Sync word | `D3 91 D3 91` |
| Packet | a length byte, the payload, then CRC-16 (poly `0x8005`, init `0xFFFF`) over the length byte and the payload |

These are the defaults of a TI CC1101 radio. There is no encryption and no whitening.

### Payload

The payload starts with a 5-byte header, `19 00 <controller id, 2 bytes> 11`.

Then come records. Each record is a key byte followed by a big-endian 16-bit value. The last
two bytes are not understood yet.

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
| `2d`, `3d`, `3e`, `3f`, `0c`, `35` | not known yet (`3d` = `0040` was seen after a setpoint change) |

### Exchange

A thermostat sends a short frame with its room temperature (`40`). When the setpoint has
changed, the frame also carries the new setpoint (`3b`). The controller answers about 120 ms
later with a 34-byte frame that repeats the setpoint and the limits (`37`, `38`, `3c`).

Controllers also send these frames for each thermostat on their own every so often. A
setpoint change shows up within 4–6 seconds.

There is also a short frame type, `11 08 <id> ff …`, that has not been decoded.

## License

MIT
