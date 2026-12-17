# home-rf

Receive-only decoders for the radio devices in a home: heating, meters and sensors that talk
on 868 MHz. All you need is a cheap RTL-SDR dongle.

| Protocol | Devices | What is read | Docs |
| --- | --- | --- | --- |
| `uponor` | Uponor Smatrix Wave (T-166 and other thermostats, their controllers) | room temperature, setpoint, limits | [docs/uponor.md](docs/uponor.md) |

Next: Wireless M-Bus (EN 13757-4), starting with Techem water meters.

```
$ home-rf uponor --controllers 1e2c --names names.json
thermostat   ctl    room    set   min   max  seen     pk
Living room  2c     22.6   23.0   5.0  35.0  13:41:28 10
Bedroom      2c     22.7   15.5   5.0  35.0  13:42:11 3
```

This is an independent project. It is not made, endorsed or supported by any of the makers
whose devices it reads. It only listens and never transmits.

## The parts

It is a Cargo workspace written in Rust:

| Crate | What |
| --- | --- |
| `home-rf-sdr` (`crates/sdr`) | The radio part, the same for every protocol. Raw RTL-SDR IQ in. A `Channel` per protocol mixes its frequency to 0 Hz, filters, decimates and finds bursts. `fsk` demodulates and slices bits. Also the CRC-16 the protocols use |
| `home-rf-uponor` (`crates/uponor`) | Uponor: the channel, the packet framing and the payload |
| `home-rf` (`crates/cli`) | The command `home-rf <protocol>`: live from a dongle or from a recording, a JSON-lines log and a table |

One dongle can serve several protocols at once if their frequencies fit in its sample rate.
Each protocol then gets its own `Channel` over the same samples.

## Requirements

- An RTL-SDR dongle (tested with an RTL-SDR Blog V4; check that `rtl_test` recognises it).
- `rtl_sdr` from librtlsdr (`brew install librtlsdr` or `apt install rtl-sdr`). home-rf starts
  it and reads its output, so no USB library is linked in.
- Rust, to build.

## Build and run

```sh
cargo build --release                # binary: target/release/home-rf
cargo install --path crates/cli      # or install it

home-rf uponor                                   # live; logs to ./uponor.jsonl
home-rf uponor --controllers 1e2c                # only your own system
home-rf uponor --names names.json --quiet        # room names, table only
home-rf uponor --file capture.cu8 --fc 868000000 --fs 2400000   # decode a recording
```

Press Ctrl-C to stop. The final table is printed when it exits.

`home-rf --help` lists every option:

- `--gain` is in dB and defaults to 15. A device close to the dongle can overload it at higher
  gain.
- `--ppm` corrects the dongle's frequency error.
- `--names` takes a JSON file that maps device ids to names:
  `{ "1a2b": "Living room" }`.

To record IQ for `--file`, run `rtl_sdr -f 868000000 -s 2400000 -g 15 capture.cu8`.

## Output

One JSON object per line. For example, from `home-rf uponor`:

```json
{"time": "2026-12-17T13:39:04.170+01:00", "mhz": 868.2687, "snr_db": 58.1,
 "controller": "1e2c", "thermostat": "1a2b", "from": "thermostat",
 "room_c": 22.4, "setpoint_c": 23.0, "k3e": "0040", "k3f": "0c02",
 "raw": "19001e2c11081a2b4002d4...", "trailer": "5112"}
```

Exact repeats within 3 seconds are dropped.

## As a library

Depend on the protocol crates from git:

```toml
home-rf-uponor = { git = "https://github.com/MadsHolten/home-rf", tag = "v0.3.0" }
```

```rust
use home_rf_uponor::{Decoder, parse, SAMPLE_RATE, TUNE_HZ};

let mut dec = Decoder::new(TUNE_HZ, SAMPLE_RATE);   // what the dongle is set to
dec.feed(&iq_bytes, unix_time_of_last_sample, &mut |pk| {
    let r = parse(&pk.payload);
    println!("{:?} room {:?} set {:?}", r.thermostat, r.get("room_c"), r.get("setpoint_c"));
});
```

To share one dongle between protocols, build each protocol's `Channel` with its
`channel()` config. Turn the bytes into samples once with `home_rf_sdr::to_complex`, feed them
to every channel, and pass each channel's bursts to that protocol's `decode`.

## Adding a protocol

1. Add a crate under `crates/` that depends on `home-rf-sdr`.
2. Give it a `channel()` (centre, filter cutoff, decimated rate) and a `decode(&Burst)` that
   checks its own framing and CRC.
3. Add a subcommand in `crates/cli`.
4. Document the protocol in `docs/`, as far as it is understood and with how it was found out.
   Write decoders from the standards and from your own recordings, so the repository stays MIT.

## License

MIT
