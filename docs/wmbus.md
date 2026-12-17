# Wireless M-Bus

Wireless M-Bus (EN 13757-4) is the radio that many utility meters use: water, heat, heat cost
allocators and electricity. Crate: `home-rf-wmbus`. Command: `home-rf wmbus`.

home-rf receives modes **T1** and **C1**, which meters use to send on their own every few
minutes. It checks every CRC, removes them, and reads the link-layer header: the
manufacturer, the meter id, the version, the device type and the CI field.

What a meter sends after the header is often encrypted (OMS, AES-128). home-rf has no keys and
logs those telegrams as they are. Where a meter sends its reading in the clear, home-rf reads
it. Today that is **Techem water meters** (see below).

## Radio

| | |
| --- | --- |
| Frequency | 868.95 MHz |
| Modulation | 2-FSK, about ±50 kHz |
| Chip rate | 100 kchip/s |
| Mode T | `0101…` preamble, sync `0000111101`, then each byte as two 3-of-6 codes (12 chips), high nibble first |
| Mode C | `0101…` preamble, sync `0x543D`, then `0x54CD` (frame format A) or `0x543D` (format B), then plain bytes |

## Frame

`L C M M A A A A V T CI …`

| Field | What |
| --- | --- |
| L | the number of bytes after it. Format A does not count the CRCs; format B does |
| C | the kind of message (`0x44`: the meter sends on its own) |
| M | the manufacturer: three letters of five bits each, little-endian (`TCH` is Techem) |
| A | the meter id, 8 BCD digits, least significant byte first. Often it is not the number printed on the meter (see below) |
| V, T | the version and the device type |
| CI | what the data after it is (`0x72`/`0x7A`: OMS, `0xA2`: Techem's own) |

In **format A** a CRC follows the first 10 bytes, then every 16 bytes, then the last bytes.
In **format B** one CRC covers up to 125 bytes, and a second covers the rest. The CRC is
polynomial `0x3D65`, starting at 0, inverted at the end.

## Techem

Techem meters send two telegrams about every four minutes, a few seconds apart:

- **Mode C, CI `0x72`/`0x7A`.** This is OMS, encrypted.
- **Mode T, CI `0xA2`.** This is Techem's own format, in the clear.

For **water meters** (device type `0x62` warm, `0x72` cold) home-rf reads the `0xA2` telegram.
The layout below was worked out by comparing telegrams with the counters on the meters:

| Bytes after CI | What |
| --- | --- |
| 0 | status (not understood yet) |
| 1–2 | the last billing date: day in bits 0–4, month in bits 5–8, year − 2000 in bits 9–15 |
| 3–4 | the counter at the billing date, 0.1 m³ |
| 5–6 | the date of this reading: day in bits 4–8, month in bits 9–12, no year |
| 7–8 | used since the billing date, 0.1 m³ |
| 9… | not understood yet; it looks like a history |

The counter is the two volumes added together, to 0.1 m³. The meter updates the values once
a day and repeats the same telegram in between. Water used today shows up tomorrow.

Heat meters (device type `0x43`) send an `0xA2` telegram too. home-rf does not read it yet.

## Finding your own meters

In a block of flats you will hear many meters, most of them the neighbours'. Run
`home-rf wmbus` without `--meters` for a while and read what each meter says against the
counters on your own meters. With the Techem radio 4 water meters seen so far, the radio
module has its **own id**, so the number printed on the meter does not appear in the
telegram. Then run with `--meters` and your ids. Only those meters are logged.

```
$ home-rf wmbus --meters 12345678,87654321 --names meters.json
meter        id         kind                m3 of       seen     tg
Warm water   12345678   warm_water       115.2 --12-17  15:29:18 2
Cold water   87654321   cold_water       301.4 --12-17  15:29:36 2
```

## Log

One JSON object per line:

```json
{"time": "2026-12-17T15:29:18.412+01:00", "mhz": 868.9563, "snr_db": 31.2, "mode": "T",
 "manufacturer": "TCH", "id": "12345678", "version": "95", "type": "62", "ci": "a2",
 "kind": "warm_water", "total_m3": 115.2, "date": "--12-17", "billing_date": "2026-02-28",
 "at_billing_m3": 102.4, "since_billing_m3": 12.8, "status": "06",
 "raw": "1d446850785634129562a2065c34..."}
```
