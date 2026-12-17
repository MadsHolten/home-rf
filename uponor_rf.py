#!/usr/bin/env python3
"""Live decoder for Uponor Smatrix Wave radio (T-166 thermostats and their controllers).

Reads raw IQ (unsigned 8-bit, as rtl_sdr writes it) either live from an RTL-SDR dongle
(it starts `rtl_sdr` itself) or from a recorded .cu8 file, finds the bursts, demodulates
them and logs every packet that passes its CRC.

Radio, as decoded from a capture (December 2026):
  ~868.275 MHz, 2-FSK +/-20 kHz, 38.4 kbit/s, 32-bit 1010 preamble,
  sync D391D391, length byte, payload, CRC-16 (poly 0x8005, init 0xFFFF) - TI CC1101 defaults.
Payload:
  5-byte header `19 00 1e <ctl> 11` (ctl = which controller), then records of
  key (1 byte) + big-endian 16-bit value, and two trailing bytes not yet understood.
  Temperatures are degrees Fahrenheit x 10.

Usage:
  uponor_rf.py                         # live, logs to ./uponor.jsonl
  uponor_rf.py --log path.jsonl --gain 15
  uponor_rf.py --file cap.cu8 --fc 868000000 --fs 2400000

Needs numpy, and for live use rtl_sdr (Homebrew: librtlsdr).
"""
import argparse
import datetime as dt
import json
import shutil
import subprocess
import sys
import time

import numpy as np

CARRIER = 868.275e6
BITRATE = 38400.0
SYNC = "1101001110010001" * 2

# Record keys. "F" = a temperature in degF x 10, "dF" = a temperature difference in degF x 10.
KEYS = {
    0x08: ("thermostat", "id"),
    0x40: ("room_c", "F"),
    0x3B: ("setpoint_c", "F"),
    0x37: ("min_setpoint_c", "F"),
    0x38: ("max_setpoint_c", "F"),
    0x3C: ("eco_setback_c", "dF"),
}


def f_to_c(v):
    return round((v / 10.0 - 32.0) * 5.0 / 9.0, 1)


def df_to_c(v):
    return round(v / 10.0 * 5.0 / 9.0, 1)


def crc16(data):
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def lowpass_taps(cutoff, fs, n=63):
    m = np.arange(n) - (n - 1) / 2
    h = np.sinc(2 * cutoff / fs * m) * np.hamming(n)
    return (h / h.sum()).astype(np.float32)


class Decoder:
    def __init__(self, fc, fs, on_packet):
        self.fs = fs
        self.shift = CARRIER - fc
        self.dec = max(1, int(fs // 500e3))
        self.fs_d = fs / self.dec
        self.taps = lowpass_taps(60e3, fs)
        self.on_packet = on_packet
        self.n = 0                      # samples consumed so far (for phase continuity + time)
        self.tail = np.zeros(0, np.complex64)   # decimated samples kept for bursts spanning blocks
        self.tail_start = 0             # decimated index of tail[0]
        self.noise = None

    def feed(self, raw, t_wall):
        c = raw.astype(np.float32) - 127.4
        iq = (c[0::2] + 1j * c[1::2]).astype(np.complex64)
        k = np.arange(self.n, self.n + iq.size)
        iq *= np.exp(-2j * np.pi * self.shift / self.fs * k).astype(np.complex64)
        self.n += iq.size
        y = np.convolve(iq, self.taps, "same")[:: self.dec]
        buf = np.concatenate([self.tail, y])
        start = self.tail_start
        p = np.abs(buf) ** 2
        w = max(1, int(0.2e-3 * self.fs_d))
        ps = np.convolve(p, np.ones(w) / w, "same")
        floor = np.percentile(ps, 20)
        self.noise = floor if self.noise is None else 0.9 * self.noise + 0.1 * floor
        on = ps > self.noise * 30   # ~15 dB over the floor
        edges = np.flatnonzero(np.diff(on.astype(np.int8)))
        if on[0]:
            edges = np.r_[-1, edges]
        keep_from = buf.size - int(0.002 * self.fs_d)
        for a, b in zip(edges[0::2] + 1, edges[1::2] + 1):
            if (b - a) / self.fs_d < 1.5e-3:
                continue
            self._burst(buf[a:b], t_wall - (buf.size - a) / self.fs_d, 10 * np.log10(ps[a:b].mean() / self.noise))
        if len(edges) % 2 == 1:         # a burst still running at the end of the block
            keep_from = min(keep_from, edges[-1] + 1)
        keep_from = max(0, min(keep_from, buf.size - 1))
        self.tail = buf[keep_from:]
        self.tail_start = start + keep_from

    def _burst(self, x, t, snr):
        fm = np.angle(x[1:] * np.conj(x[:-1])) * self.fs_d / (2 * np.pi)
        if fm.size < 40:
            return
        hi, lo = np.percentile(fm, 95), np.percentile(fm, 5)
        if hi - lo < 15e3:
            return
        offset = (hi + lo) / 2
        bits = slice_bits(fm - offset, self.fs_d / BITRATE)
        i = bits.find(SYNC)
        if i < 0:
            return
        p = bits[i + 32:]
        by = bytes(int(p[j:j + 8], 2) for j in range(0, len(p) - 7, 8))
        if not by:
            return
        n = by[0]
        if len(by) < n + 3 or crc16(by[: n + 1]) != int.from_bytes(by[n + 1: n + 3], "big"):
            return
        self.on_packet(parse(by[1: n + 1], t, (CARRIER + offset) / 1e6, snr))


def slice_bits(fm, sp):
    b = (fm > 0).astype(np.int8)
    edges = np.flatnonzero(np.diff(b)) + 1
    if edges.size == 0:
        return ""
    out, pos, ei = [], edges[0] + sp / 2, 0
    while pos < b.size:
        while ei < edges.size and edges[ei] < pos - sp / 2:
            ei += 1
        if ei < edges.size and abs(edges[ei] - (pos - sp / 2)) < sp / 3:
            pos = edges[ei] + sp / 2
        if int(pos) >= b.size:
            break
        out.append("1" if b[int(pos)] else "0")
        pos += sp
    return "".join(out)


def parse(p, t, mhz, snr):
    rec = {
        "time": dt.datetime.fromtimestamp(t).astimezone().isoformat(timespec="milliseconds"),
        "mhz": round(float(mhz), 4),
        "snr_db": round(float(snr), 1),
        "controller": p[2:4].hex(),
        "raw": p.hex(),
    }
    fields = {}
    if len(p) < 7 or p[0] != 0x19 or p[4] != 0x11:
        # Another message type (e.g. the short `11 08 <id> ff ...` frames); kept raw.
        rec["controller"] = None
        rec["from"] = "other"
        return rec
    body = p[5:-2]
    for j in range(0, len(body) - 2, 3):
        key, v = body[j], int.from_bytes(body[j + 1: j + 3], "big")
        name, kind = KEYS.get(key, ("k%02x" % key, "raw"))
        if key in (0x07, 0x0A):        # other device kinds seen with their own id key
            rec["thermostat"] = "%02x:%04x" % (key, v)
        elif kind == "id":
            rec["thermostat"] = "%04x" % v
        elif kind == "F":
            fields[name] = f_to_c(v)
        elif kind == "dF":
            fields[name] = df_to_c(v)
        else:
            fields[name] = "%04x" % v
    rec["from"] = "thermostat" if "room_c" in fields else "controller"
    rec.update(fields)
    rec["trailer"] = p[-2:].hex()
    return rec


class Table:
    """Latest state per thermostat, printed when something changes."""

    def __init__(self, names):
        self.names = names
        self.state = {}

    def update(self, r):
        tid = r.get("thermostat")
        if not tid:
            return
        s = self.state.setdefault(tid, {"controller": r["controller"] or "????"})
        before = dict(s)
        for k in ("room_c", "setpoint_c", "min_setpoint_c", "max_setpoint_c", "eco_setback_c"):
            if k in r:
                s[k] = r[k]
        s["seen"] = r["time"][11:19]
        s["count"] = s.get("count", 0) + 1
        changed = {k: v for k, v in s.items() if k not in ("seen", "count") and before.get(k) != v}
        if changed:
            self.print()

    def print(self):
        def c(v):
            return "%5.1f" % v if isinstance(v, (int, float)) else "    -"
        print("\n%-12s %-4s %6s %6s %5s %5s  %-8s %s" % ("thermostat", "ctl", "room", "set", "min", "max", "seen", "pk"))
        for tid in sorted(self.state):
            s = self.state[tid]
            name = self.names.get(tid, tid)
            print("%-12s %-4s %6s %6s %5s %5s  %-8s %d" % (
                name, s["controller"][-2:], c(s.get("room_c")), c(s.get("setpoint_c")),
                c(s.get("min_setpoint_c")), c(s.get("max_setpoint_c")), s["seen"], s["count"]))
        sys.stdout.flush()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", help="decode a recorded .cu8 file instead of the dongle")
    ap.add_argument("--fc", type=float, default=868.2e6, help="centre frequency (Hz)")
    ap.add_argument("--fs", type=float, default=1.024e6, help="sample rate (Hz)")
    ap.add_argument("--gain", default="15", help="tuner gain in dB (the controller saturates at 30)")
    ap.add_argument("--ppm", default="0", help="dongle frequency correction")
    ap.add_argument("--log", default="uponor.jsonl", help="JSONL file to append packets to")
    ap.add_argument("--names", help='JSON file {"1a2b": "Living room", ...} naming thermostats')
    ap.add_argument("--quiet", action="store_true", help="no per-packet lines, only the table")
    ap.add_argument("--controllers", default="",
                    help="comma-separated controller ids to keep, e.g. 1e2c (the radio also carries the "
                         "neighbours' systems; without this every controller heard is logged)")
    a = ap.parse_args()
    keep = {c.strip().lower() for c in a.controllers.split(",") if c.strip()}

    names = json.load(open(a.names)) if a.names else {}
    table = Table(names)
    log = open(a.log, "a")
    seen = {}

    def on_packet(r):
        if keep and r["controller"] not in keep:
            return
        # Both controllers and thermostats repeat themselves; drop exact repeats within 3 s.
        key = r["raw"]
        now = time.time() if not a.file else 0
        if a.file is None and key in seen and now - seen[key] < 3:
            return
        seen[key] = now
        log.write(json.dumps(r) + "\n")
        log.flush()
        if not a.quiet:
            vals = " ".join("%s=%s" % (k, r[k]) for k in ("room_c", "setpoint_c") if k in r)
            print("%s %-10s %-4s %s %s" % (r["time"][11:23], r["from"], r.get("thermostat", "?"),
                                          names.get(r.get("thermostat"), ""), vals))
        table.update(r)

    dec = Decoder(a.fc, a.fs, on_packet)
    block = int(a.fs * 0.25) * 2

    if a.file:
        raw = np.memmap(a.file, dtype=np.uint8, mode="r")
        t0 = time.time()
        for off in range(0, raw.size - 1, block):
            chunk = np.asarray(raw[off: off + block])
            dec.feed(chunk, t0 + (off + chunk.size) / 2 / a.fs)
        table.print()
        return

    if not shutil.which("rtl_sdr"):
        sys.exit("rtl_sdr not found (brew install librtlsdr)")
    cmd = ["rtl_sdr", "-f", str(int(a.fc)), "-s", str(int(a.fs)), "-g", a.gain, "-p", a.ppm, "-"]
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
    print("listening on %.3f MHz (gain %s dB), logging to %s - Ctrl-C to stop" % (CARRIER / 1e6, a.gain, a.log))
    try:
        while True:
            buf = bytearray()
            while len(buf) < block:
                d = proc.stdout.read(block - len(buf))
                if not d:
                    sys.exit("rtl_sdr stopped")
                buf += d
            dec.feed(np.frombuffer(bytes(buf), dtype=np.uint8), time.time())
    except KeyboardInterrupt:
        pass
    finally:
        proc.terminate()
        table.print()


if __name__ == "__main__":
    main()
