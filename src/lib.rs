//! Receive-only decoder for the radio of Uponor Smatrix Wave underfloor-heating systems
//! (T-166 thermostats and their controllers).
//!
//! Feed it raw IQ as an RTL-SDR writes it (unsigned 8-bit, I then Q) with [`Decoder::feed`];
//! it finds the bursts, demodulates them and hands every packet that passes its CRC to your
//! callback as a [`Packet`].
//!
//! Radio: about 868.275 MHz, 2-FSK +/-20 kHz, 38.4 kbit/s, a 32-bit `1010` preamble, sync
//! `D391D391`, a length byte, the payload and CRC-16 (poly 0x8005, init 0xFFFF): the defaults
//! of a TI CC1101. Payload: a 5-byte header `19 00 <controller id> 11`, then records of a key
//! byte and a big-endian 16-bit value, then two bytes not yet understood. Temperatures are
//! degrees Fahrenheit x 10.

use std::f64::consts::PI;

use serde_json::{Map, Value};

pub const CARRIER_HZ: f64 = 868.275e6;
pub const BITRATE: f64 = 38_400.0;
const SYNC: &[u8] = b"11010011100100011101001110010001";

/// A complex sample.
#[derive(Clone, Copy, Default, Debug)]
struct C {
    re: f32,
    im: f32,
}

impl C {
    fn norm_sqr(self) -> f32 {
        self.re * self.re + self.im * self.im
    }
}

/// What a decoded packet says.
#[derive(Clone, Debug)]
pub struct Packet {
    /// Unix time in seconds at the start of the burst.
    pub time: f64,
    /// Measured carrier frequency in MHz.
    pub mhz: f64,
    /// Burst power over the noise floor in dB.
    pub snr_db: f64,
    /// The payload (after the length byte, without the CRC).
    pub payload: Vec<u8>,
}

/// Which way a packet went, from its contents.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum From {
    Thermostat,
    Controller,
    Other,
}

impl From {
    pub fn as_str(self) -> &'static str {
        match self {
            From::Thermostat => "thermostat",
            From::Controller => "controller",
            From::Other => "other",
        }
    }
}

/// A packet's payload read as fields.
#[derive(Clone, Debug, Default)]
pub struct Reading {
    /// Controller id (hex), `None` for frames that are not the usual `19 00 ..` kind.
    pub controller: Option<String>,
    /// Thermostat id (hex); other device kinds are prefixed with their id key, e.g. `0a:bc60`.
    pub thermostat: Option<String>,
    /// Field name and value, in the order they came; temperatures in degrees C.
    pub fields: Vec<(String, Field)>,
    /// The two bytes at the end that are not understood yet (hex).
    pub trailer: Option<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Field {
    Celsius(f64),
    Raw(u16),
}

impl Reading {
    pub fn get(&self, name: &str) -> Option<f64> {
        self.fields.iter().find_map(|(n, v)| match v {
            Field::Celsius(c) if n == name => Some(*c),
            _ => None,
        })
    }

    pub fn from(&self) -> From {
        if self.controller.is_none() {
            From::Other
        } else if self.get("room_c").is_some() {
            From::Thermostat
        } else {
            From::Controller
        }
    }
}

fn round1(x: f64) -> f64 {
    (x * 10.0).round() / 10.0
}

fn f_to_c(v: u16) -> f64 {
    round1((v as f64 / 10.0 - 32.0) * 5.0 / 9.0)
}

fn df_to_c(v: u16) -> f64 {
    round1(v as f64 / 10.0 * 5.0 / 9.0)
}

/// Read a payload's fields.
pub fn parse(p: &[u8]) -> Reading {
    let mut r = Reading::default();
    if p.len() < 7 || p[0] != 0x19 || p[4] != 0x11 {
        return r;
    }
    r.controller = Some(hex(&p[2..4]));
    r.trailer = Some(hex(&p[p.len() - 2..]));
    let body = &p[5..p.len() - 2];
    let mut j = 0;
    while j + 2 < body.len() {
        let key = body[j];
        let v = u16::from_be_bytes([body[j + 1], body[j + 2]]);
        match key {
            0x08 => r.thermostat = Some(format!("{v:04x}")),
            0x07 | 0x0a => r.thermostat = Some(format!("{key:02x}:{v:04x}")),
            0x40 => r.fields.push(("room_c".into(), Field::Celsius(f_to_c(v)))),
            0x3b => r.fields.push(("setpoint_c".into(), Field::Celsius(f_to_c(v)))),
            0x37 => r.fields.push(("min_setpoint_c".into(), Field::Celsius(f_to_c(v)))),
            0x38 => r.fields.push(("max_setpoint_c".into(), Field::Celsius(f_to_c(v)))),
            0x3c => r.fields.push(("eco_setback_c".into(), Field::Celsius(df_to_c(v)))),
            _ => r.fields.push((format!("k{key:02x}"), Field::Raw(v))),
        }
        j += 3;
    }
    r
}

pub fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

/// A packet as one JSON object (the log format).
pub fn to_json(pk: &Packet, time_iso: &str) -> Map<String, Value> {
    let r = parse(&pk.payload);
    let mut m = Map::new();
    m.insert("time".into(), time_iso.into());
    m.insert("mhz".into(), Value::from((pk.mhz * 1e4).round() / 1e4));
    m.insert("snr_db".into(), Value::from(round1(pk.snr_db)));
    m.insert("controller".into(), r.controller.clone().map_or(Value::Null, Value::from));
    m.insert("raw".into(), hex(&pk.payload).into());
    if let Some(t) = &r.thermostat {
        m.insert("thermostat".into(), t.clone().into());
    }
    m.insert("from".into(), r.from().as_str().into());
    for (n, v) in &r.fields {
        let v = match v {
            Field::Celsius(c) => Value::from(*c),
            Field::Raw(x) => Value::from(format!("{x:04x}")),
        };
        m.insert(n.clone(), v);
    }
    if let Some(t) = r.trailer {
        m.insert("trailer".into(), t.into());
    }
    m
}

pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x8005 } else { crc << 1 };
        }
    }
    crc
}

fn lowpass_taps(cutoff: f64, fs: f64, n: usize) -> Vec<f32> {
    let mut h: Vec<f64> = (0..n)
        .map(|i| {
            let m = i as f64 - (n as f64 - 1.0) / 2.0;
            let x = 2.0 * cutoff / fs * m;
            let sinc = if x == 0.0 { 1.0 } else { (PI * x).sin() / (PI * x) };
            let ham = 0.54 - 0.46 * (2.0 * PI * i as f64 / (n as f64 - 1.0)).cos();
            sinc * ham
        })
        .collect();
    let s: f64 = h.iter().sum();
    h.iter_mut().for_each(|x| *x /= s);
    h.into_iter().map(|x| x as f32).collect()
}

/// The value at percentile `q` (0..100) of `v`, by linear interpolation as numpy does.
fn percentile(v: &[f32], q: f64) -> f32 {
    let mut s = v.to_vec();
    s.sort_unstable_by(|a, b| a.total_cmp(b));
    let pos = q / 100.0 * (s.len() - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let f = (pos - lo as f64) as f32;
    s[lo] + (s[hi] - s[lo]) * f
}

/// Streaming decoder.
pub struct Decoder {
    fs_d: f64,
    dec: usize,
    taps: Vec<f32>,
    phase: f64,
    dphase: f64,
    hist: Vec<C>,
    next: usize,
    tail: Vec<C>,
    noise: Option<f32>,
}

impl Decoder {
    /// `fc`: the frequency the dongle is tuned to; `fs`: its sample rate.
    pub fn new(fc: f64, fs: f64) -> Self {
        let dec = ((fs / 500e3).floor() as usize).max(1);
        let taps = lowpass_taps(60e3, fs, 63);
        Decoder {
            fs_d: fs / dec as f64,
            dec,
            next: taps.len() - 1,
            taps,
            phase: 0.0,
            dphase: -2.0 * PI * (CARRIER_HZ - fc) / fs,
            hist: Vec::new(),
            tail: Vec::new(),
            noise: None,
        }
    }

    /// Feed raw IQ bytes; `t_end` is the Unix time of the last sample.
    pub fn feed(&mut self, raw: &[u8], t_end: f64, on_packet: &mut dyn FnMut(Packet)) {
        // Mix the carrier down to 0 Hz with a rotating phasor (re-anchored each block, so
        // its rounding never builds up).
        self.hist.reserve(raw.len() / 2);
        let (s0, c0) = self.phase.sin_cos();
        let (sd, cd) = self.dphase.sin_cos();
        let (mut c, mut s) = (c0, s0);
        for iq in raw.chunks_exact(2) {
            let i = iq[0] as f32 - 127.4;
            let q = iq[1] as f32 - 127.4;
            let (cf, sf) = (c as f32, s as f32);
            self.hist.push(C { re: i * cf - q * sf, im: i * sf + q * cf });
            (c, s) = (c * cd - s * sd, s * cd + c * sd);
        }
        self.phase = (self.phase + self.dphase * (raw.len() / 2) as f64) % (2.0 * PI);

        // Low-pass and decimate.
        let n = self.taps.len();
        let mut y = std::mem::take(&mut self.tail);
        let mut i = self.next;
        while i < self.hist.len() {
            let w = &self.hist[i + 1 - n..=i];
            let mut acc = C::default();
            for (x, t) in w.iter().zip(&self.taps) {
                acc.re += x.re * t;
                acc.im += x.im * t;
            }
            y.push(acc);
            i += self.dec;
        }
        let drop = (i + 1 - n).min(self.hist.len());
        self.hist.drain(..drop);
        self.next = i - drop;

        // Find bursts: smoothed power over a slowly tracked noise floor.
        let p: Vec<f32> = y.iter().map(|c| c.norm_sqr()).collect();
        let w = ((0.2e-3 * self.fs_d) as usize).max(1);
        let mut cs = vec![0f64; p.len() + 1];
        for (k, v) in p.iter().enumerate() {
            cs[k + 1] = cs[k] + *v as f64;
        }
        let ps: Vec<f32> = (0..p.len())
            .map(|k| {
                let lo = k.saturating_sub(w / 2);
                let hi = (k + (w - 1) / 2 + 1).min(p.len());
                ((cs[hi] - cs[lo]) / w as f64) as f32
            })
            .collect();
        if ps.is_empty() {
            self.tail = y;
            return;
        }
        let floor = percentile(&ps, 20.0);
        let noise = match self.noise {
            None => floor,
            Some(n) => 0.9 * n + 0.1 * floor,
        };
        self.noise = Some(noise);
        let thr = noise * 30.0; // ~15 dB over the floor

        let mut keep_from = y.len().saturating_sub((0.002 * self.fs_d) as usize);
        let mut k = 0;
        while k < ps.len() {
            if ps[k] <= thr {
                k += 1;
                continue;
            }
            let a = k;
            while k < ps.len() && ps[k] > thr {
                k += 1;
            }
            if k == ps.len() {
                keep_from = keep_from.min(a); // still running at the end of the block
                break;
            }
            if (k - a) as f64 / self.fs_d < 1.5e-3 {
                continue;
            }
            let mean: f64 = ps[a..k].iter().map(|v| *v as f64).sum::<f64>() / (k - a) as f64;
            let snr = 10.0 * (mean / noise as f64).log10();
            let t = t_end - (y.len() - a) as f64 / self.fs_d;
            if let Some(pk) = self.burst(&y[a..k], t, snr) {
                on_packet(pk);
            }
        }
        // Never hold more than a second (a carrier that never stops).
        let cap = y.len().saturating_sub(self.fs_d as usize);
        keep_from = keep_from.max(cap).min(y.len().saturating_sub(1));
        self.tail = y.split_off(keep_from);
    }

    fn burst(&self, x: &[C], t: f64, snr: f64) -> Option<Packet> {
        let k = self.fs_d / (2.0 * PI);
        let fm: Vec<f32> = x
            .windows(2)
            .map(|w| {
                let (a, b) = (w[0], w[1]);
                let re = b.re * a.re + b.im * a.im;
                let im = b.im * a.re - b.re * a.im;
                (im.atan2(re) as f64 * k) as f32
            })
            .collect();
        if fm.len() < 40 {
            return None;
        }
        let hi = percentile(&fm, 95.0);
        let lo = percentile(&fm, 5.0);
        if hi - lo < 15e3 {
            return None;
        }
        let offset = (hi + lo) / 2.0;
        let bits = slice_bits(&fm, offset, self.fs_d / BITRATE);
        let i = bits.windows(SYNC.len()).position(|w| w == SYNC)?;
        let p = &bits[i + SYNC.len()..];
        let by: Vec<u8> = p
            .chunks_exact(8)
            .map(|c| c.iter().fold(0u8, |acc, b| (acc << 1) | (b - b'0')))
            .collect();
        let n = *by.first()? as usize;
        if by.len() < n + 3 || crc16(&by[..n + 1]) != u16::from_be_bytes([by[n + 1], by[n + 2]]) {
            return None;
        }
        Some(Packet {
            time: t,
            mhz: (CARRIER_HZ + offset as f64) / 1e6,
            snr_db: snr,
            payload: by[1..n + 1].to_vec(),
        })
    }
}

/// Bits as ASCII `0`/`1`, sampled mid-bit, re-aligned at every edge.
fn slice_bits(fm: &[f32], offset: f32, sp: f64) -> Vec<u8> {
    let b: Vec<bool> = fm.iter().map(|v| *v > offset).collect();
    let edges: Vec<usize> = (1..b.len()).filter(|&i| b[i] != b[i - 1]).collect();
    let mut out = Vec::new();
    let Some(&first) = edges.first() else { return out };
    let mut pos = first as f64 + sp / 2.0;
    let mut ei = 0;
    while pos < b.len() as f64 {
        while ei < edges.len() && (edges[ei] as f64) < pos - sp / 2.0 {
            ei += 1;
        }
        if ei < edges.len() && (edges[ei] as f64 - (pos - sp / 2.0)).abs() < sp / 3.0 {
            pos = edges[ei] as f64 + sp / 2.0;
        }
        if pos as usize >= b.len() {
            break;
        }
        out.push(if b[pos as usize] { b'1' } else { b'0' });
        pos += sp;
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn unhex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    #[test]
    fn crc_is_crc16_cms() {
        // CRC-16/CMS (poly 0x8005, init 0xFFFF, no reflection) check value.
        assert_eq!(crc16(b"123456789"), 0xAEE7);
    }

    #[test]
    fn parses_a_thermostat_frame() {
        let r = parse(&unhex("19001e2c11081a2b4002d43e00403f0c023c00483b02de5112"));
        assert_eq!(r.controller.as_deref(), Some("1e2c"));
        assert_eq!(r.thermostat.as_deref(), Some("1a2b"));
        assert_eq!(r.get("room_c"), Some(22.4));
        assert_eq!(r.get("setpoint_c"), Some(23.0));
        assert_eq!(r.get("eco_setback_c"), Some(4.0));
        assert_eq!(r.from(), From::Thermostat);
    }

    #[test]
    fn parses_a_controller_frame() {
        let r = parse(&unhex("19001e2c11081a2b2d7fff3d00400c002437019a3803b63b02de3c0048358000a819"));
        assert_eq!(r.get("min_setpoint_c"), Some(5.0));
        assert_eq!(r.get("max_setpoint_c"), Some(35.0));
        assert_eq!(r.get("setpoint_c"), Some(23.0));
        assert_eq!(r.from(), From::Controller);
    }
}
