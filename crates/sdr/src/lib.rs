//! The radio part of home-rf, the same for every protocol.
//!
//! Raw IQ from an RTL-SDR (unsigned 8-bit, I then Q) is turned into complex samples once
//! ([`to_complex`]) and fed to one [`Channel`] per protocol. A channel mixes its frequency down
//! to 0 Hz, low-pass filters and decimates, and finds bursts: stretches clearly over the noise
//! floor. Each [`Burst`] goes to the protocol, which demodulates it with [`fsk`] and checks its
//! own framing. One dongle can serve several channels if they fit in its sample rate.

use std::f64::consts::PI;

pub mod fsk;

/// A complex sample.
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct C {
    pub re: f32,
    pub im: f32,
}

impl C {
    pub fn norm_sqr(self) -> f32 {
        self.re * self.re + self.im * self.im
    }
}

/// RTL-SDR bytes to complex samples (an odd last byte is dropped).
pub fn to_complex(raw: &[u8]) -> Vec<C> {
    raw.chunks_exact(2)
        .map(|iq| C {
            re: iq[0] as f32 - 127.4,
            im: iq[1] as f32 - 127.4,
        })
        .collect()
}

/// What a channel listens to.
#[derive(Clone, Copy, Debug)]
pub struct ChannelConfig {
    /// The frequency the protocol sends on, Hz.
    pub center_hz: f64,
    /// The low-pass filter's cutoff, Hz either side of the centre.
    pub cutoff_hz: f64,
    /// The sample rate to decimate to, at least: the largest whole divisor of the input rate
    /// that stays at or above it is used.
    pub min_rate_hz: f64,
    /// Bursts shorter than this are ignored, s.
    pub min_burst_s: f64,
    /// How far over the noise floor a burst must be (power ratio; 30 is about 15 dB).
    pub threshold: f32,
}

/// A burst found on a channel: its samples at the channel's (decimated) rate, mixed to 0 Hz.
#[derive(Debug)]
pub struct Burst<'a> {
    /// Unix time in seconds at its start.
    pub time: f64,
    pub samples: &'a [C],
    pub sample_rate: f64,
    /// Its mean power over the noise floor, dB.
    pub snr_db: f64,
    /// The channel's centre, Hz: a demodulator's frequency offset is relative to it.
    pub center_hz: f64,
}

/// One frequency band, followed over a stream of samples.
pub struct Channel {
    cfg: ChannelConfig,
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

impl Channel {
    /// `tuned_hz` and `sample_rate`: what the dongle is set to.
    pub fn new(tuned_hz: f64, sample_rate: f64, cfg: ChannelConfig) -> Self {
        let dec = ((sample_rate / cfg.min_rate_hz).floor() as usize).max(1);
        let taps = lowpass_taps(cfg.cutoff_hz, sample_rate, 63);
        Channel {
            cfg,
            fs_d: sample_rate / dec as f64,
            dec,
            next: taps.len() - 1,
            taps,
            phase: 0.0,
            dphase: -2.0 * PI * (cfg.center_hz - tuned_hz) / sample_rate,
            hist: Vec::new(),
            tail: Vec::new(),
            noise: None,
        }
    }

    /// The channel's sample rate after decimation.
    pub fn sample_rate(&self) -> f64 {
        self.fs_d
    }

    /// Feeds samples; `t_end` is the Unix time of the last one. Every burst that has ended is
    /// handed to `on_burst`; one still going is kept for the next call.
    pub fn feed(&mut self, iq: &[C], t_end: f64, on_burst: &mut dyn FnMut(&Burst)) {
        // Mix the centre down to 0 Hz with a rotating phasor (re-anchored each call, so its
        // rounding never builds up).
        self.hist.reserve(iq.len());
        let (s0, c0) = self.phase.sin_cos();
        let (sd, cd) = self.dphase.sin_cos();
        let (mut c, mut s) = (c0, s0);
        for x in iq {
            let (cf, sf) = (c as f32, s as f32);
            self.hist.push(C {
                re: x.re * cf - x.im * sf,
                im: x.re * sf + x.im * cf,
            });
            (c, s) = (c * cd - s * sd, s * cd + c * sd);
        }
        self.phase = (self.phase + self.dphase * iq.len() as f64) % (2.0 * PI);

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
        let floor = fsk::percentile(&ps, 20.0);
        let noise = match self.noise {
            None => floor,
            Some(n) => 0.9 * n + 0.1 * floor,
        };
        self.noise = Some(noise);
        let thr = noise * self.cfg.threshold;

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
                keep_from = keep_from.min(a); // still going at the end of the block
                break;
            }
            if ((k - a) as f64 / self.fs_d) < self.cfg.min_burst_s {
                continue;
            }
            let mean: f64 = ps[a..k].iter().map(|v| *v as f64).sum::<f64>() / (k - a) as f64;
            on_burst(&Burst {
                time: t_end - (y.len() - a) as f64 / self.fs_d,
                samples: &y[a..k],
                sample_rate: self.fs_d,
                snr_db: 10.0 * (mean / noise as f64).log10(),
                center_hz: self.cfg.center_hz,
            });
        }
        // Never hold more than a second (a carrier that never stops).
        let cap = y.len().saturating_sub(self.fs_d as usize);
        keep_from = keep_from.max(cap).min(y.len().saturating_sub(1));
        self.tail = y.split_off(keep_from);
    }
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

/// CRC-16, MSB first, no reflection, no final XOR (CRC-16/CMS with 0x8005 and 0xFFFF;
/// wM-Bus's EN 13757 CRC is 0x3D65 from 0 with the result inverted).
pub fn crc16(data: &[u8], poly: u16, init: u16) -> u16 {
    let mut crc = init;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ poly } else { crc << 1 };
        }
    }
    crc
}

/// Bytes as lower-case hex.
pub fn hex(b: &[u8]) -> String {
    b.iter().map(|x| format!("{x:02x}")).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc16_check_values() {
        assert_eq!(crc16(b"123456789", 0x8005, 0xFFFF), 0xAEE7); // CRC-16/CMS
        assert_eq!(!crc16(b"123456789", 0x3D65, 0x0000), 0xC2B7); // CRC-16/EN-13757
    }

    #[test]
    fn finds_a_tone_burst() {
        // 1 Msps, a 5 ms tone 100 kHz above the tuning, in a little noise.
        let fs = 1.0e6;
        let mut raw = Vec::new();
        let mut seed = 1u32;
        for i in 0..250_000usize {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            let noise = ((seed >> 24) as f32 - 128.0) / 64.0;
            let on = (100_000..105_000).contains(&i);
            let ph = 2.0 * std::f64::consts::PI * 100e3 * i as f64 / fs;
            let (re, im) = if on { (40.0 * ph.cos() as f32, 40.0 * ph.sin() as f32) } else { (0.0, 0.0) };
            raw.push((127.4 + re + noise).clamp(0.0, 255.0) as u8);
            raw.push((127.4 + im + noise).clamp(0.0, 255.0) as u8);
        }
        let mut ch = Channel::new(
            868.0e6,
            fs,
            ChannelConfig {
                center_hz: 868.1e6,
                cutoff_hz: 60e3,
                min_rate_hz: 500e3,
                min_burst_s: 1.5e-3,
                threshold: 30.0,
            },
        );
        let mut found = Vec::new();
        ch.feed(&to_complex(&raw), 0.25, &mut |b| found.push((b.time, b.samples.len())));
        assert_eq!(found.len(), 1, "{found:?}");
        let (t, n) = found[0];
        assert!((t - 0.1).abs() < 0.001, "starts at 100 ms: {t}");
        assert!((n as f64 / ch.sample_rate() - 0.005).abs() < 0.001, "lasts 5 ms");
    }
}
