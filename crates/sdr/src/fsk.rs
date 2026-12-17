//! 2-FSK: a burst's frequency over time, its two levels, and its bits.

use crate::{Burst, C};
use std::f64::consts::PI;

/// The value at percentile `q` (0..100) of `v`, by linear interpolation (as numpy does).
pub fn percentile(v: &[f32], q: f64) -> f32 {
    let mut s = v.to_vec();
    s.sort_unstable_by(|a, b| a.total_cmp(b));
    let pos = q / 100.0 * (s.len() - 1) as f64;
    let lo = pos.floor() as usize;
    let hi = pos.ceil() as usize;
    let f = (pos - lo as f64) as f32;
    s[lo] + (s[hi] - s[lo]) * f
}

/// The instantaneous frequency of each step, Hz from the channel's centre.
pub fn discriminate(samples: &[C], sample_rate: f64) -> Vec<f32> {
    let k = sample_rate / (2.0 * PI);
    samples
        .windows(2)
        .map(|w| {
            let (a, b) = (w[0], w[1]);
            let re = b.re * a.re + b.im * a.im;
            let im = b.im * a.re - b.re * a.im;
            (im.atan2(re) as f64 * k) as f32
        })
        .collect()
}

/// A burst demodulated: its frequency track and where its two tones sit.
pub struct Demodulated {
    /// Hz from the channel's centre, per sample.
    pub fm: Vec<f32>,
    /// The middle between the two tones, Hz from the centre: the carrier's offset.
    pub offset: f32,
    /// Half the distance between the tones, Hz.
    pub deviation: f32,
    pub sample_rate: f64,
}

impl Demodulated {
    /// The carrier frequency, Hz.
    pub fn carrier_hz(&self, center_hz: f64) -> f64 {
        center_hz + self.offset as f64
    }

    /// The bits at `bitrate` (see [`slice`]).
    pub fn bits(&self, bitrate: f64) -> Vec<u8> {
        slice(&self.fm, self.offset, self.sample_rate / bitrate)
    }
}

/// Demodulates a burst, if it looks like 2-FSK with at least `min_deviation` Hz either side.
pub fn demodulate(burst: &Burst, min_deviation: f32) -> Option<Demodulated> {
    let fm = discriminate(burst.samples, burst.sample_rate);
    if fm.len() < 40 {
        return None;
    }
    let hi = percentile(&fm, 95.0);
    let lo = percentile(&fm, 5.0);
    if (hi - lo) / 2.0 < min_deviation {
        return None;
    }
    Some(Demodulated {
        fm,
        offset: (hi + lo) / 2.0,
        deviation: (hi - lo) / 2.0,
        sample_rate: burst.sample_rate,
    })
}

/// Bits (each 0 or 1), sampled mid-bit, re-aligned at every edge: above `offset` is 1.
pub fn slice(fm: &[f32], offset: f32, samples_per_bit: f64) -> Vec<u8> {
    let sp = samples_per_bit;
    let b: Vec<bool> = fm.iter().map(|v| *v > offset).collect();
    let edges: Vec<usize> = (1..b.len()).filter(|&i| b[i] != b[i - 1]).collect();
    let mut out = Vec::new();
    let Some(&first) = edges.first() else {
        return out;
    };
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
        out.push(b[pos as usize] as u8);
        pos += sp;
    }
    out
}

/// A pattern of bits (MSB first) from bytes.
pub fn pattern(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|b| (0..8).rev().map(move |i| (b >> i) & 1))
        .collect()
}

/// Where `pattern` first occurs in `bits`.
pub fn find(bits: &[u8], pattern: &[u8]) -> Option<usize> {
    bits.windows(pattern.len()).position(|w| w == pattern)
}

/// Bits to bytes, MSB first; a last partial byte is dropped.
pub fn bytes(bits: &[u8]) -> Vec<u8> {
    bits.chunks_exact(8)
        .map(|c| c.iter().fold(0u8, |acc, b| (acc << 1) | b))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bits_and_bytes() {
        let p = pattern(&[0xD3, 0x91]);
        assert_eq!(p.len(), 16);
        assert_eq!(bytes(&p), vec![0xD3, 0x91]);
        let mut bits = vec![1, 0, 1, 0];
        bits.extend(&p);
        assert_eq!(find(&bits, &p), Some(4));
    }

    #[test]
    fn slices_a_clean_square_wave() {
        // 10 samples per bit: 1 0 1 1 0 0 1.
        let want = [1u8, 0, 1, 1, 0, 0, 1];
        let fm: Vec<f32> = want
            .iter()
            .flat_map(|b| std::iter::repeat(if *b == 1 { 20e3 } else { -20e3 }).take(10))
            .collect();
        // Slicing starts at the first edge.
        assert_eq!(slice(&fm, 0.0, 10.0), want[1..].to_vec());
    }
}
