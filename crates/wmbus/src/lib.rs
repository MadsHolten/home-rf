//! Wireless M-Bus (EN 13757-4), modes T1 and C1, for home-rf. Receive only.
//!
//! [`Decoder`] takes raw IQ as an RTL-SDR writes it (unsigned 8-bit, I then Q) and hands every
//! telegram whose CRCs pass to your callback. To share a dongle with other protocols, run a
//! [`home_rf_sdr::Channel`] with [`channel`] yourself and give its bursts to [`decode`].
//!
//! Radio: 868.95 MHz, 2-FSK, 100 kchip/s. Mode T sends each byte as two 3-of-6 codes (12
//! chips) after the sync `0000111101`; mode C sends plain bytes after the sync `0x543D`
//! followed by `0x54CD` (frame format A) or `0x543D` (frame format B).
//!
//! Link layer: `L C M M A A A A V T CI ...`. L counts the bytes after it, without the CRCs.
//! Format A has a CRC after the first 10 bytes and after every 16 bytes from then on; format
//! B has one CRC over everything up to 125 bytes (and a second over the rest). The CRC is
//! 0x3D65 from 0, inverted. [`Telegram::frame`] holds the frame with its CRCs removed.
//!
//! Many meters encrypt their data (OMS, CI 0x7A/0x72 with a security mode in the header);
//! those are passed on as they are. [`techem`] reads what Techem meters send in the clear.

use home_rf_sdr::{fsk, Burst, Channel, ChannelConfig};
use serde_json::{Map, Value};

pub mod techem;

pub use home_rf_sdr::hex;

/// The frequency meters send on in modes T1 and C1.
pub const CARRIER_HZ: f64 = 868.95e6;
pub const CHIP_RATE: f64 = 100_000.0;
/// Where to tune a dongle for wM-Bus alone: beside the carrier, off the dongle's DC spike.
pub const TUNE_HZ: f64 = 868.7e6;
/// The sample rate to read a dongle at for wM-Bus alone.
pub const SAMPLE_RATE: f64 = 1.024e6;

/// Mode T's sync, after the `0101...` preamble. Mode C's sync ends in it too.
const SYNC: [u8; 10] = [0, 0, 0, 0, 1, 1, 1, 1, 0, 1];
/// What follows [`SYNC`] in mode C: frame format A or B.
const C_FORMAT_A: [u8; 2] = [0x54, 0xCD];
const C_FORMAT_B: [u8; 2] = [0x54, 0x3D];

/// The 3-of-6 code of each nibble (EN 13757-4, mode T).
const CODES: [u8; 16] = [
    0x16, 0x0D, 0x0E, 0x0B, 0x1C, 0x19, 0x1A, 0x13, 0x2C, 0x25, 0x26, 0x23, 0x34, 0x31, 0x32, 0x29,
];

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    T,
    C,
}

impl Mode {
    pub fn as_str(self) -> &'static str {
        match self {
            Mode::T => "T",
            Mode::C => "C",
        }
    }
}

/// A telegram that passed its CRCs.
#[derive(Clone, Debug)]
pub struct Telegram {
    /// Unix time in seconds at the start of the burst.
    pub time: f64,
    /// Measured carrier frequency in MHz.
    pub mhz: f64,
    /// Burst power over the noise floor in dB.
    pub snr_db: f64,
    pub mode: Mode,
    /// From the L field to the end, without the CRCs.
    pub frame: Vec<u8>,
}

/// The link-layer header.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Header {
    /// Three letters (the FLAG code), e.g. `TCH`.
    pub manufacturer: String,
    /// The meter's id, 8 digits as it is printed (BCD, sent least significant byte first).
    pub id: String,
    pub version: u8,
    pub device_type: u8,
    /// The control information field: what kind of application data follows.
    pub ci: u8,
}

impl Telegram {
    pub fn header(&self) -> Option<Header> {
        header(&self.frame)
    }

    /// The application data after the CI field.
    pub fn payload(&self) -> &[u8] {
        self.frame.get(11..).unwrap_or(&[])
    }
}

/// The header of a frame (starting at the L field, CRCs removed).
pub fn header(f: &[u8]) -> Option<Header> {
    if f.len() < 11 {
        return None;
    }
    let m = u16::from_le_bytes([f[2], f[3]]);
    let letter = |v: u16| char::from(b'@' + (v & 0x1f) as u8);
    Some(Header {
        manufacturer: [letter(m >> 10), letter(m >> 5), letter(m)].iter().collect(),
        id: f[4..8].iter().rev().map(|b| format!("{b:02x}")).collect(),
        version: f[8],
        device_type: f[9],
        ci: f[10],
    })
}

/// The EN 13757-4 CRC: 0x3D65 from 0, inverted.
pub fn crc(data: &[u8]) -> u16 {
    !home_rf_sdr::crc16(data, 0x3D65, 0)
}

fn crc_ok(data: &[u8], c: &[u8]) -> bool {
    c.len() == 2 && crc(data) == u16::from_be_bytes([c[0], c[1]])
}

/// Frame format A from its raw bytes (starting at L): the frame without its CRCs, if they pass.
pub fn deblock_a(raw: &[u8]) -> Option<Vec<u8>> {
    let total = *raw.first()? as usize + 1;
    if total < 12 {
        return None;
    }
    let mut out = Vec::with_capacity(total);
    let mut pos = 0;
    while out.len() < total {
        let n = if out.is_empty() { 10 } else { 16.min(total - out.len()) };
        let block = raw.get(pos..pos + n)?;
        if !crc_ok(block, raw.get(pos + n..pos + n + 2)?) {
            return None;
        }
        out.extend_from_slice(block);
        pos += n + 2;
    }
    Some(out)
}

/// Frame format B from its raw bytes (starting at L; L counts the CRCs): the frame without
/// its CRCs, if they pass. Its L is rewritten to count without them, as in format A.
pub fn deblock_b(raw: &[u8]) -> Option<Vec<u8>> {
    let total = *raw.first()? as usize + 1;
    if total < 14 {
        return None;
    }
    let raw = raw.get(..total)?;
    let mut out = if total <= 127 {
        let (d, c) = raw.split_at(total - 2);
        crc_ok(d, c).then(|| d.to_vec())?
    } else {
        let (d2, c2) = (&raw[..125], &raw[125..127]);
        let (d3, c3) = raw[127..].split_at(total - 127 - 2);
        if !crc_ok(d2, c2) || !crc_ok(d3, c3) {
            return None;
        }
        [d2, d3].concat()
    };
    out[0] = (out.len() - 1) as u8;
    Some(out)
}

/// Bytes as mode T chips: each nibble, high first, as its 3-of-6 code, MSB first.
pub fn encode_3of6(bytes: &[u8]) -> Vec<u8> {
    bytes
        .iter()
        .flat_map(|b| [b >> 4, b & 0xf])
        .flat_map(|n| (0..6).rev().map(move |i| (CODES[n as usize] >> i) & 1))
        .collect()
}

/// Mode T chips back to bytes, up to the first chip group that is not a 3-of-6 code.
pub fn decode_3of6(chips: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    for pair in chips.chunks_exact(12) {
        let nib = |c: &[u8]| {
            let v = c.iter().fold(0u8, |a, b| (a << 1) | b);
            CODES.iter().position(|&x| x == v).map(|n| n as u8)
        };
        match (nib(&pair[..6]), nib(&pair[6..])) {
            (Some(h), Some(l)) => out.push(h << 4 | l),
            _ => break,
        }
    }
    out
}

/// Finds a frame in a burst's chips: mode T or C, format A or B.
pub fn frame_from_chips(chips: &[u8]) -> Option<(Mode, Vec<u8>)> {
    let mut from = 0;
    while let Some(i) = fsk::find(&chips[from..], &SYNC) {
        let s = from + i + SYNC.len();
        from += i + 1;
        let Some(next) = chips.get(s..s + 16) else { break };
        let next = fsk::bytes(next);
        if next == C_FORMAT_A || next == C_FORMAT_B {
            let raw = fsk::bytes(&chips[s + 16..]);
            let f = if next == C_FORMAT_A { deblock_a(&raw) } else { deblock_b(&raw) };
            if let Some(f) = f {
                return Some((Mode::C, f));
            }
        }
        if let Some(f) = deblock_a(&decode_3of6(&chips[s..])) {
            return Some((Mode::T, f));
        }
    }
    None
}

/// What a radio chip has handed over so far of what follows the sync word ([`from_sync`]).
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Reading {
    /// So far so good, and more is to come.
    More,
    /// Not a telegram: noise that looked like the sync word.
    Noise,
    /// A telegram, but damaged on the way.
    Damaged,
    /// The whole of it: the frame without its CRCs, which passed.
    Whole(Mode, Vec<u8>),
}

/// The sync word for a radio chip that finds it itself, such as a CC1101: mode C's, and the end
/// of mode T's preamble and sync.
pub const SYNC_WORD: [u8; 2] = [0x54, 0x3D];

/// Reads the bytes a radio chip took in after [`SYNC_WORD`], as they come. Noise is told apart
/// after the first 12 bytes of a telegram at the latest, by the CRC they end in.
pub fn from_sync(raw: &[u8]) -> Reading {
    if raw.len() < 2 {
        return Reading::More;
    }
    if raw[..2] == C_FORMAT_B {
        let b = &raw[2..];
        return match b.first() {
            None => Reading::More,
            Some(&l) if l < 13 => Reading::Noise,
            Some(&l) if b.len() < l as usize + 1 => Reading::More,
            Some(_) => deblock_b(b).map_or(Reading::Damaged, |f| Reading::Whole(Mode::C, f)),
        };
    }
    let c = raw[..2] == C_FORMAT_A;
    let (mode, b, broken) = if c {
        (Mode::C, raw[2..].to_vec(), false)
    } else {
        let chips = fsk::pattern(raw);
        let b = decode_3of6(&chips);
        let broken = b.len() < chips.len() / 12;
        (Mode::T, b, broken)
    };
    if b.len() < 12 {
        return if broken { Reading::Noise } else { Reading::More };
    }
    if b[0] < 11 || !crc_ok(&b[..10], &b[10..12]) {
        return Reading::Noise;
    }
    let n = b[0] as usize + 1;
    if b.len() < n + 2 * (1 + (n - 10).div_ceil(16)) {
        return if broken { Reading::Damaged } else { Reading::More };
    }
    deblock_a(&b).map_or(Reading::Damaged, |f| Reading::Whole(mode, f))
}

/// The channel wM-Bus T1 and C1 meters are heard on.
pub fn channel() -> ChannelConfig {
    ChannelConfig {
        center_hz: CARRIER_HZ,
        cutoff_hz: 110e3,
        min_rate_hz: 500e3,
        min_burst_s: 2e-3,
        threshold: 20.0,
    }
}

/// Decodes one burst from the wM-Bus [`channel`], if it holds a telegram with good CRCs.
pub fn decode(burst: &Burst) -> Option<Telegram> {
    let d = fsk::demodulate(burst, 20e3)?;
    let chips = d.bits(CHIP_RATE);
    // Which tone is a 1 is not the same for every meter's radio: try both.
    let inverted: Vec<u8> = chips.iter().map(|c| 1 - c).collect();
    let (mode, frame) = frame_from_chips(&chips).or_else(|| frame_from_chips(&inverted))?;
    Some(Telegram {
        time: burst.time,
        mhz: d.carrier_hz(burst.center_hz) / 1e6,
        snr_db: burst.snr_db,
        mode,
        frame,
    })
}

fn round(x: f64, places: i32) -> f64 {
    let k = 10f64.powi(places);
    (x * k).round() / k
}

/// A telegram as one JSON object (the log format): the header, what is read in the clear,
/// and the frame as hex.
pub fn to_json(t: &Telegram, time_iso: &str) -> Map<String, Value> {
    let mut m = Map::new();
    m.insert("time".into(), time_iso.into());
    m.insert("mhz".into(), Value::from(round(t.mhz, 4)));
    m.insert("snr_db".into(), Value::from(round(t.snr_db, 1)));
    m.insert("mode".into(), t.mode.as_str().into());
    if let Some(h) = t.header() {
        m.insert("manufacturer".into(), h.manufacturer.clone().into());
        m.insert("id".into(), h.id.clone().into());
        m.insert("version".into(), format!("{:02x}", h.version).into());
        m.insert("type".into(), format!("{:02x}", h.device_type).into());
        m.insert("ci".into(), format!("{:02x}", h.ci).into());
        if let Some(r) = techem::parse(&h, t.payload()) {
            r.to_json(&mut m);
        }
    }
    m.insert("raw".into(), hex(&t.frame).into());
    m
}

/// A dongle for wM-Bus alone: raw IQ in, telegrams out.
pub struct Decoder {
    channel: Channel,
}

impl Decoder {
    /// `tuned_hz` and `sample_rate`: what the dongle is set to ([`TUNE_HZ`], [`SAMPLE_RATE`]).
    pub fn new(tuned_hz: f64, sample_rate: f64) -> Self {
        Decoder {
            channel: Channel::new(tuned_hz, sample_rate, channel()),
        }
    }

    /// Feeds raw IQ bytes; `t_end` is the Unix time of the last sample.
    pub fn feed(&mut self, raw: &[u8], t_end: f64, on_telegram: &mut dyn FnMut(Telegram)) {
        let iq = home_rf_sdr::to_complex(raw);
        self.channel.feed(&iq, t_end, &mut |b| {
            if let Some(t) = decode(b) {
                on_telegram(t)
            }
        });
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;

    pub fn unhex(s: &str) -> Vec<u8> {
        (0..s.len()).step_by(2).map(|i| u8::from_str_radix(&s[i..i + 2], 16).unwrap()).collect()
    }

    /// A frame (L counting without CRCs) with format A's block CRCs put in.
    fn block_a(frame: &[u8]) -> Vec<u8> {
        let mut out = Vec::new();
        let (first, rest) = frame.split_at(10);
        for b in std::iter::once(first).chain(rest.chunks(16)) {
            out.extend_from_slice(b);
            out.extend_from_slice(&crc(b).to_be_bytes());
        }
        out
    }

    /// A made-up Techem warm-water telegram (id 12345678), as mode T sends it in the clear.
    pub const FRAME: &str = "1d446850785634129562a2065c3400041019800000000000000000000000";

    fn frame() -> Vec<u8> {
        let mut f = unhex(FRAME);
        f[0] = (f.len() - 1) as u8;
        f
    }

    #[test]
    fn crc_is_en13757() {
        // CRC-16/EN-13757 check value.
        assert_eq!(crc(b"123456789"), 0xC2B7);
    }

    #[test]
    fn reads_the_header() {
        let h = header(&frame()).unwrap();
        assert_eq!(h.manufacturer, "TCH");
        assert_eq!(h.id, "12345678");
        assert_eq!((h.version, h.device_type, h.ci), (0x95, 0x62, 0xa2));
    }

    #[test]
    fn three_of_six_round_trips() {
        let b: Vec<u8> = (0..=255).collect();
        let chips = encode_3of6(&b);
        assert_eq!(chips.len(), 256 * 12);
        assert!(chips.chunks(6).all(|c| c.iter().sum::<u8>() == 3));
        assert_eq!(decode_3of6(&chips), b);
    }

    #[test]
    fn format_a_blocks_come_off_and_a_bad_crc_is_refused() {
        let f = frame();
        let mut raw = block_a(&f);
        assert_eq!(deblock_a(&raw), Some(f.clone()));
        raw[20] ^= 1;
        assert_eq!(deblock_a(&raw), None);
    }

    #[test]
    fn format_b_has_one_crc() {
        let mut f = frame();
        f[0] = (f.len() + 1) as u8; // format B's L counts its CRC
        let mut raw = f.clone();
        raw.extend_from_slice(&crc(&f).to_be_bytes());
        let mut want = f;
        want[0] = (want.len() - 1) as u8;
        assert_eq!(deblock_b(&raw), Some(want));
    }

    #[test]
    fn finds_a_mode_t_frame_in_chips() {
        let f = frame();
        let mut chips: Vec<u8> = [0, 1].repeat(20);
        chips.extend_from_slice(&SYNC);
        chips.extend(encode_3of6(&block_a(&f)));
        chips.extend_from_slice(&[1, 0, 1]);
        assert_eq!(frame_from_chips(&chips), Some((Mode::T, f)));
    }

    /// Reads `raw` a byte at a time: how many it took, and what came of it.
    fn read(raw: &[u8]) -> (usize, Reading) {
        (0..=raw.len())
            .map(|n| (n, from_sync(&raw[..n])))
            .find(|(_, r)| *r != Reading::More)
            .unwrap_or((raw.len(), Reading::More))
    }

    #[test]
    fn reads_a_telegram_as_it_comes() {
        let f = frame();
        let a = block_a(&f);
        // Mode T: the chips packed into bytes, and noise after them.
        let mut chips = encode_3of6(&a);
        chips.resize(chips.len().div_ceil(8) * 8, 0);
        let mut t = fsk::bytes(&chips);
        let whole = t.len();
        t.extend([0x55; 20]);
        assert_eq!(read(&t), (whole, Reading::Whole(Mode::T, f.clone())));
        // Mode C, format A.
        let mut c = [&C_FORMAT_A[..], &a].concat();
        let whole = c.len();
        c.extend([0xFF; 20]);
        assert_eq!(read(&c), (whole, Reading::Whole(Mode::C, f.clone())));
        // Format B, whose L counts its CRC.
        let mut b = f.clone();
        b[0] = (b.len() + 1) as u8;
        let crc = crc(&b).to_be_bytes();
        let b = [&C_FORMAT_B[..], &b, &crc].concat();
        assert_eq!(read(&b), (b.len(), Reading::Whole(Mode::C, f)));
    }

    #[test]
    fn tells_noise_from_a_damaged_telegram() {
        let a = block_a(&frame());
        assert_eq!(read(&[0x00; 30]).1, Reading::Noise);
        assert_eq!(read(&[0xA7; 30]).1, Reading::Noise);
        let c = |i: usize| {
            let mut c = [&C_FORMAT_A[..], &a].concat();
            c[i] ^= 1;
            read(&c)
        };
        assert_eq!(c(5), (14, Reading::Noise));
        assert_eq!(c(25).1, Reading::Damaged);
        // A chip group that is no code, after the header.
        let mut chips = encode_3of6(&a);
        chips[12 * 15..12 * 16].fill(1);
        chips.resize(chips.len().div_ceil(8) * 8, 0);
        assert_eq!(read(&fsk::bytes(&chips)).1, Reading::Damaged);
    }

    #[test]
    fn finds_a_mode_c_frame_in_chips() {
        let f = frame();
        let mut chips: Vec<u8> = [0, 1].repeat(16);
        chips.extend(fsk::pattern(&[0x54, 0x3D, 0x54, 0xCD]));
        chips.extend(fsk::pattern(&block_a(&f)));
        assert_eq!(frame_from_chips(&chips), Some((Mode::C, f)));
    }
}
