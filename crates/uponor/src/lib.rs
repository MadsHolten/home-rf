//! Uponor Smatrix Wave underfloor-heating systems (T-166 thermostats and their controllers),
//! for home-rf.
//!
//! [`Decoder`] takes raw IQ as an RTL-SDR writes it (unsigned 8-bit, I then Q) and hands every
//! packet that passes its CRC to your callback. To share a dongle with other protocols, run a
//! [`home_rf_sdr::Channel`] with [`channel`] yourself and give its bursts to [`decode`].
//!
//! Radio: about 868.275 MHz, 2-FSK +/-20 kHz, 38.4 kbit/s, a 32-bit `1010` preamble, sync
//! `D391D391`, a length byte, the payload and CRC-16 (poly 0x8005, init 0xFFFF): the defaults
//! of a TI CC1101. Payload: a 5-byte header `19 00 <controller id> 11`, then records of a key
//! byte and a big-endian 16-bit value, then a checksum of the payload ([`checksum`]).
//! Temperatures are degrees Fahrenheit x 10.
//!
//! [`setpoint_frame`] makes the packet a thermostat sends when it is turned. Controllers take it
//! from another radio too, so only ever make one for a system of one's own.

use home_rf_sdr::{fsk, Burst, Channel, ChannelConfig};
use serde_json::{Map, Value};

pub use home_rf_sdr::hex;

/// The frequency the thermostats and controllers send on.
pub const CARRIER_HZ: f64 = 868.275e6;
pub const BITRATE: f64 = 38_400.0;
/// CC1101's default sync word, sent twice.
const SYNC: [u8; 4] = [0xD3, 0x91, 0xD3, 0x91];
/// Where to tune a dongle for Uponor alone: beside the carrier, off the dongle's DC spike.
pub const TUNE_HZ: f64 = 868.2e6;
/// The sample rate to read a dongle at for Uponor alone.
pub const SAMPLE_RATE: f64 = 1.024e6;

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
    /// The checksum at the end (hex), see [`checksum`].
    pub trailer: Option<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Field {
    Celsius(f64),
    Raw(u16),
    /// A yes or no read off a value's bits (`heat_demand`).
    Flag(bool),
}

impl Reading {
    pub fn get(&self, name: &str) -> Option<f64> {
        self.fields.iter().find_map(|(n, v)| match v {
            Field::Celsius(c) if n == name => Some(*c),
            _ => None,
        })
    }

    /// Whether the room calls for heat: bit `0x0040` of the controller's key `3d`. It goes on
    /// within about two seconds of the setpoint being turned above the room temperature, and
    /// off again when it is turned below. `None` in frames that do not carry `3d`.
    pub fn heat_demand(&self) -> Option<bool> {
        self.fields.iter().find_map(|(n, v)| match v {
            Field::Flag(b) if n == "heat_demand" => Some(*b),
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

/// The bit of key `3d` that says the room calls for heat.
pub const HEAT_DEMAND: u16 = 0x0040;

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
            // The other bits of `3d` are not known yet: the raw value is kept beside the flag.
            0x3d => {
                r.fields.push(("heat_demand".into(), Field::Flag(v & HEAT_DEMAND != 0)));
                r.fields.push(("k3d".into(), Field::Raw(v)));
            }
            _ => r.fields.push((format!("k{key:02x}"), Field::Raw(v))),
        }
        j += 3;
    }
    r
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
            Field::Flag(b) => Value::from(*b),
        };
        m.insert(n.clone(), v);
    }
    if let Some(t) = r.trailer {
        m.insert("trailer".into(), t.into());
    }
    m
}

/// The packet CRC: CRC-16/CMS (poly 0x8005, init 0xFFFF) over the length byte and payload.
pub fn crc16(data: &[u8]) -> u16 {
    home_rf_sdr::crc16(data, 0x8005, 0xFFFF)
}

/// The checksum a payload ends in, least significant byte first: CRC-16/MODBUS (poly 0x8005
/// reflected, init 0xFFFF) over the payload before it.
pub fn checksum(data: &[u8]) -> u16 {
    data.iter().fold(0xFFFF, |c, b| {
        (0..8).fold(c ^ *b as u16, |c, _| if c & 1 == 1 { c >> 1 ^ 0xA001 } else { c >> 1 })
    })
}

/// Whether a payload ends in its own [`checksum`].
pub fn checksum_ok(payload: &[u8]) -> bool {
    payload.len() > 2 && {
        let (body, end) = payload.split_at(payload.len() - 2);
        checksum(body).to_le_bytes() == end
    }
}

/// The setpoints a thermostat can be given, °C.
pub const SETPOINT_RANGE_C: (f64, f64) = (5.0, 35.0);

/// The payload a thermostat sends when it is turned to `setpoint_c`, made from the last one it
/// sent itself (`last`: its ids, room temperature and flags). `eco_setback_c` is what its
/// controller says ([`parse`]), used if `last` does not carry it.
///
/// The controller answers within about 0.2 s with the new setpoint; the thermostat is
/// told when it next sends, which it does every few minutes. Its display shows the room; press a
/// button on it to see the setpoint.
///
/// `None` if `last` is not a thermostat's own, with a good checksum, or the setpoint is outside
/// [`SETPOINT_RANGE_C`].
pub fn setpoint_frame(last: &[u8], eco_setback_c: f64, setpoint_c: f64) -> Option<Vec<u8>> {
    let r = parse(last);
    let (min, max) = SETPOINT_RANGE_C;
    let own = r.from() == From::Thermostat && last.get(5) == Some(&0x08) && checksum_ok(last);
    if !own || !(min..=max).contains(&setpoint_c) {
        return None;
    }
    let mut out = Vec::with_capacity(25);
    let mut eco = (eco_setback_c * 18.0).round() as u16;
    out.extend_from_slice(&last[..5]);
    for rec in last[5..last.len() - 2].chunks_exact(3) {
        match rec[0] {
            0x3b => {}
            0x3c => eco = u16::from_be_bytes([rec[1], rec[2]]),
            _ => out.extend_from_slice(rec),
        }
    }
    let mut add = |key: u8, v: u16| {
        out.push(key);
        out.extend(v.to_be_bytes());
    };
    add(0x3c, eco);
    add(0x3b, setpoint_raw(setpoint_c));
    let c = checksum(&out);
    out.extend(c.to_le_bytes());
    Some(out)
}

/// A setpoint as it is sent: degrees Fahrenheit x 10.
pub fn setpoint_raw(c: f64) -> u16 {
    (c * 18.0 + 320.0).round() as u16
}

/// The channel an Uponor system is heard on.
pub fn channel() -> ChannelConfig {
    ChannelConfig {
        center_hz: CARRIER_HZ,
        cutoff_hz: 60e3,
        min_rate_hz: 500e3,
        min_burst_s: 1.5e-3,
        threshold: 30.0,
    }
}

/// Decodes one burst from the Uponor [`channel`], if it is a packet with a good CRC.
pub fn decode(burst: &Burst) -> Option<Packet> {
    let d = fsk::demodulate(burst, 7.5e3)?;
    let bits = d.bits(BITRATE);
    let sync = fsk::pattern(&SYNC);
    let i = fsk::find(&bits, &sync)?;
    let by = fsk::bytes(&bits[i + sync.len()..]);
    let n = *by.first()? as usize;
    if by.len() < n + 3 || crc16(&by[..n + 1]) != u16::from_be_bytes([by[n + 1], by[n + 2]]) {
        return None;
    }
    Some(Packet {
        time: burst.time,
        mhz: d.carrier_hz(burst.center_hz) / 1e6,
        snr_db: burst.snr_db,
        payload: by[1..n + 1].to_vec(),
    })
}

/// A dongle for Uponor alone: raw IQ in, packets out.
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
    pub fn feed(&mut self, raw: &[u8], t_end: f64, on_packet: &mut dyn FnMut(Packet)) {
        let iq = home_rf_sdr::to_complex(raw);
        self.channel.feed(&iq, t_end, &mut |b| {
            if let Some(p) = decode(b) {
                on_packet(p)
            }
        });
    }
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
        assert_eq!(r.heat_demand(), Some(true));
        assert_eq!(r.from(), From::Controller);
    }

    /// A payload with the checksum that belongs to it.
    fn summed(body: &str) -> Vec<u8> {
        let mut b = unhex(body);
        b.extend(checksum(&b).to_le_bytes());
        b
    }

    #[test]
    fn checksum_is_crc16_modbus() {
        assert_eq!(checksum(b"123456789"), 0x4B37);
        assert!(checksum_ok(&summed("19001e2c11081a2b4002d43e00403f0c02")));
        assert!(!checksum_ok(&unhex("19001e2c11081a2b4002d43e00403f0c020000")));
    }

    #[test]
    fn makes_the_frame_a_turned_thermostat_sends() {
        let turned = summed("19001e2c11081a2b4002d43e00403f0c023c00483b02de");
        // From its short frame, and from one that carried another setpoint.
        let short = summed("19001e2c11081a2b4002d43e00403f0c02");
        assert_eq!(setpoint_frame(&short, 4.0, 23.0).as_ref(), Some(&turned));
        let other = summed("19001e2c11081a2b4002d43e00403f0c023c00483b02ba");
        assert_eq!(setpoint_frame(&other, 0.0, 23.0).as_ref(), Some(&turned));
        assert_eq!(parse(&turned).get("setpoint_c"), Some(23.0));
    }

    #[test]
    fn makes_no_frame_from_anything_else() {
        let own = summed("19001e2c11081a2b4002d43e00403f0c02");
        for bad in [4.9, 35.1, f64::NAN] {
            assert_eq!(setpoint_frame(&own, 4.0, bad), None);
        }
        let controller = summed("19001e2c11081a2b2d7fff3d00400c002437019a3803b63b02de3c0048358000");
        assert_eq!(setpoint_frame(&controller, 4.0, 21.0), None);
        // Another kind of device, and a bad checksum.
        assert_eq!(setpoint_frame(&summed("19001e2c110a79de4002d43e00403f0c02"), 4.0, 21.0), None);
        let mut broken = own.clone();
        broken[9] ^= 1;
        assert_eq!(setpoint_frame(&broken, 4.0, 21.0), None);
    }

    #[test]
    fn reads_the_heat_demand() {
        // The same controller frame with `3d` = 0000: the room does not call for heat.
        let r = parse(&unhex("19001e2c11081a2b2d7fff3d00000c002437019a3803b63b02de3c0048358000a819"));
        assert_eq!(r.heat_demand(), Some(false));
        // A thermostat's own frame does not carry it.
        let t = parse(&unhex("19001e2c11081a2b4002d43e00403f0c023c00483b02de5112"));
        assert_eq!(t.heat_demand(), None);
    }
}
