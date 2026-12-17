//! What Techem meters send in the clear: the telegram with CI 0xA2 (Techem's own format).
//!
//! Read from telegrams of radio 4 water meters compared with their counters, not from a
//! specification. Water meters (device type 0x62 warm, 0x72 cold) send:
//!
//! | Bytes after CI | What |
//! | --- | --- |
//! | 0 | status (not understood yet) |
//! | 1-2 | the last billing date: day bits 0-4, month bits 5-8, year - 2000 bits 9-15 |
//! | 3-4 | the volume at that date, 0.1 m3 |
//! | 5-6 | the date of this reading: day bits 4-8, month bits 9-12 (no year) |
//! | 7-8 | the volume since the billing date, 0.1 m3 |
//! | 9.. | not understood yet (it looks like a history) |
//!
//! The counter is the two volumes added. A meter updates them once a day and repeats the same
//! telegram in between, so water used today shows tomorrow.
//!
//! Heat meters (0x43) send a telegram of the same kind that is not read yet.

use crate::Header;
use serde_json::{Map, Value};

pub const MANUFACTURER: &str = "TCH";
/// Techem's own telegram, sent unencrypted.
pub const CI: u8 = 0xA2;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    WarmWater,
    ColdWater,
    Heat,
}

impl Kind {
    pub fn from_type(device_type: u8) -> Option<Kind> {
        match device_type {
            0x62 => Some(Kind::WarmWater),
            0x72 => Some(Kind::ColdWater),
            0x43 => Some(Kind::Heat),
            _ => None,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Kind::WarmWater => "warm_water",
            Kind::ColdWater => "cold_water",
            Kind::Heat => "heat",
        }
    }
}

/// A date as Techem sends it; the date of a reading comes without a year.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Date {
    pub year: Option<u16>,
    pub month: u8,
    pub day: u8,
}

impl Date {
    /// ISO 8601: `2026-02-28`, or `--12-17` without a year.
    pub fn iso(&self) -> String {
        match self.year {
            Some(y) => format!("{y:04}-{:02}-{:02}", self.month, self.day),
            None => format!("--{:02}-{:02}", self.month, self.day),
        }
    }

    fn billing(v: u16) -> Date {
        Date { year: Some(2000 + (v >> 9)), month: (v >> 5 & 0xf) as u8, day: (v & 0x1f) as u8 }
    }

    fn reading(v: u16) -> Date {
        Date { year: None, month: (v >> 9 & 0xf) as u8, day: (v >> 4 & 0x1f) as u8 }
    }
}

/// A water meter's reading.
#[derive(Clone, Debug, PartialEq)]
pub struct Water {
    pub kind: Kind,
    pub billing_date: Date,
    /// The counter at the billing date, m3.
    pub at_billing_m3: f64,
    pub date: Date,
    /// Used since the billing date, m3.
    pub since_billing_m3: f64,
    pub status: u8,
}

impl Water {
    /// The counter, m3 (to 0.1 m3, as of [`Water::date`]).
    pub fn total_m3(&self) -> f64 {
        ((self.at_billing_m3 + self.since_billing_m3) * 10.0).round() / 10.0
    }

    pub fn to_json(&self, m: &mut Map<String, Value>) {
        m.insert("kind".into(), self.kind.as_str().into());
        m.insert("total_m3".into(), Value::from(self.total_m3()));
        m.insert("date".into(), self.date.iso().into());
        m.insert("billing_date".into(), self.billing_date.iso().into());
        m.insert("at_billing_m3".into(), Value::from(self.at_billing_m3));
        m.insert("since_billing_m3".into(), Value::from(self.since_billing_m3));
        m.insert("status".into(), format!("{:02x}", self.status).into());
    }
}

/// Reads a Techem telegram sent in the clear, if it is one this knows.
pub fn parse(h: &Header, payload: &[u8]) -> Option<Water> {
    if h.manufacturer != MANUFACTURER || h.ci != CI || payload.len() < 9 {
        return None;
    }
    let kind = Kind::from_type(h.device_type)?;
    if kind == Kind::Heat {
        return None;
    }
    let u = |i: usize| u16::from_le_bytes([payload[i], payload[i + 1]]);
    Some(Water {
        kind,
        status: payload[0],
        billing_date: Date::billing(u(1)),
        at_billing_m3: u(3) as f64 / 10.0,
        date: Date::reading(u(5)),
        since_billing_m3: u(7) as f64 / 10.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tests::{unhex, FRAME};

    #[test]
    fn reads_a_warm_water_meter() {
        let f = unhex(FRAME);
        let h = crate::header(&f).unwrap();
        let w = parse(&h, &f[11..]).unwrap();
        assert_eq!(w.kind, Kind::WarmWater);
        assert_eq!(w.billing_date.iso(), "2026-02-28");
        assert_eq!(w.at_billing_m3, 102.4);
        assert_eq!(w.date.iso(), "--12-17");
        assert_eq!(w.since_billing_m3, 12.8);
        assert_eq!(w.total_m3(), 115.2);
    }

    #[test]
    fn leaves_other_telegrams_alone() {
        let mut f = unhex(FRAME);
        f[10] = 0x7a;
        assert_eq!(parse(&crate::header(&f).unwrap(), &f[11..]), None);
    }
}
