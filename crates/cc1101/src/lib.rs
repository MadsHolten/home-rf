//! A TI CC1101 radio module on SPI as a receiver for home-rf, in place of (or beside) an RTL-SDR.
//! It sends only when told to ([`Receiver::send`]), never by itself.
//!
//! The chip finds the sync word and slices the bits itself, so the computer has next to nothing
//! to do. The price is that it hears one protocol at a time ([`Profile`]).
//!
//! Cheap modules have crystals tens of kHz off at 868 MHz, more than a receiver of the right
//! bandwidth tolerates. [`Tracker`] finds a module's own offset: the receiver starts out wide,
//! and tunes in and narrows once a few packets have said where they came in.
//!
//! [`Receiver::poll`] is called every [`Receiver::poll_every`]. No interrupt pin is needed. An
//! Uponor packet waits in the chip's FIFO until it is read. A meter's telegram is longer than the
//! FIFO, so it is read while it comes in, and `poll` takes as long as the rest of it (at most
//! about 40 ms).

use std::collections::VecDeque;
use std::io;
use std::time::Duration;

#[cfg(target_os = "linux")]
mod spidev;
#[cfg(target_os = "linux")]
pub use spidev::Spidev;

/// Full-duplex SPI (mode 0, MSB first) with chip select held low for the whole transfer.
pub trait Spi {
    /// Sends `buf` and replaces it with what came back.
    fn transfer(&mut self, buf: &mut [u8]) -> io::Result<()>;
}

/// The crystal on every common CC1101 module.
const XTAL_HZ: f64 = 26e6;

/// How the packets of a protocol are framed.
#[derive(Clone, Copy, Debug)]
pub enum Framing {
    /// As the CC1101 does it: the sync word twice, a length byte, the payload, and a CRC-16/CMS
    /// over both. Longer packets than `max_len` are ignored; it is at most 61, so that a packet
    /// fits in the FIFO.
    Packet { max_len: u8 },
    /// The sync word once, and then whatever the protocol says: `read` is given the bytes so far,
    /// as they come in.
    Stream { read: fn(&[u8]) -> Taken },
}

/// What [`Framing::Stream`]'s `read` makes of the bytes so far.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Taken {
    More,
    /// Not a packet: noise that looked like the sync word.
    Noise,
    /// A packet, but damaged.
    Damaged,
    /// A whole one, its checks passed.
    Whole,
}

/// What to listen for: a 2-FSK protocol.
#[derive(Clone, Copy, Debug)]
pub struct Profile {
    pub carrier_hz: f64,
    pub bitrate: f64,
    pub deviation_hz: f64,
    pub sync: [u8; 2],
    pub framing: Framing,
    /// The channel filter once the module's offset is known, and while it is being looked for.
    pub filter_hz: f64,
    pub search_hz: f64,
}

/// Uponor Smatrix Wave thermostats and controllers (see `home-rf-uponor`).
pub const UPONOR: Profile = Profile {
    carrier_hz: 868.275e6,
    bitrate: 38_400.0,
    deviation_hz: 20e3,
    sync: [0xD3, 0x91],
    framing: Framing::Packet { max_len: 61 },
    // Room for the senders' own spread.
    filter_hz: 162e3,
    // Hears a module or sender up to about 80 kHz off.
    search_hz: 325e3,
};

/// Wireless M-Bus meters in modes T1 and C1 (see `home-rf-wmbus`). A [`Frame`]'s payload is the
/// raw bytes after the sync word: give them to [`home_rf_wmbus::from_sync`].
pub const WMBUS: Profile = Profile {
    carrier_hz: home_rf_wmbus::CARRIER_HZ,
    bitrate: home_rf_wmbus::CHIP_RATE,
    deviation_hz: 50e3,
    sync: home_rf_wmbus::SYNC_WORD,
    framing: Framing::Stream { read: wmbus },
    filter_hz: 325e3,
    search_hz: 406e3,
};

fn wmbus(raw: &[u8]) -> Taken {
    use home_rf_wmbus::Reading;
    match home_rf_wmbus::from_sync(raw) {
        Reading::More => Taken::More,
        Reading::Noise => Taken::Noise,
        Reading::Damaged => Taken::Damaged,
        Reading::Whole(..) => Taken::Whole,
    }
}

/// A packet whose checks passed.
#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    /// The payload: after the length byte and without the CRC, or for a [`Framing::Stream`]
    /// everything after the sync word (and up to a few bytes too many).
    pub payload: Vec<u8>,
    pub rssi_dbm: f64,
    /// The signal over the noise floor, dB.
    pub snr_db: f64,
    /// The sender's carrier with the module's own offset taken out, Hz.
    pub carrier_hz: f64,
}

/// What has come in since the receiver started.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Counts {
    /// Packets that came in, the CRC right or not. Of a [`Framing::Stream`], those whose
    /// beginning was right: a short sync word is found in noise too.
    pub packets: u64,
    /// Those whose CRC was right.
    pub good: u64,
}

mod reg {
    pub const IOCFG0: u8 = 0x02;
    pub const SYNC1: u8 = 0x04;
    pub const SYNC0: u8 = 0x05;
    pub const PKTLEN: u8 = 0x06;
    pub const PKTCTRL1: u8 = 0x07;
    pub const PKTCTRL0: u8 = 0x08;
    pub const FSCTRL1: u8 = 0x0B;
    pub const FSCTRL0: u8 = 0x0C;
    pub const FREQ2: u8 = 0x0D;
    pub const FREQ1: u8 = 0x0E;
    pub const FREQ0: u8 = 0x0F;
    pub const MDMCFG4: u8 = 0x10;
    pub const MDMCFG3: u8 = 0x11;
    pub const MDMCFG2: u8 = 0x12;
    pub const MDMCFG1: u8 = 0x13;
    pub const DEVIATN: u8 = 0x15;
    pub const MCSM1: u8 = 0x17;
    pub const MCSM0: u8 = 0x18;
    pub const FOCCFG: u8 = 0x19;
    pub const BSCFG: u8 = 0x1A;
    pub const AGCCTRL2: u8 = 0x1B;
    pub const AGCCTRL1: u8 = 0x1C;
    pub const AGCCTRL0: u8 = 0x1D;
    pub const FREND1: u8 = 0x21;
    pub const FREND0: u8 = 0x22;
    pub const FSCAL3: u8 = 0x23;
    pub const FSCAL2: u8 = 0x24;
    pub const FSCAL1: u8 = 0x25;
    pub const FSCAL0: u8 = 0x26;
    pub const TEST2: u8 = 0x2C;
    pub const TEST1: u8 = 0x2D;
    pub const TEST0: u8 = 0x2E;
    pub const PATABLE: u8 = 0x3E;
    pub const FIFO: u8 = 0x3F;
}

/// Read-only status registers (read with the burst bit set).
mod status {
    pub const PARTNUM: u8 = 0x30;
    pub const VERSION: u8 = 0x31;
    pub const FREQEST: u8 = 0x32;
    pub const RSSI: u8 = 0x34;
    pub const MARCSTATE: u8 = 0x35;
    pub const PKTSTATUS: u8 = 0x38;
    pub const RXBYTES: u8 = 0x3B;
}

mod strobe {
    pub const SRES: u8 = 0x30;
    pub const SRX: u8 = 0x34;
    pub const STX: u8 = 0x35;
    pub const SIDLE: u8 = 0x36;
    pub const SFRX: u8 = 0x3A;
    pub const SFTX: u8 = 0x3B;
}

mod state {
    pub const IDLE: u8 = 1;
    pub const RX: u8 = 13;
    pub const RXFIFO_OVERFLOW: u8 = 17;
    pub const TXFIFO_UNDERFLOW: u8 = 22;
}

/// PKTLEN while listening to a [`Framing::Stream`]: not used by the chip then, but not what it is
/// after a reset either.
const STREAM_LEN: u8 = 0xFE;

const READ: u8 = 0x80;
const BURST: u8 = 0x40;

/// PATABLE for about 10 dBm at 868 MHz: under the 25 mW (14 dBm) allowed in 868.0-868.6 MHz.
const POWER: u8 = 0xC5;
/// The share of an hour's airtime allowed there without more ado is 1 %.
const AIRTIME_S: f64 = 36.0;

/// PKTSTATUS: a sync word has been found and its packet is coming in.
const SYNC_FOUND: u8 = 0x08;

/// The nearest channel filter: MDMCFG4's upper half and the intermediate frequency (FSCTRL1) that
/// suits it, which is to be over half the filter's width.
fn filter(hz: f64) -> (u8, u8) {
    let width = |v: u8| XTAL_HZ / (8.0 * (4 + (v & 3)) as f64 * (1u32 << (v >> 2)) as f64);
    let v = (0..16u8)
        .min_by(|a, b| (width(*a) - hz).abs().total_cmp(&(width(*b) - hz).abs()))
        .expect("not empty");
    (v << 4, if width(v) > 200e3 { 0x0C } else { 0x08 })
}

/// Where the receiver is tuned.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tuning {
    /// How far from the protocol's nominal carrier the chip is asked to listen, Hz.
    pub offset_hz: f64,
    /// Whether that is the module's measured offset; if not, it is still being looked for.
    pub locked: bool,
}

/// Finds and follows the module's frequency offset from where packets come in.
#[derive(Clone, Debug)]
pub struct Tracker {
    tuning: Tuning,
    /// Where to look, in turn, while not locked.
    centres: Vec<f64>,
    at: usize,
    since: f64,
    heard: VecDeque<f64>,
    last_good: f64,
}

impl Tracker {
    /// Packets needed to tune in.
    const ENOUGH: usize = 5;
    const KEPT: usize = 15;
    /// How long to listen at each place while looking. Systems send every few minutes.
    const DWELL_S: f64 = 300.0;
    /// Locked, but nothing heard for this long: look again.
    const LOST_S: f64 = 1800.0;
    /// Drift smaller than this is left alone.
    const TOLERANCE_HZ: f64 = 10e3;

    /// `known_hz`: the module's offset if it was found before.
    pub fn new(known_hz: Option<f64>, now: f64) -> Tracker {
        let mut t = Tracker {
            tuning: Tuning { offset_hz: known_hz.unwrap_or(0.0), locked: known_hz.is_some() },
            centres: Vec::new(),
            at: 0,
            since: now,
            heard: VecDeque::new(),
            last_good: now,
        };
        t.look_around(t.tuning.offset_hz);
        t
    }

    pub fn tuning(&self) -> Tuning {
        self.tuning
    }

    /// The places to look: where it last was, then the nominal carrier and either side of it.
    fn look_around(&mut self, first: f64) {
        self.centres = vec![first];
        self.centres.extend([0.0, 120e3, -120e3].into_iter().filter(|c| (c - first).abs() > 1e3));
        self.at = 0;
    }

    /// A good packet came in `freqest_hz` from where the chip was tuned. The new tuning, if it
    /// is to change.
    pub fn heard(&mut self, freqest_hz: f64, now: f64) -> Option<Tuning> {
        self.last_good = now;
        self.since = now;
        self.heard.push_back(self.tuning.offset_hz + freqest_hz);
        while self.heard.len() > Self::KEPT {
            self.heard.pop_front();
        }
        if self.heard.len() < Self::ENOUGH {
            return None;
        }
        let mut v: Vec<f64> = self.heard.iter().copied().collect();
        v.sort_by(f64::total_cmp);
        let median = v[v.len() / 2];
        if self.tuning.locked && (median - self.tuning.offset_hz).abs() < Self::TOLERANCE_HZ {
            return None;
        }
        self.tuning = Tuning { offset_hz: median, locked: true };
        self.heard.clear();
        Some(self.tuning)
    }

    /// Nothing came in: the new tuning, if it is time to look elsewhere.
    pub fn quiet(&mut self, now: f64) -> Option<Tuning> {
        if self.tuning.locked {
            if now - self.last_good < Self::LOST_S {
                return None;
            }
            self.look_around(self.tuning.offset_hz);
        } else {
            if now - self.since < Self::DWELL_S {
                return None;
            }
            self.at = (self.at + 1) % self.centres.len();
        }
        self.since = now;
        self.heard.clear();
        self.tuning = Tuning { offset_hz: self.centres[self.at], locked: false };
        Some(self.tuning)
    }
}

/// A CC1101 listening for one protocol.
pub struct Receiver<S: Spi> {
    spi: S,
    profile: Profile,
    tracker: Tracker,
    counts: Counts,
    version: u8,
    noise_dbm: Option<f64>,
    noise_at: f64,
    /// When the synthesiser was last calibrated, and when the chip was last seen listening.
    calibrated: f64,
    listening: f64,
    /// When packets were sent in the last hour, and how long each took, s.
    sent: VecDeque<(f64, f64)>,
}

#[cfg(target_os = "linux")]
impl Receiver<Spidev> {
    /// Opens a module on an SPI device such as `/dev/spidev0.0`. `known_offset_hz`: its
    /// frequency offset if it was found before ([`Receiver::tuning`]).
    pub fn open(path: &std::path::Path, profile: Profile, known_offset_hz: Option<f64>, now: f64) -> io::Result<Self> {
        Receiver::new(Spidev::open(path)?, profile, known_offset_hz, now)
    }
}

fn no_answer(what: &str) -> io::Error {
    io::Error::new(io::ErrorKind::NotFound, format!("no CC1101 answers ({what}): check its power and wires"))
}

impl<S: Spi> Receiver<S> {
    /// How often the synthesiser is calibrated anew when nothing comes in: it drifts with
    /// temperature.
    const CALIBRATE_S: f64 = 600.0;
    /// Not listening for this long: something is wrong with the chip, and it is set up again.
    const STUCK_S: f64 = 1.0;

    /// Resets the chip, checks that it is one, and starts listening. `now` is any clock in
    /// seconds that only goes forward; the same goes for [`Receiver::poll`].
    pub fn new(spi: S, profile: Profile, known_offset_hz: Option<f64>, now: f64) -> io::Result<Self> {
        if matches!(profile.framing, Framing::Packet { max_len } if !(1..=61).contains(&max_len)) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "max_len must be 1 to 61"));
        }
        let mut r = Receiver {
            spi,
            profile,
            tracker: Tracker::new(known_offset_hz, now),
            counts: Counts::default(),
            version: 0,
            noise_dbm: None,
            noise_at: f64::NEG_INFINITY,
            calibrated: now,
            listening: now,
            sent: VecDeque::new(),
        };
        r.set_up(now)?;
        Ok(r)
    }

    /// How often to call [`Receiver::poll`]: a controller answers a thermostat after about
    /// 120 ms, and the chip does not listen until a packet has been read; a meter's telegram
    /// fills the FIFO in 5 ms.
    pub fn poll_every(&self) -> Duration {
        Duration::from_millis(match self.profile.framing {
            Framing::Packet { .. } => 10,
            Framing::Stream { .. } => 2,
        })
    }

    pub fn tuning(&self) -> Tuning {
        self.tracker.tuning()
    }

    pub fn counts(&self) -> Counts {
        self.counts
    }

    /// The chip's VERSION register: 0x14 or 0x04 on those seen.
    pub fn version(&self) -> u8 {
        self.version
    }

    /// The noise floor on the channel, dBm, once measured.
    pub fn noise_dbm(&self) -> Option<f64> {
        self.noise_dbm
    }

    fn strobe(&mut self, s: u8) -> io::Result<()> {
        self.spi.transfer(&mut [s])
    }

    fn write(&mut self, addr: u8, value: u8) -> io::Result<()> {
        self.spi.transfer(&mut [addr, value])
    }

    fn read(&mut self, addr: u8) -> io::Result<u8> {
        let mut b = [addr | READ, 0];
        self.spi.transfer(&mut b)?;
        Ok(b[1])
    }

    fn status(&mut self, addr: u8) -> io::Result<u8> {
        let mut b = [addr | READ | BURST, 0];
        self.spi.transfer(&mut b)?;
        Ok(b[1])
    }

    /// A status register that changes while it is read can come back wrong (the chip's errata):
    /// it is read until it says the same twice.
    fn steady(&mut self, addr: u8) -> io::Result<u8> {
        let mut last = self.status(addr)?;
        for _ in 0..8 {
            let v = self.status(addr)?;
            if v == last {
                break;
            }
            last = v;
        }
        Ok(last)
    }

    fn set_up(&mut self, now: f64) -> io::Result<()> {
        self.strobe(strobe::SRES)?;
        std::thread::sleep(Duration::from_millis(10));
        let (part, version) = (self.status(status::PARTNUM)?, self.status(status::VERSION)?);
        if part != 0 || version == 0 || version == 0xFF {
            return Err(no_answer(&format!("PARTNUM {part:02x}, VERSION {version:02x}")));
        }
        self.version = version;
        let p = self.profile;
        let (rate_e, rate_m) = data_rate(p.bitrate);
        // Variable length, the CRC checked, and the signal strength after each packet; or
        // whatever comes until told to stop. Never whitening or an address check.
        let (len, control1, control0) = match p.framing {
            Framing::Packet { max_len } => (max_len, 0x04, 0x05),
            Framing::Stream { .. } => (STREAM_LEN, 0x00, 0x02),
        };
        // 2-FSK, and 30 of the 32 sync bits, or all 16.
        let sync_mode = if len == STREAM_LEN { 0x02 } else { 0x03 };
        // The data sheet's receiver settings by filter width, and TI's own for wM-Bus.
        let (foc, bs, agc, front) = match p.framing {
            Framing::Packet { .. } => (0x16, 0x6C, [0x43, 0x40, 0x91], 0x56),
            Framing::Stream { .. } => (0x2E, 0xBF, [0x43, 0x09, 0xB5], 0xB6),
        };
        let settings = [
            // GDO0 goes high while a packet comes in; not needed, but handy on a scope.
            (reg::IOCFG0, 0x06),
            (reg::SYNC1, p.sync[0]),
            (reg::SYNC0, p.sync[1]),
            (reg::PKTLEN, len),
            (reg::PKTCTRL1, control1),
            (reg::PKTCTRL0, control0),
            (reg::FSCTRL0, 0x00),
            (reg::MDMCFG3, rate_m),
            (reg::MDMCFG2, sync_mode),
            // 4 preamble bytes; the channel spacing is not used.
            (reg::MDMCFG1, 0x22),
            (reg::DEVIATN, deviation(p.deviation_hz)),
            // To IDLE after a packet: its frequency estimate then stays put until it is read.
            (reg::MCSM1, 0x30),
            // Calibrate when going from IDLE to RX.
            (reg::MCSM0, 0x18),
            // Frequency compensation up to a quarter of the filter's bandwidth.
            (reg::FOCCFG, foc),
            (reg::BSCFG, bs),
            (reg::AGCCTRL2, agc[0]),
            (reg::AGCCTRL1, agc[1]),
            (reg::AGCCTRL0, agc[2]),
            (reg::FREND1, front),
            (reg::FREND0, 0x10),
            (reg::TEST2, 0x81),
            (reg::TEST1, 0x35),
            (reg::TEST0, 0x09),
            (reg::PATABLE, POWER),
        ];
        for (a, v) in settings {
            self.write(a, v)?;
            if self.read(a)? != v {
                return Err(no_answer(&format!("register {a:02x} does not keep what is written to it")));
            }
        }
        for (a, v) in [(reg::FSCAL3, 0xE9), (reg::FSCAL2, 0x2A), (reg::FSCAL1, 0x00), (reg::FSCAL0, 0x1F)] {
            self.write(a, v)?;
        }
        self.tune(rate_e, now)
    }

    /// Tunes to where the tracker says and listens.
    fn tune(&mut self, rate_e: u8, now: f64) -> io::Result<()> {
        let t = self.tracker.tuning();
        let (chanbw, fsctrl1) = filter(if t.locked { self.profile.filter_hz } else { self.profile.search_hz });
        let f = frequency(self.profile.carrier_hz + t.offset_hz);
        self.strobe(strobe::SIDLE)?;
        self.write(reg::FREQ2, f[0])?;
        self.write(reg::FREQ1, f[1])?;
        self.write(reg::FREQ0, f[2])?;
        self.write(reg::FSCTRL1, fsctrl1)?;
        self.write(reg::MDMCFG4, chanbw | rate_e)?;
        // The wide filter lets more noise in: measure it anew.
        self.noise_dbm = None;
        self.noise_at = now;
        self.listen(now)
    }

    fn retune(&mut self, now: f64) -> io::Result<()> {
        self.tune(data_rate(self.profile.bitrate).0, now)
    }

    fn listen(&mut self, now: f64) -> io::Result<()> {
        self.strobe(strobe::SIDLE)?;
        self.strobe(strobe::SFRX)?;
        self.strobe(strobe::SRX)?;
        self.calibrated = now;
        Ok(())
    }

    /// Takes a packet if one has come in. Call it every [`Receiver::poll_every`].
    pub fn poll(&mut self, now: f64) -> io::Result<Option<Frame>> {
        match self.profile.framing {
            Framing::Packet { .. } => self.poll_packet(now),
            Framing::Stream { read } => self.poll_stream(read, now),
        }
    }

    /// Reads what comes in after the sync word until `read` has a whole packet or gives up.
    fn poll_stream(&mut self, read: fn(&[u8]) -> Taken, now: f64) -> io::Result<Option<Frame>> {
        if !self.stream_waits()? {
            // Once a second: is the chip still listening?
            if now - self.noise_at >= 1.0 {
                if !self.in_rx()? {
                    // It may just be on its way there.
                    std::thread::sleep(Duration::from_millis(2));
                    if !self.in_rx()? {
                        self.noise_at = now;
                        self.set_up(now)?;
                        return Ok(None);
                    }
                }
                self.idle(now)?;
            }
            return Ok(None);
        }
        let rssi_dbm = dbm(self.status(status::RSSI)?);
        let mut raw = Vec::with_capacity(128);
        let mut dry = 0;
        let taken = loop {
            let n = self.steady(status::RXBYTES)?;
            if n & 0x80 != 0 {
                // It came faster than it was read.
                break Taken::Damaged;
            }
            // The last byte in the FIFO is left until there are more: read while another comes
            // in, it can come out twice (the chip's errata).
            if n > 1 {
                let mut buf = vec![0u8; n as usize];
                buf[0] = reg::FIFO | READ | BURST;
                self.spi.transfer(&mut buf)?;
                raw.extend_from_slice(&buf[1..]);
                dry = 0;
                match read(&raw) {
                    Taken::More => {}
                    t => break t,
                }
            } else {
                dry += 1;
                if dry > 20 {
                    break Taken::Noise;
                }
            }
            std::thread::sleep(Duration::from_micros(500));
        };
        // The frequency estimate stays put once the chip stops listening.
        self.strobe(strobe::SIDLE)?;
        let freqest = self.status(status::FREQEST)?;
        self.listen(now)?;
        if taken == Taken::Noise {
            return Ok(None);
        }
        self.counts.packets += 1;
        if taken != Taken::Whole {
            return Ok(None);
        }
        self.good(raw, rssi_dbm, freqest, now).map(Some)
    }

    /// Whether bytes of a stream wait in the FIFO.
    fn stream_waits(&mut self) -> io::Result<bool> {
        match self.status(status::RXBYTES)? {
            // Every bit high: nothing drives the line. (The FIFO never holds that many.)
            0xFF => Err(no_answer("the line is high")),
            n => Ok(n != 0),
        }
    }

    fn in_rx(&mut self) -> io::Result<bool> {
        Ok(self.steady(status::MARCSTATE)? & 0x1F == state::RX)
    }

    /// A packet whose checks passed: follows its frequency.
    fn good(&mut self, payload: Vec<u8>, rssi_dbm: f64, freqest: u8, now: f64) -> io::Result<Frame> {
        self.counts.good += 1;
        let freqest = freqest as i8 as f64 * XTAL_HZ / 16384.0;
        let was = self.tracker.tuning();
        let frame = Frame {
            payload,
            rssi_dbm,
            snr_db: rssi_dbm - self.noise_dbm.unwrap_or(-105.0),
            carrier_hz: self.profile.carrier_hz + freqest + if was.locked { 0.0 } else { was.offset_hz },
        };
        if self.tracker.heard(freqest, now).is_some() {
            self.retune(now)?;
        }
        Ok(frame)
    }

    fn poll_packet(&mut self, now: f64) -> io::Result<Option<Frame>> {
        let st = self.steady(status::MARCSTATE)?;
        match st & 0x1F {
            // Every bit high: nothing drives the line.
            _ if st == 0xFF => return Err(no_answer("the line is high")),
            state::RX => {
                self.listening = now;
                self.idle(now)?;
                return Ok(None);
            }
            state::IDLE => {}
            state::RXFIFO_OVERFLOW => {
                self.listen(now)?;
                return Ok(None);
            }
            // On its way into RX.
            _ => {
                if now - self.listening > Self::STUCK_S {
                    self.listening = now;
                    self.set_up(now)?;
                }
                return Ok(None);
            }
        }
        // IDLE: a packet has ended (or the chip lost its settings, which leaves the FIFO empty).
        let n = (self.steady(status::RXBYTES)? & 0x7F) as usize;
        if n == 0 {
            if now - self.listening > Self::STUCK_S {
                self.listening = now;
                self.set_up(now)?;
            } else {
                self.listen(now)?;
            }
            return Ok(None);
        }
        let freqest = self.status(status::FREQEST)?;
        let mut buf = vec![0u8; n.min(64) + 1];
        buf[0] = reg::FIFO | READ | BURST;
        self.spi.transfer(&mut buf)?;
        self.listen(now)?;
        self.listening = now;
        self.counts.packets += 1;
        let Some((payload, rssi)) = unpack(&buf[1..]) else { return Ok(None) };
        self.good(payload, dbm(rssi), freqest, now).map(Some)
    }

    /// Sends one packet, once, and listens again. `false`: a packet is coming in or the channel
    /// is taken, and nothing was sent; try again a little later. It takes about 15 ms.
    ///
    /// Only once the module's offset is known ([`Tuning::locked`]): before that it would send
    /// beside the channel. More than 1 % airtime in an hour is refused, as the band's rules say.
    pub fn send(&mut self, payload: &[u8], now: f64) -> io::Result<bool> {
        if matches!(self.profile.framing, Framing::Stream { .. }) {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "this protocol is only listened to"));
        }
        if payload.is_empty() || payload.len() > 61 {
            return Err(io::Error::new(io::ErrorKind::InvalidInput, "a payload is 1 to 61 bytes"));
        }
        if !self.tracker.tuning().locked {
            return Err(io::Error::other("the module's frequency offset is not found yet"));
        }
        while self.sent.front().is_some_and(|(t, _)| now - t > 3600.0) {
            self.sent.pop_front();
        }
        // Preamble, sync, length and CRC are 11 bytes.
        let airtime = (payload.len() + 11) as f64 * 8.0 / self.profile.bitrate;
        if self.sent.iter().map(|(_, s)| s).sum::<f64>() + airtime > AIRTIME_S {
            return Err(io::Error::other("the hour's airtime is used up"));
        }
        let listening = self.steady(status::MARCSTATE)? & 0x1F == state::RX;
        if !listening || self.status(status::PKTSTATUS)? & SYNC_FOUND != 0 {
            return Ok(false);
        }
        self.strobe(strobe::SIDLE)?;
        self.strobe(strobe::SFTX)?;
        let mut buf = vec![reg::FIFO | BURST, payload.len() as u8];
        buf.extend_from_slice(payload);
        self.spi.transfer(&mut buf)?;
        self.listen(now)?;
        // The synthesiser settles and the signal strength becomes valid; from RX, the chip sends
        // only if the channel is clear (MCSM1).
        std::thread::sleep(Duration::from_millis(3));
        self.strobe(strobe::STX)?;
        let mut left = 40;
        let done = loop {
            match self.steady(status::MARCSTATE)? & 0x1F {
                state::RX => break Ok(false),
                state::IDLE => break Ok(true),
                state::TXFIFO_UNDERFLOW => break Err(io::Error::other("the packet was cut off")),
                _ if left == 0 => break Err(io::Error::other("the chip did not finish sending")),
                _ => left -= 1,
            }
            std::thread::sleep(Duration::from_millis(1));
        };
        if !matches!(done, Ok(false)) {
            self.sent.push_back((now, airtime));
        }
        self.strobe(strobe::SIDLE)?;
        self.strobe(strobe::SFTX)?;
        self.listen(now)?;
        done
    }

    /// Listening, and nothing to read: measures the noise, and now and then calibrates or looks
    /// elsewhere, but never in the middle of a packet.
    fn idle(&mut self, now: f64) -> io::Result<()> {
        if now - self.noise_at < 1.0 {
            return Ok(());
        }
        self.noise_at = now;
        if self.status(status::PKTSTATUS)? & SYNC_FOUND != 0 {
            return Ok(());
        }
        // A brown-out resets the chip without a word, and it would then listen for nothing.
        // SYNC1 is 0xD3 after a reset, as Uponor's is, but PKTLEN is 0xFF.
        let len = match self.profile.framing {
            Framing::Packet { max_len } => max_len,
            Framing::Stream { .. } => STREAM_LEN,
        };
        if self.read(reg::PKTLEN)? != len {
            return self.set_up(now);
        }
        let v = dbm(self.status(status::RSSI)?);
        // Follows quiet quickly and signals hardly at all, so it settles on the floor.
        self.noise_dbm = Some(match self.noise_dbm {
            None => v,
            Some(n) => n + (v - n) * if v < n { 0.2 } else { 0.02 },
        });
        if self.tracker.quiet(now).is_some() {
            self.retune(now)?;
        } else if now - self.calibrated > Self::CALIBRATE_S {
            self.listen(now)?;
        }
        Ok(())
    }
}

/// The FIFO after a packet (length, payload, RSSI, LQI with the CRC's verdict): the payload and
/// the raw RSSI, if the CRC was right.
fn unpack(b: &[u8]) -> Option<(Vec<u8>, u8)> {
    let n = *b.first()? as usize;
    let end = b.get(n + 1..n + 3)?;
    (n > 0 && end[1] & 0x80 != 0).then(|| (b[1..=n].to_vec(), end[0]))
}

fn dbm(raw: u8) -> f64 {
    raw as i8 as f64 / 2.0 - 74.0
}

/// FREQ2..FREQ0.
fn frequency(hz: f64) -> [u8; 3] {
    let v = (hz / XTAL_HZ * 65536.0).round() as u32;
    [(v >> 16) as u8, (v >> 8) as u8, v as u8]
}

/// DRATE_E and DRATE_M.
fn data_rate(bitrate: f64) -> (u8, u8) {
    let x = bitrate * (1u32 << 28) as f64 / XTAL_HZ;
    let mut e = (x / 256.0).log2().floor() as u8;
    let mut m = (x / (1u32 << e) as f64 - 256.0).round();
    if m >= 256.0 {
        e += 1;
        m = 0.0;
    }
    (e, m as u8)
}

/// DEVIATN: the nearest there is.
fn deviation(hz: f64) -> u8 {
    let of = |v: u8| XTAL_HZ / 131072.0 * (8 + (v & 7)) as f64 * (1u32 << (v >> 4)) as f64;
    (0..8u8)
        .flat_map(|e| (0..8u8).map(move |m| e << 4 | m))
        .min_by(|a, b| (of(*a) - hz).abs().total_cmp(&(of(*b) - hz).abs()))
        .expect("not empty")
}

#[cfg(test)]
mod tests;
