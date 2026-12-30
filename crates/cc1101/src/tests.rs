use super::*;

/// A chip that keeps its registers and can be handed packets.
struct Fake {
    regs: [u8; 0x40],
    marc: u8,
    fifo: Vec<u8>,
    freqest: i8,
    rssi: u8,
    dead: bool,
    strobes: Vec<u8>,
    /// Somebody else is sending.
    busy: bool,
    tx: Vec<u8>,
    sent: Vec<Vec<u8>>,
}

impl Fake {
    fn new() -> Fake {
        // -110 dBm.
        Fake { regs: [0; 0x40], marc: 1, fifo: vec![], freqest: 0, rssi: (-72i8) as u8, dead: false, strobes: vec![], busy: false, tx: vec![], sent: vec![] }
    }

    fn packet(&mut self, payload: &[u8], crc_ok: bool, freqest_hz: f64) {
        assert_eq!(self.marc, state::RX, "listening");
        self.fifo = vec![payload.len() as u8];
        self.fifo.extend_from_slice(payload);
        // -60 dBm.
        self.fifo.extend([28, if crc_ok { 0x80 } else { 0 } | 40]);
        self.freqest = (freqest_hz / (XTAL_HZ / 16384.0)).round() as i8;
        self.marc = state::IDLE;
    }

    fn tuned_hz(&self) -> f64 {
        let r = |a: u8| self.regs[a as usize] as f64;
        (r(reg::FREQ2) * 65536.0 + r(reg::FREQ1) * 256.0 + r(reg::FREQ0)) * XTAL_HZ / 65536.0
    }
}

impl Spi for Fake {
    fn transfer(&mut self, b: &mut [u8]) -> io::Result<()> {
        if self.dead {
            b.fill(0xFF);
            return Ok(());
        }
        let a = b[0] & 0x3F;
        match (b.len(), b[0] & READ != 0, b[0] & BURST != 0) {
            (1, ..) => {
                self.strobes.push(a);
                match a {
                    strobe::SRES => {
                        self.regs = [0; 0x40];
                        self.marc = state::IDLE;
                    }
                    strobe::SRX => self.marc = state::RX,
                    strobe::SIDLE => self.marc = state::IDLE,
                    strobe::SFRX => self.fifo.clear(),
                    strobe::SFTX => self.tx.clear(),
                    strobe::STX if !self.busy => {
                        assert_eq!(self.marc, state::RX, "sent only after listening");
                        self.sent.push(std::mem::take(&mut self.tx));
                        self.marc = state::IDLE;
                    }
                    _ => {}
                }
            }
            (_, true, true) if a == reg::FIFO => {
                for x in &mut b[1..] {
                    *x = if self.fifo.is_empty() { 0 } else { self.fifo.remove(0) };
                }
            }
            (_, true, true) => {
                b[1] = match a {
                    status::VERSION => 0x14,
                    status::MARCSTATE => self.marc,
                    status::RXBYTES => self.fifo.len() as u8,
                    status::FREQEST => self.freqest as u8,
                    status::RSSI => self.rssi,
                    _ => 0,
                }
            }
            (_, true, false) => b[1] = self.regs[a as usize],
            (_, false, true) if a == reg::FIFO => self.tx.extend_from_slice(&b[1..]),
            (_, false, _) => self.regs[a as usize] = b[1],
        }
        Ok(())
    }
}

fn receiver() -> Receiver<Fake> {
    Receiver::new(Fake::new(), UPONOR, None, 0.0).unwrap()
}

#[test]
fn settings_match_the_data_sheet() {
    // f = 26 MHz / 2^16 * FREQ.
    assert_eq!(frequency(868.3e6), [0x21, 0x65, 0x6A]);
    assert_eq!(frequency(433.92e6), [0x10, 0xB0, 0x71]);
    assert_eq!(data_rate(38_400.0), (0x0A, 0x83));
    assert_eq!(data_rate(100_000.0), (0x0B, 0xF8));
    assert_eq!(deviation(20e3), 0x35);
    assert_eq!(dbm(28), -60.0);
    assert_eq!(dbm(0xB8), -110.0);
}

#[test]
fn hands_over_a_good_packet_and_listens_again() {
    let mut r = receiver();
    for i in 1..5 {
        assert_eq!(r.poll(i as f64).unwrap(), None);
    }
    assert_eq!(r.noise_dbm(), Some(-110.0));
    r.spi.packet(&[1, 2, 3], true, 0.0);
    let f = r.poll(5.0).unwrap().expect("a packet");
    assert_eq!(f.payload, [1, 2, 3]);
    assert_eq!((f.rssi_dbm, f.snr_db), (-60.0, 50.0));
    assert_eq!(r.spi.marc, state::RX);
    assert_eq!(r.counts(), Counts { packets: 1, good: 1 });
}

#[test]
fn drops_a_packet_with_a_bad_crc() {
    let mut r = receiver();
    r.spi.packet(&[1, 2, 3], false, 0.0);
    assert_eq!(r.poll(0.1).unwrap(), None);
    assert_eq!(r.counts(), Counts { packets: 1, good: 0 });
    assert_eq!(r.spi.marc, state::RX);
}

#[test]
fn a_cut_off_packet_is_not_read_past_its_end() {
    assert_eq!(unpack(&[]), None);
    assert_eq!(unpack(&[5, 1, 2]), None);
    assert_eq!(unpack(&[0, 28, 0x80]), None);
    assert_eq!(unpack(&[1, 7, 28, 0x80]), Some((vec![7], 28)));
}

#[test]
fn finds_the_modules_offset_and_narrows() {
    let mut r = receiver();
    assert_eq!(r.spi.regs[reg::MDMCFG4 as usize], 0x5A);
    for (i, off) in [51e3, 48e3, 55e3, 20e3, 52e3].into_iter().enumerate() {
        assert!(!r.tuning().locked);
        r.spi.packet(&[1], true, off);
        assert!(r.poll(i as f64 * 0.1).unwrap().is_some());
    }
    let t = r.tuning();
    assert!(t.locked && (t.offset_hz - 51e3).abs() < 1e3, "{t:?}");
    assert_eq!(r.spi.regs[reg::MDMCFG4 as usize], 0x9A);
    assert!((r.spi.tuned_hz() - 868.326e6).abs() < 1e3);
    // Tuned in, a sender's carrier is given without the module's offset.
    r.spi.packet(&[1], true, 3e3);
    let f = r.poll(1.0).unwrap().unwrap();
    assert!((f.carrier_hz - 868.278e6).abs() < 1e3);
}

#[test]
fn a_known_offset_is_used_at_once() {
    let r = Receiver::new(Fake::new(), UPONOR, Some(51e3), 0.0).unwrap();
    assert!(r.tuning().locked);
    assert!((r.spi.tuned_hz() - 868.326e6).abs() < 1e3);
}

#[test]
fn looks_elsewhere_when_nothing_is_heard() {
    let mut t = Tracker::new(None, 0.0);
    assert_eq!(t.quiet(299.0), None);
    assert_eq!(t.quiet(300.0).unwrap().offset_hz, 120e3);
    assert_eq!(t.quiet(600.0).unwrap().offset_hz, -120e3);
    assert_eq!(t.quiet(900.0).unwrap().offset_hz, 0.0);
    // One that was tuned in looks where it was first.
    let mut t = Tracker::new(Some(51e3), 0.0);
    assert_eq!(t.quiet(1799.0), None);
    assert_eq!(t.quiet(1800.0), Some(Tuning { offset_hz: 51e3, locked: false }));
    assert_eq!(t.quiet(2100.0).unwrap().offset_hz, 0.0);
}

#[test]
fn small_drift_is_left_alone_and_larger_followed() {
    let mut t = Tracker::new(Some(50e3), 0.0);
    for i in 0..20 {
        assert_eq!(t.heard(4e3, i as f64), None);
    }
    let mut t = Tracker::new(Some(50e3), 0.0);
    let moved: Vec<_> = (0..5).filter_map(|i| t.heard(20e3, i as f64)).collect();
    assert_eq!(moved, [Tuning { offset_hz: 70e3, locked: true }]);
}

#[test]
fn says_when_no_chip_answers() {
    let mut dead = Fake::new();
    dead.dead = true;
    let e = Receiver::new(dead, UPONOR, None, 0.0).err().unwrap();
    assert!(e.to_string().contains("no CC1101 answers"), "{e}");
    // One that goes away while it listens.
    let mut r = receiver();
    r.spi.dead = true;
    assert!(r.poll(0.1).is_err());
}

#[test]
fn sets_up_a_chip_that_lost_its_settings() {
    let mut r = receiver();
    r.poll(1.0).unwrap();
    // A brown-out leaves the chip idle; one that hangs is anywhere. Either way it comes back.
    for marc in [state::IDLE, 7] {
        r.spi.regs = [0; 0x40];
        r.spi.marc = marc;
        r.listening = 1.0;
        for i in 0..5 {
            r.poll(1.1 + i as f64).unwrap();
        }
        assert_eq!(r.spi.regs[reg::SYNC1 as usize], 0xD3);
        assert_eq!(r.spi.marc, state::RX);
        assert!((r.spi.tuned_hz() - UPONOR.carrier_hz).abs() < 1e3);
    }
}

#[test]
fn sends_once_and_listens_again() {
    let mut r = Receiver::new(Fake::new(), UPONOR, Some(57e3), 0.0).unwrap();
    assert!(r.send(&[7, 8, 9], 1.0).unwrap());
    assert_eq!(r.spi.sent, [vec![3, 7, 8, 9]]);
    assert_eq!(r.spi.marc, state::RX);
    r.spi.packet(&[1], true, 0.0);
    assert!(r.poll(1.1).unwrap().is_some());
}

#[test]
fn does_not_send_over_others() {
    let mut r = Receiver::new(Fake::new(), UPONOR, Some(57e3), 0.0).unwrap();
    r.spi.busy = true;
    assert!(!r.send(&[7], 1.0).unwrap());
    assert!(r.spi.sent.is_empty() && r.spi.tx.is_empty());
    assert_eq!(r.spi.marc, state::RX);
    // A packet that has come in is read first.
    r.spi.busy = false;
    r.spi.packet(&[1], true, 0.0);
    assert!(!r.send(&[7], 1.2).unwrap());
    assert!(r.poll(1.3).unwrap().is_some());
    assert!(r.send(&[7], 1.4).unwrap());
}

#[test]
fn does_not_send_before_it_is_tuned_in() {
    let mut r = receiver();
    assert!(r.send(&[7], 1.0).is_err());
    assert!(r.spi.sent.is_empty());
}

#[test]
fn keeps_to_the_hours_airtime() {
    let mut r = Receiver::new(Fake::new(), UPONOR, Some(57e3), 0.0).unwrap();
    r.sent.push_back((0.0, 35.999));
    assert!(r.send(&[7], 1.0).is_err());
    assert!(r.spi.sent.is_empty());
    assert!(r.send(&[7], 3700.0).unwrap());
}

#[test]
fn never_transmits_by_itself() {
    let mut r = receiver();
    r.spi.packet(&[1], true, 0.0);
    for i in 0..2000 {
        r.poll(i as f64).unwrap();
    }
    assert!(!r.spi.strobes.contains(&strobe::STX));
}
