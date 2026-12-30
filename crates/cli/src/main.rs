//! `home-rf`: log home radio devices from an RTL-SDR dongle or a recording: `uponor` (Uponor
//! Smatrix Wave thermostats) and `wmbus` (Wireless M-Bus meters).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs::{File, OpenOptions};
use std::io::{BufReader, Read, Write};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use chrono::{Local, TimeZone};
use home_rf_uponor::{parse, Packet};
use home_rf_wmbus::{techem, Telegram};

const HELP: &str = "\
home-rf - receive-only decoder for home radio devices on 868 MHz, with an RTL-SDR

USAGE:
  home-rf <protocol> [options]            live from an RTL-SDR (starts rtl_sdr itself)
  home-rf <protocol> --cc1101 /dev/spidev0.0  live from a CC1101 module on SPI
  home-rf <protocol> --file cap.cu8 --fc 868000000 --fs 2400000

PROTOCOLS:
  uponor               Uponor Smatrix Wave thermostats and controllers (868.275 MHz)
  wmbus                Wireless M-Bus meters, modes T1 and C1 (868.95 MHz); reads Techem
                       water meters

OPTIONS:
  --file PATH          decode a recorded .cu8 file instead of the dongle
  --fc HZ              centre frequency (default 868200000 uponor, 868700000 wmbus)
  --fs HZ              sample rate (default 1024000)
  --gain DB            tuner gain (default 15; a near controller overloads at 30)
  --ppm N              dongle frequency correction (default 0)
  --cc1101 DEV         listen with a CC1101 module on SPI instead of a dongle, e.g.
                       /dev/spidev0.0 (Linux)
  --offset HZ          the module's frequency offset, if known from an earlier run; without it
                       the first packets are used to find it
  --log PATH           JSON-lines file to append to (default <protocol>.jsonl)
  --names PATH         JSON file {\"1a2b\": \"Living room\", ...} naming devices
  --controllers IDS    uponor: comma-separated controller ids to keep, e.g. 1e2c; the radio
                       also carries the neighbours' systems
  --meters IDS         wmbus: comma-separated meter ids to keep, e.g. 12345678; without it
                       every meter in range is logged, the neighbours' too
  --quiet              no line per packet, only the table
  -h, --help           this text
";

#[derive(Clone, Copy, PartialEq, Eq)]
enum Protocol {
    Uponor,
    Wmbus,
}

struct Args {
    protocol: Protocol,
    file: Option<String>,
    fc: f64,
    fs: f64,
    cc1101: Option<String>,
    offset: Option<f64>,
    gain: String,
    ppm: String,
    log: String,
    names: Option<String>,
    controllers: HashSet<String>,
    meters: HashSet<String>,
    quiet: bool,
}

fn ids(s: String) -> HashSet<String> {
    s.split(',').map(|s| s.trim().to_lowercase()).filter(|s| !s.is_empty()).collect()
}

fn args() -> Args {
    let mut it = std::env::args().skip(1).peekable();
    let protocol = match it.next().as_deref() {
        Some("uponor") => Protocol::Uponor,
        Some("wmbus") => Protocol::Wmbus,
        Some("-h" | "--help") | None => {
            print!("{HELP}");
            std::process::exit(0)
        }
        Some(other) => die(&format!("unknown protocol {other}\n\n{HELP}")),
    };
    let (fc, fs, log) = match protocol {
        Protocol::Uponor => (home_rf_uponor::TUNE_HZ, home_rf_uponor::SAMPLE_RATE, "uponor.jsonl"),
        Protocol::Wmbus => (home_rf_wmbus::TUNE_HZ, home_rf_wmbus::SAMPLE_RATE, "wmbus.jsonl"),
    };
    let mut a = Args {
        protocol,
        file: None,
        fc,
        fs,
        cc1101: None,
        offset: None,
        gain: "15".into(),
        ppm: "0".into(),
        log: log.into(),
        names: None,
        controllers: HashSet::new(),
        meters: HashSet::new(),
        quiet: false,
    };
    while let Some(k) = it.next() {
        let mut val = |name: &str| it.next().unwrap_or_else(|| die(&format!("{name} needs a value")));
        match k.as_str() {
            "--file" => a.file = Some(val("--file")),
            "--fc" => a.fc = val("--fc").parse().unwrap_or_else(|_| die("--fc: a number in Hz")),
            "--fs" => a.fs = val("--fs").parse().unwrap_or_else(|_| die("--fs: a number in Hz")),
            "--cc1101" => a.cc1101 = Some(val("--cc1101")),
            "--offset" => a.offset = Some(val("--offset").parse().unwrap_or_else(|_| die("--offset: a number in Hz"))),
            "--gain" => a.gain = val("--gain"),
            "--ppm" => a.ppm = val("--ppm"),
            "--log" => a.log = val("--log"),
            "--names" => a.names = Some(val("--names")),
            "--controllers" => a.controllers = ids(val("--controllers")),
            "--meters" => a.meters = ids(val("--meters")),
            "--quiet" => a.quiet = true,
            "-h" | "--help" => {
                print!("{HELP}");
                std::process::exit(0)
            }
            _ => die(&format!("unknown option {k}\n\n{HELP}")),
        }
    }
    if a.cc1101.is_some() && a.file.is_some() {
        die("--cc1101 listens live: leave out --file");
    }
    a
}

fn die(msg: &str) -> ! {
    eprintln!("{msg}");
    std::process::exit(2)
}

fn now() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map(|d| d.as_secs_f64()).unwrap_or(0.0)
}

fn iso(t: f64) -> String {
    let ms = (t * 1000.0).round() as i64;
    Local
        .timestamp_millis_opt(ms)
        .single()
        .map(|d| d.format("%Y-%m-%dT%H:%M:%S%.3f%:z").to_string())
        .unwrap_or_default()
}

#[derive(Default)]
struct State {
    controller: String,
    values: BTreeMap<&'static str, f64>,
    seen: String,
    count: usize,
}

/// Latest state per thermostat, printed when something changes.
struct Table {
    names: HashMap<String, String>,
    state: BTreeMap<String, State>,
}

const COLS: [&str; 5] = ["room_c", "setpoint_c", "min_setpoint_c", "max_setpoint_c", "eco_setback_c"];

impl Table {
    fn update(&mut self, pk: &Packet, time: &str) {
        let r = parse(&pk.payload);
        let Some(tid) = r.thermostat.clone() else { return };
        let s = self.state.entry(tid).or_insert_with(|| State {
            controller: r.controller.clone().unwrap_or_else(|| "????".into()),
            ..Default::default()
        });
        let mut changed = s.count == 0;
        for c in COLS {
            if let Some(v) = r.get(c) {
                if s.values.insert(c, v) != Some(v) {
                    changed = true;
                }
            }
        }
        s.seen = time[11..19].to_string();
        s.count += 1;
        if changed {
            self.print();
        }
    }

    fn print(&self) {
        let c = |v: Option<&f64>| v.map_or("    -".to_string(), |v| format!("{v:5.1}"));
        println!(
            "\n{:<12} {:<4} {:>6} {:>6} {:>5} {:>5}  {:<8} pk",
            "thermostat", "ctl", "room", "set", "min", "max", "seen"
        );
        for (tid, s) in &self.state {
            let name = self.names.get(tid).unwrap_or(tid);
            println!(
                "{:<12} {:<4} {:>6} {:>6} {:>5} {:>5}  {:<8} {}",
                name,
                &s.controller[s.controller.len().saturating_sub(2)..],
                c(s.values.get("room_c")),
                c(s.values.get("setpoint_c")),
                c(s.values.get("min_setpoint_c")),
                c(s.values.get("max_setpoint_c")),
                s.seen,
                s.count
            );
        }
        let _ = std::io::stdout().flush();
    }
}

/// Latest reading per meter, printed when something changes.
struct Meters {
    names: HashMap<String, String>,
    state: BTreeMap<String, MeterState>,
}

#[derive(Default)]
struct MeterState {
    kind: String,
    total: Option<f64>,
    date: String,
    seen: String,
    count: usize,
}

impl Meters {
    fn update(&mut self, t: &Telegram, time: &str) {
        let Some(h) = t.header() else { return };
        let s = self.state.entry(h.id.clone()).or_default();
        let mut changed = s.count == 0;
        if let Some(w) = techem::parse(&h, t.payload()) {
            changed |= s.total != Some(w.total_m3()) || s.date != w.date.iso();
            s.kind = w.kind.as_str().into();
            s.total = Some(w.total_m3());
            s.date = w.date.iso();
        } else if let Some(k) = techem::Kind::from_type(h.device_type) {
            s.kind = k.as_str().into();
        } else if s.kind.is_empty() {
            s.kind = format!("{} {:02x}", h.manufacturer, h.device_type);
        }
        s.seen = time[11..19].to_string();
        s.count += 1;
        if changed {
            self.print();
        }
    }

    fn print(&self) {
        println!("\n{:<12} {:<10} {:<12} {:>9} {:<7}  {:<8} tg", "meter", "id", "kind", "m3", "of", "seen");
        for (id, s) in &self.state {
            println!(
                "{:<12} {:<10} {:<12} {:>9} {:<7}  {:<8} {}",
                self.names.get(id).map_or("", |s| s.as_str()),
                id,
                s.kind,
                s.total.map_or("-".to_string(), |v| format!("{v:.1}")),
                s.date,
                s.seen,
                s.count
            );
        }
        let _ = std::io::stdout().flush();
    }
}

/// Turns raw IQ into log lines and a table: one per protocol.
trait Sink {
    fn feed(&mut self, raw: &[u8], t_end: f64);
    fn finish(&mut self);
}

struct Common {
    log: File,
    names: HashMap<String, String>,
    live: bool,
    quiet: bool,
    /// When each payload was last seen, to drop exact repeats.
    seen: HashMap<Vec<u8>, f64>,
}

impl Common {
    /// Live, devices repeat themselves: drop exact repeats within 3 s.
    fn repeat(&mut self, payload: &[u8]) -> bool {
        if !self.live {
            return false;
        }
        let t = now();
        if self.seen.get(payload).is_some_and(|last| t - last < 3.0) {
            return true;
        }
        self.seen.insert(payload.to_vec(), t);
        self.seen.retain(|_, last| t - *last < 60.0);
        false
    }

    fn write(&mut self, m: serde_json::Map<String, serde_json::Value>) {
        let _ = writeln!(self.log, "{}", serde_json::Value::Object(m));
        let _ = self.log.flush();
    }
}

struct Uponor {
    c: Common,
    dec: home_rf_uponor::Decoder,
    keep: HashSet<String>,
    table: Table,
}

impl Uponor {
    fn packet(&mut self, pk: Packet) {
        let r = parse(&pk.payload);
        if !self.keep.is_empty() && !r.controller.as_ref().is_some_and(|c| self.keep.contains(c)) {
            return;
        }
        if self.c.repeat(&pk.payload) {
            return;
        }
        let time = iso(pk.time);
        self.c.write(home_rf_uponor::to_json(&pk, &time));
        if !self.c.quiet {
            let tid = r.thermostat.clone().unwrap_or_else(|| "?".into());
            let vals: Vec<String> =
                ["room_c", "setpoint_c"].iter().filter_map(|k| r.get(k).map(|v| format!("{k}={v}"))).collect();
            println!(
                "{} {:<10} {:<4} {} {}",
                &time[11..23],
                r.from().as_str(),
                tid,
                self.c.names.get(&tid).map_or("", |s| s.as_str()),
                vals.join(" ")
            );
        }
        self.table.update(&pk, &time);
    }
}

/// Listens with a CC1101 on SPI until Ctrl-C.
#[cfg(target_os = "linux")]
fn listen_cc1101(
    dev: &str,
    profile: home_rf_cc1101::Profile,
    offset: Option<f64>,
    stop: &AtomicBool,
    on_frame: &mut dyn FnMut(home_rf_cc1101::Frame),
) {
    let start = std::time::Instant::now();
    let fail = |e: std::io::Error| -> ! { die(&format!("{dev}: {e}")) };
    let mut rx =
        home_rf_cc1101::Receiver::open(dev.as_ref(), profile, offset, 0.0).unwrap_or_else(|e| fail(e));
    eprintln!("CC1101 version {:02x} on {dev}", rx.version());
    let mut tuning = rx.tuning();
    while !stop.load(Ordering::SeqCst) {
        if let Some(f) = rx.poll(start.elapsed().as_secs_f64()).unwrap_or_else(|e| fail(e)) {
            on_frame(f);
        }
        if rx.tuning() != tuning {
            tuning = rx.tuning();
            let what = if tuning.locked { "tuned in" } else { "looking" };
            eprintln!("{what}: --offset {:.0}", tuning.offset_hz);
        }
        std::thread::sleep(rx.poll_every());
    }
    let c = rx.counts();
    eprintln!(
        "{} packets, {} with a good CRC; noise {:.0} dBm",
        c.packets,
        c.good,
        rx.noise_dbm().unwrap_or(f64::NAN)
    );
}

#[cfg(not(target_os = "linux"))]
fn listen_cc1101(
    _: &str,
    _: home_rf_cc1101::Profile,
    _: Option<f64>,
    _: &AtomicBool,
    _: &mut dyn FnMut(home_rf_cc1101::Frame),
) {
    die("--cc1101 needs Linux's /dev/spidev")
}

impl Sink for Uponor {
    fn feed(&mut self, raw: &[u8], t_end: f64) {
        let mut got = Vec::new();
        self.dec.feed(raw, t_end, &mut |p| got.push(p));
        for pk in got {
            self.packet(pk);
        }
    }

    fn finish(&mut self) {
        self.table.print();
    }
}

struct Wmbus {
    c: Common,
    dec: home_rf_wmbus::Decoder,
    keep: HashSet<String>,
    table: Meters,
}

impl Wmbus {
    fn telegram(&mut self, t: Telegram) {
        let Some(h) = t.header() else { return };
        if !self.keep.is_empty() && !self.keep.contains(&h.id) {
            return;
        }
        if self.c.repeat(&t.frame) {
            return;
        }
        let time = iso(t.time);
        self.c.write(home_rf_wmbus::to_json(&t, &time));
        if !self.c.quiet {
            let what = techem::parse(&h, t.payload())
                .map_or_else(|| format!("ci {:02x}", h.ci), |w| format!("{} {:.1} m3", w.kind.as_str(), w.total_m3()));
            println!(
                "{} {} {} {} {} {}",
                &time[11..23],
                t.mode.as_str(),
                h.manufacturer,
                h.id,
                self.c.names.get(&h.id).map_or("", |s| s.as_str()),
                what
            );
        }
        self.table.update(&t, &time);
    }
}

impl Sink for Wmbus {
    fn feed(&mut self, raw: &[u8], t_end: f64) {
        let mut got = Vec::new();
        self.dec.feed(raw, t_end, &mut |t| got.push(t));
        for t in got {
            self.telegram(t);
        }
    }

    fn finish(&mut self) {
        self.table.print();
    }
}

fn main() {
    let a = args();
    let names: HashMap<String, String> = match &a.names {
        Some(p) => {
            let f = File::open(p).unwrap_or_else(|e| die(&format!("{p}: {e}")));
            serde_json::from_reader(f).unwrap_or_else(|e| die(&format!("{p}: {e}")))
        }
        None => HashMap::new(),
    };
    let log = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&a.log)
        .unwrap_or_else(|e| die(&format!("{}: {e}", a.log)));
    let c = Common { log, names: names.clone(), live: a.file.is_none(), quiet: a.quiet, seen: HashMap::new() };
    let stop = Arc::new(AtomicBool::new(false));
    if a.file.is_none() {
        let stop = stop.clone();
        // rtl_sdr gets the same Ctrl-C and closes its output; then the table is printed.
        let _ = ctrlc::set_handler(move || stop.store(true, Ordering::SeqCst));
    }
    if let (Some(dev), Protocol::Wmbus) = (&a.cc1101, a.protocol) {
        if a.meters.is_empty() {
            eprintln!("no --meters given: logging every meter in range, the neighbours' too");
        }
        let mut w = Wmbus {
            c,
            dec: home_rf_wmbus::Decoder::new(a.fc, a.fs),
            keep: a.meters.clone(),
            table: Meters { names, state: BTreeMap::new() },
        };
        listen_cc1101(dev, home_rf_cc1101::WMBUS, a.offset, &stop, &mut |f| {
            if let home_rf_wmbus::Reading::Whole(mode, frame) = home_rf_wmbus::from_sync(&f.payload) {
                w.telegram(Telegram { time: now(), mhz: f.carrier_hz / 1e6, snr_db: f.snr_db, mode, frame });
            }
        });
        w.finish();
        return;
    }
    if let Some(dev) = &a.cc1101 {
        let mut u = Uponor {
            c,
            dec: home_rf_uponor::Decoder::new(a.fc, a.fs),
            keep: a.controllers.clone(),
            table: Table { names, state: BTreeMap::new() },
        };
        listen_cc1101(dev, home_rf_cc1101::UPONOR, a.offset, &stop, &mut |f| {
            u.packet(Packet { time: now(), mhz: f.carrier_hz / 1e6, snr_db: f.snr_db, payload: f.payload });
        });
        u.finish();
        return;
    }
    let (mut sink, carrier): (Box<dyn Sink>, f64) = match a.protocol {
        Protocol::Uponor => (
            Box::new(Uponor {
                c,
                dec: home_rf_uponor::Decoder::new(a.fc, a.fs),
                keep: a.controllers.clone(),
                table: Table { names, state: BTreeMap::new() },
            }),
            home_rf_uponor::CARRIER_HZ,
        ),
        Protocol::Wmbus => {
            if a.meters.is_empty() {
                eprintln!("no --meters given: logging every meter in range, the neighbours' too");
            }
            (
                Box::new(Wmbus {
                    c,
                    dec: home_rf_wmbus::Decoder::new(a.fc, a.fs),
                    keep: a.meters.clone(),
                    table: Meters { names, state: BTreeMap::new() },
                }),
                home_rf_wmbus::CARRIER_HZ,
            )
        }
    };
    let block = (a.fs * 0.25) as usize * 2;
    let mut buf = vec![0u8; block];

    if let Some(path) = &a.file {
        let mut f = BufReader::new(File::open(path).unwrap_or_else(|e| die(&format!("{path}: {e}"))));
        let t0 = now();
        let mut done = 0usize;
        loop {
            let n = read_full(&mut f, &mut buf);
            if n < 2 {
                break;
            }
            done += n;
            sink.feed(&buf[..n & !1], t0 + done as f64 / 2.0 / a.fs);
        }
        sink.finish();
        return;
    }

    let mut child = Command::new("rtl_sdr")
        .args(["-f", &format!("{}", a.fc as u64), "-s", &format!("{}", a.fs as u64)])
        .args(["-g", &a.gain, "-p", &a.ppm, "-"])
        .stdout(Stdio::piped())
        .stderr(Stdio::null())
        .spawn()
        .unwrap_or_else(|e| die(&format!("cannot start rtl_sdr ({e}); install librtlsdr")));
    println!(
        "listening on {:.3} MHz (gain {} dB), logging to {} - Ctrl-C to stop",
        carrier / 1e6,
        a.gain,
        a.log
    );
    let mut out = child.stdout.take().expect("piped stdout");
    while !stop.load(Ordering::SeqCst) {
        let n = read_full(&mut out, &mut buf);
        if n < block {
            break;
        }
        sink.feed(&buf, now());
    }
    let _ = child.kill();
    let _ = child.wait();
    sink.finish();
}

fn read_full(r: &mut impl Read, buf: &mut [u8]) -> usize {
    let mut n = 0;
    while n < buf.len() {
        match r.read(&mut buf[n..]) {
            Ok(0) => break,
            Ok(k) => n += k,
            Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
            Err(_) => break,
        }
    }
    n
}
