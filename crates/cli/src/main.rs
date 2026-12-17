//! `home-rf`: log home radio devices from an RTL-SDR dongle or a recording. Today one
//! protocol, `uponor` (Uponor Smatrix Wave thermostats).

use std::collections::{BTreeMap, HashMap, HashSet};
use std::fs::{File, OpenOptions};
use std::io::{BufReader, Read, Write};
use std::process::{Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{SystemTime, UNIX_EPOCH};

use chrono::{Local, TimeZone};
use home_rf_uponor::{parse, to_json, Decoder, Packet, CARRIER_HZ, SAMPLE_RATE, TUNE_HZ};

const HELP: &str = "\
home-rf - receive-only decoder for home radio devices on 868 MHz, with an RTL-SDR

USAGE:
  home-rf uponor [options]                live from an RTL-SDR (starts rtl_sdr itself)
  home-rf uponor --file cap.cu8 --fc 868000000 --fs 2400000

PROTOCOLS:
  uponor               Uponor Smatrix Wave thermostats and controllers (868.275 MHz)

OPTIONS:
  --file PATH          decode a recorded .cu8 file instead of the dongle
  --fc HZ              centre frequency (default 868200000)
  --fs HZ              sample rate (default 1024000)
  --gain DB            tuner gain (default 15; a near controller overloads at 30)
  --ppm N              dongle frequency correction (default 0)
  --log PATH           JSON-lines file to append packets to (default uponor.jsonl)
  --names PATH         JSON file {\"1a2b\": \"Living room\", ...} naming thermostats
  --controllers IDS    comma-separated controller ids to keep, e.g. 1e2c; the radio also
                       carries the neighbours' systems
  --quiet              no line per packet, only the table
  -h, --help           this text
";

struct Args {
    file: Option<String>,
    fc: f64,
    fs: f64,
    gain: String,
    ppm: String,
    log: String,
    names: Option<String>,
    controllers: HashSet<String>,
    quiet: bool,
}

fn args() -> Args {
    let mut a = Args {
        file: None,
        fc: TUNE_HZ,
        fs: SAMPLE_RATE,
        gain: "15".into(),
        ppm: "0".into(),
        log: "uponor.jsonl".into(),
        names: None,
        controllers: HashSet::new(),
        quiet: false,
    };
    let mut it = std::env::args().skip(1).peekable();
    match it.next().as_deref() {
        Some("uponor") => {}
        Some("-h" | "--help") | None => {
            print!("{HELP}");
            std::process::exit(0)
        }
        Some(other) => die(&format!("unknown protocol {other}\n\n{HELP}")),
    }
    while let Some(k) = it.next() {
        let mut val = |name: &str| it.next().unwrap_or_else(|| die(&format!("{name} needs a value")));
        match k.as_str() {
            "--file" => a.file = Some(val("--file")),
            "--fc" => a.fc = val("--fc").parse().unwrap_or_else(|_| die("--fc: a number in Hz")),
            "--fs" => a.fs = val("--fs").parse().unwrap_or_else(|_| die("--fs: a number in Hz")),
            "--gain" => a.gain = val("--gain"),
            "--ppm" => a.ppm = val("--ppm"),
            "--log" => a.log = val("--log"),
            "--names" => a.names = Some(val("--names")),
            "--controllers" => {
                a.controllers = val("--controllers")
                    .split(',')
                    .map(|s| s.trim().to_lowercase())
                    .filter(|s| !s.is_empty())
                    .collect()
            }
            "--quiet" => a.quiet = true,
            "-h" | "--help" => {
                print!("{HELP}");
                std::process::exit(0)
            }
            _ => die(&format!("unknown option {k}\n\n{HELP}")),
        }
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

fn main() {
    let a = args();
    let names: HashMap<String, String> = match &a.names {
        Some(p) => {
            let f = File::open(p).unwrap_or_else(|e| die(&format!("{p}: {e}")));
            serde_json::from_reader(f).unwrap_or_else(|e| die(&format!("{p}: {e}")))
        }
        None => HashMap::new(),
    };
    let mut log = OpenOptions::new()
        .create(true)
        .append(true)
        .open(&a.log)
        .unwrap_or_else(|e| die(&format!("{}: {e}", a.log)));
    let mut table = Table { names: names.clone(), state: BTreeMap::new() };
    let mut seen: HashMap<Vec<u8>, f64> = HashMap::new();
    let live = a.file.is_none();
    let quiet = a.quiet;
    let keep = a.controllers.clone();

    let mut on_packet = |pk: Packet| {
        let r = parse(&pk.payload);
        if !keep.is_empty() && !r.controller.as_ref().is_some_and(|c| keep.contains(c)) {
            return;
        }
        // Thermostats and controllers repeat themselves; drop exact repeats within 3 s.
        if live {
            let t = now();
            if seen.get(&pk.payload).is_some_and(|last| t - last < 3.0) {
                return;
            }
            seen.insert(pk.payload.clone(), t);
            seen.retain(|_, last| t - *last < 60.0);
        }
        let time = iso(pk.time);
        let _ = writeln!(log, "{}", serde_json::Value::Object(to_json(&pk, &time)));
        let _ = log.flush();
        if !quiet {
            let tid = r.thermostat.clone().unwrap_or_else(|| "?".into());
            let vals: Vec<String> = ["room_c", "setpoint_c"]
                .iter()
                .filter_map(|k| r.get(k).map(|v| format!("{k}={v}")))
                .collect();
            println!(
                "{} {:<10} {:<4} {} {}",
                &time[11..23],
                r.from().as_str(),
                tid,
                names.get(&tid).map_or("", |s| s.as_str()),
                vals.join(" ")
            );
        }
        table.update(&pk, &time);
    };

    let mut dec = Decoder::new(a.fc, a.fs);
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
            dec.feed(&buf[..n & !1], t0 + done as f64 / 2.0 / a.fs, &mut on_packet);
        }
        drop(on_packet);
        table.print();
        return;
    }

    let stop = Arc::new(AtomicBool::new(false));
    {
        let stop = stop.clone();
        // rtl_sdr gets the same Ctrl-C and closes its output; then the table is printed.
        let _ = ctrlc::set_handler(move || stop.store(true, Ordering::SeqCst));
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
        CARRIER_HZ / 1e6,
        a.gain,
        a.log
    );
    let mut out = child.stdout.take().expect("piped stdout");
    while !stop.load(Ordering::SeqCst) {
        let n = read_full(&mut out, &mut buf);
        if n < block {
            break;
        }
        dec.feed(&buf, now(), &mut on_packet);
    }
    let _ = child.kill();
    let _ = child.wait();
    drop(on_packet);
    table.print();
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
