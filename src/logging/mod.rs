use crate::ids::{EndpointId, Scope, VehicleKey};
use crate::runtime::forward;
use crate::telemetry::{Event, LatestStore, Stats, TelemetryEvent, TransportEvent};
use serde::{Deserialize, Serialize};
use std::fs::{self, File};
use std::io::{self, BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, mpsc};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

// One JSON line of a flight log: milliseconds since log start + the event.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LogRecord {
    pub t_ms: u64,
    pub kind: TelemetryEvent,
}

// Appends records to logs/flight-<unix>.jsonl. Every failure is swallowed:
// a broken log must never take down the live link.
pub struct LogWriter {
    out: BufWriter<File>,
    start: Instant,
    last_flush: Instant,
    // Set on the first I/O or encode error; later writes become no-ops
    failed: bool,
}

impl LogWriter {
    // Creates logs/<dir>/flight-<unix>.jsonl. Err only if the file cannot be created;
    // callers treat that as "logging off".
    pub fn create_default(dir: &Path) -> io::Result<Self> {
        fs::create_dir_all(dir)?;
        let unix = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let path = dir.join(format!("flight-{unix}.jsonl"));
        Self::create_at(&path)
    }

    // Creates (truncates) a log at an exact path — used by tests and sample recording.
    pub fn create_at(path: &Path) -> io::Result<Self> {
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let file = File::create(path)?;
        Ok(Self {
            out: BufWriter::new(file),
            start: Instant::now(),
            last_flush: Instant::now(),
            failed: false,
        })
    }

    // Writes one line and flushes about once a second. Never panics.
    pub fn write(&mut self, kind: &TelemetryEvent) {
        if self.failed {
            return;
        }
        let t_ms = u64::try_from(self.start.elapsed().as_millis()).unwrap_or(u64::MAX);
        let record = LogRecord {
            t_ms,
            kind: kind.clone(),
        };
        let Ok(line) = serde_json::to_string(&record) else {
            self.failed = true;
            return;
        };
        if writeln!(self.out, "{line}").is_err() {
            self.failed = true;
            return;
        }
        if self.last_flush.elapsed() >= Duration::from_secs(1) {
            if self.out.flush().is_err() {
                self.failed = true;
            } else {
                self.last_flush = Instant::now();
            }
        }
    }
}

impl Drop for LogWriter {
    fn drop(&mut self) {
        let _ = self.out.flush();
    }
}

// Message sent to the log thread.
enum LogMsg {
    Event(TelemetryEvent),
    Shutdown,
}

/// Cloneable handle to the dedicated log thread. `write` is a channel send —
/// the caller (a transport task) never blocks on disk — and `shutdown` flushes
/// the file and joins the thread so nothing is lost on exit.
#[derive(Clone)]
pub struct LogHandle {
    tx: mpsc::Sender<LogMsg>,
    join: Arc<Mutex<Option<thread::JoinHandle<()>>>>,
}

impl LogHandle {
    pub fn write(&self, kind: &TelemetryEvent) {
        // A closed log thread must never stop telemetry.
        let _ = self.tx.send(LogMsg::Event(kind.clone()));
    }

    // Asks the writer to stop, then waits for it to flush. Idempotent.
    pub fn shutdown(&self) {
        let _ = self.tx.send(LogMsg::Shutdown);
        let join = self.join.lock().unwrap_or_else(|e| e.into_inner()).take();
        if let Some(handle) = join {
            let _ = handle.join();
        }
    }
}

// Moves a [`LogWriter`] onto its own OS thread and returns the handle used to
// feed it. Dropping every handle also ends the thread (flush on drop).
pub fn spawn_writer(writer: LogWriter) -> LogHandle {
    let (tx, rx) = mpsc::channel::<LogMsg>();
    let join = thread::spawn(move || {
        let mut writer = writer;
        while let Ok(msg) = rx.recv() {
            match msg {
                LogMsg::Event(kind) => writer.write(&kind),
                LogMsg::Shutdown => break,
            }
        }
    });
    LogHandle {
        tx,
        join: Arc::new(Mutex::new(Some(join))),
    }
}

// Parses one JSONL line; damaged lines yield None (skipped by the reader).
pub fn parse_line(line: &str) -> Option<LogRecord> {
    serde_json::from_str(line).ok()
}

// Reads every well-formed line of a log, skipping damaged ones.
pub fn load_records(path: &Path) -> io::Result<Vec<LogRecord>> {
    let file = File::open(path)?;
    let reader = BufReader::new(file);
    let mut records = Vec::new();
    for line in reader.lines() {
        let Ok(line) = line else { continue };
        if let Some(record) = parse_line(&line) {
            records.push(record);
        }
    }
    Ok(records)
}

// Recorded logs do not store the sender's system id, so replayed telemetry is
// attributed to one synthetic vehicle on the synthetic replay endpoint, while
// link-level records stay endpoint-scoped exactly like live ones.
fn scope_for(kind: &TelemetryEvent) -> Scope {
    match kind {
        TelemetryEvent::Transport(_) | TelemetryEvent::TxError(_) => {
            Scope::endpoint(EndpointId::REPLAY)
        }
        _ => Scope::vehicle(VehicleKey::REPLAY),
    }
}

// Replays a log into the UI at the recorded inter-event gaps, looping
// forever. Each event is re-stamped with Instant::now() so the UI ages data
// from replay time, not from the recording. Returns false if the channel closed.
pub fn replay_once(
    records: &[LogRecord],
    tx: &mpsc::SyncSender<Event>,
    stats: &Stats,
    latest: &LatestStore,
) -> bool {
    let Some(first) = records.first() else {
        return true;
    };
    let mut prev_t = first.t_ms;
    for record in records {
        let delay = record.t_ms.saturating_sub(prev_t);
        prev_t = record.t_ms;
        if delay > 0 {
            thread::sleep(Duration::from_millis(delay));
        }
        let event = Event {
            scope: scope_for(&record.kind),
            received_at: Instant::now(),
            kind: record.kind.clone(),
        };
        if !forward(tx, event, stats, latest) {
            return false;
        }
    }
    true
}

// Background replayer: load once, then replay_once in a loop until the UI goes away.
pub fn spawn_replayer(
    path: PathBuf,
    tx: mpsc::SyncSender<Event>,
    stats: Arc<Stats>,
    latest: Arc<LatestStore>,
) {
    thread::spawn(move || {
        let records = match load_records(&path) {
            Ok(r) if !r.is_empty() => r,
            Ok(_) => {
                let event = Event::now(
                    Scope::endpoint(EndpointId::REPLAY),
                    TelemetryEvent::Transport(TransportEvent::Failed(format!(
                        "replay log empty: {}",
                        path.display()
                    ))),
                );
                let _ = forward(&tx, event, &stats, &latest);
                return;
            }
            Err(e) => {
                let event = Event::now(
                    Scope::endpoint(EndpointId::REPLAY),
                    TelemetryEvent::Transport(TransportEvent::Failed(format!(
                        "replay open failed: {e}"
                    ))),
                );
                let _ = forward(&tx, event, &stats, &latest);
                return;
            }
        };
        while replay_once(&records, &tx, &stats, &latest) {}
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::VehicleKey;
    use std::time::Instant;

    #[test]
    fn json_roundtrip_preserves_event() {
        let original = LogRecord {
            t_ms: 1234,
            kind: TelemetryEvent::Position {
                lat: 47.397742,
                lon: 8.545594,
                alt_m: 488.0,
                relative_alt_m: None,
                vx_mps: None,
                vy_mps: None,
                vz_mps: None,
            },
        };
        let line = serde_json::to_string(&original).expect("serialize");
        let parsed = parse_line(&line).expect("parse");
        assert_eq!(parsed, original);

        let hb = LogRecord {
            t_ms: 0,
            kind: TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            },
        };
        assert_eq!(
            parse_line(&serde_json::to_string(&hb).unwrap()).unwrap(),
            hb
        );

        let tr = LogRecord {
            t_ms: 9,
            kind: TelemetryEvent::Transport(TransportEvent::Failed("boom".into())),
        };
        assert_eq!(
            parse_line(&serde_json::to_string(&tr).unwrap()).unwrap(),
            tr
        );
    }

    #[test]
    fn log_handle_writes_off_thread_and_shutdown_flushes() {
        let path =
            std::env::temp_dir().join(format!("mini-gcs-handle-{}.jsonl", std::process::id()));
        let writer = LogWriter::create_at(&path).expect("create log");
        let handle = spawn_writer(writer);
        for i in 0..5u8 {
            handle.write(&TelemetryEvent::Heartbeat {
                base_mode: Some(i),
                custom_mode: Some(u32::from(i)),
            });
        }
        // shutdown joins the thread, so the records are on disk by now
        handle.shutdown();
        handle.shutdown(); // idempotent
        let records = load_records(&path).expect("read log");
        let _ = fs::remove_file(&path);
        assert_eq!(records.len(), 5);
        assert!(matches!(
            records[0].kind,
            TelemetryEvent::Heartbeat {
                base_mode: Some(0),
                ..
            }
        ));
    }

    #[test]
    fn dropping_every_handle_ends_the_writer_thread() {
        let path = std::env::temp_dir().join(format!("mini-gcs-drop-{}.jsonl", std::process::id()));
        let writer = LogWriter::create_at(&path).expect("create log");
        let handle = spawn_writer(writer);
        handle.write(&TelemetryEvent::Transport(TransportEvent::Up));
        drop(handle);
        // The writer exits on channel close and flushes in Drop; wait for it by
        // polling the file until the record appears.
        let deadline = Instant::now() + Duration::from_secs(5);
        loop {
            if load_records(&path).map(|r| !r.is_empty()).unwrap_or(false) {
                break;
            }
            assert!(Instant::now() < deadline, "log never flushed");
            thread::sleep(Duration::from_millis(10));
        }
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn damaged_lines_are_skipped() {
        let path =
            std::env::temp_dir().join(format!("mini-gcs-damaged-{}.jsonl", std::process::id()));
        let good = serde_json::to_string(&LogRecord {
            t_ms: 10,
            kind: TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            },
        })
        .unwrap();
        let content = format!(
            "not json at all\n{good}\n{{\"t_ms\":1,\"kind\":\n}}\n{{\"t_ms\":2,\"kind\":\"Nope\"}}\n"
        );
        fs::write(&path, content).unwrap();
        let records = load_records(&path).unwrap();
        let _ = fs::remove_file(&path);
        assert_eq!(records.len(), 1);
        assert_eq!(records[0].t_ms, 10);
        assert_eq!(
            records[0].kind,
            TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }
        );
    }

    #[test]
    fn replay_preserves_order_and_gaps() {
        // Three events with 40 ms gaps: order must hold and total time >= 80 ms
        let records = vec![
            LogRecord {
                t_ms: 0,
                kind: TelemetryEvent::Heartbeat {
                    base_mode: None,
                    custom_mode: None,
                },
            },
            LogRecord {
                t_ms: 40,
                kind: TelemetryEvent::Attitude {
                    roll_deg: 1.0,
                    pitch_deg: 2.0,
                    yaw_deg: 3.0,
                },
            },
            LogRecord {
                t_ms: 80,
                kind: TelemetryEvent::Position {
                    lat: 1.0,
                    lon: 2.0,
                    alt_m: 3.0,
                    relative_alt_m: None,
                    vx_mps: None,
                    vy_mps: None,
                    vz_mps: None,
                },
            },
        ];
        let (tx, rx) = mpsc::sync_channel(16);
        let stats = Stats::default();
        let latest = LatestStore::default();
        let started = Instant::now();
        assert!(replay_once(&records, &tx, &stats, &latest));
        drop(tx);

        // Discrete Heartbeat rides the channel; Attitude/Position are latest-value.
        let mut kinds = Vec::new();
        let mut stamps = Vec::new();
        while let Ok(ev) = rx.recv() {
            kinds.push(ev.kind);
            stamps.push(ev.received_at);
        }
        let elapsed = started.elapsed();

        assert_eq!(kinds.len(), 1, "only Heartbeat should be on the channel");
        assert_eq!(
            kinds[0],
            TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }
        );
        let att = latest
            .attitude(VehicleKey::REPLAY)
            .expect("attitude coalesced into latest");
        assert!(matches!(att.kind, TelemetryEvent::Attitude { .. }));
        let pos = latest
            .position(VehicleKey::REPLAY)
            .expect("position coalesced into latest");
        assert!(matches!(pos.kind, TelemetryEvent::Position { .. }));
        // Recorded gaps: 40 + 40 = 80 ms of sleep (allow a little slack the other way only)
        assert!(
            elapsed >= Duration::from_millis(80),
            "replay finished too fast: {elapsed:?}"
        );
        // received_at must be fresh wall-clock stamps
        assert!(stamps[0] <= att.received_at);
        assert!(att.received_at <= pos.received_at);
    }

    #[test]
    fn log_writer_records_and_roundtrips() {
        let path =
            std::env::temp_dir().join(format!("mini-gcs-write-{}.jsonl", std::process::id()));
        {
            let mut writer = LogWriter::create_at(&path).unwrap();
            writer.write(&TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            });
            writer.write(&TelemetryEvent::Attitude {
                roll_deg: 0.5,
                pitch_deg: -0.5,
                yaw_deg: 90.0,
            });
            // Drop flushes
        }
        let records = load_records(&path).unwrap();
        let _ = fs::remove_file(&path);
        assert_eq!(records.len(), 2);
        assert_eq!(
            records[0].kind,
            TelemetryEvent::Heartbeat {
                base_mode: None,
                custom_mode: None,
            }
        );
        assert!(
            matches!(records[1].kind, TelemetryEvent::Attitude { .. }),
            "second record should be attitude"
        );
        assert!(records[1].t_ms >= records[0].t_ms);
    }

    #[test]
    fn empty_records_replay_returns_true_immediately() {
        let (tx, rx) = mpsc::sync_channel(4);
        let stats = Stats::default();
        let latest = LatestStore::default();
        assert!(replay_once(&[], &tx, &stats, &latest));
        drop(tx);
        assert!(rx.recv().is_err());
    }

    #[test]
    fn committed_sample_log_is_valid_and_ordered() {
        let path = Path::new("samples/flight-sample.jsonl");
        let Ok(records) = load_records(path) else {
            // Sample not present (e.g. partial checkout) — nothing to assert
            return;
        };
        assert!(!records.is_empty(), "sample log must not be empty");
        // Every line already survived parse_line inside load_records; check ordering
        for pair in records.windows(2) {
            assert!(
                pair[1].t_ms >= pair[0].t_ms,
                "t_ms must be non-decreasing: {} then {}",
                pair[0].t_ms,
                pair[1].t_ms
            );
        }
        // Covers ~20 s of live traffic (full 30 s exceeds the 200 KB sample budget)
        let span = records.last().unwrap().t_ms - records.first().unwrap().t_ms;
        assert!(
            span >= 15_000,
            "sample should span at least 15 s, got {span} ms"
        );
    }

    fn temp_log(name: &str) -> PathBuf {
        std::env::temp_dir().join(format!("mini-gcs-{name}-{}.jsonl", std::process::id()))
    }

    #[test]
    fn spawn_replayer_replays_records_in_order_until_the_ui_goes_away() {
        let path = temp_log("replay-happy");
        let records = [
            LogRecord {
                t_ms: 0,
                kind: TelemetryEvent::Heartbeat {
                    base_mode: Some(29),
                    custom_mode: Some(50593792),
                },
            },
            LogRecord {
                t_ms: 5,
                kind: TelemetryEvent::Battery {
                    voltage_mv: 16200,
                    remaining_pct: 99,
                    current_ca: -1,
                },
            },
            LogRecord {
                t_ms: 10,
                kind: TelemetryEvent::MissionCurrent { seq: 3 },
            },
        ];
        let mut body = String::new();
        for record in &records {
            body.push_str(&serde_json::to_string(record).expect("serialize record"));
            body.push('\n');
        }
        fs::write(&path, body).expect("write replay log");

        let (tx, rx) = mpsc::sync_channel(16);
        let stats = Arc::new(Stats::default());
        let latest = Arc::new(LatestStore::default());
        spawn_replayer(path.clone(), tx, Arc::clone(&stats), Arc::clone(&latest));

        // The first cycle arrives in order; the loop then restarts the file,
        // so only the first `records.len()` events are asserted.
        let mut seen = Vec::new();
        for _ in records {
            let ev = rx
                .recv_timeout(Duration::from_secs(2))
                .expect("replayed event");
            assert_eq!(ev.scope, Scope::vehicle(VehicleKey::REPLAY));
            seen.push(ev.kind);
        }
        assert_eq!(
            seen,
            vec![
                TelemetryEvent::Heartbeat {
                    base_mode: Some(29),
                    custom_mode: Some(50593792),
                },
                TelemetryEvent::Battery {
                    voltage_mv: 16200,
                    remaining_pct: 99,
                    current_ca: -1,
                },
                TelemetryEvent::MissionCurrent { seq: 3 },
            ]
        );

        // Consumer gone: the replay loop stops on its next send.
        drop(rx);
        let _ = fs::remove_file(&path);
    }

    #[test]
    fn spawn_replayer_reports_a_missing_file_as_a_failed_transport_event() {
        let path = temp_log("replay-missing");
        let _ = fs::remove_file(&path);
        let (tx, rx) = mpsc::sync_channel(8);
        let stats = Arc::new(Stats::default());
        let latest = Arc::new(LatestStore::default());
        spawn_replayer(path, tx, Arc::clone(&stats), Arc::clone(&latest));

        let ev = rx
            .recv_timeout(Duration::from_secs(2))
            .expect("failure event");
        assert_eq!(ev.scope, Scope::endpoint(EndpointId::REPLAY));
        match ev.kind {
            TelemetryEvent::Transport(TransportEvent::Failed(msg)) => {
                assert!(msg.contains("replay open failed"), "got: {msg}");
            }
            other => panic!("expected transport failure, got {other:?}"),
        }
    }

    #[test]
    fn spawn_replayer_reports_an_empty_file_as_a_failed_transport_event() {
        let path = temp_log("replay-empty");
        fs::write(&path, "").expect("write empty log");
        let (tx, rx) = mpsc::sync_channel(8);
        let stats = Arc::new(Stats::default());
        let latest = Arc::new(LatestStore::default());
        spawn_replayer(path.clone(), tx, Arc::clone(&stats), Arc::clone(&latest));

        let ev = rx
            .recv_timeout(Duration::from_secs(2))
            .expect("failure event");
        assert_eq!(ev.scope, Scope::endpoint(EndpointId::REPLAY));
        match ev.kind {
            TelemetryEvent::Transport(TransportEvent::Failed(msg)) => {
                assert!(msg.contains("replay log empty"), "got: {msg}");
            }
            other => panic!("expected transport failure, got {other:?}"),
        }
        let _ = fs::remove_file(&path);
    }
}
