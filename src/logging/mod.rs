use crate::mavlink::forward;
use crate::telemetry::{Event, SharedLatest, Stats, TelemetryEvent, TransportEvent};
use serde::{Deserialize, Serialize};
use std::fs::{self, File};
use std::io::{self, BufRead, BufReader, BufWriter, Write};
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::mpsc;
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

// Replays a log into the UI at the recorded inter-event gaps, looping
// forever. Each event is re-stamped with Instant::now() so the UI ages data
// from replay time, not from the recording. Returns false if the channel closed.
pub fn replay_once(
    records: &[LogRecord],
    tx: &mpsc::SyncSender<Event>,
    stats: &Stats,
    latest: &SharedLatest,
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
    latest: Arc<SharedLatest>,
) {
    thread::spawn(move || {
        let records = match load_records(&path) {
            Ok(r) if !r.is_empty() => r,
            Ok(_) => {
                let event = Event::now(TelemetryEvent::Transport(TransportEvent::Failed(format!(
                    "replay log empty: {}",
                    path.display()
                ))));
                let _ = forward(&tx, event, &stats, &latest);
                return;
            }
            Err(e) => {
                let event = Event::now(TelemetryEvent::Transport(TransportEvent::Failed(format!(
                    "replay open failed: {e}"
                ))));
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
        let latest = SharedLatest::default();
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
        let att = latest.attitude().expect("attitude coalesced into latest");
        assert!(matches!(att.kind, TelemetryEvent::Attitude { .. }));
        let pos = latest.position().expect("position coalesced into latest");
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
        let latest = SharedLatest::default();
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
}
