//! Runtime: explicit delivery semantics for everything that crosses a thread
//! boundary, plus (as the architecture grows) task lifecycle and shutdown.
//!
//! Two delivery classes, both bounded and both non-blocking for producers:
//!
//! * **Latest-value** (`Attitude`, `Position`, ~50 Hz each) — stored per vehicle
//!   in [`LatestStore`]. Overwriting an old sample is coalescing, not loss: the
//!   UI only needs the newest sample, so these never occupy the queue and never
//!   increment the drop counters.
//! * **Discrete** (heartbeats, ACKs, mission traffic, link state, TX errors) —
//!   pushed onto a bounded queue. A short retry absorbs a transient UI stall;
//!   if the queue stays full the event is counted as dropped and the producer
//!   keeps running. A closed queue means the consumer is gone and the producer
//!   must stop.

use crate::telemetry::{Event, LatestStore, Stats, is_latest_value_kind};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Mutex, mpsc};
use std::thread;
use std::time::Duration;

/// One-shot shutdown signal shared by every background task (transport links,
/// log writer, command service). Hooks run exactly once when the signal is
/// triggered; tasks poll [`Shutdown::is_triggered`] at loop points so they can
/// flush and stop instead of being killed mid-write.
#[derive(Default)]
pub struct Shutdown {
    triggered: AtomicBool,
    hooks: Mutex<Vec<Box<dyn FnOnce() + Send>>>,
}

impl Shutdown {
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers a hook to run on shutdown. If shutdown already happened the
    /// hook runs immediately, so late subscribers still clean up.
    pub fn on_shutdown(&self, hook: impl FnOnce() + Send + 'static) {
        let already = self.triggered.load(Ordering::SeqCst);
        if already {
            hook();
            return;
        }
        let mut hooks = self.hooks.lock().unwrap_or_else(|e| e.into_inner());
        if self.triggered.load(Ordering::SeqCst) {
            drop(hooks);
            hook();
        } else {
            hooks.push(Box::new(hook));
        }
    }

    /// Fires the signal and runs every registered hook exactly once.
    pub fn trigger(&self) {
        if self.triggered.swap(true, Ordering::SeqCst) {
            return;
        }
        let hooks = std::mem::take(&mut *self.hooks.lock().unwrap_or_else(|e| e.into_inner()));
        for hook in hooks {
            hook();
        }
    }

    pub fn is_triggered(&self) -> bool {
        self.triggered.load(Ordering::SeqCst)
    }
}

/// How many discrete events may wait between a producer and the UI before we
/// start dropping.
pub const CHANNEL_CAPACITY: usize = 256;

/// Retries × 1 ms for critical discrete events when the queue is momentarily
/// full.
pub const CRITICAL_SEND_RETRIES: u32 = 20;

/// Delivers one event according to its class. Returns `false` only when the
/// consumer is gone and the producer should shut down.
pub fn forward(
    tx: &mpsc::SyncSender<Event>,
    event: Event,
    stats: &Stats,
    latest: &LatestStore,
) -> bool {
    if is_latest_value_kind(&event.kind) {
        latest.store(event);
        return true;
    }
    let mut event = event;
    let mut attempts = 0;
    loop {
        match tx.try_send(event) {
            Ok(()) => return true,
            Err(mpsc::TrySendError::Full(e)) => {
                attempts += 1;
                if attempts > CRITICAL_SEND_RETRIES {
                    stats.count_drop(&e.kind);
                    return true;
                }
                thread::sleep(Duration::from_millis(1));
                event = e;
            }
            Err(mpsc::TrySendError::Disconnected(_)) => return false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::{EndpointId, Scope, VehicleKey};
    use crate::telemetry::TelemetryEvent;
    use std::sync::Arc;
    use std::sync::atomic::Ordering;

    fn vehicle_scope() -> Scope {
        Scope::Vehicle(VehicleKey {
            endpoint: EndpointId::MAIN,
            sysid: 1,
        })
    }

    #[test]
    fn high_freq_events_coalesce_latest_instead_of_dropping() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let stats = Stats::default();
        let latest = LatestStore::default();
        // Fill the queue with a discrete event nobody reads
        assert!(forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Heartbeat {
                    base_mode: None,
                    custom_mode: None,
                }
            ),
            &stats,
            &latest
        ));
        // Attitude/Position go to LatestStore even when the channel is full
        assert!(forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Attitude {
                    roll_deg: 0.0,
                    pitch_deg: 0.0,
                    yaw_deg: 0.0
                }
            ),
            &stats,
            &latest
        ));
        assert!(forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Position {
                    lat: 1.0,
                    lon: 2.0,
                    alt_m: 3.0,
                    relative_alt_m: None,
                    vx_mps: None,
                    vy_mps: None,
                    vz_mps: None,
                }
            ),
            &stats,
            &latest
        ));
        // Overwrite with newer samples — last write wins, still no drops
        assert!(forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Attitude {
                    roll_deg: 1.0,
                    pitch_deg: 2.0,
                    yaw_deg: 3.0
                }
            ),
            &stats,
            &latest
        ));
        assert_eq!(stats.dropped.load(Ordering::Relaxed), 0);
        assert_eq!(stats.dropped_attitude.load(Ordering::Relaxed), 0);
        assert_eq!(stats.dropped_position.load(Ordering::Relaxed), 0);
        let key = VehicleKey {
            endpoint: EndpointId::MAIN,
            sysid: 1,
        };
        let att = latest.attitude(key).expect("attitude stored");
        assert!(matches!(
            att.kind,
            TelemetryEvent::Attitude { roll_deg: 1.0, .. }
        ));
        assert!(latest.position(key).is_some());
        // Latest-value storage is per vehicle: another vehicle sees nothing
        let other = VehicleKey {
            endpoint: EndpointId::MAIN,
            sysid: 2,
        };
        assert!(latest.attitude(other).is_none());
        assert!(latest.position(other).is_none());
    }

    #[test]
    fn critical_full_channel_drops_after_retry_not_block() {
        let (tx, _rx) = mpsc::sync_channel(1);
        let stats = Stats::default();
        let latest = LatestStore::default();
        assert!(forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Heartbeat {
                    base_mode: None,
                    custom_mode: None,
                }
            ),
            &stats,
            &latest
        ));
        // Channel holds one event and nobody reads: after retries, count as dropped
        assert!(forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Heartbeat {
                    base_mode: None,
                    custom_mode: None,
                }
            ),
            &stats,
            &latest
        ));
        assert_eq!(stats.dropped.load(Ordering::Relaxed), 1);
        assert_eq!(stats.dropped_heartbeat.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn shutdown_runs_hooks_exactly_once() {
        use std::sync::atomic::AtomicUsize;
        let shutdown = Shutdown::new();
        let runs = Arc::new(AtomicUsize::new(0));
        let counted = Arc::clone(&runs);
        shutdown.on_shutdown(move || {
            counted.fetch_add(1, Ordering::SeqCst);
        });
        assert!(!shutdown.is_triggered());
        shutdown.trigger();
        shutdown.trigger();
        assert!(shutdown.is_triggered());
        assert_eq!(runs.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn hook_registered_after_shutdown_runs_immediately() {
        use std::sync::atomic::AtomicUsize;
        let shutdown = Shutdown::new();
        shutdown.trigger();
        let runs = Arc::new(AtomicUsize::new(0));
        let counted = Arc::clone(&runs);
        shutdown.on_shutdown(move || {
            counted.fetch_add(1, Ordering::SeqCst);
        });
        assert_eq!(runs.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn closed_channel_stops_the_receiver() {
        let (tx, rx) = mpsc::sync_channel(1);
        drop(rx);
        assert!(!forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Heartbeat {
                    base_mode: None,
                    custom_mode: None,
                }
            ),
            &Stats::default(),
            &LatestStore::default()
        ));
        // Latest-value kinds still succeed (UI gone is irrelevant for coalescing)
        assert!(forward(
            &tx,
            Event::now(
                vehicle_scope(),
                TelemetryEvent::Attitude {
                    roll_deg: 0.0,
                    pitch_deg: 0.0,
                    yaw_deg: 0.0
                }
            ),
            &Stats::default(),
            &LatestStore::default()
        ));
    }
}
