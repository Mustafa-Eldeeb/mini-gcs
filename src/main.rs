mod app;
mod commands;
mod ids;
mod logging;
mod mission;
mod navigation;
mod protocol;
mod runtime;
mod telemetry;
mod transport;
mod ui;
mod vehicle;

use app::{CliArgs, parse_cli};
use ids::EndpointId;
use logging::LogWriter;
use runtime::{CHANNEL_CAPACITY, Shutdown};
use std::path::Path;
use std::sync::{Arc, Mutex, mpsc};
use telemetry::{LatestStore, Stats};
use transport::{Links, spawn_receiver, spawn_sender};
use ui::GcsApp;

fn main() -> eframe::Result<()> {
    let args = parse_cli(std::env::args());
    let CliArgs { endpoints, replay } = args;

    let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
    let stats = Arc::new(Stats::default());
    let latest = Arc::new(LatestStore::default());
    // One signal for every background task: transport links, log writer.
    let shutdown = Arc::new(Shutdown::new());
    // One connection slot per endpoint; commands route by the vehicle's key.
    let links = Links::default();

    // Command service: the single place that builds and sends MAVLink
    // commands. The UI only posts requests and reads the shared state.
    let (requests_tx, requests_rx) = mpsc::channel();
    let command_state = Arc::new(Mutex::new(commands::State::default()));
    let service_links = links.clone();
    app::spawn_service(
        Arc::new(move |key, msg| service_links.send(key, msg)),
        tx.clone(),
        Arc::clone(&stats),
        Arc::clone(&latest),
        Arc::clone(&command_state),
        requests_rx,
    );

    let replay_mode = replay.is_some();
    if let Some(path) = replay {
        // Replay: feed the UI from a log; no live link, no GCS heartbeat TX.
        logging::spawn_replayer(path.into(), tx, Arc::clone(&stats), Arc::clone(&latest));
    } else {
        // Live mode: log to logs/flight-<unix>.jsonl if the directory is
        // writable, then start one link per configured endpoint. Endpoint ids
        // run 0..=254; 255 is reserved for --replay.
        let log = LogWriter::create_default(Path::new("logs"))
            .ok()
            .map(logging::spawn_writer);
        if let Some(handle) = log.clone() {
            shutdown.on_shutdown(move || handle.shutdown());
        }
        for (index, address) in endpoints.iter().enumerate() {
            let id = EndpointId(u8::try_from(index).unwrap_or(u8::MAX - 1));
            let shared = links.entry(id);
            spawn_receiver(
                tx.clone(),
                Arc::clone(&stats),
                Arc::clone(&shared),
                id,
                address.clone(),
                log.clone(),
                Arc::clone(&latest),
                Arc::clone(&shutdown),
            );
            spawn_sender(
                shared,
                tx.clone(),
                Arc::clone(&stats),
                Arc::clone(&latest),
                id,
                Arc::clone(&shutdown),
            );
        }
    }

    eframe::run_native(
        "Mini GCS",
        eframe::NativeOptions {
            viewport: eframe::egui::ViewportBuilder::default()
                .with_inner_size([1600.0, 900.0])
                .with_min_inner_size([1100.0, 650.0]),
            ..Default::default()
        },
        Box::new(move |cc| {
            Ok(Box::new(GcsApp::new(
                rx,
                stats,
                cc.egui_ctx.clone(),
                replay_mode,
                requests_tx,
                command_state,
                latest,
                Arc::clone(&shutdown),
            )))
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commands::ArmResult;
    use crate::ids::VehicleKey;
    use crate::transport::SharedConn;
    use std::thread;
    use std::time::{Duration, Instant};
    use telemetry::{Event, LinkState, TelemetryEvent, TransportEvent, TransportState, link_state};

    // Waits for the first vehicle heartbeat on the event channel and returns
    // the routing key carried by its scope (endpoint + system id).
    fn wait_for_vehicle_key(rx: &mpsc::Receiver<Event>, timeout: Duration) -> Option<VehicleKey> {
        let deadline = Instant::now() + timeout;
        let mut key = None;
        while key.is_none() && Instant::now() < deadline {
            while let Ok(ev) = rx.try_recv()
                && matches!(ev.kind, TelemetryEvent::Heartbeat { .. })
                && let Some(found) = ev.scope.key()
                && found.is_commandable()
            {
                key = Some(found);
            }
            if key.is_none() {
                thread::sleep(Duration::from_millis(50));
            }
        }
        key
    }

    // --- PX4 SITL integration (ignored; needs docker container `px4-sitl`) ---
    //
    // Run with:
    //   docker run -d --network host --name px4-sitl px4io/px4-sitl:latest
    //   cargo test px4_sitl -- --ignored --nocapture
    //
    // PX4's GCS mavlink link binds UDP 18570 with no fixed peer: it streams to
    // whoever last sent it valid frames. `vehicle_status.gcs_connection_lost`
    // goes false once it accepts our GCS heartbeats; `telemetry_status` rx
    // counters on instance 0 track received frames on that link.

    fn docker(args: &[&str]) -> std::process::Output {
        std::process::Command::new("docker")
            .args(args)
            .output()
            .expect("docker CLI must be available")
    }

    fn container_running(name: &str) -> bool {
        let out = docker(&[
            "ps",
            "--filter",
            &format!("name={name}"),
            "--format",
            "{{.Names}}",
        ]);
        String::from_utf8_lossy(&out.stdout)
            .lines()
            .any(|l| l.trim() == name)
    }

    fn px4_gcs_link_healthy() -> bool {
        // gcs_connection_lost on vehicle_status flips false when PX4 accepts our heartbeat
        let out = docker(&[
            "exec",
            "px4-sitl",
            "sh",
            "-c",
            "timeout 2 /opt/px4/bin/px4-listener vehicle_status 2>/dev/null",
        ]);
        let text = String::from_utf8_lossy(&out.stdout);
        text.contains("gcs_connection_lost: False")
    }

    fn px4_gcs_rx_count() -> u64 {
        // Instance 0 is the first mavlink start = GCS link on 18570
        let out = docker(&[
            "exec",
            "px4-sitl",
            "sh",
            "-c",
            "timeout 2 /opt/px4/bin/px4-listener telemetry_status 2>/dev/null",
        ]);
        let text = String::from_utf8_lossy(&out.stdout);
        let inst0 = text.split("Instance 1:").next().unwrap_or("");
        inst0
            .lines()
            .find(|l| l.contains("rx_message_count:"))
            .and_then(|l| l.split(':').nth(1))
            .and_then(|v| v.trim().parse().ok())
            .unwrap_or(0)
    }

    fn wait_for_event(
        rx: &mpsc::Receiver<Event>,
        timeout: Duration,
        pred: impl Fn(&TelemetryEvent) -> bool,
    ) -> bool {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(ev) if pred(&ev.kind) => return true,
                Ok(_) => {}
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => return false,
            }
        }
        false
    }

    fn wait_for_healthy_link(rx: &mpsc::Receiver<Event>, timeout: Duration) -> bool {
        // Drain events while polling PX4's own view of the GCS link
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            while rx.try_recv().is_ok() {}
            if px4_gcs_link_healthy() {
                return true;
            }
            thread::sleep(Duration::from_millis(300));
        }
        false
    }

    #[test]
    #[ignore = "requires running docker container px4-sitl (--network host)"]
    fn px4_sitl_round_trip_and_recovery() {
        assert!(
            container_running("px4-sitl"),
            "start PX4 first: docker run -d --network host --name px4-sitl px4io/px4-sitl:latest"
        );

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let latest = Arc::new(LatestStore::default());
        let rx_before = px4_gcs_rx_count();

        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            "udpout:127.0.0.1:18570".to_string(),
            None,
            Arc::clone(&latest),
            Arc::new(Shutdown::new()),
        );
        spawn_sender(
            shared,
            tx,
            Arc::clone(&stats),
            Arc::clone(&latest),
            EndpointId::MAIN,
            Arc::new(Shutdown::new()),
        );

        // 1) PX4 heartbeats must reach the GCS event channel
        assert!(
            wait_for_event(&rx, Duration::from_secs(15), |e| {
                matches!(e, TelemetryEvent::Heartbeat { .. })
            }),
            "no heartbeat from PX4 SITL"
        );

        // 2) PX4 must receive our GCS heartbeats (rx counter delta + flag)
        assert!(
            wait_for_healthy_link(&rx, Duration::from_secs(15)),
            "PX4 never marked the GCS link healthy (gcs_connection_lost stayed true)"
        );
        let rx_after = px4_gcs_rx_count();
        assert!(
            rx_after > rx_before,
            "PX4 GCS link rx_message_count did not increase ({rx_before} -> {rx_after})"
        );

        // 3) Vehicle position/attitude streams (configured at 50 Hz on this link)
        //    Attitude/Position use LatestStore (keyed by vehicle), not the channel.
        let vehicle = wait_for_vehicle_key(&rx, Duration::from_secs(5))
            .expect("no vehicle heartbeat before position wait");
        let pos_deadline = Instant::now() + Duration::from_secs(10);
        let mut saw_pos = false;
        while Instant::now() < pos_deadline && !saw_pos {
            saw_pos = latest.position(vehicle).is_some();
            if !saw_pos {
                thread::sleep(Duration::from_millis(100));
            }
        }
        assert!(saw_pos, "no GLOBAL_POSITION_INT from PX4");

        // 4) Stop PX4: link must leave Connected (Lost via heartbeat age, or
        //    transport failure if the connected UDP socket errors)
        let stop = docker(&["stop", "px4-sitl"]);
        assert!(stop.status.success(), "docker stop failed: {stop:?}");

        let mut saw_not_connected = false;
        let mut last_hb: Option<Instant> = None;
        let mut transport = TransportState::Up;
        let deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < deadline {
            while let Ok(ev) = rx.try_recv() {
                match ev.kind {
                    TelemetryEvent::Heartbeat { .. } => last_hb = Some(ev.received_at),
                    TelemetryEvent::Transport(TransportEvent::Connecting) => {
                        transport = TransportState::Connecting
                    }
                    TelemetryEvent::Transport(TransportEvent::Up) => transport = TransportState::Up,
                    TelemetryEvent::Transport(TransportEvent::Reconnecting) => {
                        transport = TransportState::Reconnecting
                    }
                    TelemetryEvent::Transport(TransportEvent::Failed(_)) => {
                        transport = TransportState::Failed
                    }
                    _ => {}
                }
            }
            if link_state(last_hb, &transport, Instant::now()) != LinkState::Connected {
                saw_not_connected = true;
                break;
            }
            thread::sleep(Duration::from_millis(100));
        }
        assert!(
            saw_not_connected,
            "link stayed Connected after PX4 was stopped"
        );

        // 5) Start PX4 again: heartbeats and a healthy GCS link must return
        let start = docker(&["start", "px4-sitl"]);
        assert!(start.status.success(), "docker start failed: {start:?}");

        assert!(
            wait_for_event(&rx, Duration::from_secs(30), |e| {
                matches!(e, TelemetryEvent::Heartbeat { .. })
            }),
            "no heartbeat after PX4 restart"
        );
        assert!(
            wait_for_healthy_link(&rx, Duration::from_secs(20)),
            "PX4 did not accept our GCS heartbeats after restart"
        );
    }

    // Sends ARM then DISARM to PX4 SITL and waits for a real COMMAND_ACK.
    #[test]
    #[ignore = "requires running docker container px4-sitl (--network host)"]
    fn px4_sitl_arm_command_ack() {
        use crate::protocol::{arm_disarm_message, arm_result_from_ack};
        use crate::transport::send_message;

        assert!(
            container_running("px4-sitl"),
            "start PX4 first: docker run -d --network host --name px4-sitl px4io/px4-sitl:latest"
        );

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let latest = Arc::new(LatestStore::default());

        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            "udpout:127.0.0.1:18570".to_string(),
            None,
            Arc::clone(&latest),
            Arc::new(Shutdown::new()),
        );
        spawn_sender(
            Arc::clone(&shared),
            tx,
            Arc::clone(&stats),
            Arc::clone(&latest),
            EndpointId::MAIN,
            Arc::new(Shutdown::new()),
        );

        let target = wait_for_vehicle_key(&rx, Duration::from_secs(15))
            .expect("no vehicle heartbeat before arm test")
            .sysid;
        println!("PX4 sysid = {target}");

        // Helper: send arm/disarm and wait for matching COMMAND_ACK
        let try_arm = |arm: bool| -> Option<ArmResult> {
            let msg = arm_disarm_message(arm, target);
            send_message(&shared, &msg).expect("send arm command");
            let wait = Instant::now() + Duration::from_millis(3000);
            while Instant::now() < wait {
                match rx.recv_timeout(Duration::from_millis(200)) {
                    Ok(ev) => {
                        if let TelemetryEvent::CommandAck { command, result } = ev.kind
                            && let Some(r) = arm_result_from_ack(command, result)
                        {
                            return Some(r);
                        }
                    }
                    Err(mpsc::RecvTimeoutError::Timeout) => {}
                    Err(mpsc::RecvTimeoutError::Disconnected) => return None,
                }
            }
            Some(ArmResult::TimedOut)
        };

        // PX4 SITL usually accepts arm once the system is up; report whatever it says.
        let arm_result = try_arm(true);
        println!("ARM ack result: {arm_result:?}");
        assert!(
            matches!(
                arm_result,
                Some(ArmResult::Accepted | ArmResult::Denied | ArmResult::Failed)
            ),
            "expected a real ACK, got {arm_result:?}"
        );

        // Always try to leave the vehicle disarmed
        let disarm_result = try_arm(false);
        println!("DISARM ack result: {disarm_result:?}");
        assert!(
            matches!(
                disarm_result,
                Some(ArmResult::Accepted | ArmResult::Denied | ArmResult::Failed)
            ),
            "expected a real ACK, got {disarm_result:?}"
        );
    }

    // Sends MAV_CMD_DO_SET_MODE (HOLD then RTL) to PX4 SITL and waits for COMMAND_ACK.
    #[test]
    #[ignore = "requires running docker container px4-sitl (--network host)"]
    fn px4_sitl_safety_mode_ack() {
        use crate::commands::{ModeResult, SafetyMode};
        use crate::protocol::{mode_result_from_ack, set_mode_message};
        use crate::transport::send_message;

        assert!(
            container_running("px4-sitl"),
            "start PX4 first: docker run -d --network host --name px4-sitl px4io/px4-sitl:latest"
        );

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let latest = Arc::new(LatestStore::default());

        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            "udpout:127.0.0.1:18570".to_string(),
            None,
            Arc::clone(&latest),
            Arc::new(Shutdown::new()),
        );
        spawn_sender(
            Arc::clone(&shared),
            tx,
            Arc::clone(&stats),
            Arc::clone(&latest),
            EndpointId::MAIN,
            Arc::new(Shutdown::new()),
        );

        let target = wait_for_vehicle_key(&rx, Duration::from_secs(15))
            .expect("no vehicle heartbeat before safety-mode test")
            .sysid;
        println!("PX4 sysid = {target}");

        let try_mode = |mode: SafetyMode| -> Option<ModeResult> {
            let msg = set_mode_message(mode, target);
            send_message(&shared, &msg).expect("send DO_SET_MODE");
            let wait = Instant::now() + Duration::from_millis(3000);
            while Instant::now() < wait {
                match rx.recv_timeout(Duration::from_millis(200)) {
                    Ok(ev) => {
                        if let TelemetryEvent::CommandAck { command, result } = ev.kind
                            && let Some(r) = mode_result_from_ack(command, result)
                        {
                            return Some(r);
                        }
                    }
                    Err(mpsc::RecvTimeoutError::Timeout) => {}
                    Err(mpsc::RecvTimeoutError::Disconnected) => return None,
                }
            }
            Some(ModeResult::TimedOut)
        };

        let hold = try_mode(SafetyMode::Hold);
        println!("HOLD (DO_SET_MODE) ack result: {hold:?}");
        assert!(
            matches!(
                hold,
                Some(ModeResult::Accepted | ModeResult::Denied | ModeResult::Failed)
            ),
            "expected a real ACK for HOLD, got {hold:?}"
        );

        let rtl = try_mode(SafetyMode::Rtl);
        println!("RTL (DO_SET_MODE) ack result: {rtl:?}");
        assert!(
            matches!(
                rtl,
                Some(ModeResult::Accepted | ModeResult::Denied | ModeResult::Failed)
            ),
            "expected a real ACK for RTL, got {rtl:?}"
        );

        // Leave the vehicle in HOLD for any later probes
        let _ = try_mode(SafetyMode::Hold);
    }

    // Uploads a 2-waypoint mission to PX4 SITL and waits for a real MISSION_ACK.
    // Exercises MISSION_COUNT → MISSION_REQUEST_INT → MISSION_ITEM_INT → MISSION_ACK.
    #[test]
    #[ignore = "requires running docker container px4-sitl (--network host)"]
    fn px4_sitl_mission_upload() {
        use crate::mission::{PlanOptions, Waypoint, plan_items};
        use crate::protocol::{
            mission_count_message, mission_item_for_request, mission_result_from_ack,
        };
        use crate::transport::send_message;

        assert!(
            container_running("px4-sitl"),
            "start PX4 first: docker run -d --network host --name px4-sitl px4io/px4-sitl:latest"
        );

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let latest = Arc::new(LatestStore::default());

        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            "udpout:127.0.0.1:18570".to_string(),
            None,
            Arc::clone(&latest),
            Arc::new(Shutdown::new()),
        );
        spawn_sender(
            Arc::clone(&shared),
            tx,
            Arc::clone(&stats),
            Arc::clone(&latest),
            EndpointId::MAIN,
            Arc::new(Shutdown::new()),
        );

        let target = wait_for_vehicle_key(&rx, Duration::from_secs(15))
            .expect("no vehicle heartbeat before mission test")
            .sysid;
        println!("PX4 sysid = {target}");

        // Two waypoints near the SITL default home (Zurich area), 50 m AGL
        let waypoints = [
            Waypoint {
                lat: 47.397742,
                lon: 8.545594,
                alt_m: 50.0,
            },
            Waypoint {
                lat: 47.398200,
                lon: 8.546000,
                alt_m: 50.0,
            },
        ];

        let items = plan_items(&waypoints, PlanOptions::default());
        let count_msg = mission_count_message(u16::try_from(items.len()).unwrap(), target);
        send_message(&shared, &count_msg).expect("send MISSION_COUNT");
        println!("sent MISSION_COUNT count={}", items.len());

        // Answer MISSION_REQUEST_INT until MISSION_ACK (or timeout)
        let mut ack_result: Option<u8> = None;
        let mut requests_seen: Vec<u16> = Vec::new();
        let wait = Instant::now() + Duration::from_secs(8);
        while Instant::now() < wait && ack_result.is_none() {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(ev) => match ev.kind {
                    TelemetryEvent::MissionRequest { seq } => {
                        println!("MISSION_REQUEST_INT seq={seq}");
                        requests_seen.push(seq);
                        let Some(item) = mission_item_for_request(seq, &items, target) else {
                            panic!("vehicle requested out-of-range seq {seq}");
                        };
                        send_message(&shared, &item).expect("send MISSION_ITEM_INT");
                        println!("sent MISSION_ITEM_INT seq={seq}");
                    }
                    TelemetryEvent::MissionAck { result } => {
                        println!("MISSION_ACK result={result}");
                        ack_result = Some(result);
                    }
                    _ => {}
                },
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }

        let Some(raw) = ack_result else {
            panic!("no MISSION_ACK within 8 s (requests seen: {requests_seen:?})");
        };
        let mapped = mission_result_from_ack(raw);
        println!("MISSION_ACK raw={raw} mapped={mapped:?}");
        assert_eq!(
            mapped,
            crate::mission::MissionResult::Accepted,
            "expected MAV_MISSION_ACCEPTED (0) from PX4, got raw={raw}"
        );
        // PX4 must have pulled both items in order (possibly with retries)
        assert!(
            requests_seen.contains(&0) && requests_seen.contains(&1),
            "expected seq 0 and 1 requests, got {requests_seen:?}"
        );

        // Leave the vehicle with an empty mission (MISSION_COUNT count=0)
        let clear = mission_count_message(0, target);
        send_message(&shared, &clear).expect("send clear");
        let wait = Instant::now() + Duration::from_secs(3);
        while Instant::now() < wait {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(ev) => {
                    if let TelemetryEvent::MissionAck { result } = ev.kind {
                        println!("clear MISSION_ACK result={result}");
                        break;
                    }
                }
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }
    }

    // Uploads a small mission then sends MAV_CMD_MISSION_START and waits for
    // COMMAND_ACK + any MISSION_CURRENT the vehicle emits.
    #[test]
    #[ignore = "requires running docker container px4-sitl (--network host)"]
    fn px4_sitl_mission_start() {
        use crate::mission::{PlanOptions, Waypoint, plan_items};
        use crate::protocol::{
            mission_count_message, mission_item_for_request, mission_result_from_ack,
            mission_start_message, mission_start_result_from_ack,
        };
        use crate::transport::send_message;
        use ::mavlink::dialects::common::MavCmd;

        assert!(
            container_running("px4-sitl"),
            "start PX4 first: docker run -d --network host --name px4-sitl px4io/px4-sitl:latest"
        );

        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let latest = Arc::new(LatestStore::default());

        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            "udpout:127.0.0.1:18570".to_string(),
            None,
            Arc::clone(&latest),
            Arc::new(Shutdown::new()),
        );
        spawn_sender(
            Arc::clone(&shared),
            tx,
            Arc::clone(&stats),
            Arc::clone(&latest),
            EndpointId::MAIN,
            Arc::new(Shutdown::new()),
        );

        let target = wait_for_vehicle_key(&rx, Duration::from_secs(15))
            .expect("no vehicle heartbeat before mission-start test")
            .sysid;
        println!("PX4 sysid = {target}");

        let waypoints = [
            Waypoint {
                lat: 47.397742,
                lon: 8.545594,
                alt_m: 30.0,
            },
            Waypoint {
                lat: 47.398100,
                lon: 8.545900,
                alt_m: 30.0,
            },
        ];
        let items = plan_items(
            &waypoints,
            PlanOptions {
                takeoff: false,
                rtl: true,
            },
        );
        let count = u16::try_from(items.len()).expect("item count fits u16");
        send_message(&shared, &mission_count_message(count, target)).expect("MISSION_COUNT");
        println!("sent MISSION_COUNT count={count}");

        let mut ack: Option<u8> = None;
        let deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < deadline && ack.is_none() {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(ev) => match ev.kind {
                    TelemetryEvent::MissionRequest { seq } => {
                        let Some(item) = mission_item_for_request(seq, &items, target) else {
                            panic!("out-of-range seq {seq}");
                        };
                        send_message(&shared, &item).expect("MISSION_ITEM_INT");
                    }
                    TelemetryEvent::MissionAck { result } => {
                        println!("MISSION_ACK result={result}");
                        ack = Some(result);
                    }
                    _ => {}
                },
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }
        let Some(raw) = ack else {
            panic!("no MISSION_ACK before start");
        };
        assert_eq!(
            mission_result_from_ack(raw),
            crate::mission::MissionResult::Accepted,
            "upload rejected raw={raw}"
        );

        // MAV_CMD_MISSION_START from seq 0
        send_message(&shared, &mission_start_message(target, 0)).expect("MISSION_START");
        println!("sent MAV_CMD_MISSION_START");

        let mut start_ack: Option<u8> = None;
        let mut current: Option<u16> = None;
        let deadline = Instant::now() + Duration::from_secs(8);
        while Instant::now() < deadline && (start_ack.is_none() || current.is_none()) {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(ev) => match ev.kind {
                    TelemetryEvent::CommandAck { command, result } => {
                        if command == MavCmd::MAV_CMD_MISSION_START as u16 {
                            println!("MISSION_START COMMAND_ACK result={result}");
                            start_ack = Some(result);
                        }
                    }
                    TelemetryEvent::MissionCurrent { seq } => {
                        println!("MISSION_CURRENT seq={seq}");
                        current = Some(seq);
                    }
                    _ => {}
                },
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }

        let Some(start_raw) = start_ack else {
            panic!("no COMMAND_ACK for MISSION_START (current={current:?})");
        };
        let mapped = mission_start_result_from_ack(MavCmd::MAV_CMD_MISSION_START as u16, start_raw);
        println!("start ack raw={start_raw} mapped={mapped:?}");
        // Observed live on this SITL build: MAV_RESULT_ACCEPTED (0) when PX4
        // accepts the start, MAV_RESULT_DENIED (2) when it refuses (vehicle not
        // ready). Both are real ACKs — never invent success. MISSION_CURRENT
        // is streamed either way.
        assert!(
            matches!(
                mapped,
                Some(crate::mission::MissionResult::Accepted)
                    | Some(crate::mission::MissionResult::Denied)
            ),
            "unexpected MISSION_START result raw={start_raw}"
        );
        println!("MISSION_CURRENT observed: {current:?}");
        assert!(
            current.is_some(),
            "expected at least one MISSION_CURRENT after start attempt"
        );

        // Leave an empty mission
        send_message(&shared, &mission_count_message(0, target)).expect("clear");
        let deadline = Instant::now() + Duration::from_secs(3);
        while Instant::now() < deadline {
            match rx.recv_timeout(Duration::from_millis(200)) {
                Ok(ev) => {
                    if let TelemetryEvent::MissionAck { result } = ev.kind {
                        println!("clear MISSION_ACK result={result}");
                        break;
                    }
                }
                Err(mpsc::RecvTimeoutError::Timeout) => {}
                Err(mpsc::RecvTimeoutError::Disconnected) => break,
            }
        }
    }

    // Records samples/flight-sample.jsonl (~30 s of live PX4 traffic) for the repo.
    #[test]
    #[ignore = "records samples/flight-sample.jsonl; needs docker px4-sitl"]
    fn record_sample_log() {
        assert!(container_running("px4-sitl"), "start PX4 first");

        let path = std::path::Path::new("samples/flight-sample.jsonl");
        let log = LogWriter::create_at(path).expect("create sample log");
        let (tx, rx) = mpsc::sync_channel(CHANNEL_CAPACITY);
        let stats = Arc::new(Stats::default());
        let shared = Arc::new(SharedConn::default());
        let latest = Arc::new(LatestStore::default());
        spawn_receiver(
            tx.clone(),
            Arc::clone(&stats),
            Arc::clone(&shared),
            EndpointId::MAIN,
            "udpout:127.0.0.1:18570".to_string(),
            Some(logging::spawn_writer(log)),
            Arc::clone(&latest),
            Arc::new(Shutdown::new()),
        );
        spawn_sender(
            shared,
            tx,
            Arc::clone(&stats),
            latest,
            EndpointId::MAIN,
            Arc::new(Shutdown::new()),
        );

        // Drain for ~30 s so the UI-side channel never fills and drops events
        let deadline = Instant::now() + Duration::from_secs(30);
        while Instant::now() < deadline {
            while rx.try_recv().is_ok() {}
            thread::sleep(Duration::from_millis(50));
        }
        // Dropping the receiver threads' tx clone is not enough — writer lives in
        // the receiver thread, which keeps running. We can't join it here; instead
        // the writer flushes every second, so the file is already complete enough.
        // Give one more flush window:
        thread::sleep(Duration::from_secs(2));
    }
}
