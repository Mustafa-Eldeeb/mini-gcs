# Mini GCS

A small desktop ground-control station written in Rust. It connects to one or
more MAVLink endpoints (or PX4 SITL), shows live telemetry on a map, records a
JSONL flight log, and can replay that log without a vehicle.

## Screenshot

![Mini GCS three-column layout](docs/screenshot.png)

Captured on this machine (X11 `:1`, `xwd` → PNG) while replaying
[`samples/flight-sample.jsonl`](samples/flight-sample.jsonl). The window is
split into:

- **Top bar:** app name + LIVE/REPLAY badge, endpoint / vehicle / GPS status,
  global health badge, telemetry-drawer toggle, settings.
- **Left column:** FLEET (one card per vehicle — link dot, flight mode,
  battery; click to select), MISSION (status badge, plan counters, upload),
  CONTROL (arm/disarm, Hold/RTL), collapsible Diagnostics.
- **Center:** map with vehicle marker + heading ray, breadcrumb trail, planned
  path with numbered waypoints, Home marker; zoom / Recenter / Fit mission /
  Clear trail, Trail/Path toggles and a Street/Topo layer switch.
- **Right column:** link age, battery, artificial horizon, flight-data cards
  (altitudes, speeds, ground track, position, GPS). Stale values render as `—`.
- **Bottom drawer** (collapsible via the top-bar toggle): 60 s charts for
  relative altitude, ground speed and battery, or the Event log with severity
  colours (transport transitions, command/mission ACKs; capped at 200 rows).

![Telemetry drawer](docs/screenshot-drawer.png)

A capture of the decorated window is in
[`docs/screenshot-window.png`](docs/screenshot-window.png).

## Features

- Live MAVLink link over UDP (`udpin` / `udpout`), one endpoint per argument, reconnect with backoff
- GCS heartbeat TX (1 Hz) so PX4 marks the link healthy
- Map with vehicle marker, breadcrumb trail, one-shot follow on first GPS fix, Recenter / Clear trail buttons
- Map layers: OpenStreetMap streets or OpenTopoMap, switched at runtime
- Map legend: heading, ground track, mission bearing, trail, planned path, Home
- Arrival-timestamped events (queue backlog cannot fake `LINK LOST`)
- JSONL flight logging to `logs/flight-<unix>.jsonl` + `--replay` mode
- Arm / disarm with confirmation dialog and `COMMAND_ACK` result (stronger confirm when airborne)
- HOLD / RTL safety buttons (`MAV_CMD_DO_SET_MODE` → AUTO LOITER / AUTO RTL) with real ACK
- ARMED/DISARMED from `HEARTBEAT.base_mode` (SAFETY_ARMED bit; observed PX4 29 / 157) — raw value in tooltip only
- Flight mode from `HEARTBEAT.custom_mode` (PX4 main/sub bits; `Unknown (raw: N)` otherwise) — raw value in tooltip
- Artificial horizon (roll/pitch attitude indicator) with stale/unknown state
- Ground speeds from `GLOBAL_POSITION_INT` and battery from `SYS_STATUS` (colour-coded)
- Fleet panel: one card per (endpoint, sysid) with link dot, mode and battery; click to select
- Top bar health badge (Nominal / Warning / Error) aggregated from link, endpoints and battery
- Bottom drawer with 60 s charts (relative altitude, ground speed, battery) and an event log
- Mission planning: left-click to add waypoints at the chosen AGL altitude (1–500 m, default 50 m), right-click to remove nearest
- Optional takeoff + RTL mission items (`Plan` form toggles) and configurable mission altitude
- Mission upload: `MISSION_COUNT` → answer `MISSION_REQUEST_INT` with `MISSION_ITEM_INT` → `MISSION_ACK` (accepted / denied / failed / timeout); Upload disabled at 0 WP
- **Start mission** after an accepted upload: `COMMAND_LONG` `MAV_CMD_MISSION_START` → `COMMAND_ACK`; live `MISSION_CURRENT` shows the active waypoint
- Mission readouts (bearing / dist / progress) only while AUTO MISSION is active; command results fade after 5 s
- Bounded UI channel with per-kind drop counters (never blocks the receiver)

## Requirements

- Rust stable (edition 2024)
- For live use: a MAVLink endpoint, or Docker for PX4 SITL
- Linux desktop libraries for `eframe` (see CI workflow for the apt package list)

## Run PX4 SITL (Docker)

```bash
docker run -d --network host --name px4-sitl px4io/px4-sitl:latest
```

PX4’s GCS mavlink link listens on UDP **18570** and streams to whoever last sent
it valid frames. Stop/restart with `docker stop px4-sitl` / `docker start px4-sitl`.

## Run the app

```bash
# Live link to SITL (default endpoint is udpin:0.0.0.0:14550)
cargo run --release -- udpout:127.0.0.1:18570
```

```bash
# Replay a recorded log (no vehicle, no GCS heartbeat TX, REPLAY badge in the top bar)
cargo run --release -- --replay samples/flight-sample.jsonl
```

CLI:

| Form | Meaning |
|------|---------|
| `mini-gcs [endpoint...]` | one or more MAVLink endpoints (default `udpin:0.0.0.0:14550`) |
| `mini-gcs --replay <file>` | Replay a JSONL log in a loop |
| both | Endpoints are ignored while replaying |

## Record and replay

- **Record:** in live mode the receiver writes `logs/flight-<unix>.jsonl`
  (one JSON object per line: `t_ms` + event) *before* handing the event to the
  UI, so UI drops never lose log data.
- **Replay:** `--replay <file>` reads the file (skipping damaged lines), sends
  events at their recorded gaps, loops forever, and re-stamps `received_at` at
  send time. Commands and heartbeat TX are disabled.
- **Sample:** [`samples/flight-sample.jsonl`](samples/flight-sample.jsonl) —
  ~20.7 s of live PX4 traffic, 195 KB (a full 30 s at the default 50 Hz streams
  is ~290 KB, over the 200 KB sample budget).

```bash
# Re-record the sample against a running px4-sitl container
cargo test record_sample_log -- --ignored --nocapture
```

## Architecture

```mermaid
flowchart TB
    subgraph io [I/O tasks and threads]
        RX[spawn_receiver<br/>connect / recv / parse / log]
        TX[spawn_sender<br/>GCS heartbeat 1 Hz]
        RP[spawn_replayer<br/>--replay only]
        SVC[command service<br/>ACK bookkeeping + timeouts]
        LOG[log writer thread]
        UI[eframe GcsApp<br/>~30 FPS UI thread]
    end

    subgraph shared [Shared state]
        SC[SharedConn<br/>Mutex Option Arc Connection]
        ST[Stats atomics<br/>received / dropped]
        LS[LatestStore<br/>newest sample per vehicle]
        VR[VehicleRegistry<br/>per-vehicle state]
    end

    CH["sync_channel 256<br/>discrete events<br/>try_send / drop on full"]

    RX -->|LogHandle write| LOG
    RX -->|forward latest-value| LS
    RX -->|forward discrete| CH
    RP -->|forward stamped now| CH
    LS -->|pull newest| UI
    CH -->|drain| UI
    UI -->|mutate one vehicle| VR
    UI -->|Request channel| SVC
    SVC -->|send_message| SC
    TX -->|heartbeat| SC
    RX -->|install / clear| SC
```

Transport tasks run on a shared multi-thread Tokio runtime; the command
service and the UI stay on plain threads and cross boundaries through
`runtime::forward` — high-rate Attitude/Position coalesce into `LatestStore`,
everything else goes through the bounded queue. Delivery rules and invariants
are written up in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

Module roles:

| Module | Responsibility |
|--------|----------------|
| `src/ids.rs` | `EndpointId` / `VehicleKey` / `Scope` — the routing vocabulary |
| `src/telemetry/` | Pure types & logic: events, parse, link state, GPS checks, latest-value store |
| `src/protocol/` | MAVLink wire encoding: command and mission messages |
| `src/transport/` | Tokio tasks: connect, recv, parse, log, heartbeat TX |
| `src/runtime/` | Delivery rules across threads: coalesced latest-values vs bounded event queue |
| `src/commands/` | Arm / safety-mode flows and the shared command state |
| `src/mission/` | Plan, upload state machine, start flow |
| `src/vehicle/` | Per-vehicle state + registry (vehicles stay isolated) |
| `src/app/` | CLI parsing and service spawning |
| `src/logging/` | JSONL writer thread (`LogHandle`) and the replayer |
| `src/ui/` | egui: top bar, panels, widgets, theme, map centre, bottom drawer |
| `src/main.rs` | Wiring + PX4 SITL integration tests (`#[ignore]`) |

## Measured numbers (real run)

Probe against `px4-sitl` (Docker, host network), 5 s with a UI-equivalent drain
every 16 ms:

| Metric | Value |
|--------|------:|
| MAVLink frames received | 1479 (**≈ 296 msgs/s**) |
| Events delivered to UI | 398 (**≈ 80 events/s**) |
| Dropped (channel full) | **0** |

Sample log composition (20.7 s): Attitude ×1022, Position ×1021, Heartbeat ×20,
Transport ×2 → **≈ 100 parsed events/s** on that link.

## Tests

```bash
cargo fmt --all -- --check
cargo clippy --all-targets -- -D warnings
cargo test                          # unit + loopback (SITL tests ignored)
cargo test px4_sitl_round -- --ignored    # needs docker px4-sitl
cargo test px4_sitl_arm -- --ignored
cargo test px4_sitl_mission_upload -- --ignored
cargo test px4_sitl_mission_start -- --ignored
```

## Known limitations

- **Mission planning is basic:** altitude is global (not per-waypoint), takeoff uses default params, no land/loiter items, no parameter editing.
- **`MAV_CMD_MISSION_START` can return DENIED** when PX4 is not ready (not armed / not AUTO) — the UI surfaces the real `COMMAND_ACK`, never invents success.
- **Fleet is keyed by endpoint + sysid:** several endpoints and vehicles are listed and routed independently, but map, planner and controls always act on the selected card.
- **Arm button needs a known vehicle sysid** (from a heartbeat) and `Connected` link.
- **Replay is not a simulator:** it only re-drives the UI; no commands out.
- **Sample log is ~21 s, not 30 s** — full-rate 30 s exceeded the 200 KB budget.
- **CI not executed on GitHub in this environment** — the workflow is written and
  the same three commands pass locally; Actions itself was not run here.
- **Home marker is the first valid GPS fix**, not a parsed `HOME_POSITION`
  message (that MAVLink message is not yet wired on SITL).
- Map tiles require network access (OpenStreetMap / OpenTopoMap via `walkers`).
