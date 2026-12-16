# Mini GCS

A small desktop ground-control station written in Rust. It connects to a MAVLink
vehicle (or PX4 SITL), shows live telemetry on a map, records a JSONL flight log,
and can replay that log without a vehicle.

## Screenshot

![Mini GCS live against PX4 SITL](docs/screenshot.png)

Captured live on this machine (X11 `:1`, `xwd` → PNG) while
`./target/release/mini-gcs udpout:127.0.0.1:18570` was connected to the
`px4-sitl` Docker container. Visible in the frame:

- **Sidebar (collapsible):** battery at top (green/yellow/red by %), link state,
  Status (ARMED + friendly mode name; Arm/Disarm, Hold/RTL), Mission
  (plan/upload/start + live bearing/dist/progress), Attitude (horizon), Position
  (lat/lon/alt, ground track, relative-altitude plot), Diagnostics (collapsed).
- **Map:** vehicle marker + heading ray, blue breadcrumb trail, orange planned
  path with numbered waypoints, yellow Home marker, Recenter / Clear trail, and
  a legend for Trail / Planned path / Home.

A second capture of the decorated window is in
[`docs/screenshot-window.png`](docs/screenshot-window.png).

## Features

- Live MAVLink link over UDP (`udpin` / `udpout`), reconnect with backoff
- GCS heartbeat TX (1 Hz) so PX4 marks the link healthy
- Map with vehicle marker, breadcrumb trail, one-shot follow on first GPS fix, Recenter / Clear trail buttons
- Map legend: heading, ground track, mission bearing, trail, planned path, Home
- Arrival-timestamped events (queue backlog cannot fake `LINK LOST`)
- JSONL flight logging to `logs/flight-<unix>.jsonl` + `--replay` mode
- Arm / disarm with confirmation dialog and `COMMAND_ACK` result (stronger confirm when airborne)
- HOLD / RTL safety buttons (`MAV_CMD_DO_SET_MODE` → AUTO LOITER / AUTO RTL) with real ACK
- ARMED/DISARMED from `HEARTBEAT.base_mode` (SAFETY_ARMED bit; observed PX4 29 / 157) — raw value in tooltip only
- Flight mode from `HEARTBEAT.custom_mode` (PX4 main/sub bits; `Unknown (raw: N)` otherwise) — raw value in tooltip
- Artificial horizon (roll/pitch attitude indicator) with stale/unknown state
- Ground speeds from `GLOBAL_POSITION_INT` and battery from `SYS_STATUS` (colour-coded)
- Relative-altitude plot (AGL, last 60 s, min 2 m y-span, x = seconds ago)
- Collapsible sidebar sections: Status / Mission / Attitude / Position / Diagnostics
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
# Replay a recorded log (no vehicle, no GCS heartbeat TX, REPLAY MODE banner)
cargo run --release -- --replay samples/flight-sample.jsonl
```

CLI:

| Form | Meaning |
|------|---------|
| `mini-gcs [endpoint]` | MAVLink endpoint (default `udpin:0.0.0.0:14550`) |
| `mini-gcs --replay <file>` | Replay a JSONL log in a loop |
| both | Endpoint is ignored while replaying |

## Record and replay

- **Record:** in live mode the receiver writes `logs/flight-<unix>.jsonl`
  (one JSON object per line: `t_ms` + event) *before* handing the event to the
  UI, so UI drops never lose log data. `logs/` is gitignored.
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
    subgraph threads [Threads]
        RX[spawn_receiver<br/>connect / recv / parse / log]
        TX[spawn_sender<br/>GCS heartbeat 1 Hz]
        RP[spawn_replayer<br/>--replay only]
        UI[eframe GcsApp<br/>~30 FPS UI thread]
    end

    subgraph shared [Shared state]
        SC[SharedConn<br/>Mutex Option Arc Connection]
        ST[Stats atomics<br/>received / dropped]
        VID[VehicleId sysid]
    end

    CH["sync_channel 256<br/>Event received_at + kind<br/>try_send / drop on full"]

    RX -->|log first| LOG[(logs/*.jsonl)]
    RX -->|forward| CH
    RP -->|forward stamped now| CH
    CH --> UI
    TX -->|send heartbeat| SC
    RX -->|install / clear| SC
    UI -->|send_message arm/disarm| SC
    RX -->|store sysid| VID
    UI -->|read counters| ST
```

Module roles:

| Module | Responsibility |
|--------|----------------|
| `src/telemetry/` | Pure types & logic: events, parse, link state, GPS checks |
| `src/mavlink/` | Threads + I/O: receiver, heartbeat sender, CLI, arm + mission builders |
| `src/logging/` | JSONL writer and replayer |
| `src/ui/` | egui panels, artificial horizon, map + breadcrumb + plan mode, arm/mission dialogs |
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
- **Single vehicle:** first heartbeat’s system id wins; no multi-vehicle list.
- **Arm button needs a known vehicle sysid** (from a heartbeat) and `Connected` link.
- **Replay is not a simulator:** it only re-drives the UI; no commands out.
- **Sample log is ~21 s, not 30 s** — full-rate 30 s exceeded the 200 KB budget.
- **JSONL/replay were added in this branch** (they did not exist in the original code).
- **CI not executed on GitHub in this environment** — the workflow is written and
  the same three commands pass locally; Actions itself was not run here.
- **Home marker is the first valid GPS fix**, not a parsed `HOME_POSITION`
  message (that MAVLink message is not yet wired on SITL).
- Map tiles require network access (OpenStreetMap via `walkers`).
