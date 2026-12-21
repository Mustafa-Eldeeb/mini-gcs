# Mini GCS — Architecture

This document describes the layered architecture introduced by the
`feature/gcs-architecture-modernization` branch. It supersedes the ad-hoc
single-crate layout of `main` and is intended as the map for future work.

## Layer map

Dependencies point **downward only**; the graph is acyclic and enforced by
`cargo check` (any violation is a compile error).

```
┌────────────────────────────────────────────────────────────────────┐
│  ui          egui/eframe views (theme, sidebar, center)            │
│              src/ui/{mod,theme,sidebar,center}.rs                  │
└───────────────┬────────────────────────────┬───────────────────────┘
                │                            │
┌───────────────▼──────────────┐  ┌──────────▼───────────────────────┐
│  vehicle     VehicleRegistry │  │  app                            │
│  + VehicleState (per key)    │  │  config (CLI) · services (cmd)  │
└───────┬───────────┬──────────┘  └──────┬───────────────┬──────────┘
        │           │                    │               │
┌───────▼───────┐ ┌─▼──────────────┐ ┌───▼──────────┐ ┌──▼──────────┐
│  telemetry    │ │  commands      │ │  mission     │ │  transport  │
│  Event/Scope  │ │  phases/acks   │ │  plan/upload │ │  tokio I/O  │
│  LatestStore  │ └────────────────┘ └──────────────┘ │  Links/…    │
└───────┬───────┘                                     └──┬───┬──────┘
        │                                                │   │
┌───────▼────────────────────────────────────────────────▼┐  │
│  runtime     forward() delivery semantics · Shutdown     │  │
└───────┬─────────────────────────────────────────────────┘  │
        │                                                   │
┌───────▼──────────┐  ┌──────────────┐  ┌────────────────────▼──────┐
│  logging        │  │  navigation  │  │  protocol (wire codec)    │
│  writer/replay  │  │  math only   │  │  builders · ack mappers   │
└──────────────────┘  └──────────────┘  └───────────────────────────┘
                     ids   (EndpointId · VehicleKey · Scope — leaf)
```

| Module | Responsibility |
|---|---|
| `ids` | Identity types: `EndpointId`, `VehicleKey { endpoint, sysid }`, `Scope` (`Vehicle` / `Endpoint`). Leaf — everyone may depend on it. |
| `protocol` | Wire codec only: MAVLink message builders (`arm_disarm_message`, `set_mode_message`, mission builders) and ACK result mappers (`arm_result_from_ack`, `mission_result_from_ack`, …). No domain state. |
| `telemetry` | `Event { scope, received_at, kind }`, `TelemetryEvent`, `Stats`, `LatestStore` (per-`VehicleKey` latest-value slots), parse/validation helpers, link-state math. |
| `runtime` | The one place that decides *how* an event is delivered: `forward()` (latest-value vs discrete classes) plus `Shutdown` (one-shot signal + hooks). |
| `commands` / `mission` | Pure domain state machines: arm/mode/mission-upload/start phases, timeouts, plan → `PlannedItem` conversion. No I/O. |
| `navigation` | Pure math: bearings, ground track, mission progress, altitude bounds. |
| `transport` | All socket/MavLink I/O on a shared Tokio runtime: async connect/receive, GCS heartbeat TX, `SharedConn`, `Links` registry, `EndpointStatus`. |
| `vehicle` | `VehicleRegistry` keyed by `VehicleKey`: selection, per-vehicle state (telemetry, plan, breadcrumb). |
| `app` | `config` (CLI parsing: multiple endpoints, `--replay`), `services` (the command/mission service thread: request → wait-for-ACK → timeout). |
| `logging` | JSONL record/replay: `LogWriter` (buffered, fallible), `LogHandle` (off-thread writer API), `spawn_replayer`. |
| `ui` | egui views only. Knows nothing about MAVLink — it consumes `Event`s and emits `app::services::Request`s. |

## Threading & task model

```
                 ┌──────────────────────────────┐
   eframe/egui   │  UI thread                   │  drain_events() once per frame
   rendering  ◄──┤  GcsApp (ui::{sidebar,center})│──► Request channel ──┐
                 └──────────────┬───────────────┘                       │
                                │ mpsc::sync_channel(256)              │
                 ┌──────────────▼───────────────┐          ┌───────────▼──────────┐
                 │  runtime::forward()          │          │  service thread      │
                 │  latest → LatestStore        │          │  app::services       │
                 │  discrete → bounded queue    │          │  waits for ACKs,     │
                 └──────────────▲───────────────┘          │  timeouts, retries   │
                                │                          └───────────┬──────────┘
   shared Tokio runtime         │                                      │ block_on(send)
   (LazyLock, multi-thread)    │                                      ▼
   ┌────────────────────────────┴──────────────────────┐      Links::send(key,msg)
   │  per endpoint: spawn_receiver (async recv loop)   │             │
   │              spawn_sender   (1 Hz heartbeat tick) │             ▼
   └───────────────────────────────────────────────────┘      AsyncConnection.send
   ┌──────────────────────────┐   ┌───────────────────────────┐
   │ log writer thread        │   │ replayer thread (--replay)│
   │ LogHandle::write → mpsc  │   │ spawn_replayer → forward  │
   │ flush on Shutdown hook   │   └───────────────────────────┘
   └──────────────────────────┘
```

* **UI thread** — egui/eframe owns it. Never blocks on I/O; drains a bounded
  channel each frame and pulls latest samples from `LatestStore`.
* **Tokio runtime** — one process-wide `LazyLock<Runtime>`; every transport
  task (connect/recv/heartbeat timers) is spawned onto it. MAVLink's async API
  (`connect_async`, `recv().await`, `send().await`) runs here.
* **Command service** — a plain OS thread running `app::services::spawn_service`:
  a `recv_timeout` loop that owns command/mission phase state and performs
  sends through a `Fn(VehicleKey, &MavMessage)` outbound closure
  (`Links::send`, internally `Handle::block_on` — safe because the service
  thread is not a runtime task).
* **Log writer** — a dedicated thread behind `LogHandle` so recording never
  stalls transport or the UI; joins on shutdown.
* **Replayer** — only in `--replay` mode; re-stamps records with
  `Instant::now()` and loops the file until the UI drops the receiver.

## Delivery semantics (`runtime::forward`)

Two classes, both bounded, both non-blocking for producers:

| Class | Kinds | Behaviour |
|---|---|---|
| **Latest-value** | `Attitude`, `Position` (~50 Hz) | Stored per `VehicleKey` in `LatestStore`. Overwriting is coalescing, not loss — never touches the queue, never counted as a drop. |
| **Discrete** | heartbeats, ACKs, mission traffic, link state, TX errors | `try_send` onto `sync_channel(256)`; up to 20 × 1 ms retries absorb a transient UI stall; then `stats.count_drop()` and the producer continues. A closed queue means the consumer is gone → producer stops (`false`). |

Routing is by `Event.scope`: `Scope::Vehicle(key)` updates exactly one
vehicle's slot; `Scope::Endpoint(id)` is link-level. The UI therefore never
confuses vehicles, and the same code path serves any number of them.

## Multi-vehicle & multi-endpoint model

* **Endpoints** — every positional CLI argument is an endpoint
  (`udpin:0.0.0.0:14550`, `udpout:127.0.0.1:18570`, …). `main.rs` spawns an
  independent receiver + heartbeat sender pair per endpoint, each tagged with
  an `EndpointId` (index `0..=254`; `REPLAY = u8::MAX`).
* **Links registry** — `transport::Links` maps `EndpointId → Arc<SharedConn>`;
  the command service addresses a vehicle as `VehicleKey { endpoint, sysid }`
  and `Links::send` routes to the right connection (or reports
  "endpoint N has no link").
* **Vehicles** — `vehicle::VehicleRegistry` holds one `VehicleState` per key;
  selection, plans, breadcrumbs and home fix are all per vehicle. The sidebar
  shows a selector whenever more than one vehicle exists.
* **Isolation guarantees** (tested): vehicles never receive each other's
  events (`events_are_routed_by_scope_and_vehicles_stay_isolated`,
  `entries_are_isolated_per_vehicle`); endpoints never share connections
  (`two_endpoints_keep_their_vehicles_isolated`, `links_route_by_endpoint`).

## Command & mission service (`app::services`)

```
UI Request ──► service loop ──► outbound(VehicleKey, MavMessage)
                  │
                  ├─ send ok  → phase = Waiting { deadline }
                  ├─ ACK(key matches) → phase = Result { Accepted/Denied }
                  ├─ deadline  → phase = Result { TimedOut }
                  └─ send err → phase = Result { Failed } + TxError event
```

* Every wait is **keyed by `VehicleKey`**: an ACK from a different vehicle or
  endpoint can never complete another vehicle's wait
  (`mission_ack_from_another_vehicle_is_ignored`,
  `ack_from_another_vehicle_never_completes_the_wait`).
* Mission upload: `MissionCount` → answer each `MissionRequest` with
  `MissionItem` (out-of-range seq → `Failed`) → `MissionAck` completes.
* Start-mission waits for its own ACK with a timeout.
* The UI holds only `CommandState` (phases + timestamps) — it never touches
  MAVLink types, which keeps `ui/` testable and transport-agnostic.

## Shutdown lifecycle

1. eframe calls `GcsApp::on_exit` (WM close) → `Shutdown::trigger()`.
2. Hooks run exactly once, in registration order:
   log-writer `LogHandle::shutdown()` (send sentinel + join → flush),
   transport tasks poll `is_triggered()` at loop points and stop after their
   current iteration, the service loop exits on its next wake-up.
3. `on_shutdown` registered *after* trigger runs immediately, so late
   subscribers still clean up.

Verified end-to-end: closing the window flushes the JSONL log
(`log_handle_writes_off_thread_and_shutdown_flushes`,
`closing_the_app_fires_the_shutdown_hooks`).

## Logging

* `LogWriter` — buffered appender of `LogRecord { t_ms, kind }` JSONL lines;
  all I/O errors are swallowed (a broken log must never take down the link).
* `LogHandle` — cloneable handle (`write` = channel send, non-blocking) plus
  `shutdown()` which joins the writer thread.
* `spawn_replayer` — loads a file once, then `replay_once` in a loop at the
  recorded inter-event gaps; open/empty failures surface as
  `Transport(Failed)` events scoped to the replay endpoint.

## UI structure

`src/ui/mod.rs` keeps `GcsApp` (state, `drain_events`, event application) and
the drawing helpers; rendering is split by panel:

* `theme.rs` — palette (`COLOR_*`), sidebar geometry, semantic status colours.
* `sidebar.rs` — vehicle selector, link/battery rows, Status / Mission /
  Attitude / Position / Diagnostics sections inside a vertical `ScrollArea`
  (the panel stays usable in short windows).
* `center.rs` — map panel: tiles, vehicle marker + bearing rays, breadcrumb,
  mission path, Home marker, legend, plan-mode click editing.

The UI repaints at ~30 FPS (`request_repaint_after(33 ms)`) and shows
"Waiting for GPS position fix…" until a real fix exists — it never falls back
to (0, 0).

## Why Tokio

* `mavlink` 0.21 ships a first-class async client (`connect_async`,
  `recv().await`, `send().await`) behind its `tokio` feature — no blocking
  sockets, no hand-rolled threads per link.
* One shared multi-thread runtime hosts N endpoint tasks + timers (heartbeat
  interval with `MissedTickBehavior::Skip`) without per-endpoint thread math.
* Graceful shutdown composes cleanly: tasks are plain async fns polling
  `Shutdown`, and the UI thread stays free of I/O (`Handle::block_on` is used
  only on the non-runtime service thread).
* egui remains on its native thread — Tokio is an implementation detail of
  `transport`, not of the UI.

## Testing

`cargo test`: **119 passed, 6 ignored** (the `#[ignore]` six are PX4 SITL
integration tests requiring the `px4-sitl` Docker container).

* protocol/builders & ack mapping · commands/mission phases · telemetry
  parsing/scaling/validation · navigation math · vehicle registry ·
  runtime delivery + shutdown · transport round-trips & isolation ·
  app services (ACK, timeout, wrong-key, upload, start-mission) ·
  logging round-trip, damaged lines, replayer end-to-end · UI helpers
  (horizon geometry, arm rules, colours, event routing).

## Known limitations

* `ui/` is still large (~2.6 k lines) — further widget extraction
  (`widgets/`) is the natural next refactor.
* The sidebar shows link state for the *selected* vehicle's endpoint only;
  per-endpoint status rows would help when several links are up.
* `runtime::forward`'s retry budget (20 ms) bounds worst-case producer stall
  under a frozen UI; a truly stuck consumer only ever costs drops, not
  liveness.
* Replay loops the file forever by design (demo mode); there is no
  end-of-log notification yet.
* No commits were made on this branch — all work lives in the working tree.
