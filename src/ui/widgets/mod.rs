//! Small reusable widgets shared by the panels (spec §6). Each widget is a
//! pure render helper: no app state, no imports from transport/protocol.
use super::*;

mod battery_indicator;
mod progress_bar;
mod status_badge;
mod telemetry_card;
mod vehicle_card;

pub(crate) use battery_indicator::battery_indicator;
pub(crate) use progress_bar::progress_bar;
pub(crate) use status_badge::status_badge;
pub(crate) use telemetry_card::telemetry_card;
pub(crate) use vehicle_card::{VehicleCard, vehicle_card};
