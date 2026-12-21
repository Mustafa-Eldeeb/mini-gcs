//! The four chrome regions around the map. Each module exposes one `show`
//! that borrows the app for exactly as long as it renders.
// Bring the parent `ui` namespace into `panels` so the child modules' own
// `use super::*;` resolve against the app types, theme and helpers.
use super::*;

pub(crate) mod bottom_panel;
pub(crate) mod left_panel;
pub(crate) mod right_panel;
pub(crate) mod top_bar;
