//! The logging facade of `osc_servo_core::log`, re-exported so call sites
//! use `crate::log::*`. The chip crate is embedded-only (no host `log`
//! arm): without `defmt` it no-ops. It *invokes* the macros, so it keeps
//! its own `defmt` dep beside `osc-servo-core/defmt`.

pub use osc_servo_core::log::{debug, error, info, trace, warn};
