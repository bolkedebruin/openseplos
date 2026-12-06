//! What acts on the alarm bits (`crate::alarms` sets them).
//!
//! | Module | What |
//! |---|---|
//! | `faults` | which MOSFETs the protection forces off, the pack state, current direction |
//! | `fast_oc` | secondary over-current, every 1 ms |
//! | `aerosol` | aerosol fire-suppression input |

pub mod faults;
pub mod fast_oc;
pub mod aerosol;
