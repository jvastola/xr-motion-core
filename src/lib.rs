//! Math-only hand-driven XR locomotion. Supply collision queries from your engine;
//! no renderer, device, runtime, network, or physics framework is required.
//!
//! World coordinates are metres, velocities are metres/second and Y is up.
//! Call [`GorillaState::reset`] on teleports, tracking-origin changes, and
//! when changing modes. The accepted [`GorillaStep::root_delta`] is applied
//! **once** by the caller, with any velocity override applied independently.
//! The collision adapter must exclude the player and unrelated non-solid objects.
#![forbid(unsafe_code)]

pub mod gorilla_solver;
pub mod motion_guard;
pub use glam::{Quat, Vec3};
pub use gorilla_solver::{
    DEFAULT_GORILLA_HEAD_RADIUS, GorillaFrame, GorillaHit, GorillaSettings, GorillaState,
    GorillaStep, GorillaWorld,
};
pub use motion_guard::{
    Epoch, Guarded, Limits, MotionFrame, MotionGuard, MotionOutput, PalmHit, PalmSample, PalmWorld,
};
