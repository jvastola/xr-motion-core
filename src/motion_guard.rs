//! Shared tracking validation and motion limits for custom hand solvers.
//! Adapters for collision engines are intentionally external.
use glam::Vec3;

const REACQUIRE: f32 = 0.075;
const MAX_ARM_DISTANCE: f32 = 1.10;
const MAX_TRACKING_STEP: f32 = 0.28;

#[derive(Clone, Copy, Debug, Default)]
pub struct PalmSample {
    pub tracked: Vec3,
    pub physical: Vec3,
    pub physical_velocity: Vec3,
    pub local: Vec3,
}

#[derive(Clone, Copy, Debug)]
pub struct MotionFrame {
    pub scale: f32,
    pub dt: f32,
    pub velocity: Vec3,
    pub head: Vec3,
    pub root: Vec3,
    pub palms: [Option<PalmSample>; 2],
}

#[derive(Clone, Copy, Debug, Default)]
pub struct MotionOutput {
    /// Additions to body velocity (m/s). Launches are still bounded.
    pub velocity_delta: Vec3,
    /// Kinematic constraint requested for this frame (m). The body must
    /// sweep it with its collider, not write directly to a world transform.
    pub displacement: Vec3,
    pub supports: [bool; 2],
    pub coast: bool,
    pub invalidate_coast: bool,
    /// A bare palm holds the body: it moves by `displacement` alone.
    pub planted: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct PalmHit {
    pub distance: f32,
    pub point: Vec3,
    pub normal: Vec3,
}

pub trait PalmWorld {
    /// The selected hand's actual current physics collider.
    fn sweep(&self, hand: usize, from: Vec3, delta: Vec3, skin: f32) -> Option<PalmHit>;
    /// A solver-specified sphere rather than changing the live hand shape.
    fn sphere(&self, radius: f32, from: Vec3, delta: Vec3, skin: f32) -> Option<PalmHit>;
    fn ray(&self, from: Vec3, delta: Vec3) -> bool;
    fn clip_body(&self, delta: Vec3) -> Vec3;
    /// Prefer an actual physics contact manifold for the selected palm.
    fn touching(&self, hand: usize, toward_target: Vec3) -> bool;
    /// Delta at a moving support point, including platform rotation.
    fn support_delta(&self, _support: u64, _point: Vec3, _dt: f32) -> Vec3 {
        Vec3::ZERO
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Epoch {
    /// Current world root entity, distinct even when revisiting one world id.
    pub world: u64,
    /// Changes when the selected engine changes or its defaults reset.
    pub selection: u64,
}

#[derive(Default)]
struct History {
    local: Option<Vec3>,
    armed: bool,
    was_eligible: bool,
    stable: u8,
}

#[derive(Default)]
pub struct MotionGuard {
    stamp: Option<Epoch>,
    hands: [History; 2],
}

#[derive(Clone, Copy, Debug)]
pub struct Guarded {
    pub frame: MotionFrame,
    /// Clear all solver history before considering this frame.
    pub reset_solver: bool,
    /// Ownership, tracking, or reach loss is not a deliberate launch.
    pub suppress_release: bool,
}

impl MotionGuard {
    pub fn reset_palm(&mut self, hand: usize) {
        if let Some(history) = self.hands.get_mut(hand) {
            *history = History::default();
        }
    }

    pub fn filter(
        &mut self,
        mut frame: MotionFrame,
        stamp: Epoch,
        blocked: bool,
        snap_gap: f32,
    ) -> Guarded {
        let changed = self.stamp != Some(stamp);
        if blocked
            || changed
            || !frame.head.is_finite()
            || !frame.root.is_finite()
            || !frame.velocity.is_finite()
            || !frame.dt.is_finite()
            || frame.dt <= 0.0
            || frame.dt > 0.1
            || !frame.scale.is_finite()
            || frame.scale <= 0.0
            || !snap_gap.is_finite()
            || snap_gap <= 0.0
        {
            self.hands = Default::default();
            self.stamp = (!blocked).then_some(stamp);
            frame.palms = [None; 2];
            return Guarded {
                frame,
                reset_solver: true,
                suppress_release: true,
            };
        }

        let mut lost = false;
        for i in 0..2 {
            let h = &mut self.hands[i];
            let p = frame.palms[i].filter(|p| {
                p.local.is_finite()
                    && p.physical_velocity.is_finite()
                    && p.tracked.is_finite()
                    && p.physical.is_finite()
                    && p.tracked.distance_squared(frame.head)
                        <= (frame.scale * MAX_ARM_DISTANCE).powi(2)
                    && p.tracked.distance_squared(p.physical) <= snap_gap * snap_gap
            });
            frame.palms[i] = match p {
                Some(p) => {
                    let jumped = h.local.replace(p.local).is_some_and(|old| {
                        old.distance_squared(p.local) > MAX_TRACKING_STEP * MAX_TRACKING_STEP
                    });
                    // Wait for the actual hand to catch back up; don't create
                    // an impulse from a click, stale hand or fast recenter.
                    h.stable = if jumped {
                        0
                    } else {
                        h.stable.saturating_add(1)
                    };
                    if jumped {
                        h.armed = false;
                    } else if p.physical.distance_squared(p.tracked)
                        < (REACQUIRE * frame.scale).powi(2)
                        || (h.stable >= 5
                            && p.physical.distance_squared(p.tracked)
                                < (0.30 * frame.scale).powi(2))
                    {
                        h.armed = true;
                    }
                    h.armed.then_some(p)
                }
                None => {
                    h.local = None;
                    h.stable = 0;
                    h.armed = false;
                    None
                }
            };
            lost |= h.was_eligible && frame.palms[i].is_none();
            h.was_eligible = frame.palms[i].is_some();
        }
        Guarded {
            frame,
            reset_solver: false,
            suppress_release: lost,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub response: f32,
    pub max_accel: f32,
    pub max_speed: f32,
}

impl Default for Limits {
    fn default() -> Self {
        Self {
            response: 1.0,
            max_accel: 400.0,
            max_speed: 8.0,
        }
    }
}

impl Limits {
    /// For a player this many times the usual size: the same stroke, in their
    /// own metres, has to give the same throw.
    pub fn scaled(self, scale: f32) -> Self {
        Self {
            max_accel: self.max_accel * scale,
            max_speed: self.max_speed * scale,
            ..self
        }
    }

    pub fn apply(self, valid: &Guarded, output: MotionOutput) -> MotionOutput {
        let frame = valid.frame;
        if valid.reset_solver
            || !frame.dt.is_finite()
            || frame.dt <= 0.0
            || frame.dt > 0.1
            || !frame.velocity.is_finite()
            || ![self.response, self.max_accel, self.max_speed]
                .iter()
                .all(|v| v.is_finite() && *v >= 0.0)
        {
            return MotionOutput {
                invalidate_coast: true,
                ..MotionOutput::default()
            };
        }
        let dt = frame.dt.clamp(1e-4, 1.0 / 30.0);
        let sum = MotionOutput {
            supports: std::array::from_fn(|i| output.supports[i] && frame.palms[i].is_some()),
            ..output
        };
        let active = sum.supports.into_iter().any(|on| on);
        let drive = if sum.velocity_delta.is_finite() && (active || !valid.suppress_release) {
            (sum.velocity_delta * self.response).clamp_length_max(self.max_accel * dt)
        } else {
            Vec3::ZERO
        };
        let placement = if active && sum.displacement.is_finite() {
            (sum.displacement * self.response).clamp_length_max(self.max_speed * dt)
        } else {
            Vec3::ZERO
        };
        let velocity_delta = if drive == Vec3::ZERO {
            Vec3::ZERO
        } else {
            // Never clamp a faster pre-existing fall/jump just because a hand acted.
            (frame.velocity + drive).clamp_length_max(self.max_speed.max(frame.velocity.length()))
                - frame.velocity
        };
        MotionOutput {
            supports: sum.supports,
            velocity_delta,
            displacement: placement,
            coast: sum.coast
                && (active || !valid.suppress_release)
                && (velocity_delta != Vec3::ZERO || placement != Vec3::ZERO),
            invalidate_coast: sum.invalidate_coast || (valid.suppress_release && !active),
            planted: sum.planted && active,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn palm(x: f32, gap: f32) -> PalmSample {
        PalmSample {
            tracked: Vec3::X * x,
            physical: Vec3::X * (x + gap),
            local: Vec3::X * x,
            ..Default::default()
        }
    }

    fn frame(p: Option<PalmSample>) -> MotionFrame {
        MotionFrame {
            scale: 1.,
            dt: 1. / 60.,
            velocity: Vec3::ZERO,
            head: Vec3::Y * 0.4,
            root: Vec3::ZERO,
            palms: [p, None],
        }
    }

    #[test]
    fn mode_world_and_seat_clear_history_before_a_solver_runs() {
        let mut guard = MotionGuard::default();
        let a = Epoch {
            world: 1,
            selection: 0,
        };
        let probe = frame(Some(palm(0.1, 0.015)));
        assert!(guard.filter(probe, a, false, 0.5).reset_solver);
        assert!(guard.filter(probe, a, false, 0.5).frame.palms[0].is_some());
        assert!(
            guard
                .filter(probe, Epoch { selection: 1, ..a }, false, 0.5)
                .reset_solver
        );
        assert!(
            guard
                .filter(probe, Epoch { world: 2, ..a }, false, 0.5)
                .reset_solver
        );
        assert!(guard.filter(probe, a, true, 0.5).reset_solver);
        assert!(guard.filter(probe, a, false, 0.5).frame.palms[0].is_none());
    }

    #[test]
    fn reacquisition_and_claim_loss_do_not_fake_launch() {
        let mut g = MotionGuard::default();
        let stamp = Epoch {
            world: 4,
            selection: 2,
        };
        g.filter(frame(None), stamp, false, 0.6);
        g.filter(frame(Some(palm(0.1, 0.01))), stamp, false, 0.6);
        let bad = g.filter(frame(Some(palm(0.45, 0.22))), stamp, false, 0.6);
        assert!(bad.frame.palms[0].is_none() && bad.suppress_release);
        let invalid_launch = MotionOutput {
            velocity_delta: Vec3::Y * 9.0,
            coast: true,
            ..Default::default()
        };
        assert_eq!(
            Limits::default().apply(&bad, invalid_launch).velocity_delta,
            Vec3::ZERO
        );
        assert!(
            g.filter(frame(Some(palm(0.45, 0.22))), stamp, false, 0.6)
                .frame
                .palms[0]
                .is_none()
        );
        assert!(
            g.filter(frame(Some(palm(0.45, 0.01))), stamp, false, 0.6)
                .frame
                .palms[0]
                .is_some()
        );
        assert!(g.filter(frame(None), stamp, false, 0.6).suppress_release);
    }

    #[test]
    fn clamp_two_strong_hands_once_without_clamping_an_unrelated_fall() {
        let mut f = frame(Some(palm(0.1, 0.02)));
        f.palms[1] = f.palms[0];
        f.velocity = Vec3::NEG_Y * 19.0;
        let managed = Guarded {
            frame: f,
            reset_solver: false,
            suppress_release: false,
        };
        let very_strong = MotionOutput {
            supports: [true, true],
            displacement: Vec3::X * 10.0,
            velocity_delta: Vec3::X * 32.,
            coast: true,
            ..Default::default()
        };
        let capped = Limits::default().apply(&managed, very_strong);
        assert_eq!(capped.supports, [true, true]);
        assert!(capped.displacement.length() <= 8.0 / 60.0 + 1e-5);
        assert!(capped.velocity_delta.length() <= 400.0 / 60.0 + 1e-5);
        assert!((f.velocity + capped.velocity_delta).length() > 8.0);
    }
}

#[cfg(test)]
mod adversarial_tests {
    use super::*;
    #[test]
    fn invalid_scale_limits_and_explicit_invalidation() {
        let frame = MotionFrame {
            scale: f32::NAN,
            dt: 0.01,
            velocity: Vec3::ZERO,
            head: Vec3::ZERO,
            root: Vec3::ZERO,
            palms: [Some(PalmSample::default()), None],
        };
        let mut guard = MotionGuard::default();
        let stamp = Epoch {
            world: 0,
            selection: 0,
        };
        assert!(guard.filter(frame, stamp, false, 1.0).reset_solver);
        guard.reset_palm(2);
        let valid = Guarded {
            frame: MotionFrame {
                scale: 1.0,
                ..frame
            },
            reset_solver: false,
            suppress_release: false,
        };
        let output = MotionOutput {
            supports: [true, false],
            velocity_delta: Vec3::X,
            invalidate_coast: true,
            ..Default::default()
        };
        let bad = Limits {
            max_accel: -1.0,
            ..Default::default()
        }
        .apply(&valid, output);
        assert_eq!(bad.velocity_delta, Vec3::ZERO);
        assert!(bad.invalidate_coast);
        assert!(Limits::default().apply(&valid, output).invalidate_coast);
    }
}
