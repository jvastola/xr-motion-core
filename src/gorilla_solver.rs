//! Controller locomotion adapted from Another-Axiom/GorillaLocomotion's
//! January 2021 public MIT sample, not the current commercial game's code.
//! Copyright (c) 2021 Another-Axiom. See third_party/Another-Axiom-MIT.txt.
//! `step_unity` follows the project's NewGorillaLocomotionScripts/Player.cs
//! fork. The assisted path remains independent of its contact timing.
#[cfg(test)]
use glam::Quat;
use glam::Vec3;

const MAX_HISTORY: usize = 64;
const DOWN_PROBE_ACCEL: f32 = 9.8;
const EPSILON: f32 = 1e-6;
pub const DEFAULT_GORILLA_HEAD_RADIUS: f32 = 0.15;

/// Defaults read from the pinned sample's Gorilla Rig prefab.
#[derive(Clone, Copy, Debug)]
pub struct GorillaSettings {
    pub history_size: usize,
    pub arm_length: f32,
    pub unstick_distance: f32,
    pub velocity_limit: f32,
    pub maximum_jump_speed: f32,
    pub jump_multiplier: f32,
    pub hand_radius: f32,
    pub default_slip: f32,
    pub precision: f32,
    /// Throw at the speed of the push itself, over no less than this long.
    /// None counts the rest before a short push as part of it, which slows it.
    pub shortest_push: Option<f32>,
}

impl GorillaSettings {
    pub fn natural(scale: f32, collision_scale: f32, speed_scale: f32) -> Self {
        let settings = Self::scaled(scale, collision_scale, speed_scale);
        Self {
            shortest_push: Some(0.05),
            jump_multiplier: 1.,
            maximum_jump_speed: 8. * speed_scale,
            ..settings
        }
    }

    pub fn scaled(scale: f32, collision_scale: f32, speed_scale: f32) -> Self {
        let mut settings = Self::default();
        settings.arm_length *= scale;
        settings.hand_radius *= collision_scale;
        settings.unstick_distance *= scale;
        settings.velocity_limit *= speed_scale;
        settings.maximum_jump_speed *= speed_scale;
        settings
    }
}

impl Default for GorillaSettings {
    fn default() -> Self {
        Self {
            history_size: 8,
            arm_length: 1.5,
            unstick_distance: 1.0,
            velocity_limit: 0.4,
            maximum_jump_speed: 6.5,
            jump_multiplier: 1.1,
            hand_radius: 0.05,
            default_slip: 0.03,
            precision: 0.995,
            shortest_push: None,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GorillaFrame {
    /// Tracking-origin translation before this mode's contact displacement.
    pub root: Vec3,
    /// Actual tracked head center, in the same world frame as root/hands.
    pub head: Vec3,
    /// World palm centers, or already transformed tool tips for step_unity.
    /// None means tracking is invalid or the hand belongs to another system.
    pub hands: [Option<Vec3>; 2],
    pub dt: f32,
    pub head_radius: f32,
    /// Suppress stale release velocity on a tracking/ownership transition.
    /// To fully disable, select another mode and reset.
    pub disable_launch: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct GorillaHit {
    /// World point on the surface (not the center of the swept sphere).
    pub point: Vec3,
    /// Normal from the surface toward its free side.
    pub normal: Vec3,
    /// Distance travelled by the swept sphere center along the unit ray.
    pub distance: f32,
    /// Optional surface override following the original Surface component.
    pub slip: Option<f32>,
}

/// Backend contract. Pass only locomotion solids. Start-in-overlap behavior
/// should ignore mere penetration while separating, as Unity's cast does;
/// don't treat overlap as an infinite anchor. Use the head/player/hand
/// exclusion filter for both shape casts and center rays.
pub trait GorillaWorld {
    /// A held compound body replaces the bare-hand sphere. Zero denotes
    /// a free tool, None denotes an ordinary palm.
    fn tool_push(&self, _hand: usize) -> Option<Vec3> {
        None
    }

    fn sphere(&mut self, start: Vec3, radius: f32, dir: Vec3, distance: f32) -> Option<GorillaHit>;
    fn ray(&mut self, start: Vec3, dir: Vec3, distance: f32) -> bool;
    /// The fork reuses the ray's normal and surface point for slide and
    /// sanity casts. Boolean-only backends can conservatively stop in place.
    fn ray_contact(&mut self, start: Vec3, dir: Vec3, distance: f32) -> Option<GorillaHit> {
        self.ray(start, dir, distance).then_some(GorillaHit {
            point: start,
            normal: -dir,
            distance: 0.,
            slip: None,
        })
    }
    /// Preview the body's actual collision-accepted displacement. The caller
    /// applies the returned displacement once, not by replaying a second
    /// integration of the same movement.
    fn clip_root(&mut self, requested: Vec3) -> Vec3 {
        requested
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct GorillaStep {
    pub root_delta: Vec3,
    /// Surface-constrained player-hand positions for optional visuals.
    pub followers: [Option<Vec3>; 2],
    pub touching: [bool; 2],
    /// Absolute velocity override. A first supported sweep can stop the
    /// body and a supported averaged stroke can launch it. None on a free
    /// release intentionally keeps the previous velocity instead of adding
    /// a second impulse.
    pub velocity: Option<Vec3>,
    /// Averaged accepted stroke velocity (diagnostic, metres/second).
    pub average_velocity: Vec3,
}

#[derive(Clone, Copy, Default)]
struct HandState {
    anchor: Option<Vec3>,
    touching: bool,
}

pub struct GorillaState {
    hands: [HandState; 2],
    head: Option<Vec3>,
    durations: [f32; MAX_HISTORY],
    history: [Vec3; MAX_HISTORY],
    history_size: usize,
    oldest: usize,
    average: Vec3,
    /// How long something has been planted.
    planted_for: f32,
    // Only the Unity fork samples travel between completed root positions.
    unity_root: Option<Vec3>,
    unity_held: [bool; 2],
}

impl Default for GorillaState {
    fn default() -> Self {
        Self {
            hands: [HandState::default(); 2],
            head: None,
            durations: [0.0; MAX_HISTORY],
            history: [Vec3::ZERO; MAX_HISTORY],
            history_size: 0,
            oldest: 0,
            average: Vec3::ZERO,
            planted_for: 0.,
            unity_root: None,
            unity_held: [false; 2],
        }
    }
}

impl GorillaState {
    /// Spawn/teleport/seating/mode-change reset. Do not bridge a jump across
    /// a coordinate-frame change or dormant tracking.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Rotation corresponding to the public solver's Turn API. Anchors are
    /// world contacts; any explicit teleport/recenter should call reset.
    #[cfg(test)]
    pub fn rotate_history(&mut self, yaw: Quat) {
        if !yaw.is_finite() {
            self.reset();
            return;
        }
        for v in &mut self.history {
            *v = yaw * *v;
        }
        self.average = yaw * self.average;
    }

    fn clear_history(&mut self, size: usize) {
        self.history.fill(Vec3::ZERO);
        self.durations.fill(0.0);
        self.history_size = size;
        self.average = Vec3::ZERO;
        self.oldest = 0;
        self.planted_for = 0.;
    }

    // Keep eight 72 Hz ticks of travel at the default setting, even when
    // render frames arrive unevenly. Count only the overlapping part of
    // the oldest frame and treat missing startup samples as rest.
    fn sample_velocity(&mut self, v: Vec3, dt: f32, shortest: Option<f32>) {
        self.history[self.oldest] = v;
        self.durations[self.oldest] = dt;
        self.oldest = (self.oldest + 1) % MAX_HISTORY;
        let window = self.history_size as f32 / 72.0;
        let window = shortest.map_or(window, |least| {
            self.planted_for.clamp(least.min(window), window)
        });
        let mut remaining = window;
        let mut distance = Vec3::ZERO;
        for age in 1..=MAX_HISTORY {
            let index = (self.oldest + MAX_HISTORY - age) % MAX_HISTORY;
            let duration = self.durations[index].min(remaining);
            if duration <= 0.0 {
                break;
            }
            distance += self.history[index] * duration;
            remaining -= duration;
        }
        self.average = distance / window;
    }

    // StorePlayerVelocity uses an arithmetic mean over render samples, with
    // zero-filled entries at startup. Free flight also contributes.
    fn sample_unity(&mut self, travel: Vec3, dt: f32) {
        let v = if dt > 0.0001 { travel / dt } else { Vec3::ZERO };
        let n = self.history_size as f32;
        self.average -= self.history[self.oldest] / n;
        self.average += v / n;
        self.history[self.oldest] = v;
        self.oldest = (self.oldest + 1) % self.history_size;
    }

    pub fn step(
        &mut self,
        cfg: &GorillaSettings,
        frame: GorillaFrame,
        world: &mut impl GorillaWorld,
    ) -> GorillaStep {
        self.advance(cfg, frame, None, world)
    }

    /// Match Player.Update. A held tip and a bare wrist use the same
    /// sphere sweep. Only bare wrists are limited by arm length.
    pub fn step_unity(
        &mut self,
        cfg: &GorillaSettings,
        frame: GorillaFrame,
        held: [bool; 2],
        world: &mut impl GorillaWorld,
    ) -> GorillaStep {
        self.advance(cfg, frame, Some(held), world)
    }

    fn advance(
        &mut self,
        cfg: &GorillaSettings,
        frame: GorillaFrame,
        unity_held: Option<[bool; 2]>,
        world: &mut impl GorillaWorld,
    ) -> GorillaStep {
        if !frame.root.is_finite()
            || !frame.head.is_finite()
            || !frame.dt.is_finite()
            || frame.dt <= EPSILON
            || frame.dt > 0.10
            || !frame.head_radius.is_finite()
            || frame.head_radius <= EPSILON
            || !cfg.is_valid()
        {
            self.reset();
            return GorillaStep::default();
        }
        let unity = unity_held.is_some();
        let held = unity_held.unwrap_or_default();
        if self.unity_root.is_some() != unity {
            self.reset();
        }
        let history_size = cfg.history_size.clamp(1, MAX_HISTORY);
        let palms: [Option<Vec3>; 2] = std::array::from_fn(|i| {
            frame.hands[i].filter(|p| p.is_finite()).map(|p| {
                if held[i] {
                    p
                } else {
                    frame.head + (p - frame.head).clamp_length_max(cfg.arm_length)
                }
            })
        });
        // Never connect an old palm anchor to a newly grabbed tip or vice
        // versa. Losing tracking on one side must not launch the other.
        let mut suppress = frame.disable_launch;
        if unity {
            for i in 0..2 {
                if self.unity_held[i] != held[i] || palms[i].is_none() {
                    suppress |= self.hands[i].anchor.is_some();
                    self.hands[i] = HandState::default();
                }
            }
            self.unity_held = held;
        }
        let Some(previous_head) = self.head else {
            self.head = Some(frame.head);
            self.unity_root = unity.then_some(frame.root);
            self.hands = palms.map(|anchor| HandState {
                anchor,
                touching: false,
            });
            self.clear_history(history_size);
            return GorillaStep {
                followers: palms,
                ..Default::default()
            };
        };
        // When neither palm is eligible, prevent re-entry from launching on
        // old history, but still check the headset's physical movement.
        let any_eligible = palms.iter().any(Option::is_some);
        let reacquired = self.hands.iter().all(|h| h.anchor.is_none());
        if self.history_size != history_size || !any_eligible || reacquired {
            self.clear_history(history_size);
        }

        let mut first = [Vec3::ZERO; 2];
        let mut touched = [false; 2];
        let mut was_touching = [false; 2];
        let mut followers = palms;
        let down = Vec3::NEG_Y * (DOWN_PROBE_ACCEL * frame.dt * frame.dt);
        for (i, palm) in palms.iter().copied().enumerate() {
            let Some(palm) = palm else {
                self.hands[i] = HandState::default();
                continue;
            };
            let Some(anchor) = self.hands[i].anchor else {
                // Newly restored tracking cannot sweep from the origin.
                continue;
            };
            was_touching[i] = self.hands[i].touching;
            let motion = palm - anchor + if was_touching[i] { down } else { Vec3::ZERO };
            let hit = if unity {
                let slip = if was_touching[i] {
                    0.75 * cfg.default_slip
                } else {
                    0.001
                };
                sweep(world, anchor, cfg.hand_radius, motion, cfg, slip, true)
            } else if let Some(push) = world.tool_push(i) {
                first[i] = if push.is_finite() { push } else { Vec3::ZERO };
                touched[i] = first[i] != Vec3::ZERO;
                continue;
            } else {
                iterative(world, anchor, cfg.hand_radius, motion, cfg, true)
            };
            if let Some(on_surface) = hit {
                first[i] = if was_touching[i] { anchor } else { on_surface } - palm;
                touched[i] = true;
                followers[i] = Some(on_surface);
            }
        }
        let first_contact = touched.iter().any(|&hit| hit);
        // Player.cs counts a lost contact for one frame only for a tool.
        let previous = std::array::from_fn(|i| was_touching[i] && (!unity || held[i]));
        let requested = blend(first, touched, previous);
        let head_safe = if unity {
            let attempt = frame.head + requested - previous_head;
            if attempt.length_squared() > 0.00001 {
                sweep(
                    world,
                    previous_head,
                    frame.head_radius,
                    attempt,
                    cfg,
                    cfg.default_slip,
                    true,
                )
                .map_or(requested, |center| center - previous_head)
            } else {
                requested
            }
        } else {
            head_adjusted(
                world,
                previous_head,
                frame.head,
                requested,
                frame.head_radius,
                cfg,
            )
        };
        let min_travel_sq = if unity { 0.000001 } else { EPSILON * EPSILON };
        let root_delta = if head_safe.length_squared() <= min_travel_sq {
            Vec3::ZERO
        } else {
            let accepted = world.clip_root(head_safe);
            if accepted.is_finite() {
                accepted
            } else {
                Vec3::ZERO
            }
        };
        let head = frame.head + root_delta;

        // The Unity fork keeps the first-pass world anchor even after
        // moving the body. Only the assisted solver recasts the palms.
        if !unity {
            for (i, palm) in palms.iter().copied().enumerate() {
                let Some(palm) = palm.map(|p| p + root_delta) else {
                    continue;
                };
                let Some(anchor) = self.hands[i].anchor else {
                    followers[i] = Some(palm);
                    continue;
                };
                if let Some(push) = world.tool_push(i) {
                    followers[i] = Some(if push.is_finite() {
                        palm + push - root_delta
                    } else {
                        palm
                    });
                    continue;
                }
                let one_hand = !both_support(touched, was_touching);
                if let Some(on_surface) =
                    iterative(world, anchor, cfg.hand_radius, palm - anchor, cfg, one_hand)
                {
                    followers[i] = Some(on_surface);
                    touched[i] = true;
                } else {
                    followers[i] = Some(palm);
                }
            }
        }

        let root = frame.root + root_delta;
        if suppress {
            self.clear_history(history_size);
        } else if any_eligible {
            if let Some(last) = self.unity_root {
                if !reacquired {
                    self.sample_unity(root - last, frame.dt);
                }
            } else {
                // Assisted mode charges a launch only from a constrained stroke.
                let travel = if first_contact {
                    root_delta
                } else {
                    Vec3::ZERO
                };
                self.planted_for = if first_contact {
                    self.planted_for + frame.dt
                } else {
                    0.
                };
                self.sample_velocity(travel / frame.dt, frame.dt, cfg.shortest_push);
            }
        }
        self.unity_root = unity.then_some(root);
        self.head = Some(head);

        let mut velocity = first_contact.then_some(Vec3::ZERO);
        if touched.iter().any(|&hit| hit) && !suppress {
            if let Some(v) = launch(self.average, cfg) {
                velocity = Some(v);
            }
        }

        // The fork unsticks against the targets sampled before moving.
        let unstick_head = if unity { frame.head } else { head };
        let unstick_delta = if unity { Vec3::ZERO } else { root_delta };
        for (i, palm) in palms.iter().copied().enumerate() {
            let Some(palm) = palm.map(|p| p + unstick_delta) else {
                continue;
            };
            if let Some(anchor) = followers[i] {
                if touched[i] && can_unstick(world, unstick_head, palm, anchor, cfg) {
                    followers[i] = Some(palm);
                    touched[i] = false;
                }
            }
            self.hands[i] = HandState {
                anchor: followers[i],
                touching: touched[i],
            };
        }
        if !root_delta.is_finite()
            || !head.is_finite()
            || !root.is_finite()
            || followers.iter().flatten().any(|p| !p.is_finite())
            || velocity.is_some_and(|v| !v.is_finite())
            || !self.average.is_finite()
        {
            self.reset();
            return GorillaStep::default();
        }
        GorillaStep {
            root_delta,
            followers,
            touching: touched,
            velocity,
            average_velocity: self.average,
        }
    }
}

impl GorillaSettings {
    fn is_valid(&self) -> bool {
        [
            self.arm_length,
            self.unstick_distance,
            self.velocity_limit,
            self.maximum_jump_speed,
            self.jump_multiplier,
            self.hand_radius,
            self.default_slip,
            self.precision,
        ]
        .iter()
        .all(|n| n.is_finite() && *n >= 0.0)
            && self.arm_length > EPSILON
            && self.hand_radius > EPSILON
            && self.precision > EPSILON
            && self.precision <= 1.0
            && self.shortest_push.is_none_or(|s| s.is_finite() && s > 0.0)
    }
}

fn both_support(touched: [bool; 2], previous: [bool; 2]) -> bool {
    (touched[0] || previous[0]) && (touched[1] || previous[1])
}

fn blend(motions: [Vec3; 2], touched: [bool; 2], previous: [bool; 2]) -> Vec3 {
    (motions[0] + motions[1])
        * if both_support(touched, previous) {
            0.5
        } else {
            1.0
        }
}

fn launch(avg: Vec3, cfg: &GorillaSettings) -> Option<Vec3> {
    (avg.length() > cfg.velocity_limit)
        .then(|| (avg * cfg.jump_multiplier).clamp_length_max(cfg.maximum_jump_speed))
}

fn motion(movement: Vec3) -> Option<(Vec3, f32)> {
    let d = movement.length();
    (d > EPSILON && d.is_finite()).then(|| (movement / d, d))
}

fn ray_extra(world: &mut impl GorillaWorld, start: Vec3, delta: Vec3, extra: f32) -> bool {
    motion(delta).is_some_and(|(dir, distance)| world.ray(start, dir, distance + extra))
}

/// Closest safe center with a reduced-radius confirmation and ray guard.
fn collision(
    world: &mut impl GorillaWorld,
    start: Vec3,
    radius: f32,
    delta: Vec3,
    precision: f32,
    unity: bool,
) -> Option<(Vec3, GorillaHit)> {
    let (dir, distance) = motion(delta)?;
    let radius = if unity { radius.max(0.001) } else { radius };
    if unity && distance < 0.0001 {
        let hit = world.sphere(
            start - dir * 0.001,
            radius * precision,
            dir,
            0.001 + radius * (1. - precision),
        )?;
        return Some((hit.point + hit.normal * radius, hit));
    }
    let Some(hit) = world.sphere(
        start,
        radius * precision,
        dir,
        distance + radius * (1.0 - precision),
    ) else {
        if unity {
            return world
                .ray_contact(start, dir, distance + radius * precision * 0.999)
                .map(|hit| (start, hit));
        }
        if world.ray(start, dir, distance + radius * precision * 0.999) {
            // A center ray is a safety guard, not a fabricated slide normal.
            return Some((
                start,
                GorillaHit {
                    point: start,
                    normal: -dir,
                    distance: 0.0,
                    slip: None,
                },
            ));
        }
        return None;
    };
    let center = hit.point + hit.normal * radius;
    if unity && (center - start).length_squared() <= 0.0001 {
        return Some((center, hit));
    }
    let inner = precision * precision;
    let Some((safe_dir, safe_distance)) = motion(center - start) else {
        return Some((start, hit));
    };
    if let Some(inner_hit) = world.sphere(
        start,
        radius * inner,
        safe_dir,
        safe_distance + radius * (1.0 - inner),
    ) {
        let travel = if unity {
            inner_hit.distance
        } else {
            hit.distance
        };
        let stopped = (travel - radius * (1.0 - inner)).max(0.0);
        return Some((start + safe_dir * stopped.min(safe_distance), inner_hit));
    }
    if !unity && world.ray(start, safe_dir, safe_distance + radius * inner * 0.999) {
        return Some((start, hit));
    }
    Some((center, hit))
}

/// Three sweeps: touch, tangent slide, return toward the original target.
/// A small speculative sphere catches the source's initially touching cases.
fn iterative(
    world: &mut impl GorillaWorld,
    start: Vec3,
    radius: f32,
    delta: Vec3,
    cfg: &GorillaSettings,
    single: bool,
) -> Option<Vec3> {
    let slip = if single { 0.001 } else { cfg.default_slip };
    sweep(world, start, radius, delta, cfg, slip, false)
}

fn sweep(
    world: &mut impl GorillaWorld,
    start: Vec3,
    radius: f32,
    delta: Vec3,
    cfg: &GorillaSettings,
    fallback_slip: f32,
    unity: bool,
) -> Option<Vec3> {
    let p = cfg.precision;
    if let Some((center, hit)) = collision(world, start, radius * p, delta, p, unity) {
        let slip = hit
            .slip
            .filter(|s| s.is_finite())
            .unwrap_or(fallback_slip)
            .clamp(0.0, 1.0);
        let to_goal = start + delta - center;
        let tangent = (to_goal - hit.normal * to_goal.dot(hit.normal)) * slip;
        if unity && tangent.length_squared() <= 0.00001 {
            return Some(center);
        }
        if let Some((stopped, _)) = collision(world, center, radius, tangent, p * p, unity) {
            return Some(stopped);
        }
        let slide_goal = center + tangent;
        return Some(
            collision(
                world,
                slide_goal,
                radius,
                start + delta - slide_goal,
                p * p * p,
                unity,
            )
            .map_or(center, |(stopped, _)| stopped),
        );
    }
    let (dir, distance) = motion(delta)?;
    collision(
        world,
        start,
        radius * p * 0.66,
        dir * (distance + radius * p * 0.34),
        p * 0.66,
        unity,
    )
    .map(|(_, hit)| {
        if !unity || (hit.distance < 0.001 && hit.point.distance_squared(start) < 0.001) {
            start
        } else {
            hit.point + hit.normal * radius
        }
    })
}

fn head_adjusted(
    world: &mut impl GorillaWorld,
    previous: Vec3,
    current: Vec3,
    requested: Vec3,
    radius: f32,
    cfg: &GorillaSettings,
) -> Vec3 {
    let Some(center) = iterative(
        world,
        previous,
        radius,
        current + requested - previous,
        cfg,
        false,
    ) else {
        return requested;
    };
    // The accepted center is already world-space. Subtract the current
    // tracked head, not the previous head, to avoid applying the physical
    // head delta twice when the player leans into a wall during a push.
    if ray_extra(
        world,
        previous,
        center - previous,
        radius * cfg.precision * 0.999,
    ) {
        previous - current
    } else {
        center - current
    }
}

fn can_unstick(
    world: &mut impl GorillaWorld,
    head: Vec3,
    palm: Vec3,
    anchor: Vec3,
    cfg: &GorillaSettings,
) -> bool {
    if anchor.distance(palm) <= cfg.unstick_distance {
        return false;
    }
    motion(palm - head).is_none_or(|(dir, distance)| {
        distance <= cfg.hand_radius
            || world
                .sphere(
                    head,
                    cfg.hand_radius * cfg.precision,
                    dir,
                    distance - cfg.hand_radius,
                )
                .is_none()
    })
}

#[cfg(test)]
#[path = "gorilla_solver/tests.rs"]
mod tests;
