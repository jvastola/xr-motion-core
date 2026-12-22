# xr-motion-core

Small, engine-independent building blocks for hand-driven locomotion in XR.
The crate computes swept-sphere contact movement and a bounded launch velocity;
provide collision queries from your own engine. Includes tracking reacquisition
and ownership/epoch guards, plus velocity and displacement limits for other
hand solvers. No Bevy, Unity, OpenXR, or physics-runtime dependency.

```toml
[dependencies]
xr-motion-core = "0.1"
```

Run the synthetic floor example: `cargo run --example floor_push`.

## Integration

* Implement `GorillaWorld::sphere` and `ray` with nearest-hit collision queries
  against locomotion solids. Return actual surface point, unit outward normal,
  ray travel distance and optional slip override. Ignore mere overlap while
  moving out of a collider. `clip_root` should preview the collision-accepted
  displacement without mutating the body itself. All values must be finite.
* Feed world-space head and hand positions, tracking-origin translation and
  frame time in seconds. Coordinates are Y-up, metres. Pass an ineligible or
  lost hand as `None`, not a zero pose. Call `reset` after recentering, world
  change, seating, teleporting, or a change of solver. Apply `root_delta` once;
  a returned `velocity` is absolute, never an additional release impulse.
* `step` uses a time-windowed stroke; `step_unity` preserves the arithmetic-
  sample timing of the reference-derived path and allows transformed held tips.
  In `step`, optional `tool_push` supplies collision-constrained displacement
  from your held object's own collision solver. In `step_unity`, the `held`
  mask relaxes the arm-length limit on supplied tips. This crate does not solve
  object grabbing, moving-platform anchors or full-body IK.
* `MotionGuard::filter` rejects stale tracking and suppresses false releases;
  `Limits::apply` bounds valid custom solver output. They are separate tools;
  they are not automatically applied by `GorillaState`.

## Verification and limitations

The synthetic half-space tests cover source prefab settings, floor/wall
contacts, clipping, two-hand averaging, stroke timing, tracking reset, tool
motion and deterministic replay. Tests do not certify a particular headset,
VR comfort, a physics adapter, network authority, or parity with any current
commercial game. Use adapters and hardware testing appropriate for your game.

Original portions are available under MIT OR Apache-2.0. The MIT-licensed
2021 Another-Axiom reference ancestry is preserved; see `third_party/NOTICE.md`
and `third_party/Another-Axiom-MIT.txt`. This is an independent library, not
endorsed by Another Axiom. See both top-level license files.
