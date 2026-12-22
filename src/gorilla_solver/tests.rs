use super::*;

#[derive(Clone, Copy)]
struct Plane {
    normal: Vec3,
    offset: f32,
    slip: Option<f32>,
}

struct Planes {
    solid: Vec<Plane>,
    clip_scale: f32,
    casts: u32,
    rays: u32,
}

impl Planes {
    fn open() -> Self {
        Self {
            solid: Vec::new(),
            clip_scale: 1.0,
            casts: 0,
            rays: 0,
        }
    }

    fn half_space(normal: Vec3, offset: f32) -> Self {
        Self {
            solid: vec![Plane {
                normal,
                offset,
                slip: None,
            }],
            ..Self::open()
        }
    }

    fn floor() -> Self {
        Self::half_space(Vec3::Y, 0.0)
    }

    fn hit(&self, from: Vec3, radius: f32, dir: Vec3, distance: f32) -> Option<GorillaHit> {
        self.solid
            .iter()
            .filter_map(|p| {
                let start_gap = from.dot(p.normal) - p.offset - radius;
                let toward = -dir.dot(p.normal);
                // Like Unity, ignore sweeps starting inside an overlapping shape.
                if toward <= 1e-6 || start_gap < -1e-5 {
                    return None;
                }
                let d = start_gap.max(0.0) / toward;
                (d <= distance).then_some(GorillaHit {
                    point: from + dir * d - p.normal * radius,
                    normal: p.normal,
                    distance: d,
                    slip: p.slip,
                })
            })
            .min_by(|a, b| a.distance.total_cmp(&b.distance))
    }
}

impl GorillaWorld for Planes {
    fn sphere(&mut self, start: Vec3, radius: f32, dir: Vec3, distance: f32) -> Option<GorillaHit> {
        self.casts += 1;
        self.hit(start, radius, dir, distance)
    }

    fn ray(&mut self, start: Vec3, dir: Vec3, distance: f32) -> bool {
        self.rays += 1;
        self.hit(start, 0.0, dir, distance).is_some()
    }

    fn clip_root(&mut self, requested: Vec3) -> Vec3 {
        requested * self.clip_scale
    }
}

fn frame(root: Vec3, hands: [Option<Vec3>; 2]) -> GorillaFrame {
    GorillaFrame {
        root,
        head: root + Vec3::Y * 1.3,
        hands,
        dt: 1.0 / 72.0,
        head_radius: DEFAULT_GORILLA_HEAD_RADIUS,
        disable_launch: false,
    }
}

#[test]
fn stock_prefab_values_are_not_live_game_guesses() {
    let p = GorillaSettings::default();
    assert_eq!(p.history_size, 8);
    assert_eq!(p.arm_length, 1.5);
    assert_eq!(p.unstick_distance, 1.0);
    assert_eq!(
        (p.velocity_limit, p.jump_multiplier, p.maximum_jump_speed),
        (0.4, 1.1, 6.5)
    );
    assert_eq!(
        (p.hand_radius, p.default_slip, p.precision),
        (0.05, 0.03, 0.995)
    );
    assert_eq!(DEFAULT_GORILLA_HEAD_RADIUS, 0.15);
}

#[test]
fn one_hand_push_moves_body_away_and_rechecks_follower() {
    let cfg = GorillaSettings::default();
    let mut g = GorillaState::default();
    let mut world = Planes::floor();
    let raised = Some(Vec3::new(0.2, 0.08, 0.0));
    let low = Some(Vec3::new(0.2, -0.12, 0.0));
    g.step(&cfg, frame(Vec3::ZERO, [raised, None]), &mut world);
    let out = g.step(&cfg, frame(Vec3::ZERO, [low, None]), &mut world);
    assert_eq!(out.touching, [true, false]);
    assert!(
        out.root_delta.y > 0.16 && out.root_delta.y < 0.18,
        "{out:?}"
    );
    assert!(
        (out.followers[0].unwrap().y - 0.05).abs() < 0.005,
        "{out:?}"
    );
    assert!(out.velocity.unwrap().y > 0.4);
}

#[test]
fn capsule_clip_limits_fling_history_to_actual_translation() {
    let cfg = GorillaSettings::default();
    let mut g = GorillaState::default();
    let mut world = Planes {
        clip_scale: 0.25,
        ..Planes::floor()
    };
    let initial = Some(Vec3::new(0.2, 0.08, 0.0));
    let low = Some(Vec3::new(0.2, -0.12, 0.0));
    g.step(&cfg, frame(Vec3::ZERO, [initial, None]), &mut world);
    let input = frame(Vec3::ZERO, [low, None]);
    let out = g.step(&cfg, input, &mut world);
    assert!((out.average_velocity.y - out.root_delta.y / (input.dt * 8.0)).abs() < 1e-5);
    assert!(out.root_delta.y > 0.04 && out.root_delta.y < 0.05);
}

#[test]
fn two_planted_palms_average_instead_of_doubling_or_adding_axes() {
    let cfg = GorillaSettings::default();
    let left = (
        Some(Vec3::new(-0.25, 0.08, 0.0)),
        Some(Vec3::new(-0.25, -0.1, 0.0)),
    );
    let right = (
        Some(Vec3::new(0.25, 0.08, 0.0)),
        Some(Vec3::new(0.25, -0.06, 0.0)),
    );
    type Track = (Option<Vec3>, Option<Vec3>);
    let solve = |a: Track, b: Track| {
        let mut g = GorillaState::default();
        let mut world = Planes::floor();
        g.step(&cfg, frame(Vec3::ZERO, [a.0, b.0]), &mut world);
        g.step(&cfg, frame(Vec3::ZERO, [a.1, b.1]), &mut world)
    };
    let single_left = solve(left, (None, None)).root_delta.y;
    let single_right = solve((None, None), right).root_delta.y;
    let both = solve(left, right);
    assert_eq!(both.touching, [true, true]);
    assert!((both.root_delta.y - (single_left + single_right) * 0.5).abs() < 0.002);
    assert_eq!(
        blend([Vec3::X, Vec3::ZERO], [true, false], [false, true]),
        Vec3::X * 0.5,
        "a formerly planted hand counts during one transition"
    );
}

#[test]
fn physical_head_probe_prevents_crossing_even_with_no_eligible_hands() {
    let cfg = GorillaSettings::default();
    let mut g = GorillaState::default();
    let mut world = Planes::half_space(Vec3::X, 0.0);
    let mut input = frame(Vec3::ZERO, [None, None]);
    input.head.x = 0.7;
    g.step(&cfg, input, &mut world);
    input.head.x = -0.5;
    let out = g.step(&cfg, input, &mut world);
    let final_eye = input.head + out.root_delta;
    assert!(final_eye.x >= 0.145 && final_eye.x <= 0.7 + 1e-4, "{out:?}");
    assert!(world.rays > 0);
    assert_eq!(out.velocity, None);
}

#[test]
fn unstick_needs_long_clear_head_to_palm_path() {
    let cfg = GorillaSettings::default();
    let mut world = Planes::open();
    let head = Vec3::ZERO;
    let anchor = Vec3::Y;
    assert!(!can_unstick(&mut world, head, Vec3::Y * 0.8, anchor, &cfg));
    assert!(can_unstick(&mut world, head, Vec3::X * 1.3, anchor, &cfg));
    let mut wall = Planes::half_space(Vec3::NEG_X, -0.6);
    assert!(!can_unstick(&mut wall, head, Vec3::X * 1.3, anchor, &cfg));
}

#[test]
fn authored_slip_override_can_move_the_anchor_along_the_wall() {
    let cfg = GorillaSettings::default();
    let start = Vec3::new(0.0, 0.10, 0.0);
    let delta = Vec3::new(0.4, -0.15, 0.0);
    let normal = iterative(
        &mut Planes::floor(),
        start,
        cfg.hand_radius,
        delta,
        &cfg,
        true,
    )
    .unwrap();
    let mut slippery = Planes::floor();
    slippery.solid[0].slip = Some(0.30);
    let larger = iterative(&mut slippery, start, cfg.hand_radius, delta, &cfg, true).unwrap();
    assert!(larger.x > normal.x + 0.05, "{normal:?}, {larger:?}");
    assert!((normal.y - larger.y).abs() < 0.003);
}

#[test]
fn threshold_average_caps_jump_and_no_free_release_relaunch() {
    let cfg = GorillaSettings::default();
    let mut g = GorillaState::default();
    g.clear_history(cfg.history_size);
    g.sample_velocity(Vec3::Y * 2.0, 1.0 / 72.0, None);
    assert_eq!(launch(g.average, &cfg), None, "single one-frame twitch");
    for _ in 0..7 {
        g.sample_velocity(Vec3::Y * 12.0, 1.0 / 72.0, None);
    }
    assert_eq!(launch(g.average, &cfg).unwrap().y, cfg.maximum_jump_speed);
    g.rotate_history(Quat::from_rotation_z(std::f32::consts::FRAC_PI_2));
    assert!(
        launch(g.average, &cfg)
            .unwrap()
            .abs_diff_eq(Vec3::NEG_X * 6.5, 1e-5)
    );
    let mut world = Planes::floor();
    g.reset();
    g.step(
        &cfg,
        frame(Vec3::ZERO, [Some(Vec3::Y * 0.08), None]),
        &mut world,
    );
    let pushed = g.step(
        &cfg,
        frame(Vec3::ZERO, [Some(Vec3::NEG_Y * 0.2), None]),
        &mut world,
    );
    assert!(pushed.velocity.is_some());
    let out = g.step(&cfg, frame(pushed.root_delta, [None, None]), &mut world);
    assert_eq!(out.velocity, None, "free release is not another impulse");
    assert_eq!(out.touching, [false, false]);
}

#[test]
fn invalid_tracking_and_reset_do_not_bridge_anchors_or_velocity() {
    let cfg = GorillaSettings::default();
    let mut g = GorillaState::default();
    let mut world = Planes::open();
    let initial = frame(Vec3::ZERO, [Some(Vec3::X * 5.0), Some(Vec3::Y)]);
    let out = g.step(&cfg, initial, &mut world);
    assert!((out.followers[0].unwrap().distance(initial.head) - 1.5).abs() < 1e-6);
    let mut interrupted = initial;
    interrupted.dt = f32::NAN;
    let stopped = g.step(&cfg, interrupted, &mut world);
    assert_eq!(stopped.followers, [None, None]);
    let out = g.step(&cfg, frame(Vec3::X * 64.0, [None, None]), &mut world);
    assert_eq!(out.root_delta, Vec3::ZERO);
    assert_eq!(out.velocity, None);
    assert_eq!(out.average_velocity, Vec3::ZERO);
}

#[test]
fn launch_window_is_independent_of_render_rate() {
    for hz in [72., 90., 120.] {
        let mut state = GorillaState::default();
        state.clear_history(8);
        for _ in 0..(hz as usize / 6) {
            state.sample_velocity(Vec3::Y * 2., 1. / hz, None);
        }
        assert!((state.average.y - 2.).abs() < 1e-5);
        // A 50 ms pause partially ages the oldest sample.
        state.sample_velocity(Vec3::ZERO, 0.05, None);
        assert!((state.average.y - 1.1).abs() < 1e-5);
    }
}

#[test]
fn deterministic_held_tool_push_and_invalid_backend_output() {
    struct Tool(Vec3);
    impl GorillaWorld for Tool {
        fn tool_push(&self, hand: usize) -> Option<Vec3> {
            (hand == 0).then_some(self.0)
        }
        fn sphere(&mut self, _: Vec3, _: f32, _: Vec3, _: f32) -> Option<GorillaHit> {
            None
        }
        fn ray(&mut self, _: Vec3, _: Vec3, _: f32) -> bool {
            false
        }
    }
    let cfg = GorillaSettings::default();
    let initial = frame(Vec3::ZERO, [Some(Vec3::Y), None]);
    let run = |push| {
        let mut solver = GorillaState::default();
        let mut backend = Tool(push);
        solver.step(&cfg, initial, &mut backend);
        solver.step(&cfg, initial, &mut backend)
    };
    let first = run(Vec3::Y * 0.1);
    let second = run(Vec3::Y * 0.1);
    assert_eq!(first.root_delta, second.root_delta);
    assert_eq!(first.velocity, second.velocity);
    assert!(first.touching[0] && first.root_delta.y > 0.0);
    let bad = run(Vec3::splat(f32::NAN));
    assert_eq!(bad.root_delta, Vec3::ZERO);
    assert!(bad.followers.iter().flatten().all(|v| v.is_finite()));
}

#[test]
fn rejects_invalid_settings() {
    let cfg = GorillaSettings {
        shortest_push: Some(f32::NAN),
        ..Default::default()
    };
    let input = frame(Vec3::ZERO, [Some(Vec3::Y), None]);
    let out = GorillaState::default().step(&cfg, input, &mut Planes::open());
    assert_eq!(out.followers, [None, None]);
    assert_eq!(out.velocity, None);
}
