use xr_motion_core::{
    DEFAULT_GORILLA_HEAD_RADIUS, GorillaFrame, GorillaHit, GorillaSettings, GorillaState,
    GorillaWorld, Vec3,
};

struct Floor;
impl GorillaWorld for Floor {
    fn sphere(&mut self, start: Vec3, radius: f32, dir: Vec3, distance: f32) -> Option<GorillaHit> {
        if dir.y >= 0.0 || start.y < radius {
            return None;
        }
        let travel = (start.y - radius) / -dir.y;
        (travel <= distance).then_some(GorillaHit {
            point: start + dir * travel - Vec3::Y * radius,
            normal: Vec3::Y,
            distance: travel,
            slip: None,
        })
    }
    fn ray(&mut self, start: Vec3, dir: Vec3, distance: f32) -> bool {
        self.sphere(start, 0.0, dir, distance).is_some()
    }
}

fn main() {
    let mut solver = GorillaState::default();
    let cfg = GorillaSettings::default();
    let mut floor = Floor;
    let frame = GorillaFrame {
        root: Vec3::ZERO,
        head: Vec3::Y * 1.3,
        hands: [Some(Vec3::new(0.2, 0.08, 0.0)), None],
        dt: 1.0 / 72.0,
        head_radius: DEFAULT_GORILLA_HEAD_RADIUS,
        disable_launch: false,
    };
    // First frame initializes contact history; second presses into the floor.
    solver.step(&cfg, frame, &mut floor);
    let step = solver.step(
        &cfg,
        GorillaFrame {
            hands: [Some(Vec3::new(0.2, -0.12, 0.0)), None],
            ..frame
        },
        &mut floor,
    );
    assert!(step.touching[0] && step.root_delta.y > 0.0);
    println!(
        "accepted movement {:?}; velocity {:?}",
        step.root_delta, step.velocity
    );
}
