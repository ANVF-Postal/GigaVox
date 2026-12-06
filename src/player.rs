//! Fixed-step walking against the authoritative terrain octree.
use gigavox::{residency::TILE_METRES, volume::Bounds, Position, World, SUBUNITS};
use glam::DVec3;

const HEIGHT: f64 = 2.0;
const RADIUS: f64 = 0.35;
const EYE_HEIGHT: f64 = 1.7;
const STEP_HEIGHT: f64 = 0.25;
const TICK: f64 = 1.0 / 120.0;
const FLOOR_PROBE: f64 = 0.002;
const SCALE: f64 = SUBUNITS as f64;

pub struct Terrain<'a> {
    pub world: &'a World,
    pub window: [i64; 2],
    pub tiles: i64,
}

impl Terrain<'_> {
    // Each sweep moves along one axis. The capsule's vertical line segment
    // sweeps a rectangle (or line), with a spherical radius around it.
    fn blocked(&self, start: DVec3, end: DVec3) -> bool {
        let (lo, hi) = capsule_axis_bounds(start, end);
        let min = lo - DVec3::splat(RADIUS);
        let max = hi + DVec3::splat(RADIUS);
        for (axis, tile) in [(0, self.window[0]), (2, self.window[1])] {
            if min[axis] < (tile * TILE_METRES) as f64
                || max[axis] > ((tile + self.tiles) * TILE_METRES) as f64
            {
                return true;
            }
        }
        if min.y < 0.0 {
            return true;
        }

        let bounds = Bounds::new(
            (min * SCALE).floor().as_i64vec3().to_array(),
            (max * SCALE).ceil().as_i64vec3().to_array(),
        )
        .expect("capsule has nonempty bounds");
        self.world.intersects_solid(bounds, |origin, edge| {
            let cube_min = position_metres(origin);
            let cube_max = cube_min + DVec3::splat(edge as f64 / SCALE);
            within_radius(lo, hi, cube_min, cube_max)
        })
    }

    fn travel(&self, start: DVec3, delta: DVec3) -> (DVec3, bool) {
        if delta == DVec3::ZERO || !self.blocked(start, start + delta) {
            return (start + delta, false);
        }
        let (mut clear, mut blocked) = (0.0, 1.0);
        for _ in 0..12 {
            let mid = (clear + blocked) * 0.5;
            if self.blocked(start, start + delta * mid) {
                blocked = mid;
            } else {
                clear = mid;
            }
        }
        (start + delta * clear, true)
    }
}

fn position_metres(p: Position) -> DVec3 {
    DVec3::from_array(p.map(|v| v as f64 / SCALE))
}

fn capsule_axis_bounds(start: DVec3, end: DVec3) -> (DVec3, DVec3) {
    (
        start.min(end) + DVec3::Y * RADIUS,
        start.max(end) + DVec3::Y * (HEIGHT - RADIUS),
    )
}

fn within_radius(lo: DVec3, hi: DVec3, box_lo: DVec3, box_hi: DVec3) -> bool {
    let gap = (box_lo - hi).max(lo - box_hi).max(DVec3::ZERO);
    gap.length_squared() < RADIUS * RADIUS - 1e-10
}

pub struct Player {
    feet: DVec3,
    vertical_speed: f64,
    accumulator: f64,
    jump_queued: bool,
}

impl Player {
    pub fn from_eye(eye: DVec3, terrain: &Terrain<'_>) -> Option<Self> {
        // Free flight can leave the lower capsule slightly inside a slope.
        let feet = eye - DVec3::Y * EYE_HEIGHT;
        let feet = (0..=SUBUNITS).find_map(|i| {
            let candidate = feet + DVec3::Y * (i as f64 / SCALE);
            (!terrain.blocked(candidate, candidate)).then_some(candidate)
        })?;
        Some(Self {
            feet,
            vertical_speed: 0.0,
            accumulator: 0.0,
            jump_queued: false,
        })
    }

    pub fn eye(&self) -> DVec3 {
        self.feet + DVec3::Y * EYE_HEIGHT
    }

    pub fn overlaps_box(&self, lo: Position, hi: Position) -> bool {
        let (start, end) = capsule_axis_bounds(self.feet, self.feet);
        within_radius(start, end, position_metres(lo), position_metres(hi))
    }

    pub fn queue_jump(&mut self) {
        self.jump_queued = true;
    }

    pub fn advance(&mut self, terrain: &Terrain<'_>, movement: DVec3, dt: f64) {
        self.accumulator += dt;
        while self.accumulator >= TICK {
            self.accumulator -= TICK;
            self.tick(terrain, movement);
        }
    }

    fn tick(&mut self, terrain: &Terrain<'_>, movement: DVec3) {
        let grounded = self.vertical_speed <= 0.0
            && terrain.blocked(self.feet, self.feet - DVec3::Y * FLOOR_PROBE);
        let jumping = std::mem::take(&mut self.jump_queued) && grounded;
        if jumping {
            self.vertical_speed = 4.5;
        }

        let walking = grounded && !jumping;
        for axis in [0, 2] {
            let mut delta = DVec3::ZERO;
            delta[axis] = movement[axis] * TICK;
            let start = self.feet;
            let (next, hit) = terrain.travel(start, delta);
            self.feet = next;
            if walking && hit {
                let up = DVec3::Y * STEP_HEIGHT;
                let lifted = start + up;
                if !terrain.blocked(start, lifted) && !terrain.blocked(lifted, lifted + delta) {
                    let (landing, supported) = terrain.travel(lifted + delta, -up);
                    if supported {
                        self.feet = landing;
                    }
                }
            }
        }
        if walking && movement != DVec3::ZERO {
            let (floor, supported) = terrain.travel(self.feet, -DVec3::Y * STEP_HEIGHT);
            if supported {
                self.feet = floor;
            }
        }

        self.vertical_speed = (self.vertical_speed - 9.81 * TICK).max(-40.0);
        let (next, hit) = terrain.travel(self.feet, DVec3::Y * (self.vertical_speed * TICK));
        self.feet = next;
        if hit {
            self.vertical_speed = 0.0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ground() -> World {
        let mut world = World::default();
        world.fill_box([-64, 0, -64], [64, 16, 64], 3);
        world
    }

    fn terrain(world: &World) -> Terrain<'_> {
        Terrain {
            world,
            window: [-1, -1],
            tiles: 2,
        }
    }

    fn start(world: &World, feet: DVec3) -> Player {
        Player::from_eye(feet + DVec3::Y * EYE_HEIGHT, &terrain(world)).unwrap()
    }

    #[test]
    fn steps_up_a_quarter_metre_but_stops_at_a_taller_wall() {
        let mut world = ground();
        world.fill_box([0, 16, -16], [16, 20, 16], 3);
        world.fill_box([16, 16, -16], [32, 48, 16], 3);
        let mut player = start(&world, DVec3::new(-0.8, 1.0, 0.0));
        for _ in 0..25 {
            player.advance(&terrain(&world), DVec3::X * 2.0, 0.03);
        }
        assert!(
            player.feet.x > 0.62 && player.feet.x < 0.651,
            "{:?}",
            player.feet
        );
        assert!((player.feet.y - 1.25).abs() < 0.001, "{:?}", player.feet);
    }

    #[test]
    fn lands_jumps_and_stops_at_a_thin_ceiling() {
        let mut world = ground();
        let mut player = start(&world, DVec3::new(0.0, 3.0, 0.0));
        for _ in 0..15 {
            player.advance(&terrain(&world), DVec3::ZERO, 0.1);
        }
        assert!((player.feet.y - 1.0).abs() < 0.001);

        world.fill_box([-16, 52, -16], [16, 53, 16], 3);
        player.queue_jump();
        let mut apex: f64 = 0.0;
        for _ in 0..60 {
            player.advance(&terrain(&world), DVec3::ZERO, 0.01);
            apex = apex.max(player.feet.y);
        }
        assert!((apex - 1.25).abs() < 0.001, "{apex}");
        assert!((player.feet.y - 1.0).abs() < 0.001);
    }

    #[test]
    fn capsule_has_round_corners_and_reacts_to_terrain_edits() {
        let mut world = ground();
        let mut player = start(&world, DVec3::new(0.0, 1.0, 0.0));
        assert!((player.eye().y - 2.7).abs() < 1e-9);
        assert!(player.overlaps_box([0, 16, 0], [1, 17, 1]));
        assert!(player.overlaps_box([0, 47, 0], [1, 48, 1]));
        assert!(!player.overlaps_box([0, 48, 0], [1, 49, 1]));
        assert!(!player.overlaps_box([5, 24, 5], [6, 25, 6]));
        world.fill_box([-16, 0, -16], [16, 16, 16], 0);
        for _ in 0..10 {
            player.advance(&terrain(&world), DVec3::ZERO, 0.1);
        }
        assert!(player.feet.y < 0.001);
    }

    #[test]
    fn sweep_cannot_cross_a_thin_wall_or_an_unloaded_edge() {
        let mut world = ground();
        world.fill_box([0, 16, -16], [1, 64, 16], 3);
        let terrain = terrain(&world);
        let start = DVec3::new(-2.0, 1.0, 0.0);
        let (next, hit) = terrain.travel(start, DVec3::X * 4.0);
        assert!(hit && (next.x + RADIUS).abs() < 0.002);
        let edge = DVec3::new(127.5, 1.0, 0.0);
        assert!(terrain.blocked(edge, edge + DVec3::X));
    }
}
