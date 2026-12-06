//! Small Eulerian spring with solid-cell barriers, a source and an open outlet.
use crate::{
    micro_tree::MicroTree, ravine::SPRING, rigid::Body, volume::Bounds, volume::ReadVolume, World,
    SUBUNITS,
};
use glam::{DVec3, Vec3};
pub const EDGE: usize = 32;
pub const CELL: i64 = 4;
const COUNT: usize = EDGE * EDGE * EDGE;
fn index(x: usize, y: usize, z: usize) -> usize {
    x + EDGE * (y + EDGE * z)
}
pub struct Brook {
    mass: Vec<u8>,
    solid: Vec<bool>,
    obstacles: Vec<bool>,
    flow: Vec<Vec3>,
    phase: usize,
    dirty: bool,
}
impl Brook {
    pub fn new() -> Self {
        Self {
            mass: vec![0; COUNT],
            solid: vec![false; COUNT],
            obstacles: vec![false; COUNT],
            flow: vec![Vec3::ZERO; COUNT],
            phase: 0,
            dirty: true,
        }
    }
    pub fn refresh_terrain(&mut self, world: &World) {
        for z in 0..EDGE {
            for y in 0..EDGE {
                for x in 0..EDGE {
                    let p = std::array::from_fn(|a| SPRING[a] + [x, y, z][a] as i64 * CELL);
                    let hi = p.map(|v| v + CELL);
                    self.solid[index(x, y, z)] = world
                        .intersects_solid(Bounds::new(p, hi).unwrap(), |lo, e| {
                            (0..3).all(|a| lo[a] < hi[a] && lo[a] + e > p[a])
                        });
                }
            }
        }
        self.dirty = true;
    }
    pub fn refresh_bodies(&mut self, bodies: &[Body]) {
        self.obstacles.fill(false);
        let origin = DVec3::from_array(SPRING.map(|v| v as f64)) / SUBUNITS as f64;
        let pitch = CELL as f64 / SUBUNITS as f64;
        for body in bodies {
            let bounds = body.object.world_bounds();
            let lo = ((bounds.min - origin) / pitch)
                .floor()
                .clamp(DVec3::ZERO, DVec3::splat(EDGE as f64))
                .as_ivec3();
            let hi = ((bounds.max - origin) / pitch)
                .ceil()
                .clamp(DVec3::ZERO, DVec3::splat(EDGE as f64))
                .as_ivec3();
            for z in lo.z as usize..hi.z as usize {
                for y in lo.y as usize..hi.y as usize {
                    for x in lo.x as usize..hi.x as usize {
                        let p = origin
                            + (DVec3::new(x as f64, y as f64, z as f64) + DVec3::splat(0.5))
                                * pitch;
                        let cell = (body.object.pose().point_to_local(p) * SUBUNITS as f64)
                            .floor()
                            .as_i64vec3()
                            .to_array();
                        if body.object.volume().sample(cell).unwrap_or(0) != 0 {
                            self.obstacles[index(x, y, z)] = true;
                        }
                    }
                }
            }
        }
    }
    pub(crate) fn water_at(&self, p: DVec3) -> (f64, DVec3) {
        let coords = ((p * SUBUNITS as f64 - DVec3::from_array(SPRING.map(|v| v as f64)))
            / CELL as f64)
            .floor()
            .as_ivec3();
        if coords.min_element() < 0 || coords.max_element() >= EDGE as i32 {
            return (0., DVec3::ZERO);
        }
        let [x, y, z] = coords.to_array().map(|v| v as usize);
        let mut i = index(x, y, z);
        if self.obstacles[i] {
            // Sample adjacent wet cells where water touches the obstacle.
            for d in [
                [1, 0, 0],
                [-1, 0, 0],
                [0, 1, 0],
                [0, -1, 0],
                [0, 0, 1],
                [0, 0, -1],
            ] {
                let q = coords + glam::IVec3::from_array(d);
                if q.min_element() < 0 || q.max_element() >= EDGE as i32 {
                    continue;
                }
                let j = index(q.x as usize, q.y as usize, q.z as usize);
                if !self.obstacles[j] && !self.solid[j] && self.mass[j] > self.mass[i] {
                    i = j;
                }
            }
        }
        (
            f64::from(self.mass[i]) / 255.,
            self.flow[i].as_dvec3() * ((CELL as f64 / SUBUNITS as f64) / (255. * 0.1)),
        )
    }
    pub fn tick(&mut self) {
        self.flow.fill(Vec3::ZERO);
        for z in 13..19 {
            let i = index(0, 11, z);
            if !self.solid[i] && !self.obstacles[i] {
                self.mass[i] = 255;
            }
        }
        for z in 0..EDGE {
            for y in 0..EDGE {
                for x in 0..EDGE {
                    let i = index(x, y, z);
                    if self.mass[i] == 0 {
                        continue;
                    }
                    if x == EDGE - 1 {
                        self.mass[i] = 0;
                        continue;
                    }
                    if y > 0 {
                        let j = i - EDGE;
                        if !self.solid[j] && !self.obstacles[j] {
                            let n = self.mass[i].min(255 - self.mass[j]);
                            self.mass[i] -= n;
                            self.mass[j] += n;
                            self.flow[i].y -= f32::from(n) * 0.5;
                            self.flow[j].y -= f32::from(n) * 0.5;
                        }
                    }
                    for d in 0..4 {
                        let (dx, dz) = [(1, 0), (-1, 0), (0, 1), (0, -1)][(d + self.phase) % 4];
                        let (nx, nz) = (x as i32 + dx, z as i32 + dz);
                        if !(0..EDGE as i32).contains(&nx) || !(0..EDGE as i32).contains(&nz) {
                            continue;
                        }
                        let j = index(nx as usize, y, nz as usize);
                        if self.solid[j] || self.obstacles[j] {
                            continue;
                        }
                        let n = self.mass[i].saturating_sub(self.mass[j]) / 2;
                        self.mass[i] -= n;
                        self.mass[j] += n;
                        let flux = Vec3::new(dx as f32, 0., dz as f32) * f32::from(n) * 0.5;
                        self.flow[i] += flux;
                        self.flow[j] += flux;
                    }
                }
            }
        }
        self.phase = (self.phase + 1) % 4;
        self.dirty = true;
    }
    pub fn take_mesh(&mut self) -> Option<MicroTree> {
        if !std::mem::take(&mut self.dirty) {
            return None;
        }
        let cells = self
            .mass
            .iter()
            .zip(&self.solid)
            .zip(&self.obstacles)
            .map(|((&m, &s), &blocked)| {
                if !s && !blocked && m >= 16 {
                    0xffa38138
                } else {
                    0
                }
            })
            .collect::<Vec<_>>();
        Some(MicroTree::build(EDGE, &cells))
    }
    pub fn max_mesh_words() -> usize {
        MicroTree::build(EDGE, &vec![1; COUNT]).words().len()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn submerged_wood_rises_and_drifts_with_measured_flow() {
        let mut water = Brook::new();
        water.mass.fill(255);
        water.flow.fill(Vec3::X * 100.);
        let lo = SPRING.map(|v| v + 8 * CELL);
        let (mut log, _) = Body::from_leaves(
            &[crate::detachment::Leaf {
                lo,
                edge: 4,
                material: 4,
            }],
            1,
        )
        .unwrap();
        let centre = DVec3::splat(2. / SUBUNITS as f64);
        let before = log.object.pose().point_to_world(centre);
        log.apply_water(&water, 0.1);
        let world = World::default();
        for _ in 0..12 {
            log.tick(&world, DVec3::ZERO, DVec3::Z);
        }
        let after = log.object.pose().point_to_world(centre);
        assert!(after.y > before.y && after.x > before.x);
    }

    #[test]
    fn moving_log_blocks_a_channel_and_releases_it_when_removed() {
        use crate::detachment::Leaf;
        let mut brook = Brook::new();
        brook.solid.fill(true);
        for x in 0..EDGE {
            brook.solid[index(x, 11, 15)] = false;
        }
        let p = [
            SPRING[0] + 8 * CELL,
            SPRING[1] + 11 * CELL,
            SPRING[2] + 15 * CELL,
        ];
        let (log, _) = Body::from_leaves(
            &[Leaf {
                lo: p,
                edge: CELL,
                material: 4,
            }],
            1,
        )
        .unwrap();
        brook.refresh_bodies(&[log]);
        for _ in 0..100 {
            brook.tick();
        }
        assert_eq!(brook.mass[index(9, 11, 15)], 0);
        brook.refresh_bodies(&[]);
        for _ in 0..100 {
            brook.tick();
        }
        assert!(brook.mass[index(9, 11, 15)] > 0);
    }

    #[test]
    fn spring_reaches_the_lower_channel() {
        let mut world = World::default();
        crate::ravine::generate(&mut world, 0, 0);
        let mut water = Brook::new();
        let wall_x = 16 * CELL;
        world.fill_box(
            [wall_x, SPRING[1], 0],
            [wall_x + CELL, SPRING[1] + 128, 128],
            3,
        );
        water.refresh_terrain(&world);
        for _ in 0..240 {
            water.tick();
        }
        assert!((0..EDGE).all(|z| (0..EDGE).all(|y| water.mass[index(26, y, z)] == 0)));
        world.fill_box(
            [wall_x, SPRING[1] + 8, 12 * CELL],
            [wall_x + CELL, SPRING[1] + 48, 21 * CELL],
            0,
        );
        water.refresh_terrain(&world);
        for _ in 0..240 {
            water.tick();
        }
        assert!((10..23).any(|z| (0..7).any(|y| water.mass[index(26, y, z)] >= 16)));
    }
}
