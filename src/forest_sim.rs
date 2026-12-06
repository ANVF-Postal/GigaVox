//! Bounded reference interactions for the forest clearing.
use crate::{
    forest::{self, LOG_EDGE, POOL_CELL, POOL_EDGE},
    micro_demo,
    micro_tree::MicroTree,
    objects::{Pose, VoxelObject},
    volume::{Bounds, DenseVolume, Descriptor, EditVolume, Frame, Pitch, ReadVolume},
    Position, World, SUBUNITS,
};
use glam::{DQuat, DVec3};

const POOL_CELLS: usize = POOL_EDGE * POOL_EDGE * POOL_EDGE;
const LOG_PITCH: u32 = 8;
const SCALE: f64 = SUBUNITS as f64;
const LOG_CELL: i64 = SUBUNITS / LOG_PITCH as i64;

fn occupied(world: &World, lo: Position, hi: Position) -> bool {
    world.intersects_solid(
        Bounds::new(lo, hi).expect("simulation bounds"),
        |p, edge| (0..3).all(|axis| p[axis] < hi[axis] && p[axis] + edge > lo[axis]),
    )
}

pub struct FallingLog {
    pub object: VoxelObject,
    y: f64,
    velocity: f64,
    column_bottom: [[usize; 4]; LOG_EDGE],
}

impl FallingLog {
    pub fn new() -> Self {
        let id = 7;
        let edge = LOG_EDGE as i64;
        let origin = forest::metres(forest::log_site()) + DVec3::Y * 1.5;
        let descriptor = Descriptor {
            bounds: Bounds::new([0; 3], [edge; 3]).unwrap(),
            pitch: Pitch::new(LOG_PITCH).unwrap(),
            frame: Frame::Local(id),
        };
        let mut volume = DenseVolume::new(descriptor, LOG_EDGE.pow(3) * 2).unwrap();
        volume
            .fill(Bounds::new([0; 3], [edge, 4, 4]).unwrap(), 4)
            .unwrap();
        let pose = Pose::new(origin, DQuat::IDENTITY).unwrap();
        let mut object = VoxelObject::new(id, pose, volume, LOG_EDGE.pow(3) * 4).unwrap();
        object.attributes_mut().enable_color().unwrap();
        let color = object.attributes_mut().color_mut().unwrap();
        for x in 0..edge {
            for y in 0..4 {
                for z in 0..4 {
                    let shade = ((x * 11 + y * 5 + z * 13) % 21) as u8;
                    let rgba = if x == 0 || x == edge - 1 {
                        [169 + shade, 117 + shade, 67 + shade, 255]
                    } else {
                        [88 + shade, 48 + shade, 25 + shade, 255]
                    };
                    color.set([x, y, z], rgba).unwrap();
                }
            }
        }
        Self {
            object,
            y: origin.y,
            velocity: 0.0,
            column_bottom: [[0; 4]; LOG_EDGE],
        }
    }

    pub fn mesh(&self) -> MicroTree {
        MicroTree::build(LOG_EDGE, &micro_demo::packed(&self.object))
    }

    pub fn carve(&mut self, p: Position) {
        self.object.set(p, 0).expect("picked log voxel");
        let [x, _, z] = p;
        self.column_bottom[x as usize][z as usize] = (0..4)
            .find(|&y| self.object.volume().sample([x, y, z]).unwrap_or(0) != 0)
            .unwrap_or(4) as usize;
    }

    pub fn advance(&mut self, world: &World, dt: f64) {
        self.velocity = (self.velocity - 9.81 * dt).max(-24.0);
        let mut origin = self.object.pose().point_to_world(DVec3::ZERO);
        let proposed = (self.y + self.velocity * dt).max(0.0);
        let bottom = (proposed * SCALE).floor() as i64;
        let [ox, oy, oz] = (origin * SCALE).floor().as_i64vec3().to_array();
        for y in (bottom..oy).rev() {
            let supported = self.column_bottom.iter().enumerate().any(|(x, row)| {
                row.iter().enumerate().any(|(z, &base)| {
                    if base == 4 {
                        return false;
                    }
                    let lo = [
                        ox + x as i64 * LOG_CELL,
                        y + base as i64 * LOG_CELL,
                        oz + z as i64 * LOG_CELL,
                    ];
                    occupied(world, lo, [lo[0] + LOG_CELL, lo[1] + 1, lo[2] + LOG_CELL])
                })
            });
            if supported {
                self.y = (y + 1) as f64 / SCALE;
                self.velocity = 0.0;
                break;
            }
        }
        if self.velocity != 0.0 {
            self.y = proposed;
        }
        origin.y = self.y;
        self.object
            .set_pose(Pose::new(origin, DQuat::IDENTITY).unwrap());
    }
}

pub struct Pool {
    water: Vec<bool>,
    blocked: Vec<bool>,
    changed: bool,
    phase: usize,
}

fn index(x: usize, y: usize, z: usize) -> usize {
    x + POOL_EDGE * (y + POOL_EDGE * z)
}

impl Pool {
    pub fn new() -> Self {
        let mut water = vec![false; POOL_CELLS];
        for z in 1..15 {
            for y in 2..4 {
                for x in 1..7 {
                    water[index(x, y, z)] = true;
                }
            }
        }
        Self {
            water,
            blocked: vec![false; POOL_CELLS],
            changed: true,
            phase: 0,
        }
    }

    pub fn refresh_terrain(&mut self, world: &World) {
        let origin = forest::pool_origin();
        for z in 0..POOL_EDGE {
            for y in 0..POOL_EDGE {
                for x in 0..POOL_EDGE {
                    let lo = std::array::from_fn(|axis| {
                        origin[axis] + [x, y, z][axis] as i64 * POOL_CELL
                    });
                    self.blocked[index(x, y, z)] = occupied(world, lo, lo.map(|v| v + POOL_CELL));
                }
            }
        }
        self.changed = true;
    }

    pub fn tick(&mut self) {
        let directions = [[1isize, 0isize], [0, 1], [-1, 0], [0, -1]];
        let mut moved = vec![false; POOL_CELLS];
        for y in 1..POOL_EDGE {
            for z in 0..POOL_EDGE {
                for x in 0..POOL_EDGE {
                    let source = index(x, y, z);
                    if !self.water[source] || moved[source] {
                        continue;
                    }
                    let available = |i: usize| !self.water[i] && !self.blocked[i];
                    let below = index(x, y - 1, z);
                    let mut dest = available(below).then_some(below);
                    if dest.is_none() {
                        let pressed = self.blocked[source]
                            || (y + 1 < POOL_EDGE && self.water[index(x, y + 1, z)]);
                        for offset in 0..4 {
                            let [dx, dz] = directions[(self.phase + offset) % 4];
                            let tx = x as isize + dx;
                            let tz = z as isize + dz;
                            if !(0..POOL_EDGE as isize).contains(&tx)
                                || !(0..POOL_EDGE as isize).contains(&tz)
                            {
                                continue;
                            }
                            let (tx, tz) = (tx as usize, tz as usize);
                            let target = index(tx, y, tz);
                            if available(target) && (pressed || available(index(tx, y - 1, tz))) {
                                dest = Some(target);
                                break;
                            }
                        }
                    }
                    if let Some(dest) = dest {
                        self.water[source] = false;
                        self.water[dest] = true;
                        moved[dest] = true;
                        self.changed = true;
                    }
                }
            }
        }
        self.phase = (self.phase + 1) % 4;
    }

    pub fn take_mesh(&mut self) -> Option<MicroTree> {
        if !std::mem::take(&mut self.changed) {
            return None;
        }
        let dense: Vec<_> = self
            .water
            .iter()
            .zip(&self.blocked)
            .map(|(&water, &solid)| if water && !solid { 0xffba8739 } else { 0 })
            .collect();
        Some(MicroTree::build(POOL_EDGE, &dense))
    }

    pub fn max_mesh_words() -> usize {
        MicroTree::build(POOL_EDGE, &vec![0xffffffff; POOL_CELLS])
            .words()
            .len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn opening_the_bank_releases_water_without_losing_volume() {
        let mut world = World::default();
        forest::populate(&mut world, [0, 0], 128);
        let mut pool = Pool::new();
        pool.refresh_terrain(&world);
        let volume = pool.water.iter().filter(|&&v| v).count();
        for _ in 0..12 {
            pool.tick();
        }
        assert!(pool
            .water
            .iter()
            .enumerate()
            .all(|(i, &v)| !v || i % POOL_EDGE < 7));
        let [x, y, z] = forest::pool_origin();
        world.fill_box(
            [x + 7 * POOL_CELL, y + 2 * POOL_CELL, z + 7 * POOL_CELL],
            [x + 8 * POOL_CELL, y + 3 * POOL_CELL, z + 8 * POOL_CELL],
            0,
        );
        pool.refresh_terrain(&world);
        for _ in 0..80 {
            pool.tick();
        }
        assert_eq!(pool.water.iter().filter(|&&v| v).count(), volume);
        assert!(pool
            .water
            .iter()
            .enumerate()
            .any(|(i, &v)| v && i % POOL_EDGE >= 8));
        assert!(pool.take_mesh().unwrap().words().len() <= Pool::max_mesh_words());
    }

    #[test]
    fn carving_the_logs_underside_changes_its_resting_height() {
        let mut world = World::default();
        forest::populate(&mut world, [0, -128], 128);
        let mut log = FallingLog::new();
        let initial_y = log.y;
        for x in 8..12 {
            for z in 0..4 {
                log.carve([x, 0, z]);
            }
        }
        for _ in 0..60 {
            log.advance(&world, 1.0 / 60.0);
        }
        assert_eq!(log.y, initial_y - 1.0 / LOG_PITCH as f64);
    }

    #[test]
    fn log_leaves_support_and_lands_on_an_edited_floor() {
        let mut world = World::default();
        forest::populate(&mut world, [0, -128], 128);
        let mut log = FallingLog::new();
        let initial_y = log.y;
        for _ in 0..9 {
            log.advance(&world, 1.0 / 60.0);
        }
        assert_eq!(log.y, initial_y);
        let [x, y, z] = forest::log_site();
        world.fill_box(
            [x + SUBUNITS, y, z],
            [x + 3 * SUBUNITS / 2, y + 3 * SUBUNITS / 2, z + SUBUNITS / 2],
            0,
        );
        world.fill_box(
            [x, y, z],
            [x + SUBUNITS / 2, y + SUBUNITS / 2, z + SUBUNITS / 2],
            3,
        );
        for _ in 0..120 {
            log.advance(&world, 1.0 / 60.0);
        }
        assert_eq!(log.y, y as f64 / SCALE + 0.5);
    }
}
