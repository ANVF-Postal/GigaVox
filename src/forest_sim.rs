//! Bounded reference interactions for the forest clearing.
use crate::{
    forest::{self, LOG_EDGE},
    micro_demo,
    micro_tree::MicroTree,
    objects::{Pose, VoxelObject},
    volume::{Bounds, DenseVolume, Descriptor, EditVolume, Frame, Pitch, ReadVolume},
    Position, World, SUBUNITS,
};
use glam::{DQuat, DVec3};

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

#[cfg(test)]
mod tests {
    use super::*;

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
