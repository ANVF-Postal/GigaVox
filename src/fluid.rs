//! Bounded CPU MLS-MPM water with quadratic particle/grid transfers.
use crate::{micro_tree::MicroTree, World, SUBUNITS};
use glam::{IVec3, Mat3, Vec3};
use std::collections::HashMap;

pub const ORIGIN: Vec3 = Vec3::new(-32., 0., -32.);
pub const EDGE: usize = 256;
pub const DT: f32 = 1. / 120.;
pub const LIMIT: usize = 4096;
const DX: f32 = 0.25;
const REST_VOLUME: f32 = DX * DX * DX / 8.;
pub const MESH_WORDS: usize = 2 + LIMIT * (64 + 6 * 16);

#[derive(Clone, Copy)]
struct Particle {
    x: Vec3,
    v: Vec3,
    affine: Mat3,
    volume_ratio: f32,
}

#[derive(Default)]
struct Node {
    mass: f32,
    momentum: Vec3,
}

#[derive(Default)]
pub struct Fluid {
    particles: Vec<Particle>,
    grid: HashMap<IVec3, Node>,
    sequence: u32,
}

fn stencil(x: Vec3, mut visit: impl FnMut(IVec3, Vec3, f32)) {
    let grid = x / DX;
    let base = (grid - Vec3::splat(0.5)).floor().as_ivec3();
    let f = grid - base.as_vec3();
    let a = Vec3::splat(1.5) - f;
    let b = f - Vec3::ONE;
    let c = f - Vec3::splat(0.5);
    let weights = [0.5 * a * a, Vec3::splat(0.75) - b * b, 0.5 * c * c];
    for z in 0..3 {
        for y in 0..3 {
            for x in 0..3 {
                let key = base + IVec3::new(x as i32, y as i32, z as i32);
                visit(
                    key,
                    (key.as_vec3() - grid) * DX,
                    weights[x].x * weights[y].y * weights[z].z,
                );
            }
        }
    }
}
fn blocked(world: &World, p: Vec3) -> bool {
    world.get((p * SUBUNITS as f32).floor().as_i64vec3().to_array()) != 0
}
fn inside(p: Vec3) -> bool {
    let q = p - ORIGIN;
    q.min_element() >= 0. && q.max_element() < EDGE as f32 * DX
}
impl Fluid {
    pub fn count(&self) -> usize {
        self.particles.len()
    }
    pub fn emit(&mut self, world: &World, origin: Vec3, velocity: Vec3, count: usize) {
        for _ in 0..count.min(LIMIT - self.count()) {
            self.sequence = self.sequence.wrapping_add(1);
            let angle = self.sequence as f32 * 2.399963;
            let forward = velocity.try_normalize().unwrap_or(Vec3::Z);
            let side = forward.any_orthonormal_vector();
            let up = forward.cross(side);
            let radius = 0.12 * ((self.sequence % 17) as f32 / 16.).sqrt();
            let x = origin + radius * (angle.cos() * side + angle.sin() * up);
            if inside(x) && !blocked(world, x) {
                self.particles.push(Particle {
                    x,
                    v: velocity,
                    affine: Mat3::ZERO,
                    volume_ratio: 1.,
                });
            }
        }
    }
    pub fn step(&mut self, world: &World) {
        self.grid.clear();
        for p in &self.particles {
            // Weakly compressible equation of state. Mass is normalized to one.
            let pressure = (1. / p.volume_ratio - 1.).max(0.) * 40.;
            let affine =
                p.affine + Mat3::IDENTITY * (DT * 4. / (DX * DX) * p.volume_ratio * pressure);
            stencil(p.x, |key, d, w| {
                let n = self.grid.entry(key).or_default();
                n.mass += w;
                n.momentum += w * (p.v + affine * d);
            });
        }
        for (key, n) in &mut self.grid {
            if n.mass < 1e-8 || blocked(world, key.as_vec3() * DX) {
                n.momentum = Vec3::ZERO;
            } else {
                n.momentum = n.momentum / n.mass - Vec3::Y * (9.81 * DT);
            }
        }
        for p in &mut self.particles {
            let mut v = Vec3::ZERO;
            let mut affine = Mat3::ZERO;
            stencil(p.x, |key, d, w| {
                let velocity = self.grid[&key].momentum;
                v += w * velocity;
                affine += Mat3::from_cols(velocity * d.x, velocity * d.y, velocity * d.z)
                    * (4. * w / (DX * DX));
            });
            p.v = v.clamp_length_max(12.);
            p.affine = affine;
            p.volume_ratio = (p.volume_ratio
                * (1. + DT * (affine.x_axis.x + affine.y_axis.y + affine.z_axis.z)))
                .clamp(0.5, 2.);
            // Sweep at less than half a terrain voxel to catch thin edited walls.
            let steps = (p.v.length() * DT * SUBUNITS as f32 * 2.).ceil().max(1.) as usize;
            for _ in 0..steps {
                for axis in [1, 0, 2] {
                    let mut next = p.x;
                    next[axis] += p.v[axis] * DT / steps as f32;
                    if blocked(world, next) {
                        p.v[axis] = 0.;
                    } else {
                        p.x = next;
                    }
                }
            }
        }
        self.particles
            .retain(|p| inside(p.x) && !blocked(world, p.x));
    }
    pub fn mesh(&self) -> MicroTree {
        MicroTree::from_points(
            EDGE,
            self.particles.iter().map(|p| {
                (
                    ((p.x - ORIGIN) / DX).floor().as_uvec3().to_array(),
                    0xffbd913d,
                )
            }),
        )
    }
    pub fn litres(&self) -> f32 {
        self.count() as f32 * REST_VOLUME * 1000.
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stored_water_drains_when_floor_is_cut() {
        let mut world = World::default();
        world.fill_box([-32, 30, -32], [32, 32, 32], 3);
        let mut fluid = Fluid::default();
        fluid.emit(&world, Vec3::new(0., 2.5, 0.), Vec3::ZERO, 40);
        for _ in 0..120 {
            fluid.step(&world);
        }
        assert_eq!(fluid.count(), 40);
        assert!(fluid.particles.iter().all(|p| p.x.y >= 2.));
        world.fill_box([-16, 30, -16], [16, 32, 16], 0);
        for _ in 0..40 {
            fluid.step(&world);
        }
        assert_eq!(fluid.count(), 40);
        assert!(fluid.particles.iter().any(|p| p.x.y < 1.9));
    }

    #[test]
    fn spray_hits_thin_wall_and_flows_through_opening() {
        let mut world = World::default();
        world.fill_box([0, 0, -32], [1, 96, 32], 3);
        let mut fluid = Fluid::default();
        fluid.emit(&world, Vec3::new(-0.4, 4., 0.), Vec3::X * 6., 24);
        let volume = fluid.litres();
        for _ in 0..18 {
            fluid.step(&world);
        }
        assert_eq!(fluid.count(), 24);
        assert!(fluid.particles.iter().all(|p| p.x.x < 0.));
        world.fill_box([0, 0, -32], [1, 96, 32], 0);
        fluid.emit(&world, Vec3::new(-0.4, 4., 0.), Vec3::X * 6., 24);
        for _ in 0..30 {
            fluid.step(&world);
        }
        assert!(fluid.particles.iter().any(|p| p.x.x > 0.1));
        assert_eq!(fluid.litres(), 2. * volume);
        let mesh = fluid.mesh();
        for p in &fluid.particles {
            let cell = ((p.x - ORIGIN) / DX).floor().as_i64vec3().to_array();
            assert!(mesh.sample(cell, 1).is_some());
        }
    }
}
