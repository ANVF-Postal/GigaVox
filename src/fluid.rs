//! Bounded CPU MLS-MPM water with quadratic particle/grid transfers.
use crate::{micro_tree::MicroTree, World, SUBUNITS};
use glam::{IVec3, Mat3, Vec3};
use std::collections::{HashMap, HashSet};

pub const ORIGIN: Vec3 = Vec3::new(-32., 0., -32.);
pub const EDGE: usize = 64 * SUBUNITS as usize;
pub const DT: f32 = 1. / 120.;
pub const LIMIT: usize = 4096;
const DX: f32 = 0.25;
const REST_VOLUME: f32 = DX * DX * DX / 8.;
pub const CAPACITY_LITRES: f32 = LIMIT as f32 * REST_VOLUME * 1000.;
pub const MESH_WORDS: usize = {
    // A parcel touches at most eight bricks. At each coarser level the
    // number of child groups is also bounded by the size of that level.
    let max_bricks = LIMIT * 8;
    let mut words = 2 + max_bricks * 64;
    let mut width = EDGE / 8;
    while width > 0 {
        let groups = width * width * width;
        words += 16
            * if groups < max_bricks {
                groups
            } else {
                max_bricks
            };
        width /= 2;
    }
    words
};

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
    grid: HashMap<IVec3, usize>,
    nodes: Vec<Node>,
    transfers: Vec<(usize, Vec3, f32)>,
    occupied: HashSet<IVec3>,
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
    q.min_element() >= 0. && q.max_element() < EDGE as f32 / SUBUNITS as f32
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
        self.nodes.clear();
        self.transfers.clear();
        for p in &self.particles {
            stencil(p.x, |key, d, w| {
                let index = *self.grid.entry(key).or_insert_with(|| {
                    self.nodes.push(Node::default());
                    self.nodes.len() - 1
                });
                self.transfers.push((index, d, w));
                let n = &mut self.nodes[index];
                n.mass += w;
                n.momentum += w * (p.v + p.affine * d);
            });
        }
        // Measure current density so overlapping streams exert pressure even
        // when particles arrive with identical velocity and zero divergence.
        for (p, transfers) in self.particles.iter().zip(self.transfers.chunks_exact(27)) {
            let density: f32 = transfers
                .iter()
                .map(|&(i, _, w)| w * self.nodes[i].mass)
                .sum();
            let compression = (density / 8. - 1.).max(1. / p.volume_ratio - 1.).max(0.);
            if compression > 0. {
                let impulse =
                    DT * 4. / (DX * DX) * 40. * compression.min(4.) / (density / 8.).max(1.);
                for &(i, d, w) in transfers {
                    self.nodes[i].momentum += w * impulse * d;
                }
            }
        }
        for (key, &index) in &self.grid {
            let n = &mut self.nodes[index];
            if n.mass < 1e-8 || blocked(world, key.as_vec3() * DX) {
                n.momentum = Vec3::ZERO;
            } else {
                n.momentum = n.momentum / n.mass - Vec3::Y * (9.81 * DT);
            }
        }
        for (p, transfers) in self
            .particles
            .iter_mut()
            .zip(self.transfers.chunks_exact(27))
        {
            let mut v = Vec3::ZERO;
            let mut affine = Mat3::ZERO;
            for &(i, d, w) in transfers {
                let velocity = self.nodes[i].momentum;
                v += w * velocity;
                affine += Mat3::from_cols(velocity * d.x, velocity * d.y, velocity * d.z)
                    * (4. * w / (DX * DX));
            }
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
        // Enforce rest volume locally at contacts. Coincident parcels on a flat
        // floor have the same pressure gradient and otherwise stay coincident.
        let spacing = DX * 0.5;
        self.occupied.clear();
        for p in &mut self.particles {
            let cell = (p.x / spacing).floor().as_ivec3();
            if self.occupied.insert(cell) {
                continue;
            }
            let sides = [IVec3::X, IVec3::Z, IVec3::NEG_X, IVec3::NEG_Z];
            let rotation = (cell.x ^ cell.z ^ self.sequence as i32) as usize;
            let directions = std::iter::once(IVec3::NEG_Y)
                .chain((0..4).map(|i| sides[(i + (rotation % 4)) % 4]))
                .chain(std::iter::once(IVec3::Y));
            for offset in directions {
                let dest = cell + offset;
                let shift = offset.as_vec3() * spacing;
                if !self.occupied.contains(&dest)
                    && inside(p.x + shift)
                    && !blocked(world, p.x + shift * 0.5)
                    && !blocked(world, p.x + shift)
                {
                    self.occupied.insert(dest);
                    p.x += shift;
                    break;
                }
            }
        }
        self.particles
            .retain(|p| inside(p.x) && !blocked(world, p.x));
    }
    pub fn mesh(&self) -> MicroTree {
        MicroTree::from_points(
            EDGE,
            self.particles.iter().flat_map(|p| {
                // Each particle carries the volume of eight terrain voxels.
                let base = ((p.x - ORIGIN) * SUBUNITS as f32 - Vec3::splat(0.5))
                    .floor()
                    .as_ivec3();
                (0..8).map(move |i| {
                    let q = base + IVec3::new(i & 1, (i >> 1) & 1, i >> 2);
                    (q.as_uvec3().to_array(), 0xffbd913d)
                })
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
    #[ignore = "release CPU timing for a full particle budget"]
    fn full_budget_timing() {
        use std::time::Instant;
        let mut world = World::default();
        world.fill_box([-96, 0, -96], [96, 16, 96], 3);
        let mut fluid = Fluid::default();
        for y in 0..16 {
            for z in 0..16 {
                for x in 0..16 {
                    let origin = Vec3::new(x as f32, y as f32 + 10., z as f32) * 0.125;
                    fluid.emit(&world, origin, Vec3::ZERO, 1);
                }
            }
        }
        let mut steps = Vec::new();
        let mut meshes = Vec::new();
        for _ in 0..120 {
            let start = Instant::now();
            fluid.step(&world);
            steps.push(start.elapsed());
            let start = Instant::now();
            std::hint::black_box(fluid.mesh());
            meshes.push(start.elapsed());
        }
        assert_eq!(fluid.count(), LIMIT);
        steps.sort();
        meshes.sort();
        eprintln!(
            "4096 particles, median step {:?}, median mesh {:?}",
            steps[60], meshes[60]
        );
    }

    #[test]
    fn repeated_pours_raise_the_surface_in_a_closed_basin() {
        let mut world = World::default();
        world.fill_box([-12, 12, -12], [12, 16, 12], 3);
        for axis in [0, 2] {
            for side in [-12, 8] {
                let mut lo = [-12, 16, -12];
                let mut hi = [12, 56, 12];
                lo[axis] = side;
                hi[axis] = side + 4;
                world.fill_box(lo, hi, 3);
            }
        }
        let mut fluid = Fluid::default();
        let mut heights = Vec::new();
        for _ in 0..2 {
            for _ in 0..64 {
                fluid.emit(&world, Vec3::new(0., 2., 0.), -Vec3::Y, 2);
                fluid.step(&world);
            }
            for _ in 0..120 {
                fluid.step(&world);
            }
            let mut ys: Vec<_> = fluid.particles.iter().map(|p| p.x.y).collect();
            ys.sort_by(f32::total_cmp);
            heights.push(ys[ys.len() * 9 / 10]);
        }
        eprintln!(
            "Basin surface above floor after 250 L and 500 L: {:.3} m and {:.3} m",
            heights[0] - 1.,
            heights[1] - 1.
        );
        assert_eq!(fluid.count(), 256);
        assert!((1.15..1.35).contains(&heights[0]));
        assert!((1.38..1.62).contains(&heights[1]));
        assert!(
            heights[1] > heights[0] + 0.06,
            "surface heights {heights:?}"
        );
    }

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
            let cell = ((p.x - ORIGIN) * SUBUNITS as f32)
                .floor()
                .as_i64vec3()
                .to_array();
            assert!(mesh.sample(cell, 1).is_some());
        }
    }
}
