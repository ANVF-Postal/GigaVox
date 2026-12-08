//! Position-based liquid. Continuous particle positions are authoritative;
//! render voxels are sampled from their density field.
use crate::{micro_tree::MicroTree, World, SUBUNITS};
use crate::{
    objects::{Aabb, VoxelObject},
    rigid::Body,
    volume::ReadVolume,
};
use glam::{DVec3, IVec3, Vec3};
use std::collections::HashMap;

pub const ORIGIN: Vec3 = Vec3::new(-32., 0., -32.);
pub const EDGE: usize = 64 * SUBUNITS as usize;
pub const DT: f32 = 1. / 120.;
pub const LIMIT: usize = 4096;
const DX: f32 = 0.25;
const REST_VOLUME: f32 = DX * DX * DX / 8.;
pub const CAPACITY_LITRES: f32 = LIMIT as f32 * REST_VOLUME * 1000.;
pub const MESH_WORDS: usize = {
    // A parcel kernel touches at most eight bricks. At each coarser level the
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

const SPACING: f32 = DX / 2.;
const RADIUS: f32 = SPACING * 0.45;
// Poly6 kernel multiplied by parcel volume, with the cube of DX factored out.
const KERNEL: f32 = 315. / (64. * std::f32::consts::PI) / 8.;
#[derive(Clone, Copy)]
struct Particle {
    x: Vec3,
    v: Vec3,
}
struct Pair {
    a: usize,
    b: usize,
    gradient: Vec3,
    weight: f32,
}
#[derive(Default)]
pub struct Fluid {
    particles: Vec<Particle>,
    predicted: Vec<Vec3>,
    bins: HashMap<IVec3, Vec<usize>>,
    pairs: Vec<Pair>,
    bin_order: Vec<IVec3>,
    density: Vec<f32>,
    gradients: Vec<Vec3>,
    denominator: Vec<f32>,
    lambda: Vec<f32>,
    correction: Vec<Vec3>,
    sequence: u32,
    wet_bounds: Option<Aabb>,
}
fn cell(p: Vec3) -> IVec3 {
    (p * SUBUNITS as f32).floor().as_ivec3()
}
fn air(world: &World, q: IVec3) -> bool {
    world.get(q.as_i64vec3().to_array()) == 0
}
fn blocked(world: &World, p: Vec3) -> bool {
    !air(world, cell(p))
}
fn in_domain(q: IVec3) -> bool {
    let local = q - cell(ORIGIN);
    local.min_element() >= 0 && local.max_element() < EDGE as i32
}
fn inside(p: Vec3) -> bool {
    in_domain(cell(p))
}

struct Boundaries<'a> {
    terrain: &'a World,
    bodies: Vec<(Aabb, &'a VoxelObject)>,
}
impl Boundaries<'_> {
    fn solid(&self, p: Vec3) -> bool {
        if blocked(self.terrain, p) {
            return true;
        }
        let p = p.as_dvec3();
        self.bodies.iter().any(|(bb, obj)| {
            if !p.cmpge(bb.min).all() || !p.cmple(bb.max).all() {
                return false;
            }
            let volume = obj.volume();
            let local = obj.pose().point_to_local(p) / volume.descriptor().pitch.metres();
            volume
                .sample(local.floor().as_i64vec3().to_array())
                .unwrap_or(0)
                != 0
        })
    }
}

// Sweep the leading face through fine terrain cells for both inertial motion
// and pressure projection. Only the blocked velocity component is lost.
fn slide(world: &Boundaries, mut pos: Vec3, delta: Vec3) -> Vec3 {
    let steps = (delta.abs().max_element() * SUBUNITS as f32 * 2.)
        .ceil()
        .max(1.) as usize;
    for _ in 0..steps {
        for axis in [1, 0, 2] {
            if delta[axis] == 0. {
                continue;
            }
            let mut next = pos;
            next[axis] += delta[axis] / steps as f32;
            let mut probe = next;
            probe[axis] += delta[axis].signum() * RADIUS;
            if !world.solid(probe) && !world.solid(next) {
                pos = next;
            }
        }
    }
    pos
}
impl Fluid {
    pub fn count(&self) -> usize {
        self.particles.len()
    }
    fn add(&mut self, x: Vec3, v: Vec3) {
        self.particles.push(Particle { x, v });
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
                self.add(x, velocity);
            }
        }
    }

    fn index_positions(&mut self) {
        self.bins.clear();
        for (i, x) in self.predicted.iter().enumerate() {
            self.bins
                .entry((*x / DX).floor().as_ivec3())
                .or_default()
                .push(i);
        }
    }
    fn constrain_density(&mut self, world: &Boundaries) {
        let n = self.count();
        self.index_positions();
        self.pairs.clear();
        self.density.clear();
        self.density.resize(n, KERNEL);
        self.gradients.clear();
        self.gradients.resize(n, Vec3::ZERO);
        self.denominator.clear();
        self.denominator.resize(n, 0.);
        self.bin_order.clear();
        self.bin_order.extend(self.bins.keys().copied());
        self.bin_order.sort_unstable_by_key(|p| (p.z, p.y, p.x));
        for &bin in &self.bin_order {
            let indices = &self.bins[&bin];
            for z in -1..=1 {
                for y in -1..=1 {
                    for x in -1..=1 {
                        let offset = IVec3::new(x, y, z);
                        if (z, y, x) < (0, 0, 0) {
                            continue;
                        }
                        let Some(other) = self.bins.get(&(bin + offset)) else {
                            continue;
                        };
                        for &a in indices {
                            for &b in other {
                                if offset == IVec3::ZERO && b <= a {
                                    continue;
                                }
                                let diff = self.predicted[a] - self.predicted[b];
                                let t = 1. - diff.length_squared() / (DX * DX);
                                if t <= 0. {
                                    continue;
                                }
                                let weight = KERNEL * t * t * t;
                                let gradient = -6. * KERNEL * t * t / (DX * DX) * diff;
                                self.density[a] += weight;
                                self.density[b] += weight;
                                self.gradients[a] += gradient;
                                self.gradients[b] -= gradient;
                                self.denominator[a] += gradient.length_squared();
                                self.denominator[b] += gradient.length_squared();
                                self.pairs.push(Pair {
                                    a,
                                    b,
                                    gradient,
                                    weight,
                                });
                            }
                        }
                    }
                }
            }
        }
        self.lambda.clear();
        self.lambda.extend((0..n).map(|i| {
            -(self.density[i] - 1.).max(0.)
                / (self.denominator[i] + self.gradients[i].length_squared() + 0.01 / (DX * DX))
        }));
        self.correction.clear();
        self.correction.resize(n, Vec3::ZERO);
        for pair in &self.pairs {
            let delta = (self.lambda[pair.a] + self.lambda[pair.b]) * pair.gradient;
            // Short-range repulsion supplies missing neighbours near the free surface.
            let separation = self.predicted[pair.a] - self.predicted[pair.b];
            let r = separation.length();
            let contact =
                separation.try_normalize().unwrap_or(Vec3::X) * (SPACING - r).max(0.) * 0.22;
            self.correction[pair.a] += delta + contact;
            self.correction[pair.b] -= delta + contact;
        }
        for (x, delta) in self.predicted.iter_mut().zip(&self.correction) {
            *x = slide(world, *x, delta.clamp_length_max(SPACING * 0.3));
        }
    }
    pub fn step(&mut self, terrain: &World, bodies: &[Body]) {
        let world = Boundaries {
            terrain,
            bodies: bodies
                .iter()
                .map(|b| (b.object.world_bounds(), &b.object))
                .collect(),
        };
        self.predicted.clear();
        for p in &self.particles {
            self.predicted
                .push(slide(&world, p.x, (p.v - Vec3::Y * 9.81 * DT) * DT));
        }
        for _ in 0..2 {
            self.constrain_density(&world);
        }
        for (p, &x) in self.particles.iter_mut().zip(&self.predicted) {
            p.v = ((x - p.x) / DT).clamp_length_max(12.);
            p.x = x;
        }
        // Symmetric viscosity on the final neighbourhood preserves bulk momentum.
        self.correction.fill(Vec3::ZERO);
        for pair in &self.pairs {
            let dv = (self.particles[pair.b].v - self.particles[pair.a].v) * pair.weight * 0.12
                / self.density[pair.a].max(self.density[pair.b]).max(1.);
            self.correction[pair.a] += dv;
            self.correction[pair.b] -= dv;
        }
        for (p, dv) in self.particles.iter_mut().zip(&self.correction) {
            p.v += *dv;
        }
        self.particles
            .retain(|p| inside(p.x) && !blocked(terrain, p.x));
        self.predicted.clear();
        self.predicted.extend(self.particles.iter().map(|p| p.x));
        self.index_positions();
        self.wet_bounds = self.predicted.first().map(|&start| {
            let (lo, hi) = self
                .predicted
                .iter()
                .fold((start, start), |(lo, hi), &p| (lo.min(p), hi.max(p)));
            Aabb {
                min: (lo - Vec3::splat(DX)).as_dvec3(),
                max: (hi + Vec3::splat(DX)).as_dvec3(),
            }
        });
    }
    pub fn overlaps(&self, bounds: Aabb) -> bool {
        self.wet_bounds
            .is_some_and(|bb| bb.min.cmple(bounds.max).all() && bounds.min.cmple(bb.max).all())
    }
    pub fn water_at(&self, position: DVec3) -> (f64, DVec3) {
        let x = position.as_vec3();
        let bin = (x / DX).floor().as_ivec3();
        let mut density = 0.;
        let mut flow = Vec3::ZERO;
        for z in -1..=1 {
            for y in -1..=1 {
                for i in -1..=1 {
                    if let Some(indices) = self.bins.get(&(bin + IVec3::new(i, y, z))) {
                        for &index in indices {
                            let p = self.particles[index];
                            let t = (1. - x.distance_squared(p.x) / (DX * DX)).max(0.);
                            let w = KERNEL * t * t * t;
                            density += w;
                            flow += p.v * w;
                        }
                    }
                }
            }
        }
        (
            density.min(1.) as f64,
            (flow / density.max(1e-8)).as_dvec3(),
        )
    }
    pub fn mesh(&self, world: &World) -> MicroTree {
        // Sample the continuous density field only when building a render cache.
        // A compact radial kernel gives touching parcels a continuous surface.
        // The support spans one rest spacing in every direction. At a cell
        // shared by eight regularly spaced parcels their kernels overlap.
        let render_radius = SPACING * SUBUNITS as f32;
        let mut density = HashMap::<IVec3, f32>::new();
        for p in &self.particles {
            let centre = p.x * SUBUNITS as f32 - Vec3::splat(0.5);
            let lo = (centre - Vec3::splat(render_radius)).ceil().as_ivec3();
            let hi = (centre + Vec3::splat(render_radius)).floor().as_ivec3();
            for z in lo.z..=hi.z {
                for y in lo.y..=hi.y {
                    for x in lo.x..=hi.x {
                        let q = IVec3::new(x, y, z);
                        let w = 1.
                            - q.as_vec3().distance_squared(centre)
                                / (render_radius * render_radius);
                        if w > 0. {
                            *density.entry(q).or_default() += w * w;
                        }
                    }
                }
            }
        }
        let surface = density
            .into_iter()
            .filter_map(|(q, w)| (w >= 0.33).then_some(q));
        MicroTree::from_points(
            EDGE,
            surface
                .filter(|&q| in_domain(q) && air(world, q))
                .map(|q| ((q - cell(ORIGIN)).as_uvec3().to_array(), 0xffa78336)),
        )
    }
    pub fn litres(&self) -> f32 {
        self.count() as f32 * REST_VOLUME * 1000.
    }
}

// Four-metre flume, closed at both ends. The removable gate divides a
// one-metre upstream reservoir from the initially dry downstream bed.
pub fn dam_demo() -> (World, Fluid) {
    let mut world = World::default();
    world.fill_box([-1, 0, -1], [65, 28, 9], 3);
    world.fill_box([0, 16, 0], [64, 40, 8], 0);
    world.fill_box([16, 16, 0], [17, 24, 8], 4);
    let mut fluid = Fluid::default();
    for x in 0..8 {
        for y in 0..4 {
            for z in 0..4 {
                fluid.add(
                    (Vec3::new(x as f32, y as f32 + 8., z as f32) + Vec3::splat(0.5)) * SPACING,
                    Vec3::ZERO,
                );
            }
        }
    }
    (world, fluid)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spring_water_reaches_the_ravine_bed_after_shutoff() {
        let mut world = World::default();
        crate::ravine::generate(&mut world, -1, 0);
        crate::ravine::generate(&mut world, 0, 0);
        let mut water = Fluid::default();
        for t in 0..960 {
            if t < 480 {
                water.emit(&world, Vec3::new(0.2, 10.85, 4.), Vec3::X * 1.8, 1);
            }
            water.step(&world, &[]);
        }
        assert_eq!(water.litres(), 937.5);
        assert!(water.particles.iter().any(|p| p.x.x > 4. && p.x.y < 10.));
    }

    #[test]
    #[ignore = "full-budget release timing"]
    fn compact_liquid_timing() {
        use std::time::Instant;
        let mut world = World::default();
        world.fill_box([-64, 0, -64], [64, 16, 64], 3);
        let mut fluid = Fluid::default();
        for z in 0..16 {
            for y in 8..24 {
                for x in 0..16 {
                    fluid.add(
                        (Vec3::new(x as f32, y as f32, z as f32) + Vec3::splat(0.5)) * SPACING,
                        Vec3::ZERO,
                    );
                }
            }
        }
        let mut timings = Vec::new();
        for _ in 0..90 {
            let t = Instant::now();
            fluid.step(&world, &[]);
            timings.push(t.elapsed());
        }
        timings.sort();
        eprintln!(
            "4096 parcels: median {:?}, p95 {:?}",
            timings[45], timings[85]
        );
        assert_eq!(fluid.count(), LIMIT);
    }

    #[test]
    fn immersed_wood_responds_to_the_particle_velocity_field() {
        let mut water = Fluid::default();
        let world = World::default();
        for x in -2..3 {
            for y in 12..17 {
                for z in -2..3 {
                    water.add(Vec3::new(x as f32, y as f32, z as f32) * SPACING, Vec3::X);
                }
            }
        }
        water.step(&world, &[]);
        let (mut body, _) = Body::from_leaves(
            &[crate::detachment::Leaf {
                lo: [0, 26, 0],
                edge: 2,
                material: 4,
            }],
            1,
        )
        .unwrap();
        let before = body.object.pose().point_to_world(DVec3::ZERO);
        body.apply_water(&water, 0.1);
        body.tick(&world, DVec3::ZERO, DVec3::Z);
        let after = body.object.pose().point_to_world(DVec3::ZERO);
        assert!(after.y > before.y && after.x > before.x);
    }
    #[test]
    fn pulse_rounds_a_bend_and_reaches_resident_water() {
        let mut world = World::default();
        world.fill_box([-1, 0, -1], [37, 36, 41], 3);
        world.fill_box([0, 16, 0], [36, 36, 12], 0);
        world.fill_box([24, 16, 12], [36, 36, 40], 0);
        let mut water = Fluid::default();
        for x in 0..18 {
            for z in 0..20 {
                if x < 12 && z >= 6 {
                    continue;
                }
                for y in 8..10 {
                    water.add(
                        (Vec3::new(x as f32, y as f32, z as f32) + Vec3::splat(0.5)) * SPACING,
                        Vec3::ZERO,
                    );
                }
            }
        }
        for _ in 0..90 {
            water.step(&world, &[]);
        }
        let residents = water.count();
        let mut control = Fluid {
            particles: water.particles.clone(),
            ..Default::default()
        };
        let mut peak = 0.0f32;
        for t in 0..120 {
            if t < 16 {
                water.emit(&world, Vec3::new(0.45, 1.21, 0.375), Vec3::X * 4.0, 2);
            }
            water.step(&world, &[]);
            control.step(&world, &[]);
            let mut n = 0;
            let mut impulse = 0.;
            for (p, c) in water.particles[..residents].iter().zip(&control.particles) {
                if c.x.z > 1. && c.x.z < 1.65 {
                    n += 1;
                    impulse += p.v.z - c.v.z;
                }
            }
            peak = peak.max(impulse / n.max(1) as f32);
        }
        assert_eq!(water.count(), residents + 32);
        assert!(peak > 0.04, "downstream mean velocity change {peak}");
    }
    #[test]
    fn filled_channel_holds_then_drains_through_cut() {
        let (mut world, mut water) = dam_demo();
        for _ in 0..180 {
            water.step(&world, &[]);
        }
        assert_eq!(water.litres(), 250.);
        assert!(water.particles.iter().all(|p| p.x.x < 1.));
        let upper = water.particles.iter().map(|p| p.x.y).fold(0., f32::max);

        assert!((1.25..1.65).contains(&upper));
        world.fill_box([16, 16, 0], [17, 24, 8], 0);
        for _ in 0..160 {
            water.step(&world, &[]);
        }
        let downstream = water.particles.iter().filter(|p| p.x.x > 1.25).count();

        assert!(downstream > 24);
        assert_eq!(water.litres(), 250.);
    }

    #[test]
    fn injected_momentum_moves_existing_particles() {
        let (world, mut water) = dam_demo();
        for _ in 0..120 {
            water.step(&world, &[]);
        }
        let original = water.count();
        water.emit(&world, Vec3::new(0.2, 1.35, 0.25), Vec3::X * 4., 8);
        let mut peak = 0.0f32;
        for _ in 0..24 {
            water.step(&world, &[]);
            for p in &water.particles[..original] {
                if p.x.x > 0.45 {
                    peak = peak.max(p.v.x);
                }
            }
        }
        assert!(peak > 0.3, "downstream resident velocity {peak}");
        assert_eq!(water.count(), original + 8);
    }
}
