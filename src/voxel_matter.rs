//! Previous hybrid voxel-pool experiment, retained as a reference for granular matter.
//! The sandbox liquid simulation runs in the independent fluid module.
use crate::{micro_tree::MicroTree, World, SUBUNITS};
use glam::{IVec3, Mat3, Vec3};
use std::collections::{HashMap, HashSet, VecDeque};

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

#[derive(Clone, Copy)]
struct Particle {
    x: Vec3,
    v: Vec3,
    affine: Mat3,
    volume_ratio: f32,
    liquid: bool,
    quiet: u8,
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
    pool: HashSet<IVec3>,
    tick: u32,
    resting: bool,
    mesh_current: bool,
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
const SIDES: [IVec3; 4] = [IVec3::X, IVec3::Z, IVec3::NEG_X, IVec3::NEG_Z];

fn cell(p: Vec3) -> IVec3 {
    (p * SUBUNITS as f32).floor().as_ivec3()
}

fn air(world: &World, q: IVec3) -> bool {
    world.get(q.as_i64vec3().to_array()) == 0
}

fn in_domain(q: IVec3) -> bool {
    let local = q - cell(ORIGIN);
    local.min_element() >= 0 && local.max_element() < EDGE as i32
}

// Exchange one impacting parcel for exactly eight connected fine cells.
fn deposit(world: &World, pool: &mut HashSet<IVec3>, start: IVec3) -> bool {
    let mut queue = VecDeque::from([start]);
    let mut visited = HashSet::from([start]);
    let mut vacant = Vec::with_capacity(8);
    while let Some(q) = queue.pop_front() {
        if !in_domain(q) || !air(world, q) {
            continue;
        }
        if !pool.contains(&q) {
            vacant.push(q);
            if vacant.len() == 8 {
                pool.extend(vacant);
                return true;
            }
        }
        for d in [
            IVec3::NEG_Y,
            SIDES[0],
            SIDES[1],
            SIDES[2],
            SIDES[3],
            IVec3::Y,
        ] {
            if visited.insert(q + d) {
                queue.push_back(q + d);
            }
        }
    }
    false
}

fn surface(pool: &HashSet<IVec3>, mut q: IVec3) -> IVec3 {
    while pool.contains(&(q + IVec3::Y)) {
        q += IVec3::Y;
    }
    q
}

// Withdraw exactly one parcel of connected resting water. Keep its centre in
// a wet cell even along concave banks, where the centroid can lie in rock.
fn wake(
    pool: &mut HashSet<IVec3>,
    start: IVec3,
    world: &World,
    velocity: Vec3,
) -> Option<Particle> {
    if !pool.contains(&start) || !air(world, start) {
        return None;
    }
    let mut cells = [start; 8];
    let mut len = 1;
    let mut cursor = 0;
    while cursor < len && len < 8 {
        let q = cells[cursor];
        cursor += 1;
        for d in [
            IVec3::X,
            IVec3::Z,
            IVec3::NEG_X,
            IVec3::NEG_Z,
            IVec3::Y,
            IVec3::NEG_Y,
        ] {
            let next = q + d;
            if pool.contains(&next) && !cells[..len].contains(&next) && air(world, next) {
                cells[len] = next;
                len += 1;
                if len == 8 {
                    break;
                }
            }
        }
    }
    if len < 8 {
        return None;
    }
    let centre = cells.iter().fold(Vec3::ZERO, |sum, q| sum + q.as_vec3()) / 8.;
    let nearest = cells
        .iter()
        .min_by(|a, b| {
            a.as_vec3()
                .distance_squared(centre)
                .total_cmp(&b.as_vec3().distance_squared(centre))
        })
        .unwrap();
    let x = (nearest.as_vec3() + Vec3::splat(0.5)) / SUBUNITS as f32;
    cells.sort_unstable_by_key(|q| std::cmp::Reverse(q.y));
    for q in cells {
        let top = surface(pool, q);
        pool.remove(&top);
    }
    Some(Particle {
        x,
        v: velocity,
        affine: Mat3::ZERO,
        volume_ratio: 1.,
        liquid: true,
        quiet: 0,
    })
}

impl Fluid {
    pub fn count(&self) -> usize {
        self.particles.len() + self.pool.len().div_ceil(8)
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
                    liquid: false,
                    quiet: 0,
                });
            }
        }
    }
    pub fn terrain_changed(&mut self) {
        self.resting = false;
        self.mesh_current = false;
    }

    pub fn take_mesh(&mut self, world: &World, force: bool) -> Option<MicroTree> {
        if self.mesh_current && !force {
            return None;
        }
        self.mesh_current = true;
        Some(self.mesh(world))
    }

    pub fn step(&mut self, world: &World) {
        // Mobilize the receiving liquid before the shared particle/grid solve.
        // The withdrawn mass starts at rest. Its velocity comes from the grid.
        let incoming = self.particles.len();
        if incoming > 0 {
            self.terrain_changed();
        }
        if self.resting && incoming == 0 {
            return;
        }
        for i in 0..incoming {
            let p = self.particles[i];
            if p.liquid || p.v.length_squared() < 0.36 {
                continue;
            }
            let ahead = cell(p.x + p.v.normalize() * 0.09);
            for q in [ahead, cell(p.x), ahead - IVec3::Y] {
                let target = (q.as_vec3() + Vec3::splat(0.5)) / SUBUNITS as f32;
                if !self.pool.contains(&q)
                    || (1..=4).any(|n| blocked(world, p.x.lerp(target, n as f32 / 4.)))
                {
                    continue;
                }
                if let Some(resident) = wake(&mut self.pool, q, world, Vec3::ZERO) {
                    self.particles[i].liquid = true;
                    self.particles.push(resident);
                    break;
                }
            }
        }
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
        self.particles.retain_mut(|p| {
            if !inside(p.x) || blocked(world, p.x) {
                return false;
            }
            let q = cell(p.x);
            let below = q - IVec3::Y;
            let supported =
                !air(world, below) || self.pool.contains(&below) || self.pool.contains(&q);
            // Dissipate submerged relative motion upon rejoining the quiet bulk.
            if p.liquid && self.pool.contains(&q) {
                p.v *= 0.88;
                p.affine *= 0.88;
            }
            if supported && p.v.length_squared() < 0.35 * 0.35 {
                p.quiet = p.quiet.saturating_add(1);
            } else {
                p.quiet = 0;
            }
            !(p.quiet >= 5 && deposit(world, &mut self.pool, q))
        });
        self.tick = self.tick.wrapping_add(1);
        if self.tick % 4 == 0 {
            self.resting = !self.settle(world);
            self.mesh_current &= self.resting;
        }
    }

    fn settle(&mut self, world: &World) -> bool {
        let mut changed = false;
        // Bottom first lets an entire column follow its base through a cut.
        let mut cells: Vec<_> = self.pool.iter().copied().collect();
        cells.sort_unstable_by_key(|q| (q.y, q.z, q.x));
        // A submerged opening releases moving liquid under hydrostatic head.
        // Probe the intact column before relaxation can flatten the difference.
        let mut discharges = Vec::new();
        for &q in &cells {
            if !self.pool.contains(&(q + IVec3::Y)) || !self.pool.contains(&(q + IVec3::Y * 2)) {
                continue;
            }
            let Some(side) = SIDES.into_iter().find(|&d| {
                let outside = q + d;
                air(world, outside)
                    && !self.pool.contains(&outside)
                    && air(world, outside + IVec3::Y)
                    && !self.pool.contains(&(outside + IVec3::Y))
            }) else {
                continue;
            };
            let mut height = 1;
            while self.pool.contains(&(q + IVec3::Y * height)) {
                height += 1;
            }
            let speed = (2. * 9.81 * height as f32 / SUBUNITS as f32).sqrt();
            discharges.push((q, side.as_vec3() * speed));
        }
        // Evaluate every outlet against the same free surface. Withdrawing a
        // parcel must never manufacture a new pressure outlet on this pass.
        for (q, velocity) in discharges {
            if !self.pool.contains(&(q + IVec3::Y * 2)) {
                continue;
            }
            if let Some(parcel) = wake(&mut self.pool, q, world, velocity) {
                self.particles.push(parcel);
                changed = true;
            }
        }
        for q in cells {
            if !self.pool.contains(&q) {
                continue;
            }
            if !air(world, q) {
                changed |= self.pool.remove(&q);
                continue;
            }
            let below = q - IVec3::Y;
            let vacant = |cell| !self.pool.contains(&cell) && air(world, cell);
            let dest = if vacant(below) {
                Some(below)
            } else if self.pool.contains(&(q + IVec3::Y)) {
                None
            } else {
                // Estimate the downhill direction across voxel stair treads.
                // Move one face at a time and stop searching at walls or water.
                let mut best = None;
                let mut nearest = 9;
                for side in SIDES {
                    for distance in 1..nearest {
                        let next = q + side * distance;
                        if !vacant(next) {
                            break;
                        }
                        if vacant(next - IVec3::Y) {
                            nearest = distance;
                            let edge = q + side;
                            best = Some(if distance == 1 { edge - IVec3::Y } else { edge });
                            break;
                        }
                    }
                }
                best
            };
            if let Some(dest) = dest {
                changed = true;
                self.pool.remove(&q);
                if in_domain(dest) {
                    self.pool.insert(dest);
                }
            }
        }

        // Water connected at one elevation transmits pressure sideways. Match
        // exposed edges with fluid one layer above anywhere on that sheet.
        let mut remaining = self.pool.clone();
        let mut seeds: Vec<_> = remaining.iter().copied().collect();
        // Start each sheet at incoming excess so a local pour advances the
        // nearby shore before drawing a stripe along a distant map axis.
        seeds.sort_by_cached_key(|q| (q.y, !self.pool.contains(&(*q + IVec3::Y)), q.z, q.x));
        for seed in seeds {
            if !remaining.remove(&seed) {
                continue;
            }
            let mut stack = VecDeque::from([seed]);
            let mut donors = Vec::new();
            let mut outlets = Vec::new();
            let mut seen = HashSet::new();
            while let Some(q) = stack.pop_front() {
                let above = q + IVec3::Y;
                if self.pool.contains(&above) {
                    donors.push(above);
                }
                for side in SIDES {
                    let next = q + side;
                    if remaining.remove(&next) {
                        stack.push_back(next);
                    } else if !self.pool.contains(&next) && air(world, next) && seen.insert(next) {
                        outlets.push(next);
                    }
                }
            }
            // Fill shoreline pockets before extending a thin finger. BFS keeps
            // equally supported outlets together along the connected shoreline.
            if donors.is_empty() {
                continue;
            }
            outlets.sort_by_cached_key(|&q| {
                std::cmp::Reverse(
                    SIDES
                        .iter()
                        .filter(|&&d| self.pool.contains(&(q + d)))
                        .count(),
                )
            });
            for (source, dest) in donors.into_iter().zip(outlets) {
                changed = true;
                let top = surface(&self.pool, source);
                self.pool.remove(&top);
                remaining.remove(&top);
                if in_domain(dest) {
                    self.pool.insert(dest);
                }
            }
        }
        changed
    }

    pub fn mesh(&self, world: &World) -> MicroTree {
        // Airborne samples and settled volume share the terrain lattice.
        // Reconstruct overlapping moving parcels on the same grid as the pool.
        // A compact radial kernel gives touching parcels a continuous surface.
        let mut density = HashMap::<IVec3, f32>::new();
        for p in self.particles.iter().filter(|p| p.liquid) {
            let centre = p.x * SUBUNITS as f32 - Vec3::splat(0.5);
            let lo = (centre - Vec3::splat(1.8)).ceil().as_ivec3();
            let hi = (centre + Vec3::splat(1.8)).floor().as_ivec3();
            for z in lo.z..=hi.z {
                for y in lo.y..=hi.y {
                    for x in lo.x..=hi.x {
                        let q = IVec3::new(x, y, z);
                        let w = 1. - q.as_vec3().distance_squared(centre) / (1.8 * 1.8);
                        if w > 0. {
                            *density.entry(q).or_default() += w * w;
                        }
                    }
                }
            }
        }
        let surface = density
            .into_iter()
            .filter_map(|(q, w)| (w >= 0.25).then_some(q));
        let spray = self
            .particles
            .iter()
            .filter(|p| !p.liquid)
            .map(|p| cell(p.x));
        let points = self.pool.iter().copied().chain(surface).chain(spray);
        MicroTree::from_points(
            EDGE,
            points
                .filter(|&q| in_domain(q) && air(world, q))
                .map(|q| ((q - cell(ORIGIN)).as_uvec3().to_array(), 0xffa78336)),
        )
    }
    pub fn litres(&self) -> f32 {
        (self.particles.len() * 8 + self.pool.len()) as f32 * REST_VOLUME * 125.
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
    for x in 0..16 {
        for z in 0..8 {
            for y in 16..24 {
                fluid.pool.insert(IVec3::new(x, y, z));
            }
        }
    }
    (world, fluid)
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
            std::hint::black_box(fluid.mesh(&world));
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
    fn ravine_spring_reaches_the_lower_bed_and_quiets_after_shutoff() {
        let mut world = World::default();
        crate::ravine::generate(&mut world, -1, 0);
        crate::ravine::generate(&mut world, 0, 0);
        let mut fluid = Fluid::default();
        for _ in 0..480 {
            fluid.emit(&world, Vec3::new(0.2, 10.85, 4.), Vec3::new(1.8, 0., 0.), 1);
            fluid.step(&world);
        }
        for _ in 0..2400 {
            fluid.step(&world);
            if fluid.resting && fluid.particles.is_empty() {
                break;
            }
        }
        assert!(fluid.pool.iter().any(|q| q.x >= 64 && q.y < 160));
        assert!(
            fluid.resting && fluid.particles.is_empty(),
            "active {}, stored {}",
            fluid.particles.len(),
            fluid.pool.len()
        );
        assert_eq!(fluid.litres(), 937.5);
    }

    #[test]
    fn localized_inflow_advances_the_near_shore_first() {
        let mut world = World::default();
        world.fill_box([-40, 0, -1], [80, 16, 2], 3);
        world.fill_box([-40, 16, -1], [80, 24, 0], 3);
        world.fill_box([-40, 16, 1], [80, 24, 2], 3);
        let mut fluid = Fluid::default();
        for x in 0..40 {
            fluid.pool.insert(IVec3::new(x, 16, 0));
        }
        fluid.pool.insert(IVec3::new(27, 17, 0));
        fluid.settle(&world);
        assert!(fluid.pool.contains(&IVec3::new(40, 16, 0)));
        assert!(!fluid.pool.contains(&IVec3::new(-1, 16, 0)));
        assert_eq!(fluid.pool.len(), 41);
    }

    #[test]
    fn small_pour_at_the_spillway_preserves_visible_bulk() {
        let (world, mut fluid) = dam_demo();
        let original = fluid.pool.clone();
        fluid.emit(
            &world,
            Vec3::new(0.65, 1.8, 0.25),
            Vec3::new(0.4, -3., 0.),
            1,
        );
        for t in 0..360 {
            fluid.step(&world);
            assert_eq!(fluid.litres(), 251.953125);
            if t % 4 == 0 {
                let mesh = fluid.mesh(&world);
                let visible = original
                    .iter()
                    .filter(|&&q| {
                        mesh.sample((q - cell(ORIGIN)).as_i64vec3().to_array(), 1)
                            .unwrap()
                            .0
                            != 0
                    })
                    .count();
                assert!(
                    visible >= original.len() - 8,
                    "step {t}: {visible} original cells visible"
                );
            }
        }
        assert!(fluid.resting && fluid.particles.is_empty());
    }

    #[test]
    fn overflowing_reservoir_stops_at_the_sill_and_keeps_its_bed_covered() {
        let (mut world, mut fluid) = dam_demo();
        // Keep splash inside the test channel while leaving the gate at sill height.
        for (lo, hi) in [
            ([-1, 28, -1], [65, 50, 0]),
            ([-1, 28, 8], [65, 50, 9]),
            ([-1, 28, 0], [0, 50, 8]),
            ([64, 28, 0], [65, 50, 8]),
        ] {
            world.fill_box(lo, hi, 3);
        }
        for _ in 0..96 {
            fluid.emit(
                &world,
                Vec3::new(0.7, 1.85, 0.25),
                Vec3::new(1., -2., 0.),
                1,
            );
            fluid.step(&world);
        }
        for _ in 0..1200 {
            fluid.step(&world);
        }
        assert_eq!(fluid.litres(), 437.5);
        assert!(
            fluid.resting && fluid.particles.is_empty(),
            "active {}, stored {}",
            fluid.particles.len(),
            fluid.pool.len()
        );
        let downstream = fluid.pool.iter().filter(|q| q.x > 16).count();
        assert!(downstream > 640, "only {downstream} cells over sill");
        for x in 0..16 {
            for z in 0..8 {
                for y in 16..24 {
                    assert!(
                        fluid.pool.contains(&IVec3::new(x, y, z)),
                        "dry cell {x} {y} {z}"
                    );
                }
            }
        }
    }

    #[test]
    fn jet_transfers_momentum_to_resident_water() {
        let (world, mut fluid) = dam_demo();
        let origin = Vec3::new(0.25, 1.51, 0.25);
        fluid.emit(&world, origin, Vec3::new(5., -1., 0.), 8);
        let incoming = fluid.particles.len();
        let volume = fluid.litres();
        fluid.step(&world);
        let residents = &fluid.particles[incoming..];
        assert!(residents.iter().any(|p| p.v.x > 0.5));
        assert_eq!(fluid.litres(), volume);
        for _ in 0..24 {
            fluid.step(&world);
        }
        assert!(fluid
            .particles
            .iter()
            .any(|p| p.liquid && p.x.x > origin.x + 0.3));
        assert_eq!(fluid.litres(), volume);
    }

    #[test]
    fn cutting_a_dam_releases_a_conserved_moving_front() {
        let (mut world, mut fluid) = dam_demo();
        let initial = fluid.pool.clone();
        for _ in 0..24 {
            fluid.step(&world);
        }
        assert_eq!(fluid.pool, initial);
        assert!(fluid.resting);
        assert!(fluid.take_mesh(&world, false).is_some());
        assert!(fluid.take_mesh(&world, false).is_none());
        world.fill_box([16, 16, 0], [17, 40, 8], 0);
        fluid.terrain_changed();
        let volume = fluid.litres();
        for _ in 0..4 {
            fluid.step(&world);
        }
        assert!(fluid.particles.iter().any(|p| p.v.x > 1.));
        for _ in 0..116 {
            fluid.step(&world);
        }
        let downstream = fluid.pool.iter().filter(|q| q.x > 20).count()
            + 8 * fluid.particles.iter().filter(|p| cell(p.x).x > 20).count();
        assert!(downstream > initial.len() / 5, "downstream {downstream}");
        assert_eq!(fluid.litres(), volume);
    }

    #[test]
    fn a_grazing_jet_keeps_moving_across_a_flat_bank() {
        let mut world = World::default();
        world.fill_box([-64, 0, -32], [64, 16, 32], 3);
        let mut fluid = Fluid::default();
        fluid.emit(&world, Vec3::new(0., 1.08, 0.), Vec3::new(4., -1., 0.), 8);
        let volume = fluid.litres();
        for _ in 0..30 {
            fluid.step(&world);
        }
        assert_eq!(fluid.litres(), volume);
        let downstream = fluid.particles.iter().filter(|p| p.x.x > 0.5).count() * 8
            + fluid.pool.iter().filter(|q| q.x >= 8).count();
        assert!(downstream >= 32, "{downstream} fine cells past 0.5 m");
    }

    #[test]
    fn a_thin_film_drains_over_multiple_terraces_into_a_basin() {
        let mut world = World::default();
        world.fill_box([-1, 0, -1], [22, 22, 2], 3);
        for x in 0..21 {
            let floor = 16 - x / 5;
            world.fill_box([x, floor, 0], [x + 1, 22, 1], 0);
        }
        let mut fluid = Fluid::default();
        fluid.pool.insert(IVec3::new(0, 16, 0));
        for _ in 0..25 {
            fluid.settle(&world);
        }
        assert_eq!(fluid.pool, HashSet::from([IVec3::new(20, 12, 0)]));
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
        for layers in [4, 8] {
            for _ in 0..64 {
                fluid.emit(&world, Vec3::new(0., 2., 0.), -Vec3::Y, 2);
                fluid.step(&world);
            }
            for _ in 0..720 {
                fluid.step(&world);
            }
            assert!(
                fluid.particles.is_empty(),
                "active {}, stored {}, first {:?}",
                fluid.particles.len(),
                fluid.pool.len(),
                fluid.particles.first().map(|p| (p.x, p.v))
            );
            let mesh = fluid.mesh(&world);
            for x in -8..8 {
                for z in -8..8 {
                    for y in 15..=16 + layers {
                        let q = IVec3::new(x, y, z);
                        assert_eq!(
                            mesh.sample((q - cell(ORIGIN)).as_i64vec3().to_array(), 1)
                                .is_some_and(|(color, _)| color != 0),
                            (16..16 + layers).contains(&y),
                            "water occupancy at {q}"
                        );
                    }
                }
            }
            let settled = fluid.pool.clone();
            for _ in 0..12 {
                fluid.step(&world);
            }
            assert_eq!(settled, fluid.pool);
        }
        assert_eq!(fluid.litres(), 500.);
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
        assert!(fluid.particles.is_empty());
        assert!(fluid.pool.iter().all(|p| p.y >= 32));
        world.fill_box([-16, 30, -16], [16, 32, 16], 0);
        fluid.terrain_changed();
        for _ in 0..40 {
            fluid.step(&world);
        }
        assert_eq!(fluid.count(), 40);
        assert!(fluid.pool.iter().any(|q| q.y < 30));
    }

    #[test]
    fn airborne_render_uses_one_cell_and_masks_a_newly_placed_solid() {
        let mut world = World::default();
        let mut fluid = Fluid::default();
        fluid.emit(&world, Vec3::new(-0.1, 3., 0.), Vec3::X, 1);
        let q = cell(fluid.particles[0].x);
        let mesh = fluid.mesh(&world);
        for x in -1..=1 {
            for y in -1..=1 {
                for z in -1..=1 {
                    let offset = IVec3::new(x, y, z);
                    let local = (q + offset - cell(ORIGIN)).as_i64vec3().to_array();
                    assert_eq!(mesh.sample(local, 1).unwrap().0 != 0, offset == IVec3::ZERO);
                }
            }
        }
        world.set(q.as_i64vec3().to_array(), 3);
        let local = (q - cell(ORIGIN)).as_i64vec3().to_array();
        assert_eq!(fluid.mesh(&world).sample(local, 1).unwrap().0, 0);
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
        let mesh = fluid.mesh(&world);
        for p in &fluid.particles {
            let cell = ((p.x - ORIGIN) * SUBUNITS as f32)
                .floor()
                .as_i64vec3()
                .to_array();
            assert!(mesh.sample(cell, 1).is_some_and(|(color, _)| color != 0));
        }
    }
}
