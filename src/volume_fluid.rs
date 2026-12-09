//! Conservative liquid volume on a sparse quarter-metre lattice.
//! The simulation grid and the fine voxel render grid have separate resolutions.
use crate::{
    fluid, micro_tree::MicroTree, objects::Aabb, rigid::Body, volume::Bounds, World, SUBUNITS,
};
use glam::{DVec3, IVec3, Vec3};
use std::collections::HashMap;

pub trait WaterSample {
    fn count(&self) -> usize;
    fn overlaps(&self, bounds: Aabb) -> bool;
    fn water_at(&self, position: DVec3) -> (f64, DVec3);
}

pub const DT: f32 = 1. / 60.;
const WIDTH: f32 = 0.25;
const CELL_LITRES: f32 = WIDTH * WIDTH * WIDTH * 1000.;
pub const CAPACITY_LITRES: f32 = 32_000.;
const MAX_CELLS: usize = 32_768;
const DIRECTIONS: [IVec3; 6] = [
    IVec3::NEG_Y,
    IVec3::X,
    IVec3::NEG_X,
    IVec3::Z,
    IVec3::NEG_Z,
    IVec3::Y,
];

#[derive(Clone, Copy, Default)]
struct Cell {
    volume: f32,
    velocity: Vec3,
}

#[derive(Default)]
pub struct VolumeFluid {
    cells: HashMap<IVec3, Cell>,
    jet_travel: f32,
}

fn centre(q: IVec3) -> Vec3 {
    (q.as_vec3() + Vec3::splat(0.5)) * WIDTH
}
fn coord(p: Vec3) -> IVec3 {
    (p / WIDTH).floor().as_ivec3()
}
fn capacity(world: &World, q: IVec3) -> f32 {
    let p = centre(q);
    let local = p - fluid::ORIGIN;
    if local.min_element() < 0. || local.max_element() >= 64. {
        return 0.;
    }
    let lo = (q * 4).as_i64vec3();
    let hi = lo + glam::I64Vec3::splat(4);
    let solid = world.intersects_solid(
        Bounds::new(lo.to_array(), hi.to_array()).unwrap(),
        |p, e| (0..3).all(|i| p[i] < hi[i] && p[i] + e > lo[i]),
    );
    if !solid {
        return 1.;
    }
    let mut air = 0;
    for y in 0..4 {
        for z in 0..4 {
            for x in 0..4 {
                let fine = lo + glam::I64Vec3::new(x, y, z);
                if world.get(fine.to_array()) == 0 {
                    air += 1;
                }
            }
        }
    }
    air as f32 / 64.
}

impl VolumeFluid {
    pub fn count(&self) -> usize {
        (self.litres() / (CELL_LITRES / 8.)).round() as usize
    }
    pub fn litres(&self) -> f32 {
        self.cells.values().map(|c| c.volume).sum::<f32>() * CELL_LITRES
    }
    pub fn clear(&mut self) {
        self.cells.clear();
    }
    fn add(&mut self, world: &World, p: Vec3, velocity: Vec3, volume: f32) {
        let mut remaining = volume.min((CAPACITY_LITRES - self.litres()).max(0.) / CELL_LITRES);
        let source = coord(p);
        // A nozzle can deposit several cells' worth in one tick. Spread its
        // volume into available neighbours instead of storing hidden pressure.
        let mut candidates = vec![source];
        let mut index = 0;
        while remaining > 1e-6 && index < candidates.len() && index < 64 {
            let q = candidates[index];
            index += 1;
            let available = capacity(world, q);
            if available == 0. {
                continue;
            }
            if self.cells.contains_key(&q) || self.cells.len() < MAX_CELLS {
                let c = self.cells.entry(q).or_default();
                let added = remaining.min((available - c.volume).max(0.));
                c.velocity =
                    (c.velocity * c.volume + velocity * added) / (c.volume + added).max(1e-6);
                c.volume += added;
                remaining -= added;
            }
            for d in DIRECTIONS {
                let next = q + d;
                if !candidates.contains(&next) {
                    candidates.push(next);
                }
            }
        }
    }
    pub fn emit(&mut self, world: &World, p: Vec3, v: Vec3, count: usize) {
        for _ in 0..count {
            self.add(world, p, v, 0.125);
        }
    }
    pub fn camera_jet(&mut self, world: &World, eye: Vec3, forward: Vec3) {
        self.jet_travel += 6.5 * DT;
        if self.jet_travel < 0.125 {
            return;
        }
        self.jet_travel -= 0.125;
        let right = forward.cross(Vec3::Y).try_normalize().unwrap_or(Vec3::X);
        let up = right.cross(forward);
        let nozzle = forward * 0.55 - up * 0.48;
        let direction = (forward * 5. - nozzle).normalize();
        let disc_up = right.cross(direction);
        for y in -2i32..=2 {
            for x in -2i32..=2 {
                if x * x + y * y > 5 {
                    continue;
                }
                let end = eye + nozzle + (right * x as f32 + disc_up * y as f32) * 0.125;
                let steps = ((end - eye).length() * SUBUNITS as f32 * 2.).ceil() as usize;
                if (1..=steps).all(|i| {
                    let p = eye + (end - eye) * i as f32 / steps as f32;
                    let local = p - fluid::ORIGIN;
                    let fine = (p * SUBUNITS as f32).floor().as_ivec3();
                    local.min_element() >= 0.
                        && local.max_element() < 64.
                        && world.get(fine.as_i64vec3().to_array()) == 0
                }) {
                    self.add(world, end, direction * 6.5, 0.125);
                }
            }
        }
    }
    pub fn step(&mut self, world: &World, _bodies: &[Body]) {
        struct Transfer {
            from: IVec3,
            to: IVec3,
            volume: f32,
            velocity: Vec3,
        }
        let mut transfers = Vec::new();
        let mut capacities = HashMap::new();
        let mut keys: Vec<_> = self.cells.keys().copied().collect();
        keys.sort_unstable_by_key(|q| (q.y, q.z, q.x));
        for q in keys {
            let c = self.cells[&q];
            if c.volume < 0.001 {
                continue;
            }
            let mut remaining = c.volume;
            let velocity = (c.velocity + Vec3::NEG_Y * 9.81 * DT).clamp_length_max(3.);
            for d in DIRECTIONS {
                let next = q + d;
                let available = *capacities
                    .entry(next)
                    .or_insert_with(|| capacity(world, next));
                if available == 0. {
                    continue;
                }
                let neighbor = self.cells.get(&next).map_or(0., |c| c.volume);
                let head = if d.y < 0 {
                    c.volume + 1. - neighbor
                } else if d.y > 0 {
                    c.volume - neighbor - 1.
                } else {
                    c.volume - neighbor
                };
                let drift = velocity.dot(d.as_vec3()) * DT / WIDTH;
                let mobile = if d.y == 0 && drift < 0.05 {
                    (c.volume - 0.125).max(0.)
                } else {
                    c.volume
                };
                let amount = (head * 0.12 + drift * 0.1)
                    .max(0.)
                    .min(remaining)
                    .min(mobile)
                    .min((available - neighbor).max(0.));
                if amount < 1e-5 {
                    continue;
                }
                remaining -= amount;
                transfers.push(Transfer {
                    from: q,
                    to: next,
                    volume: amount,
                    velocity,
                });
            }
        }
        // Many source cells can feed one destination. Scale their proposals
        // together so the destination never exceeds one cell of volume.
        let mut requested = HashMap::<IVec3, f32>::new();
        for t in &transfers {
            *requested.entry(t.to).or_default() += t.volume;
        }
        let mut changes = HashMap::<IVec3, (f32, Vec3)>::new();
        for t in transfers {
            let existing = self.cells.get(&t.to).map_or(0., |c| c.volume);
            let available = capacities[&t.to];
            let scale = ((available - existing).max(0.) / requested[&t.to]).min(1.);
            let amount = t.volume * scale;
            changes.entry(t.from).or_default().0 -= amount;
            let target = changes.entry(t.to).or_default();
            target.0 += amount;
            target.1 += t.velocity * amount;
        }
        for (q, (delta, momentum)) in changes {
            let c = self.cells.entry(q).or_default();
            let before = c.volume;
            c.volume = (before + delta).max(0.);
            if delta > 0. {
                c.velocity = (c.velocity * before + momentum) / c.volume.max(1e-6);
            }
            c.velocity = (c.velocity * 0.9).clamp_length_max(3.);
        }
        self.cells.retain(|_, c| c.volume > 0.);
    }
    pub fn overlaps(&self, bounds: Aabb) -> bool {
        self.cells.keys().any(|&q| {
            let p = centre(q).as_dvec3();
            p.cmple(bounds.max).all() && p.cmpge(bounds.min).all()
        })
    }
    pub fn water_at(&self, position: DVec3) -> (f64, DVec3) {
        self.cells
            .get(&coord(position.as_vec3()))
            .map_or((0., DVec3::ZERO), |c| {
                (c.volume.min(1.) as f64, c.velocity.as_dvec3())
            })
    }
    pub fn render_surface(&self, world: &World) -> (Vec3, usize, MicroTree) {
        let min = self
            .cells
            .keys()
            .copied()
            .reduce(|a, b| a.min(b))
            .unwrap_or(IVec3::ZERO);
        let max = self
            .cells
            .keys()
            .copied()
            .reduce(|a, b| a.max(b))
            .unwrap_or(min);
        let base = min * 4;
        let edge = (((max - min).max_element() as usize + 1) * 4)
            .max(4)
            .next_power_of_two();
        let mut bricks = Vec::new();
        for (&q, c) in &self.cells {
            if c.volume <= 0. {
                continue;
            }
            let full_air = capacity(world, q) == 1.;
            let mut remaining = c.volume * 64.;
            let mut colors = [0u32; 64];
            for y in 0..4 {
                let mut layer = [0usize; 16];
                let mut count = 0;
                for z in 0..4 {
                    for x in 0..4 {
                        let fine = (q * 4 + IVec3::new(x, y, z)).as_i64vec3();
                        if full_air || world.get(fine.to_array()) == 0 {
                            layer[count] = (x + 4 * y + 16 * z) as usize;
                            count += 1;
                        }
                    }
                }
                if count == 0 {
                    continue;
                }
                if remaining < count as f32 * 0.5 {
                    break;
                }
                for &index in &layer[..count] {
                    colors[index] = 0xffa78336;
                }
                remaining -= count as f32;
            }
            if colors.iter().all(|&color| color == 0) {
                continue;
            }
            bricks.push(((q - min).as_uvec3().to_array().map(|n| n as usize), colors));
        }
        (
            base.as_vec3() / SUBUNITS as f32,
            edge,
            MicroTree::from_bricks(edge, bricks.into_iter()),
        )
    }
}

pub fn dam_demo() -> (World, VolumeFluid) {
    let (world, _) = fluid::dam_demo();
    let mut water = VolumeFluid::default();
    for x in 0..4 {
        for z in 0..2 {
            for y in 0..2 {
                water.add(
                    &world,
                    Vec3::new(x as f32 + 0.5, y as f32 + 8.5, z as f32 + 0.5) * WIDTH,
                    Vec3::ZERO,
                    1.,
                );
            }
        }
    }
    (world, water)
}

impl WaterSample for VolumeFluid {
    fn count(&self) -> usize {
        self.count()
    }
    fn overlaps(&self, bounds: Aabb) -> bool {
        self.overlaps(bounds)
    }
    fn water_at(&self, position: DVec3) -> (f64, DVec3) {
        self.water_at(position)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn half_full_cell_renders_as_two_complete_horizontal_layers() {
        let world = World::default();
        let mut water = VolumeFluid::default();
        let q = IVec3::new(0, 8, 0);
        water.cells.insert(
            q,
            Cell {
                volume: 0.5,
                velocity: Vec3::ZERO,
            },
        );
        let (origin, _, mesh) = water.render_surface(&world);
        assert_eq!(origin, Vec3::new(0., 2., 0.));
        for y in 0..4 {
            for z in 0..4 {
                for x in 0..4 {
                    let color = mesh.sample([x, y, z], 1).unwrap().0;
                    assert_eq!(color != 0, y < 2, "({x}, {y}, {z})");
                }
            }
        }
    }

    #[test]
    fn shallow_water_and_partly_solid_cells_render_full_layers() {
        let mut world = World::default();
        let mut water = VolumeFluid::default();
        let q = IVec3::new(0, 8, 0);
        water.cells.insert(
            q,
            Cell {
                volume: 0.125,
                velocity: Vec3::ZERO,
            },
        );
        let (_, _, mesh) = water.render_surface(&world);
        for z in 0..4 {
            for x in 0..4 {
                assert_ne!(mesh.sample([x, 0, z], 1).unwrap().0, 0);
                assert_eq!(mesh.sample([x, 1, z], 1).unwrap().0, 0);
            }
        }
        world.fill_box([0, 32, 0], [4, 34, 4], 3);
        assert_eq!(capacity(&world, q), 0.5);
        water.cells.get_mut(&q).unwrap().volume = 0.25;
        let (_, _, mesh) = water.render_surface(&world);
        for z in 0..4 {
            for x in 0..4 {
                assert_eq!(mesh.sample([x, 1, z], 1).unwrap().0, 0);
                assert_ne!(mesh.sample([x, 2, z], 1).unwrap().0, 0);
                assert_eq!(mesh.sample([x, 3, z], 1).unwrap().0, 0);
            }
        }
    }

    #[test]
    fn concentrated_pour_stays_bounded_and_conserves_volume() {
        let mut world = World::default();
        world.fill_box([-32, 0, -32], [32, 16, 32], 3);
        let mut water = VolumeFluid::default();
        let source = Vec3::new(0.5, 3., 0.5);
        for _ in 0..128 {
            water.emit(&world, source, Vec3::ZERO, 1);
        }
        let initial = water.litres();
        assert!((initial - 250.).abs() < 0.01);
        for _ in 0..360 {
            water.step(&world, &[]);
        }
        assert!((water.litres() - initial).abs() < 0.5, "{}", water.litres());
        assert!(water.cells.values().all(|c| c.volume <= 1.00001));
        assert!(water.cells.values().all(|c| c.velocity.length() <= 3.00001));
    }

    #[test]
    fn dam_preserves_volume_and_drains_after_gate_cut() {
        let (mut world, mut water) = dam_demo();
        assert_eq!(water.litres(), 250.);
        for _ in 0..120 {
            water.step(&world, &[]);
        }
        assert!((water.litres() - 250.).abs() < 0.1, "{}", water.litres());
        world.fill_box([16, 16, 0], [17, 24, 8], 0);
        for _ in 0..240 {
            water.step(&world, &[]);
        }
        assert!((water.litres() - 250.).abs() < 0.1, "{}", water.litres());
        assert!(water.cells.iter().any(|(q, c)| q.x > 5 && c.volume > 0.01));
    }
}

#[cfg(test)]
mod performance_tests {
    use super::*;
    #[test]
    #[ignore = "large-pool release timing"]
    fn large_pool_timing() {
        let mut world = World::default();
        world.fill_box([-64, 0, -64], [64, 16, 64], 3);
        let mut water = VolumeFluid::default();
        for x in 0..16 {
            for z in 0..16 {
                for y in 0..5 {
                    water.add(
                        &world,
                        Vec3::new(x as f32 + 0.5, y as f32 + 16.5, z as f32 + 0.5) * WIDTH,
                        Vec3::ZERO,
                        1.,
                    );
                }
            }
        }
        assert_eq!(water.litres(), 20_000.);
        let start = std::time::Instant::now();
        for _ in 0..120 {
            water.step(&world, &[]);
        }
        eprintln!("20k L field step: {:?}", start.elapsed() / 120);
        let start = std::time::Instant::now();
        let (_, _, mesh) = water.render_surface(&world);
        eprintln!(
            "20k L surface: {:?}, {} words",
            start.elapsed(),
            mesh.words().len()
        );
        assert!((water.litres() - 20_000.).abs() < 2., "{}", water.litres());
    }
}

#[cfg(test)]
mod ravine_tests {
    use super::*;
    #[test]
    fn spring_reaches_downstream() {
        let mut world = World::default();
        crate::ravine::generate(&mut world, 0, 0);
        let mut water = VolumeFluid::default();
        for _ in 0..600 {
            water.emit(&world, Vec3::new(0.2, 10.85, 4.), Vec3::X * 1.8, 1);
            water.step(&world, &[]);
        }
        let significant: Vec<_> = water
            .cells
            .iter()
            .filter(|(_, c)| c.volume > 0.05)
            .collect();
        let farthest = significant.iter().map(|(q, _)| q.x).max().unwrap_or(0);
        assert!((water.litres() - 1171.875).abs() < 0.1);
        assert!(water.cells.len() < 1_000);
        assert!(significant.len() > 250);
        assert!(farthest > 16);
    }
}
