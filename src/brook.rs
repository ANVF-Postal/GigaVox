//! Small Eulerian spring with solid-cell barriers, a source and an open outlet.
use crate::{micro_tree::MicroTree, ravine::SPRING, volume::Bounds, World};
pub const EDGE: usize = 32;
pub const CELL: i64 = 4;
const COUNT: usize = EDGE * EDGE * EDGE;
fn index(x: usize, y: usize, z: usize) -> usize {
    x + EDGE * (y + EDGE * z)
}
pub struct Brook {
    mass: Vec<u8>,
    solid: Vec<bool>,
    phase: usize,
    dirty: bool,
}
impl Brook {
    pub fn new() -> Self {
        Self {
            mass: vec![0; COUNT],
            solid: vec![false; COUNT],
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
    pub fn tick(&mut self) {
        for z in 13..19 {
            let i = index(0, 11, z);
            if !self.solid[i] {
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
                        if !self.solid[j] {
                            let n = self.mass[i].min(255 - self.mass[j]);
                            self.mass[i] -= n;
                            self.mass[j] += n;
                        }
                    }
                    for d in 0..4 {
                        let (dx, dz) = [(1, 0), (-1, 0), (0, 1), (0, -1)][(d + self.phase) % 4];
                        let (nx, nz) = (x as i32 + dx, z as i32 + dz);
                        if !(0..EDGE as i32).contains(&nx) || !(0..EDGE as i32).contains(&nz) {
                            continue;
                        }
                        let j = index(nx as usize, y, nz as usize);
                        if self.solid[j] {
                            continue;
                        }
                        let n = self.mass[i].saturating_sub(self.mass[j]) / 2;
                        self.mass[i] -= n;
                        self.mass[j] += n;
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
            .map(|(&m, &s)| if !s && m >= 16 { 0xffa38138 } else { 0 })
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
