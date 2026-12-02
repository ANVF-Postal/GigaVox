//! CPU reference storage; not the final GPU representation.
use std::collections::HashMap;

pub const EDGE: usize = 8;
pub const CELLS: usize = EDGE * EDGE * EDGE;
pub type Position = [i64; 3];
pub type Material = u16;
pub const AIR: Material = 0;

/// Aligned origin of the level-sized cell containing a finest-grid position.
pub fn cell_origin(p: Position, level: u32) -> Option<Position> {
    if level > 62 {
        return None;
    }
    let edge = 1_i64 << level;
    Some(p.map(|v| v.div_euclid(edge) * edge))
}

#[derive(Default)]
pub struct World {
    bricks: HashMap<Position, Box<[Material; CELLS]>>,
}

fn address(p: Position) -> (Position, usize) {
    let brick = p.map(|v| v.div_euclid(EDGE as i64));
    let [x, y, z] = p.map(|v| v.rem_euclid(EDGE as i64) as usize);
    (brick, x + EDGE * (y + EDGE * z))
}

impl World {
    pub fn get(&self, p: Position) -> Material {
        let (key, i) = address(p);
        self.bricks.get(&key).map_or(AIR, |b| b[i])
    }

    pub fn set(&mut self, p: Position, material: Material) {
        let (key, i) = address(p);
        if material == AIR {
            if let Some(b) = self.bricks.get_mut(&key) {
                b[i] = AIR;
                if b.iter().all(|&v| v == AIR) {
                    self.bricks.remove(&key);
                }
            }
        } else {
            self.bricks.entry(key).or_insert_with(|| Box::new([AIR; CELLS]))[i] = material;
        }
    }

    /// Iterate allocated bricks, using brick coordinates, not cell coordinates.
    pub fn bricks(&self) -> impl Iterator<Item = (Position, &[Material; CELLS])> + '_ {
        self.bricks.iter().map(|(p, b)| (*p, b.as_ref()))
    }

    pub fn brick_count(&self) -> usize {
        self.bricks.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_and_reclaim() {
        let mut w = World::default();
        assert_eq!(w.get([0; 3]), AIR);
        w.set([0; 3], AIR);
        assert_eq!(w.brick_count(), 0);
        w.set([0; 3], 1);
        w.set([7; 3], 2);
        assert_eq!(w.brick_count(), 1);
        w.set([0; 3], AIR);
        assert_eq!(w.get([7; 3]), 2);
        w.set([7; 3], AIR);
        assert_eq!(w.brick_count(), 0);
    }

    #[test]
    fn negative_and_positive_boundaries() {
        let mut w = World::default();
        for (i, x) in [-9, -8, -1, 0, 7, 8].into_iter().enumerate() {
            w.set([x, 0, 0], i as u16 + 1);
        }
        assert_eq!(w.brick_count(), 4);
        for (i, x) in [-9, -8, -1, 0, 7, 8].into_iter().enumerate() {
            assert_eq!(w.get([x, 0, 0]), i as u16 + 1);
        }
    }

    #[test]
    fn multiscale_alignment() {
        assert_eq!(cell_origin([-1, 7, 8], 3), Some([-8, 0, 8]));
        assert_eq!(cell_origin([i64::MIN, i64::MAX, 0], 62),
                   Some([i64::MIN, 1_i64 << 62, 0]));
        assert_eq!(cell_origin([0; 3], 63), None);
    }
}
