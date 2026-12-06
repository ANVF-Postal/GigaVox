//! Decorative wind frames share fixed world-grid roots and integer blade tips.
use crate::{micro_tree::MicroTree, terrain, World, SUBUNITS};
pub const EDGE: usize = 64;
pub const FRAMES: usize = 4;
pub fn origin() -> [i64; 3] {
    [0, (terrain::height(0, 0) - 1) * SUBUNITS, 0]
}

pub fn mesh(world: &World, phase: usize) -> MicroTree {
    let base = origin();
    let mut cells = vec![0u32; EDGE.pow(3)];
    for z in (3..EDGE - 4).step_by(3) {
        for x in (3..EDGE - 4).step_by(3) {
            let seed = (x * 373 + z * 887 + x * z * 31) as i32;
            let x = x + (seed as usize % 3);
            let z = z + ((seed as usize / 13) % 3);
            let root = (0..EDGE - 10).rev().find(|&y| {
                world.get([base[0] + x as i64, base[1] + y as i64, base[2] + z as i64]) != 0
            });
            let Some(y) = root else { continue };
            if world.get([base[0] + x as i64, base[1] + y as i64, base[2] + z as i64]) != 1 {
                continue;
            }
            let height = 3 + seed as usize % 6;
            let bend = [0, 1, 2, 1][(phase + z / 12) % FRAMES];
            for h in 1..=height {
                let dx = bend * h * h / (height * height);
                let shade = (seed as usize % 24 + 5 * h) as u32;
                let color =
                    0xff000000 | (22 + shade / 2) | ((64 + shade) << 8) | ((27 + shade / 3) << 16);
                cells[x + dx + EDGE * (y + h + EDGE * z)] = color;
            }
        }
    }
    MicroTree::build(EDGE, &cells)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn clearing_wind_frames_change_and_cut_ground_clears_the_blades() {
        let mut world = World::default();
        crate::residency::generate_region(&mut world, 0, 0);
        let still = mesh(&world, 0);
        assert_ne!(still.words()[1], 0);
        assert_ne!(still.words(), mesh(&world, 1).words());
        let lo = origin();
        world.fill_box(lo, lo.map(|v| v + EDGE as i64), 0);
        assert_eq!(mesh(&world, 1).words(), &[0, 0]);
    }
}
