//! Bounded spring ravine. All solid geometry is sampled on the terrain lattice.
use crate::{World, SUBUNITS as M};
pub const SPRING: [i64; 3] = [0, 8 * M, 0];
pub const RADIUS: i64 = 24;

pub fn top(x: i64, z: i64) -> i64 {
    let (x, z) = ((x as f64 + 0.5) / M as f64, (z as f64 + 0.5) / M as f64);
    let centre = 4.0 + 0.7 * (x * 0.73).sin() + 0.45 * (x * 0.23).sin();
    let bank = ((z - centre).abs() - 1.0).max(0.0);
    let rise = (bank * 0.78).min(4.0);
    let shelf = 1.65 / (1.0 + ((x - 3.5) * 5.0).exp());
    let noise = crate::terrain::surface_variation(x, z);
    let relief = (bank / 2.0).min(1.0) * (noise + 0.7 * (x * 0.29 + z * 0.18).sin());
    ((8.4 + shelf + rise + relief) * M as f64).round() as i64
}

pub fn generate(world: &mut World, rx: i64, rz: i64) {
    let xmin = (rx * 128).max(-RADIUS);
    let zmin = (rz * 128).max(-RADIUS);
    let xmax = ((rx + 1) * 128).min(RADIUS);
    let zmax = ((rz + 1) * 128).min(RADIUS);
    for zm in zmin..zmax {
        for xm in xmin..xmax {
            let (x, z) = (xm * M, zm * M);
            let heights: [[i64; 16]; 16] = std::array::from_fn(|dz| {
                std::array::from_fn(|dx| top(x + dx as i64, z + dz as i64))
            });
            let base = heights.iter().flatten().min().unwrap() - 3;
            world.fill_box([x, 0, z], [x + M, base, z + M], 3);
            for (dz, row) in heights.iter().enumerate() {
                let pz = z + dz as i64;
                let mut dx = 0;
                while dx < 16 {
                    let h = row[dx];
                    let mut end = dx + 1;
                    while end < 16 && row[end] == h {
                        end += 1;
                    }
                    let lo = x + dx as i64;
                    let hi = x + end as i64;
                    world.fill_box([lo, base, pz], [hi, h, pz + 1], 3);
                    if h > 12 * M {
                        world.fill_box([lo, h - 3, pz], [hi, h - 1, pz + 1], 2);
                        world.fill_box([lo, h - 1, pz], [hi, h, pz + 1], 1);
                    }
                    dx = end;
                }
            }
        }
    }
    // A limestone arch spans the lower reach. Its underside is an open vault
    // on the same lattice as the bed, so channels can be cut through its feet.
    if rx == 0 && rz == 0 {
        for x in 72..106 {
            for z in 12..118 {
                let across = (z as f64 - 65.0) / 53.0;
                let vault = (1.0 - across * across).max(0.0).sqrt();
                let bed = top(x, z);
                let roof = 150 + (36.0 * vault) as i64;
                let bottom = bed.max(roof - 12 - (16.0 * across.abs()) as i64);
                let ridge = ((x - 72).min(105 - x) / 4).min(3);
                world.fill_box([x, bottom, z], [x + 1, roof + ridge, z + 1], 3);
            }
        }
    }
    // Generate the trees from global coordinates, clipping every stamp to its tile.
    for (i, &(x, z)) in TREES.iter().enumerate() {
        let y = top(x * M, z * M);
        let mut stamp = |a: [i64; 3], b: [i64; 3], m| {
            world.fill_box(
                [
                    (x * M + a[0]).max(xmin * M),
                    y + a[1],
                    (z * M + a[2]).max(zmin * M),
                ],
                [
                    (x * M + b[0]).min(xmax * M),
                    y + b[1],
                    (z * M + b[2]).min(zmax * M),
                ],
                m,
            );
        };
        let height = 56 + (i as i64 * 7) % 25;

        for layer in 0..(height / 2) {
            let r = ((height / 2 - layer) * 2 / 3 + 2 - layer % 5).max(1);
            for dz in -r..=r {
                let width = ((r * r - dz * dz) as f64).sqrt() as i64;
                stamp(
                    [-width, height / 2 + layer, dz],
                    [width + 1, height / 2 + layer + 1, dz + 1],
                    if (layer / 4 + i as i64) % 3 == 0 {
                        7
                    } else {
                        6
                    },
                );
            }
        }
        stamp([-3, -8, -3], [3, height - 4, 3], 4);
    }
}
pub const TREES: &[(i64, i64)] = &[
    (6, -4),
    (-4, -6),
    (12, -3),
    (-10, -1),
    (-16, 0),
    (16, 0),
    (-18, 12),
    (-11, 11),
    (-4, 13),
    (4, 12),
    (9, 14),
    (17, 11),
    (-19, -12),
    (-11, -14),
    (1, -12),
    (14, -12),
];
