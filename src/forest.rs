//! Deterministic static scenery and the Living Forest interaction sites.
use crate::{terrain, Material, Position, World, SUBUNITS};
use glam::DVec3;

pub const POOL_EDGE: usize = 16;
pub const POOL_CELL: i64 = SUBUNITS / 2;
pub const LOG_EDGE: usize = 16;

fn anchor(x: i64, z: i64) -> Position {
    [
        x * SUBUNITS,
        (terrain::height(x, z) + 1) * SUBUNITS,
        z * SUBUNITS,
    ]
}

pub fn pool_origin() -> Position {
    anchor(5, 6)
}

pub fn log_site() -> Position {
    anchor(5, -6)
}

pub fn metres(p: Position) -> DVec3 {
    DVec3::from_array(p.map(|v| v as f64 / SUBUNITS as f64))
}

fn translated(p: Position, delta: Position) -> Position {
    std::array::from_fn(|axis| p[axis] + delta[axis])
}

pub fn has_authored_trees(x: i64, z: i64) -> bool {
    (-49..49).contains(&x) && (-49..49).contains(&z)
}

pub fn populate(world: &mut World, tile_min: [i64; 2], tile_edge: i64) {
    let [x0, z0] = tile_min;
    if x0 >= 56 || z0 >= 56 || x0 + tile_edge <= -56 || z0 + tile_edge <= -56 {
        return;
    }
    let mut put = |mut lo: Position, mut hi: Position, material: Material| {
        for (axis, min) in [(0, x0), (2, z0)] {
            lo[axis] = lo[axis].max(min * SUBUNITS);
            hi[axis] = hi[axis].min((min + tile_edge) * SUBUNITS);
        }
        world.fill_box(lo, hi, material);
    };
    let m = SUBUNITS;
    let mut site_box =
        |origin, lo, hi, material| put(translated(origin, lo), translated(origin, hi), material);

    // An elevated reservoir drains onto a lower catchment floor.
    let pool = pool_origin();
    site_box(pool, [0, -m, 0], [8 * m, 4 * m, 8 * m], 0);
    site_box(pool, [0, -m, 0], [8 * m, m / 2, 8 * m], 3);
    site_box(pool, [0, m / 2, 0], [4 * m, m, 8 * m], 3);
    for (lo, hi) in [
        ([0, m, 0], [m / 2, 5 * m / 2, 8 * m]),
        ([0, m, 0], [4 * m, 5 * m / 2, m / 2]),
        ([0, m, 15 * m / 2], [4 * m, 5 * m / 2, 8 * m]),
        ([7 * m / 2, m, 0], [4 * m, 5 * m / 2, 8 * m]),
    ] {
        site_box(pool, lo, hi, 2);
    }

    let log = log_site();
    site_box(log, [-m, 0, -m], [4 * m, 4 * m, 2 * m], 0);
    site_box(log, [-m, -m, -m], [4 * m, 0, 2 * m], 3);
    // Sever the end of the overhanging support to open the log's fall path.
    site_box(log, [m, m, -m], [3 * m / 2, 3 * m / 2, m / 2], 4);
    site_box(log, [m, 0, -m], [3 * m / 2, m, -m / 2], 4);

    // Jittered conifers, with a clearing around the demo sites and a path
    // through the middle. Generate the same trees regardless of tile order.
    for tz in -6..=6 {
        for tx in -6..=6 {
            let random = ((tx as u64).wrapping_mul(0x9e3779b97f4a7c15)
                ^ (tz as u64).wrapping_mul(0xbf58476d1ce4e5b9))
            .rotate_left(19);
            let x = tx * 7 + (random % 5) as i64 - 2;
            let z = tz * 7 + ((random >> 17) % 5) as i64 - 2;
            if (x.abs() < 16 && z.abs() < 16)
                || (x.abs() < 6 && z > 0)
                || x + 4 < x0
                || z + 4 < z0
                || x - 4 >= x0 + tile_edge
                || z - 4 >= z0 + tile_edge
            {
                continue;
            }
            let trunk = anchor(x, z);
            let height = 5 + ((random >> 8) % 4) as i64;
            site_box(
                trunk,
                [-m / 4, -m / 2, -m / 4],
                [m / 4, height * m, m / 4],
                4,
            );

            let step = m / 4;
            for layer in 0..(height - 1) * 4 {
                let radius = (11 - (layer * 9 / ((height - 1) * 4)) - (layer % 5) / 2).max(1);
                for dz in -radius..=radius {
                    let row = radius - dz.abs() / 2;
                    if dz.abs() + row > radius * 3 / 2 {
                        continue;
                    }
                    let y = 2 * m + layer * step;
                    let shade = if (layer + dz + (random % 3) as i64).rem_euclid(4) == 0 {
                        7
                    } else {
                        6
                    };
                    site_box(
                        trunk,
                        [-row * step, y, dz * step],
                        [(row + 1) * step, y + step, (dz + 1) * step],
                        shade,
                    );
                }
            }
        }
    }

    // Lower silhouettes at the clearing edge. Each group is stamped onto
    // the same editable lattice as terrain, including the small fronds.
    for (x, z, scale) in [
        (-6, -5, 3),
        (-7, 2, 2),
        (4, -9, 4),
        (-5, 8, 2),
        (9, -2, 3),
        (-4, 13, 3),
    ] {
        let base = anchor(x, z);
        let s = m / 8;
        for y in -4i64..scale {
            let radius = scale + 2 - (y + 2).abs();
            for dz in -radius..=radius {
                let row = radius - dz.abs() / 2;
                let material = if y >= scale - 2 && (dz + x).rem_euclid(3) != 0 {
                    6
                } else {
                    3
                };
                site_box(
                    base,
                    [-row * s, y * s, dz * s],
                    [(row + 1) * s, (y + 1) * s, (dz + 1) * s],
                    material,
                );
            }
        }

        let fern = translated(anchor(x - 1, z + 1), [0, -m / 4, 0]);
        let twig = m / 16;
        site_box(fern, [0, 0, 0], [twig, 10 * twig, twig], 6);
        for (dx, dz) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, -1), (-1, 1)] {
            for i in 1..7 {
                let point = [dx * i * twig, (7 + i - i * i / 5) * twig, dz * i * twig];
                site_box(
                    fern,
                    point,
                    [point[0] + 2 * twig, point[1] + twig, point[2] + 2 * twig],
                    7,
                );
            }
        }
    }
}
