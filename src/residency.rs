//! Tile residency and deterministic generation; coordinates are signed.
use std::collections::HashMap;
use crate::{Material, World, SUBUNITS};
pub const TILE_METRES: i64 = 128;
pub const TILE_CELLS: i64 = TILE_METRES * SUBUNITS;
pub const HEIGHT_CELLS: i64 = 256 * SUBUNITS;

pub type EditJournal=HashMap<[i64;2],Vec<([i64;3],[i64;3],u16)>>;
pub fn in_window(tile:[i64;2],min:[i64;2],tiles:i64)->bool{
    (0..2).all(|a|tile[a]>=min[a]&&tile[a]<min[a]+tiles)
}
pub fn record_edit(journal:&mut EditJournal,lo:[i64;3],hi:[i64;3],m:u16){
    for z in lo[2].div_euclid(TILE_CELLS)..=(hi[2]-1).div_euclid(TILE_CELLS){
        for x in lo[0].div_euclid(TILE_CELLS)..=(hi[0]-1).div_euclid(TILE_CELLS){
            let a=[lo[0].max(x*TILE_CELLS),lo[1],lo[2].max(z*TILE_CELLS)];
            let b=[hi[0].min((x+1)*TILE_CELLS),hi[1],hi[2].min((z+1)*TILE_CELLS)];
            journal.entry([x,z]).or_default().push((a,b,m));
        }
    }
}

// Terrain is evaluated in global coordinates, independent of region order.
pub fn terrain_height(x:i64,z:i64)->i64 {crate::terrain::height(x,z)}
fn tree_at(x:i64,z:i64)->bool {crate::terrain::tree_seed(x,z)}

const DETAIL_RADIUS: i64 = 32;
const FINE_RADIUS: i64 = 16;

fn surface_step(x: i64, z: i64) -> i64 {
    let inside = |radius: i64| (-radius..radius).contains(&x) && (-radius..radius).contains(&z);
    if inside(4) {
        1
    } else if inside(FINE_RADIUS) {
        SUBUNITS / 4
    } else if inside(DETAIL_RADIUS) {
        SUBUNITS / 2
    } else {
        SUBUNITS
    }
}

// Heights are exclusive upper bounds, in the existing quarter-metre lattice.
fn detail_top(x: i64, z: i64, step: i64, legacy_top: i64) -> i64 {
    let mx = (x as f64 + step as f64 * 0.5) / SUBUNITS as f64;
    let mz = (z as f64 + step as f64 * 0.5) / SUBUNITS as f64;
    let blend = ((DETAIL_RADIUS as f64 - mx.abs().max(mz.abs()) - 1.0) / 4.0).clamp(0.0, 1.0);
    let surface = crate::terrain::surface_height(mx, mz)
        + crate::terrain::surface_variation(mx, mz)
        + 1.0;
    let height = legacy_top as f64 + blend * (surface * SUBUNITS as f64 - legacy_top as f64);
    (height / step as f64).round() as i64 * step
}

fn surface_material(y: i64, top: i64, grassy: bool) -> Material {
    if y >= top {
        0
    } else if grassy && y >= top - SUBUNITS {
        1
    } else if grassy && y >= top - 4 * SUBUNITS {
        2
    } else {
        3
    }
}

fn refine_surface(world: &mut World, x: i64, z: i64, h: i64, step: i64) {
    let legacy_top = (h + 1) * SUBUNITS;
    let level = step.trailing_zeros();
    let grassy = h < 65;
    for dz in (0..SUBUNITS).step_by(step as usize) {
        for dx in (0..SUBUNITS).step_by(step as usize) {
            let px = x * SUBUNITS + dx;
            let pz = z * SUBUNITS + dz;
            let top = detail_top(px, pz, step, legacy_top);
            // Below the two surface layers, both representations are solid stone.
            let start = legacy_top.min(top) - 4 * SUBUNITS;
            for y in (start..legacy_top.max(top)).step_by(step as usize) {
                let material = surface_material(y, top, grassy);
                if material != surface_material(y, legacy_top, grassy) {
                    world.set_cell([px, y, pz], level, material);
                }
            }
        }
    }
}

pub fn generate_region(world:&mut World,rx:i64,rz:i64){
    let (ox,oz)=(rx*TILE_METRES,rz*TILE_METRES);
    for z in oz..oz+TILE_METRES {for x in ox..ox+TILE_METRES {
        let h=terrain_height(x,z);
        for y in 0..=h {
            let m=if y==h && h<65 {1}else if y>=h-3 && h<65 {2}else{3};
            world.set_cell([x*SUBUNITS,y*SUBUNITS,z*SUBUNITS],SUBUNITS.trailing_zeros(),m);
        }
        let step = surface_step(x, z);
        if step < SUBUNITS {
            refine_surface(world, x, z, h, step);
        }
    }}
    // Include trees rooted outside the region, but write only inside it.
    // Trunks win over foliage, and terrain wins over both.
    for z in oz-2..oz+TILE_METRES+2 {for x in ox-2..ox+TILE_METRES+2 {
        if !tree_at(x,z) || crate::forest::has_authored_trees(x,z){continue;}
        let h=terrain_height(x,z);
        for dz in -2i64..=2 {for dx in -2i64..=2 {
            let (tx,tz)=(x+dx,z+dz);
            if !(ox..ox+TILE_METRES).contains(&tx)||!(oz..oz+TILE_METRES).contains(&tz){continue;}
            for dy in 5i64..=9 {
                if dx.abs()+dz.abs()+(dy-7).abs()>4 || h+dy<=terrain_height(tx,tz){continue;}
                let p=[tx*SUBUNITS,(h+dy)*SUBUNITS,tz*SUBUNITS];
                if world.get(p)==0 {world.set_cell(p,SUBUNITS.trailing_zeros(),1);}
            }
        }}
        if (ox..ox+TILE_METRES).contains(&x)&&(oz..oz+TILE_METRES).contains(&z){
            let step = surface_step(x, z);
            if step < SUBUNITS {
                let trunk_base = (h + 1) * SUBUNITS;
                for dz in (0..SUBUNITS).step_by(step as usize) {
                    for dx in (0..SUBUNITS).step_by(step as usize) {
                        let px = x * SUBUNITS + dx;
                        let pz = z * SUBUNITS + dz;
                        let top = detail_top(px, pz, step, trunk_base);
                        for y in (top..trunk_base + 7 * SUBUNITS).step_by(step as usize) {
                            world.set_cell([px, y, pz], step.trailing_zeros(), 4);
                        }
                    }
                }
            } else {
                for y in h+1..=h+7 {world.set_cell([x*SUBUNITS,y*SUBUNITS,z*SUBUNITS],SUBUNITS.trailing_zeros(),4);}
            }
        }
    }}
    crate::forest::populate(world, [ox, oz], TILE_METRES);
}

/// Generate only newly resident tiles; retain the old window until integration.
pub fn generate_incoming(old:[i64;2],old_tiles:i64,next:[i64;2],next_tiles:i64)->World{
    let mut incoming=World::default();
    for z in next[1]..next[1]+next_tiles{for x in next[0]..next[0]+next_tiles{
        if !in_window([x,z],old,old_tiles){crate::ravine::generate(&mut incoming,x,z);}
    }}
    incoming
}
/// Apply accepted edits after generating a tile, preserving journal order.
pub fn replay_region(world: &mut World, journal: &EditJournal, tile: [i64; 2]) {
    if let Some(edits) = journal.get(&tile) {
        for &(lo, hi, material) in edits {
            world.fill_box(lo, hi, material);
        }
    }
}

pub fn replay_incoming(incoming:&mut World,journal:&EditJournal,old:[i64;2],old_tiles:i64,next:[i64;2],next_tiles:i64){
    for z in next[1]..next[1]+next_tiles{for x in next[0]..next[0]+next_tiles{
        if !in_window([x,z],old,old_tiles){
            replay_region(incoming, journal, [x, z]);
        }
    }}
}

#[cfg(test)]
mod detail_tests {
    use super::*;

    #[test]
    fn detail_plot_generates_submetre_surfaces_and_replays_signed_boundary_edits() {
        let mut world = World::default();
        generate_region(&mut world, -1, 0);
        generate_region(&mut world, 0, 0);

        for (metres, step) in [(0..4, 1), (4..15, 4), (16..27, 8)] {
            let tops: Vec<_> = metres
                .flat_map(|z| (0..3).map(move |x| (x * SUBUNITS, z * SUBUNITS)))
                .map(|(x, z)| (0..HEIGHT_CELLS).rev().find(|&y| world.get([x, y, z]) != 0).unwrap() + 1)
                .collect();
            assert!(tops.iter().all(|top| top % step == 0));
            assert!(tops.iter().any(|top| top % (2 * step) != 0));
        }

        for z in [31, 32] {
            let top = (terrain_height(0, z) + 1) * SUBUNITS;
            for dx in 0..SUBUNITS {
                assert_ne!(world.get([dx, top - 1, z * SUBUNITS]), 0);
                assert_eq!(world.get([dx, top, z * SUBUNITS]), 0);
            }
        }

        let mut journal = EditJournal::new();
        record_edit(&mut journal, [-1, 4, 0], [1, 5, 1], 0);
        record_edit(&mut journal, [-1, 5, 0], [1, 6, 1], 5);
        replay_incoming(&mut world, &journal, [4, 4], 2, [-1, 0], 2);
        for x in [-1, 0] {
            assert_eq!(world.get([x, 4, 0]), 0);
            assert_eq!(world.get([x, 5, 0]), 5);
            assert_eq!(world.get([x, 4, 1]), 3);
        }
    }
}
