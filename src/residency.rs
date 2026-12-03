//! Tile residency and deterministic generation; coordinates are signed.
use std::collections::HashMap;
use crate::World;
pub type EditJournal=HashMap<[i64;2],Vec<([i64;3],[i64;3],u16)>>;
pub fn in_window(tile:[i64;2],min:[i64;2],tiles:i64)->bool{
    (0..2).all(|a|tile[a]>=min[a]&&tile[a]<min[a]+tiles)
}
pub fn record_edit(journal:&mut EditJournal,lo:[i64;3],hi:[i64;3],m:u16){
    for z in lo[2].div_euclid(512)..=(hi[2]-1).div_euclid(512){
        for x in lo[0].div_euclid(512)..=(hi[0]-1).div_euclid(512){
            let a=[lo[0].max(x*512),lo[1],lo[2].max(z*512)];
            let b=[hi[0].min((x+1)*512),hi[1],hi[2].min((z+1)*512)];
            journal.entry([x,z]).or_default().push((a,b,m));
        }
    }
}

// Terrain is evaluated in global coordinates, independent of region order.
pub fn terrain_height(x:i64,z:i64)->i64 {crate::terrain::height(x,z)}
fn tree_at(x:i64,z:i64)->bool {crate::terrain::tree_seed(x,z)}
pub fn generate_region(world:&mut World,rx:i64,rz:i64){
    let (ox,oz)=(rx*128,rz*128);
    for z in oz..oz+128 {for x in ox..ox+128 {
        let h=terrain_height(x,z);
        for y in 0..=h {
            let m=if y==h && h<65 {1}else if y>=h-3 && h<65 {2}else{3};
            world.set_cell([x*4,y*4,z*4],2,m);
        }
    }}
    // Include trees rooted outside the region, but write only inside it.
    // Trunks win over foliage, and terrain wins over both.
    for z in oz-2..oz+130 {for x in ox-2..ox+130 {
        if !tree_at(x,z){continue;}
        let h=terrain_height(x,z);
        for dz in -2i64..=2 {for dx in -2i64..=2 {
            let (tx,tz)=(x+dx,z+dz);
            if !(ox..ox+128).contains(&tx)||!(oz..oz+128).contains(&tz){continue;}
            for dy in 5i64..=9 {
                if dx.abs()+dz.abs()+(dy-7).abs()>4 || h+dy<=terrain_height(tx,tz){continue;}
                let p=[tx*4,(h+dy)*4,tz*4];
                if world.get(p)==0 {world.set_cell(p,2,1);}
            }
        }}
        if (ox..ox+128).contains(&x)&&(oz..oz+128).contains(&z){
            for y in h+1..=h+7 {world.set_cell([x*4,y*4,z*4],2,4);}
        }
    }}
}

/// Generate only newly resident tiles; retain the old window until integration.
pub fn generate_incoming(old:[i64;2],old_tiles:i64,next:[i64;2],next_tiles:i64)->World{
    let mut incoming=World::default();
    for z in next[1]..next[1]+next_tiles{for x in next[0]..next[0]+next_tiles{
        if !in_window([x,z],old,old_tiles){generate_region(&mut incoming,x,z);}
    }}
    incoming
}
pub fn replay_incoming(incoming:&mut World,journal:&EditJournal,old:[i64;2],old_tiles:i64,next:[i64;2],next_tiles:i64){
    for z in next[1]..next[1]+next_tiles{for x in next[0]..next[0]+next_tiles{
        if !in_window([x,z],old,old_tiles){
            if let Some(edits)=journal.get(&[x,z]){for &(lo,hi,m) in edits{incoming.fill_box(lo,hi,m);}}
        }
    }}
}
