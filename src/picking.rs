use gigavox::{World,Position,AIR};
use gigavox::residency::{HEIGHT_CELLS, TILE_CELLS};
use glam::Vec3;

pub struct Hit { pub cell:Position, pub previous:Option<Position> }
pub fn inside_window(p:Position,min:[i64;2],tiles:i64)->bool { (min[0]*TILE_CELLS..(min[0]+tiles)*TILE_CELLS).contains(&p[0]) && (0..HEIGHT_CELLS).contains(&p[1]) && (min[1]*TILE_CELLS..(min[1]+tiles)*TILE_CELLS).contains(&p[2]) }

/// Reference traversal for the bounded viewer grid, including entry from outside.
#[cfg(test)]
pub fn pick(world:&World,origin:Vec3,dir:Vec3,reach:f32)->Option<Hit>{pick_window(world,origin,dir,reach,[-1,-1],4)}
pub fn pick_window(world:&World,origin:Vec3,dir:Vec3,reach:f32,window:[i64;2],tiles:i64)->Option<Hit> {
    if !origin.is_finite() || !dir.is_finite() || dir.length_squared()==0.0 || !reach.is_finite() || reach<0.0 {return None;}
    let mut d=dir.normalize();
    // Match shader's treatment of almost-parallel directions.
    for a in 0..3 {if d[a].abs()<0.000001 {d[a]=if d[a]>=0.0 {0.000001}else{-0.000001};}}
    let inv=1.0/d;
    let min=Vec3::new(window[0] as f32*TILE_CELLS as f32,0.0,window[1] as f32*TILE_CELLS as f32);
    let max=min+Vec3::new(tiles as f32*TILE_CELLS as f32,HEIGHT_CELLS as f32,tiles as f32*TILE_CELLS as f32);
    let t0=(min-origin)*inv;
    let t1=(max-origin)*inv;
    let lo=t0.min(t1);
    let entry=lo.max_element();
    let enter=entry.max(0.0);
    let exit=t0.max(t1).min_element().min(reach);
    if exit<=enter {return None;}
    let mut start=origin+d*enter;
    if entry>=0.0 {
        let mut axis=0;
        if lo[1]>lo[axis] {axis=1;}
        if lo[2]>lo[axis] {axis=2;}
        start[axis]=if d[axis]>0.0 {min[axis]}else{max[axis]};
    }
    let mut p=[0i64;3];
    for a in 0..3 {
        p[a]=if d[a]>0.0 {start[a].floor() as i64}else{start[a].ceil() as i64-1};
        if entry>=0.0 {p[a]=p[a].clamp(min[a] as i64,max[a] as i64-1);}
    }
    let step=d.signum().as_i64vec3().to_array();
    let mut side=[0.0;3];
    for a in 0..3 {side[a]=(p[a] as f32+if step[a]>0 {1.0}else{0.0}-start[a])*inv[a];}
    let mut previous=None;
    for _ in 0..(2 * tiles * TILE_CELLS + HEIGHT_CELLS + 3) {
        if !inside_window(p,window,tiles) {break;}
        if world.get(p)!=AIR {return Some(Hit{cell:p,previous});}
        previous=Some(p);
        let mut axis=0;
        if side[1]<side[axis] {axis=1;}
        if side[2]<side[axis] {axis=2;}
        if enter+side[axis]>exit {break;}
        p[axis]+=step[axis];
        side[axis]+=inv[axis].abs();
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn enters_and_picks_adjacent() {
        let mut w=World::default();w.set([5,5,5],1);
        let hit=pick(&w,Vec3::new(-2.0,5.5,5.5),Vec3::X,20.0).unwrap();
        assert_eq!(hit.cell,[5,5,5]);assert_eq!(hit.previous,Some([4,5,5]));
        assert!(pick(&w,Vec3::new(-2.0,5.5,5.5),Vec3::X,4.0).is_none());
    }
    #[test] fn all_outer_faces_and_outward_ray() {
        let mut w=World::default();
        for a in 0..3 {
            for high in [false,true] {
                let mut pos=[10;3];let low=if a==1 {0}else{-TILE_CELLS};let high_edge=if a==1 {HEIGHT_CELLS}else{3*TILE_CELLS};
                pos[a]=if high {high_edge-1}else{low};
                w.set(pos,3);
                let mut origin=Vec3::splat(10.5);
                origin[a]=if high {high_edge as f32+44.0}else{low as f32-40.0};
                let mut dir=Vec3::ZERO;dir[a]=if high {-1.0}else{1.0};
                assert_eq!(pick(&w,origin,dir,100.0).unwrap().cell,pos);
                assert!(pick(&w,origin,-dir,100.0).is_none());
            }
        }
    }
    #[test] fn expanded_window_far_face(){
        let mut w=World::default();w.set([8*TILE_CELLS-1,10,100],3);
        let h=pick_window(&w,Vec3::new((8*TILE_CELLS+4) as f32,10.5,100.5),-Vec3::X,20.0,[0,0],8).unwrap();
        assert_eq!(h.cell,[8*TILE_CELLS-1,10,100]);
    }
    #[test] fn grazing_high_face() {
        let mut w=World::default();w.set([3*TILE_CELLS-1,10,100],3);
        let origin=Vec3::new((3*TILE_CELLS) as f32+0.01,10.5,0.5);
        let d=Vec3::new(-0.0001,0.0,1.0);
        assert_eq!(pick(&w,origin,d,120.0).unwrap().cell,[3*TILE_CELLS-1,10,100]);
    }
    #[test] fn negative_direction_and_inside() {
        let mut w=World::default();w.set([5,5,5],1);
        let hit=pick(&w,Vec3::new(9.5,5.5,5.5),-Vec3::X,20.0).unwrap();
        assert_eq!(hit.previous,Some([6,5,5]));
        assert_eq!(pick(&w,Vec3::splat(5.5),Vec3::X,20.0).unwrap().previous,None);
    }
}
