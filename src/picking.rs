use gigavox::{World,Position,AIR};
use glam::Vec3;

pub struct Hit { pub cell:Position, pub previous:Option<Position> }
pub fn inside(p:Position)->bool { p.iter().all(|&v|(0..256).contains(&v)) }

/// Reference traversal for the bounded viewer grid, including entry from outside.
pub fn pick(world:&World,origin:Vec3,dir:Vec3,reach:f32)->Option<Hit> {
    if !origin.is_finite() || !dir.is_finite() || dir.length_squared()==0.0 || !reach.is_finite() || reach<0.0 {return None;}
    let mut d=dir.normalize();
    // Match shader's treatment of almost-parallel directions.
    for a in 0..3 {if d[a].abs()<0.000001 {d[a]=if d[a]>=0.0 {0.000001}else{-0.000001};}}
    let inv=1.0/d;
    let t0=-origin*inv;
    let t1=(Vec3::splat(256.0)-origin)*inv;
    let enter=t0.min(t1).max_element().max(0.0);
    let exit=t0.max(t1).min_element().min(reach);
    if exit<enter {return None;}
    let start=origin+d*(enter+0.0001);
    let mut p=start.floor().as_i64vec3().to_array();
    let step=d.signum().as_i64vec3().to_array();
    let mut side=[0.0;3];
    for a in 0..3 {side[a]=(p[a] as f32+if step[a]>0 {1.0}else{0.0}-start[a])*inv[a];}
    let mut previous=None;
    for _ in 0..800 {
        if !inside(p) {break;}
        if world.get(p)!=AIR {return Some(Hit{cell:p,previous});}
        previous=Some(p);
        let mut axis=0;
        if side[1]<side[axis] {axis=1;}
        if side[2]<side[axis] {axis=2;}
        if enter+0.0001+side[axis]>exit {break;}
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
    #[test] fn negative_direction_and_inside() {
        let mut w=World::default();w.set([5,5,5],1);
        let hit=pick(&w,Vec3::new(9.5,5.5,5.5),-Vec3::X,20.0).unwrap();
        assert_eq!(hit.previous,Some([6,5,5]));
        assert_eq!(pick(&w,Vec3::splat(5.5),Vec3::X,20.0).unwrap().previous,None);
    }
}
