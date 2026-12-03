//! Natural asset prototypes. All use one shared authored pitch; bounds vary.
use crate::{objects::{Pose,VoxelObject},volume::{Bounds,DenseVolume,Descriptor,Frame,Pitch,ReadVolume},Material,Position};
use glam::{DVec3,DQuat};
pub const PITCH:usize=64;
#[derive(Clone,Copy,Debug)]
pub enum Natural{Tree,Rock,Fern}
impl Natural{
    pub fn edge(self)->usize{match self{Self::Tree=>256,Self::Rock|Self::Fern=>64}}
}
fn hash(p:Position,seed:u64)->u64{
    let mut h=seed;
    for v in p{h^=(v as u64).wrapping_add(0x9e3779b97f4a7c15);h=h.rotate_left(23).wrapping_mul(0xbf58476d1ce4e5b9);}
    h^=h>>30;h=h.wrapping_mul(0xbf58476d1ce4e5b9);h^=h>>27;h=h.wrapping_mul(0x94d049bb133111eb);h^(h>>31)
}
fn paint(o:&mut VoxelObject,p:Position,m:Material,c:[u8;3]){
    o.set(p,m).unwrap();
    o.attributes_mut().color_mut().unwrap().set(p,[c[0],c[1],c[2],255]).unwrap();
}
fn shade(c:[u8;3],p:Position,seed:u64)->[u8;3]{
    let d=(hash(p,seed)%31) as i16-15;
    c.map(|v|(i16::from(v)+d).clamp(0,255) as u8)
}
fn each_box(o:&mut VoxelObject,lo:DVec3,hi:DVec3,mut f:impl FnMut(&mut VoxelObject,Position,DVec3)){
    let bounds=o.volume().descriptor().bounds;
    let l=lo.floor().to_array().map(|v|v as i64);let h=hi.ceil().to_array().map(|v|v as i64);
    let a=bounds.lo();let b=bounds.hi();
    for z in l[2].max(a[2])..h[2].min(b[2]){for y in l[1].max(a[1])..h[1].min(b[1]){for x in l[0].max(a[0])..h[0].min(b[0]){
        let p=[x,y,z];f(o,p,DVec3::new(x as f64+0.5,y as f64+0.5,z as f64+0.5));
    }}}
}
fn capsule(o:&mut VoxelObject,a:DVec3,b:DVec3,r0:f64,r1:f64,m:Material,color:[u8;3],seed:u64){
    let radius=DVec3::splat(r0.max(r1)+1.0);let ab=b-a;
    each_box(o,a.min(b)-radius,a.max(b)+radius,|o,p,q|{
        let t=((q-a).dot(ab)/ab.length_squared()).clamp(0.0,1.0);
        let r=r0+(r1-r0)*t;
        if (q-a-ab*t).length_squared()<r*r{paint(o,p,m,shade(color,p,seed));}
    });
}
fn canopy(o:&mut VoxelObject,c:DVec3,r:DVec3,seed:u64){
    each_box(o,c-r,c+r,|o,p,q|{
        if o.volume().sample(p)!=Some(0){return;}
        let d=((q-c)/r).length_squared();
        let coarse=p.map(|v|v.div_euclid(5));
        let jagged=(hash(coarse,seed)%100) as f64/100.0;
        if d<0.70+0.30*jagged && hash(p,seed^7)%100<76{
            let color=if jagged>0.6{[70,126,37]}else{[44,100,28]};
            paint(o,p,1,shade(color,p,seed));
        }
    });
}
fn tree(o:&mut VoxelObject,seed:u64){
    let v=|x,y,z|DVec3::new(x,y,z);
    let base=v(128.0,0.0,128.0);let mid=v(126.0,94.0,130.0);let top=v(134.0,202.0,124.0);
    capsule(o,base,mid,10.0,7.0,4,[99,68,39],seed);
    capsule(o,mid,top,7.0,2.0,4,[99,68,39],seed);
    for i in 0..6{
        let angle=i as f64*2.39996323+(seed%31) as f64*0.03;
        let radial=v(angle.cos(),0.0,angle.sin());
        let start=mid.lerp(top,0.12+i as f64*0.12);
        let end=start+radial*(54.0-i as f64*3.0)+v(0.0,32.0,0.0);
        capsule(o,start,end,4.5,1.7,4,[104,73,42],seed+i);
        for j in [-1.0,1.0]{
            let twig=end+v(-radial.z,0.0,radial.x)*(j*18.0)+v(0.0,12.0,0.0);
            capsule(o,start.lerp(end,0.65),twig,2.5,0.9,4,[108,78,43],seed+i);
            canopy(o,twig,v(27.0,23.0,27.0),seed+i*13+(j>0.0) as u64);
        }
        canopy(o,end+v(0.0,15.0,0.0),v(31.0,29.0,31.0),seed+i*11);
    }
    canopy(o,top+v(0.0,16.0,0.0),v(36.0,29.0,36.0),seed^99);
}
fn rock(o:&mut VoxelObject,seed:u64){
    let c=DVec3::new(32.0,18.0,32.0);let r=DVec3::new(29.0,24.0,25.0);
    each_box(o,DVec3::ZERO,DVec3::splat(64.0),|o,p,q|{
        let d=((q-c)/r).length_squared();
        let coarse=p.map(|v|v.div_euclid(6));
        let n=(hash(coarse,seed)%100) as f64/100.0;
        if d<0.84+0.22*n{
            let moss=q.y>20.0 && n>0.46 && d>0.45;
            paint(o,p,if moss{1}else{3},shade(if moss{[75,105,42]}else{[108,112,118]},p,seed));
        }
    });
}
fn fern(o:&mut VoxelObject,seed:u64){
    let base=DVec3::new(32.0,1.0,32.0);
    for i in 0..7{
        let angle=i as f64*std::f64::consts::TAU/7.0;
        let radial=DVec3::new(angle.cos(),0.0,angle.sin());
        let side=DVec3::new(-radial.z,0.0,radial.x);
        let curve=|t:f64|base+radial*(27.0*t)+DVec3::Y*(46.0*t-25.0*t*t);
        for k in 0..12{
            let t=k as f64/12.0;
            capsule(o,curve(t),curve(t+1.0/12.0),1.2,0.8,1,[91,137,44],seed+i);
            if k>1{
                for sign in [-1.0,1.0]{
                    let tip=curve(t)+side*(sign*(7.0*(1.0-t)+2.0))+radial*3.0;
                    capsule(o,curve(t),tip,1.55,0.55,1,[59,132,37],seed+i);
                }
            }
        }
    }
}
pub fn generate(kind:Natural,id:u64,origin:DVec3,seed:u64)->VoxelObject{
    let edge=kind.edge();
    let d=Descriptor{bounds:Bounds::new([0;3],[edge as i64;3]).unwrap(),pitch:Pitch::new(PITCH as u32).unwrap(),frame:Frame::Local(id)};
    let mut o=VoxelObject::new(id,Pose::new(origin,DQuat::IDENTITY).unwrap(),DenseVolume::new(d,edge.pow(3)*2).unwrap(),edge.pow(3)*4).unwrap();
    o.attributes_mut().enable_color().unwrap();
    match kind{Natural::Tree=>tree(&mut o,seed),Natural::Rock=>rock(&mut o,seed),Natural::Fern=>fern(&mut o,seed)}
    o
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test]fn tree_has_trunk_canopy_and_real_physical_extent(){
        let tree=generate(Natural::Tree,4,DVec3::ZERO,42);
        let desc=tree.volume().descriptor();
        assert_eq!(desc.bounds.dimensions().unwrap(),[256;3]);
        assert_eq!(desc.pitch.samples_per_metre(),64);
        assert_eq!(tree.volume().sample([128,0,128]),Some(4));
        let bounds=tree.world_bounds();
        assert_eq!(bounds.max-bounds.min,DVec3::splat(4.0));
        let wood=tree.volume().samples().iter().filter(|&&m|m==4).count();
        let leaves=tree.volume().samples().iter().filter(|&&m|m==1).count();
        assert!(wood>1000&&leaves>10000);
        let hit=tree.raycast(DVec3::new(-1.0,0.5,2.0),DVec3::X,6.0).unwrap();
        assert_eq!(hit.material,4);
    }
    #[test]fn natural_assets_share_pitch_and_are_deterministic(){
        for kind in [Natural::Rock,Natural::Fern]{
            let a=generate(kind,4,DVec3::ZERO,42);
            let b=generate(kind,4,DVec3::ZERO,42);
            assert_eq!(a.volume().descriptor().pitch.samples_per_metre(),64);
            assert_eq!(a.volume().samples(),b.volume().samples());
            let packed=crate::micro_demo::packed(&a);
            assert_eq!(packed,crate::micro_demo::packed(&b));
            assert!(packed.iter().filter(|&&v|v!=0).count()>100);
            assert!(packed.iter().any(|&v|v==0));
            let cache=crate::micro_tree::MicroTree::build(kind.edge(),&packed);
            assert!(cache.words().len()<packed.len());
        }
        assert_eq!(Natural::Tree.edge()/PITCH,4);
    }
}
