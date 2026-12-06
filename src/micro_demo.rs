//! A deliberately bounded independent voxel asset, not terrain storage.
use crate::{objects::{Pose,VoxelObject},volume::{Bounds,DenseVolume,Descriptor,Frame,Pitch,ReadVolume},AIR};
use glam::{DVec3,DQuat};
pub const EDGE:usize=64;
pub fn exhibit(position:DVec3)->VoxelObject{crystal(1,position,64)}
/// A one-metre asset at a selected power-of-two resolution.
pub fn crystal(id:u64,position:DVec3,edge:usize)->VoxelObject{
    assert!([32,64,128,256].contains(&edge));
    let desc=Descriptor{bounds:Bounds::new([0;3],[edge as i64;3]).unwrap(),pitch:Pitch::new(edge as u32).unwrap(),frame:Frame::Local(id)};
    let volume=DenseVolume::new(desc,edge.pow(3)*2).unwrap();
    let pose=Pose::new(position,DQuat::from_rotation_y(0.45)).unwrap();
    let mut obj=VoxelObject::new(id,pose,volume,edge.pow(3)*4).unwrap();
    obj.attributes_mut().enable_color().unwrap();
    for p in desc.bounds.positions(){
        let [x,y,z]=p.map(|v|(v as f64+0.5)*64.0/edge as f64);
        let dx=x-32.0;let dz=z-32.0;
        let radius=(dx*dx+dz*dz).sqrt();
        let base=y<9.0&&radius<27.0-0.35*y;
        let mut crystal=false;
        for (cx,cz,h,w) in [(32.0,32.0,61.0,11.0),(17.0,25.0,40.0,7.0),(46.0,37.0,46.0,8.0),(28.0,48.0,29.0,6.0)]{
            let yy=y-7.0;
            let taper=((h-y)/10.0).clamp(0.0,1.0);
            let a=(x-cx-(yy*0.08)).abs();let b=(z-cz+(yy*0.035)).abs();
            if yy>=0.0&&y<h&&a.max(b)<w*taper&&(a+b)<1.55*w*taper{crystal=true;}
        }
        if !base&&!crystal{continue;}
        obj.set(p,3).unwrap();
        let noise=((p[0]*73+p[1]*151+p[2]*197).rem_euclid(23)) as u8;
        let color=if crystal{if id==2{[190+noise,78+noise+(y as u8)/2,35+noise,255]}else if id==3{[105+noise,40+noise,190+noise,255]}else{[35+noise,115+noise+(y as u8)/2,190+noise,255]}}else{[72+noise,62+noise,58+noise,255]};
        obj.attributes_mut().color_mut().unwrap().set(p,color).unwrap();
    }
    obj
}
/// X-major index for the zero-based cubic demonstration volumes.
pub fn sample_index(edge:usize,p:[i64;3])->Option<usize>{
    if ![32,64,128,256].contains(&edge)||p.iter().any(|&v|v<0||v>=edge as i64){return None;}
    let [x,y,z]=p.map(|v|v as usize);
    Some(x+edge*(y+edge*z))
}
/// One u32 per sample: RGB8 plus occupancy in the high byte.
pub fn packed(obj:&VoxelObject)->Vec<u32>{
    let desc=obj.volume().descriptor();
    let color=obj.attributes().color().expect("demo color channel");
    desc.bounds.positions().map(|p|{
        if obj.volume().sample(p)==Some(AIR){0}else{
            let [r,g,b,_]=color.get(p).unwrap();
            u32::from_le_bytes([r,g,b,255])
        }
    }).collect()
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test] fn variable_resolution_and_edit_address(){
        let o=crystal(2,DVec3::ZERO,32);
        let data=packed(&o);
        assert_eq!(data.len(),32usize.pow(3));
        assert_eq!(sample_index(32,[31;3]),Some(data.len()-1));
        assert_eq!(sample_index(128,[127;3]),Some(128usize.pow(3)-1));
        assert_eq!(sample_index(32,[-1,0,0]),None);
        for p in o.volume().descriptor().bounds.positions(){
            assert_eq!(data[sample_index(32,p).unwrap()]!=0,o.volume().sample(p)!=Some(AIR));
        }
    }
    #[test] fn asset_payload_and_occupancy(){
        let o=exhibit(DVec3::ZERO);let data=packed(&o);
        assert_eq!(data.len(),EDGE.pow(3));
        assert_eq!(data[0],0);
        assert!(data.iter().filter(|&&v|v!=0).count()>1000);
        assert!(data.iter().all(|&v|v==0||v>>24==255));
    }
}
