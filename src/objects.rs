//! Independent CPU voxel objects. Positions in metres, rigid poses, local samples.
use glam::{DVec3,DQuat};
use crate::{AIR,Material,Position,attributes::Attributes,material::MaterialRegistry,volume::{DenseVolume,Frame,ReadVolume,VolumeError}};

#[derive(Debug,Clone,Copy,PartialEq,Eq)]
pub enum ObjectError{InvalidPose,InvalidFrame,UnknownMaterial(Material),Volume(VolumeError)}
impl From<VolumeError> for ObjectError{fn from(e:VolumeError)->Self{Self::Volume(e)}}
#[derive(Debug,Clone,Copy)]
pub struct Pose{translation:DVec3,rotation:DQuat}
impl Pose{
    pub fn new(translation:DVec3,rotation:DQuat)->Result<Self,ObjectError>{
        let n=rotation.length_squared();
        if !translation.is_finite()||!rotation.is_finite()||!n.is_finite()||n<1e-20{return Err(ObjectError::InvalidPose);}
        Ok(Self{translation,rotation:rotation.normalize()})
    }
    pub fn rotation(self)->DQuat{self.rotation}
    pub fn point_to_world(self,p:DVec3)->DVec3{self.translation+self.rotation*p}
    pub fn point_to_local(self,p:DVec3)->DVec3{self.rotation.conjugate()*(p-self.translation)}
    pub fn direction_to_local(self,d:DVec3)->DVec3{self.rotation.conjugate()*d}
}
#[derive(Debug,Clone,Copy)]
pub struct Aabb{pub min:DVec3,pub max:DVec3}
#[derive(Debug,Clone,Copy)]
pub struct ObjectHit{pub cell:Position,pub material:Material,pub distance_m:f64,pub position:DVec3}
#[derive(Debug,Clone,Copy)]
pub struct Mass{pub kg:f64,pub centre_local:DVec3}
pub struct VoxelObject{ id:u64,pose:Pose,volume:DenseVolume,attributes:Attributes }
impl VoxelObject{
    pub fn new(id:u64,pose:Pose,volume:DenseVolume,attribute_budget:usize)->Result<Self,ObjectError>{
        let desc=volume.descriptor();
        if desc.frame!=Frame::Local(id){return Err(ObjectError::InvalidFrame);}
        // f64 integer coordinates must remain exactly representable for reference rays.
        if desc.bounds.lo().into_iter().chain(desc.bounds.hi()).any(|v|v.unsigned_abs()> (1u64<<50)){return Err(ObjectError::InvalidFrame);}
        Ok(Self{id,pose,volume,attributes:Attributes::new(desc,attribute_budget)})
    }
    pub fn id(&self)->u64{self.id}
    pub fn pose(&self)->Pose{self.pose}
    pub fn set_pose(&mut self,p:Pose){self.pose=p;}
    pub fn volume(&self)->&DenseVolume{&self.volume}
    pub fn attributes(&self)->&Attributes{&self.attributes}
    pub fn attributes_mut(&mut self)->&mut Attributes{&mut self.attributes}
    pub fn set(&mut self,p:Position,m:Material)->Result<(),ObjectError>{
        self.volume.set(p,m)?;
        if m==AIR{self.attributes.clear_sample(p)?;}
        Ok(())
    }
    pub fn world_bounds(&self)->Aabb{
        let d=self.volume.descriptor();
        let lo=d.bounds.lo();let hi=d.bounds.hi();
        let mut min=DVec3::splat(f64::INFINITY);let mut max=-min;
        for i in 0..8{
            let p=DVec3::from_array(std::array::from_fn(|a|if i&(1<<a)==0{lo[a] as f64}else{hi[a] as f64}))*d.pitch.metres();
            let p=self.pose.point_to_world(p);min=min.min(p);max=max.max(p);
        }
        Aabb{min,max}
    }
    pub fn mass(&self,registry:&MaterialRegistry)->Result<Option<Mass>,ObjectError>{
        let d=self.volume.descriptor();let pitch=d.pitch.metres();
        let mut kg=0.0;let mut moment=DVec3::ZERO;
        for p in d.bounds.positions(){
            let m=self.volume.sample(p).expect("in bounds");
            if m==AIR{continue;}
            let mass=f64::from(registry.get(m).ok_or(ObjectError::UnknownMaterial(m))?.density_kg_m3)*pitch.powi(3);
            kg+=mass;moment+=(DVec3::from_array(p.map(|v|v as f64))+DVec3::splat(0.5))*pitch*mass;
        }
        Ok((kg>0.0).then(||Mass{kg,centre_local:moment/kg}))
    }
    /// Reference DDA, including exact parallel slabs and simultaneous crossings.
    pub fn raycast(&self,origin:DVec3,direction:DVec3,reach_m:f64)->Option<ObjectHit>{
        if !origin.is_finite()||!direction.is_finite()||!reach_m.is_finite()||reach_m<=0.0{return None;}
        let length=direction.length();
        if !length.is_finite()||length==0.0{return None;}
        let dir=direction/length;
        let desc=self.volume.descriptor();let pitch=desc.pitch.metres();
        let o=self.pose.point_to_local(origin)/pitch;
        let d=self.pose.direction_to_local(dir)/pitch;
        if !o.is_finite()||!d.is_finite(){return None;}
        let lo=desc.bounds.lo();let hi=desc.bounds.hi();
        let mut enter=0.0f64;let mut exit=reach_m;
        for a in 0..3{
            if d[a].abs()<1e-12{
                if o[a]<lo[a] as f64||o[a]>=hi[a] as f64{return None;}
            }else{
                let t0=(lo[a] as f64-o[a])/d[a];let t1=(hi[a] as f64-o[a])/d[a];
                enter=enter.max(t0.min(t1));exit=exit.min(t0.max(t1));
            }
        }
        if exit<=enter{return None;}
        let start=o+d*enter;
        let mut p:Position=std::array::from_fn(|a|{
            let v=if d[a]< -1e-12{start[a].ceil() as i64-1}else{start[a].floor() as i64};
            v.clamp(lo[a],hi[a]-1)
        });
        let mut next=[f64::INFINITY;3];let mut delta=next;let mut step=[0i64;3];
        for a in 0..3{
            if d[a].abs()>=1e-12{
                step[a]=if d[a]>0.0{1}else{-1};
                next[a]=((p[a]+if step[a]>0 {1}else{0}) as f64-o[a])/d[a];
                delta[a]=1.0/d[a].abs();
            }
        }
        let mut t=enter;
        let max_steps=desc.bounds.dimensions().ok()?.into_iter().try_fold(3usize,|n,v|n.checked_add(v))?;
        for _ in 0..max_steps{
            let m=self.volume.sample(p)?;
            if m!=AIR{return Some(ObjectHit{cell:p,material:m,distance_m:t,position:origin+dir*t});}
            let crossing=next[0].min(next[1]).min(next[2]);
            if crossing>=exit||!crossing.is_finite(){break;}
            for a in 0..3{if next[a]<=crossing+1e-10{p[a]+=step[a];next[a]+=delta[a];}}
            t=crossing.max(t);
        }
        None
    }
}
#[cfg(test)]
mod tests{
    use super::*;
    use crate::volume::{Bounds,Descriptor,Pitch};
    fn object()->VoxelObject{
        let d=Descriptor{bounds:Bounds::new([0;3],[4;3]).unwrap(),pitch:Pitch::new(4).unwrap(),frame:Frame::Local(7)};
        let v=DenseVolume::new(d,128).unwrap();
        VoxelObject::new(7,Pose::new(DVec3::new(10.0,2.0,-5.0),DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2)).unwrap(),v,1024).unwrap()
    }
    #[test] fn rotated_pick_and_bounds(){
        let mut o=object();o.set([1,1,1],3).unwrap();
        let local=DVec3::new(-1.0,0.375,0.375);
        let origin=o.pose().point_to_world(local);
        let direction=o.pose().point_to_world(local+DVec3::X)-origin;
        let h=o.raycast(origin,direction,3.0).unwrap();
        assert_eq!(h.cell,[1;3]);assert!((h.distance_m-1.25).abs()<1e-9);
        assert!(o.raycast(origin,direction,1.0).is_none());
        let b=o.world_bounds();assert!((b.min-DVec3::new(10.0,2.0,-6.0)).length()<1e-9);
        assert!((b.max-DVec3::new(11.0,3.0,-5.0)).length()<1e-9);
    }
    #[test] fn mass_and_removal(){
        let mut o=object();let r=MaterialRegistry::sandbox();
        assert!(o.mass(&r).unwrap().is_none());
        o.set([0;3],3).unwrap();
        let m=o.mass(&r).unwrap().unwrap();
        assert!((m.kg-40.625).abs()<1e-9);
        assert_eq!(m.centre_local,DVec3::splat(0.125));
        o.attributes_mut().enable_color().unwrap();
        o.attributes_mut().color_mut().unwrap().set([0;3],[255;4]).unwrap();
        o.set([0;3],AIR).unwrap();
        assert_eq!(o.attributes().color().unwrap().get([0;3]),Some([0;4]));
        o.set([0;3],999).unwrap();
        assert!(matches!(o.mass(&r),Err(ObjectError::UnknownMaterial(999))));
    }
}
