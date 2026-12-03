//! Optional typed channels on the same lattice as a dense material volume.
use crate::{Position,volume::{Descriptor,VolumeError}};
use std::mem::size_of;

pub struct Channel<T> { desc:Descriptor, dims:[usize;3], values:Vec<T> }
impl<T:Copy> Channel<T> {
    pub fn new(desc:Descriptor,default:T,budget:usize)->Result<Self,VolumeError>{
        let dims=desc.bounds.dimensions()?;
        let n=desc.bounds.sample_count()?;
        if n.checked_mul(size_of::<T>()).ok_or(VolumeError::SizeOverflow)?>budget{return Err(VolumeError::BudgetExceeded);}
        let mut values=Vec::new();
        values.try_reserve_exact(n).map_err(|_|VolumeError::AllocationFailed)?;
        values.resize(n,default);
        Ok(Self{desc,dims,values})
    }
    pub fn descriptor(&self)->Descriptor{self.desc}
    fn index(&self,p:Position)->Option<usize>{
        if !self.desc.bounds.contains(p){return None;}
        let lo=self.desc.bounds.lo();
        let [x,y,z]=std::array::from_fn(|i|(i128::from(p[i])-i128::from(lo[i])) as usize);
        Some(x+self.dims[0]*(y+self.dims[1]*z))
    }
    pub fn get(&self,p:Position)->Option<T>{self.index(p).map(|i|self.values[i])}
    pub fn set(&mut self,p:Position,value:T)->Result<(),VolumeError>{
        let i=self.index(p).ok_or(VolumeError::OutsideBounds)?;
        self.values[i]=value;Ok(())
    }
    pub fn bytes(&self)->usize{self.values.len()*size_of::<T>()}
}
/// Color override in RGBA8; alpha zero means no override.
/// Normal in signed normalized local XYZ; zero means no override.
/// Channels are allocated only on request; they do not change occupancy.
pub struct Attributes {
    desc:Descriptor,
    budget:usize,
    color:Option<Channel<[u8;4]>>,
    normal:Option<Channel<[i8;3]>>,
}
impl Attributes {
    pub fn new(desc:Descriptor,budget:usize)->Self{Self{desc,budget,color:None,normal:None}}
    pub fn descriptor(&self)->Descriptor{self.desc}
    pub fn bytes(&self)->usize{
        self.color.as_ref().map_or(0,Channel::bytes)+self.normal.as_ref().map_or(0,Channel::bytes)
    }
    pub fn enable_color(&mut self)->Result<(),VolumeError>{
        if self.color.is_none(){self.color=Some(Channel::new(self.desc,[0;4],self.budget-self.bytes())?);}
        Ok(())
    }
    pub fn enable_normal(&mut self)->Result<(),VolumeError>{
        if self.normal.is_none(){self.normal=Some(Channel::new(self.desc,[0;3],self.budget-self.bytes())?);}
        Ok(())
    }
    pub fn color(&self)->Option<&Channel<[u8;4]>>{self.color.as_ref()}
    pub fn color_mut(&mut self)->Option<&mut Channel<[u8;4]>>{self.color.as_mut()}
    pub fn normal(&self)->Option<&Channel<[i8;3]>>{self.normal.as_ref()}
    pub fn normal_mut(&mut self)->Option<&mut Channel<[i8;3]>>{self.normal.as_mut()}
    pub fn clear_sample(&mut self,p:Position)->Result<(),VolumeError>{
        if !self.desc.bounds.contains(p){return Err(VolumeError::OutsideBounds);}
        if let Some(c)=&mut self.color{c.set(p,[0;4])?;}
        if let Some(n)=&mut self.normal{n.set(p,[0;3])?;}
        Ok(())
    }
}
#[cfg(test)]
mod tests{
    use super::*;
    use crate::volume::{Bounds,Frame,Pitch};
    #[test] fn optional_channels_and_shared_budget(){
        let d=Descriptor{bounds:Bounds::new([-1;3],[1;3]).unwrap(),pitch:Pitch::new(64).unwrap(),frame:Frame::Local(1)};
        let mut a=Attributes::new(d,32);
        assert_eq!(a.bytes(),0);
        a.enable_color().unwrap();a.enable_color().unwrap();
        assert_eq!(a.bytes(),32);
        assert_eq!(a.enable_normal(),Err(VolumeError::BudgetExceeded));
        a.color_mut().unwrap().set([-1;3],[1,2,3,255]).unwrap();
        assert_eq!(a.color().unwrap().get([-1;3]),Some([1,2,3,255]));
        a.clear_sample([-1;3]).unwrap();
        assert_eq!(a.color().unwrap().get([-1;3]),Some([0;4]));
    }
}
