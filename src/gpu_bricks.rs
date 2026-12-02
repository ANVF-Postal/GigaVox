use gigavox::{World,Position,Material};
pub const SIDE:usize=128;
const B:usize=SIDE/8;
const CELLS:usize=512;
pub struct Change { pub cell:Option<(usize,usize)>, pub page:Option<usize> }
pub struct Pool {
    pub pages:Vec<u32>,
    pub cells:Vec<u32>,
    counts:Vec<u16>,
    free:Vec<usize>,
}
fn address(p:Position)->(usize,usize){
    let [x,y,z]=p.map(|v|v as usize);
    (x/8+B*(y/8+B*(z/8)),x%8+8*(y%8+8*(z%8)))
}
impl Pool {
    pub fn from_world(w:&World)->Self {
        // Reserve a bounded pool with headroom, not a full dense volume.
        let capacity=(w.brick_count()+512).min(B*B*B).max(1);
        let mut p=Self{pages:vec![0;B*B*B],cells:vec![0;capacity*CELLS],counts:vec![0;capacity],free:(0..capacity).rev().collect()};
        for z in 0..SIDE as i64 {for y in 0..SIDE as i64 {for x in 0..SIDE as i64 {
            let pos=[x,y,z]; let m=w.get(pos);
            if m!=0 {p.edit(pos,m).expect("initial pool capacity");}
        }}}
        p
    }
    pub fn capacity(&self)->usize {self.counts.len()}
    pub fn active(&self)->usize {self.capacity()-self.free.len()}
    pub fn bytes(&self)->usize {(self.pages.len()+self.cells.len())*4}
    pub fn edit(&mut self,p:Position,m:Material)->Option<Change>{
        if !p.iter().all(|&v|(0..SIDE as i64).contains(&v)){return None;}
        let (page,offset)=address(p);
        let mut page_changed=false;
        if self.pages[page]==0 {
            if m==0{return Some(Change{cell:None,page:None});}
            let slot=self.free.pop()?;
            self.pages[page]=slot as u32+1;
            page_changed=true;
        }
        let slot=self.pages[page] as usize-1;
        let cell=&mut self.cells[slot*CELLS+offset];
        if *cell==0 && m!=0 {self.counts[slot]+=1;}
        if *cell!=0 && m==0 {self.counts[slot]-=1;}
        *cell=m as u32;
        if self.counts[slot]==0 {
            self.pages[page]=0;
            self.free.push(slot);
            return Some(Change{cell:None,page:Some(page)});
        }
        Some(Change{cell:if page_changed {None}else{Some((slot,offset))},page:if page_changed{Some(page)}else{None}})
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn alloc_reclaim_reuse(){
        let w=World::default();let mut p=Pool::from_world(&w);
        let a=p.edit([1,2,3],7).unwrap();let page=a.page.unwrap();
        let slot=p.pages[page];assert_eq!(p.active(),1);
        p.edit([1,2,3],0).unwrap();assert_eq!(p.active(),0);
        let b=p.edit([9,2,3],4).unwrap();assert_eq!(p.pages[b.page.unwrap()],slot);
        assert_eq!(p.cells.iter().filter(|&&v|v!=0).count(),1);
    }
}
