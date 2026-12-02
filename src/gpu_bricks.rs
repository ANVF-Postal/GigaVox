use gigavox::{World, Position, Material};
pub const SIDE: usize = 256;
const B: usize = SIDE / 8;
const M: usize = SIDE / 32;
const PAGES: usize = B * B * B;
const CELLS: usize = 512;
pub const UNIFORM: u32 = 0x8000_0000;
pub struct Change { pub page: usize, pub coarse: usize, pub slot: Option<usize> }
pub struct Pool {
    pub pages: Vec<u32>, // brick pages followed by counts of nonempty bricks per 32^3 region
    pub cells: Vec<u32>,
    free: Vec<usize>,
    active: usize,
    uniform: usize,
}
fn inside(p: Position) -> bool { p.iter().all(|&v| (0..SIDE as i64).contains(&v)) }
fn address(p: Position) -> (usize, usize, usize) {
    let [x,y,z] = p.map(|v| v as usize);
    (x/8+B*(y/8+B*(z/8)), x%8+8*(y%8+8*(z%8)), PAGES+x/32+M*(y/32+M*(z/32)))
}
fn encode_uniform(c: &[Material; CELLS]) -> Option<u32> {
    let m = c[0];
    if c.iter().all(|&v| v==m) { Some(if m==0 {0} else {UNIFORM | m as u32}) } else {None}
}
impl Pool {
    pub fn from_world(w: &World) -> Self {
        let valid = |b: Position| b.iter().all(|&v| (0..B as i64).contains(&v));
        let mixed = w.bricks().filter(|(b,c)| valid(*b) && encode_uniform(c).is_none()).count();
        let capacity = (mixed+2048).min(PAGES).max(1);
        let mut p = Self {pages:vec![0;PAGES+M*M*M], cells:vec![0;capacity*CELLS], free:(0..capacity).rev().collect(), active:0, uniform:0};
        for (b,c) in w.bricks() {
            if !valid(b) {continue;}
            let (page,_,coarse)=address(b.map(|v|v*8));
            let entry=match encode_uniform(&c) {
                Some(e)=>e,
                None=>{
                    let slot=p.free.pop().expect("initial capacity");
                    for (dst,&src) in p.cells[slot*CELLS..(slot+1)*CELLS].iter_mut().zip(c.iter()) {*dst=src as u32;}
                    slot as u32+1
                }
            };
            p.pages[page]=entry;
            if entry!=0 {p.active+=1;p.pages[coarse]+=1;}
            if entry&UNIFORM!=0 {p.uniform+=1;}
        }
        p
    }
    pub fn capacity(&self)->usize {self.cells.len()/CELLS}
    pub fn active(&self)->usize {self.active}
    pub fn uniform(&self)->usize {self.uniform}
    pub fn bytes(&self)->usize {(self.pages.len()+self.cells.len())*4}
    pub fn edit(&mut self,p:Position,m:Material)->Option<Change>{
        self.edit_cell(p,0,m)
    }
    pub fn edit_cell(&mut self,p:Position,level:u32,m:Material)->Option<Change>{
        if !inside(p) || level>3{return None;}
        let (page,offset,coarse)=address(p);
        let old=self.pages[page];
        let old_slot=if old!=0 && old&UNIFORM==0 {Some(old as usize-1)}else{None};
        let mut data=[0u32;CELLS];
        if let Some(slot)=old_slot {data.copy_from_slice(&self.cells[slot*CELLS..(slot+1)*CELLS]);}
        else if old&UNIFORM!=0 {data.fill(old&0xffff);}
        let edge=1usize<<level;
        let x=(offset%8)/edge*edge;
        let y=((offset/8)%8)/edge*edge;
        let z=(offset/64)/edge*edge;
        for dz in z..z+edge {for dy in y..y+edge {for dx in x..x+edge {
            data[dx+8*(dy+8*dz)]=m as u32;
        }}}
        let same=data.iter().all(|&v|v==data[0]);
        let (entry,slot)=if same {
            if let Some(s)=old_slot {self.free.push(s);}
            (if data[0]==0 {0}else{UNIFORM|data[0]},None)
        }else{
            let slot=match old_slot {Some(s)=>s,None=>self.free.pop()?};
            self.cells[slot*CELLS..(slot+1)*CELLS].copy_from_slice(&data);
            (slot as u32+1,Some(slot))
        };
        if old==0 && entry!=0 {self.active+=1;self.pages[coarse]+=1;}
        if old!=0 && entry==0 {self.active-=1;self.pages[coarse]-=1;}
        if old&UNIFORM!=0 {self.uniform-=1;}
        if entry&UNIFORM!=0 {self.uniform+=1;}
        self.pages[page]=entry;
        Some(Change{page,coarse,slot})
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test] fn alloc_reclaim_reuse(){
        let w=World::default();let mut p=Pool::from_world(&w);
        let a=p.edit([1,2,3],7).unwrap();
        let slot=p.pages[a.page];assert_eq!(p.active(),1);assert_eq!(p.pages[a.coarse],1);
        p.edit([1,2,3],0).unwrap();assert_eq!(p.active(),0);assert_eq!(p.pages[a.coarse],0);
        let b=p.edit([40,2,3],4).unwrap();assert_eq!(p.pages[b.page],slot);
        assert_eq!(p.cells[(slot as usize-1)*512..slot as usize*512].iter().filter(|&&v|v!=0).count(),1);
    }
    #[test] fn coarse_edit_matches_cpu() {
        let mut w=World::default();let mut p=Pool::from_world(&w);
        for (pos,level,m) in [([10,10,10],3,3),([10,10,10],1,0),([10,10,10],0,2),([10,10,10],3,4)] {
            let c=p.edit_cell(pos,level,m).unwrap();w.set_cell(pos,level,m);
            let entry=p.pages[c.page];
            let actual:Vec<u32>=if entry==0 {vec![0;512]}else if entry&UNIFORM!=0 {vec![entry&0xffff;512]}else{
                let start=(entry as usize-1)*512;p.cells[start..start+512].to_vec()
            };
            assert_eq!(actual,w.brick([1,1,1]).map(u32::from).to_vec());
        }
    }
    #[test] fn uniform_split_and_merge(){
        let mut w=World::default();
        for z in 0..8 {for y in 0..8 {for x in 0..8 {w.set([x,y,z],2);}}}
        let mut p=Pool::from_world(&w);assert_eq!(p.uniform(),1);
        let a=p.edit([1,2,3],0).unwrap();assert_eq!(p.uniform(),0);
        let slot=a.slot.unwrap();let (_,offset,_)=address([1,2,3]);
        assert_eq!(p.cells[slot*512+offset],0);
        assert_eq!(p.cells[slot*512..(slot+1)*512].iter().filter(|&&v|v==2).count(),511);
        p.edit([1,2,3],2).unwrap();assert_eq!(p.uniform(),1);
        assert_eq!(p.pages[a.page],UNIFORM|2);assert_eq!(p.pages[a.coarse],1);
    }
}
