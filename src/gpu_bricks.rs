use gigavox::World;
pub struct Pool {
    pub pages:Vec<u32>,
    pub cells:Vec<u32>,
    active:usize,
    uniform:usize,
}
impl Pool {
    pub fn from_world(w:&World)->Self {
        let mut p=Self{pages:vec![0;32768+512],cells:vec![0],active:0,uniform:0};
        for b in w.roots() {
            if !b.iter().all(|&v|(0..32).contains(&v)){continue;}
            let [x,y,z]=b.map(|v|v as usize);
            let entry=w.encode_root(b,&mut p.cells);
            p.pages[x+32*(y+32*z)]=entry;
            if entry!=0 {
                p.active+=1;
                p.pages[32768+x/4+8*(y/4+8*(z/4))]+=1;
                if entry&0x8000_0000!=0 {p.uniform+=1;}
            }
        }
        p
    }
    pub fn active(&self)->usize{self.active}
    pub fn uniform(&self)->usize{self.uniform}
    pub fn bytes(&self)->usize{(self.pages.len()+self.cells.len())*4}
}
#[cfg(test)]
mod tests {
    use super::*;
    fn sample(p:&Pool,xyz:[usize;3])->u32 {
        let [x,y,z]=xyz;
        let mut v=p.pages[x/32+32*(y/32+32*(z/32))];
        for bit in (0..5).rev(){
            if v==0 || v&0x8000_0000!=0 {break;}
            let i=((x>>bit)&1)|(((y>>bit)&1)<<1)|(((z>>bit)&1)<<2);
            v=p.cells[v as usize-1+i];
        }
        v&0xffff
    }
    #[test] fn micro_edit_matches_gpu_tree(){
        let mut w=World::default();
        w.set_cell([0;3],5,3);
        w.set_cell([7,9,11],0,0);
        w.set_cell([8,8,8],1,4);
        let p=Pool::from_world(&w);
        for z in 0..32 {for y in 0..32 {for x in 0..32 {
            assert_eq!(sample(&p,[x,y,z]),u32::from(w.get([x as i64,y as i64,z as i64])));
        }}}
        assert!(p.cells.len()<512);
    }
}
