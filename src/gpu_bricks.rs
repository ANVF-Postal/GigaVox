use gigavox::World;
pub const MAX_TILES: i64=16;
pub fn page_words(tiles:i64)->usize{let n=tiles as usize*16;n*32*n+(n/4)*8*(n/4)}
fn indices_at(b:[i64;3],min:[i64;2],tiles:i64)->Option<(usize,usize)> {
    let b=[b[0]-min[0]*16,b[1],b[2]-min[1]*16];
    let n=tiles*16;
    if !(0..n).contains(&b[0]) || !(0..32).contains(&b[1]) || !(0..n).contains(&b[2]) {return None;}
    let x=b[0] as usize;let y=b[1] as usize;let z=b[2] as usize;
    let n=n as usize;
    Some((x+n*(y+32*z),n*32*n+x/4+(n/4)*(y/4+8*(z/4))))
}
pub struct Update {pub page:usize,pub coarse:usize,pub ranges:Vec<std::ops::Range<usize>>}
pub struct Pool {
    pub pages:Vec<u32>,
    pub cells:Vec<u32>,
    active:usize,
    uniform:usize,
    free:Vec<usize>,
    min:[i64;2],
    tiles:i64,
}
impl Pool {
    #[cfg(test)]
    pub fn from_world(w:&World)->Self {Self::from_window(w,[-1,-1],4)}
    pub fn from_window(w:&World,min:[i64;2],tiles:i64)->Self {
        let mut p=Self{pages:vec![0;page_words(tiles)],cells:vec![0],active:0,uniform:0,free:Vec::new(),min,tiles};
        for b in w.roots() {
            let Some((page,coarse))=indices_at(b,min,tiles) else {continue;};
            let entry=w.encode_root(b,&mut p.cells);
            p.pages[page]=entry;
            if entry!=0 {
                p.active+=1;
                p.pages[coarse]+=1;
                if entry&0x8000_0000!=0 {p.uniform+=1;}
            }
        }
        p
    }
    // Re-encode just one root. Reuse old child groups and previously freed groups.
    // Capacity is checked before mutating the cache, so failure is transactional.
    pub fn update_root(&mut self,w:&World,b:[i64;3],limit:usize)->Option<Update> {
        let (page,coarse)=indices_at(b,self.min,self.tiles)?;
        let old=self.pages[page];
        fn branch(v:u32)->bool{v!=0 && v&0x8000_0000==0}
        fn collect(v:u32,cells:&[u32],out:&mut Vec<usize>){
            if branch(v){
                let i=v as usize-1;
                out.push(i);
                for &child in &cells[i..i+8]{collect(child,cells,out);}
            }
        }
        let mut old_groups=Vec::new();
        collect(old,&self.cells,&mut old_groups);
        let mut local=Vec::new();
        let encoded=w.encode_root(b,&mut local);
        let needed=local.len()/8;
        let available=old_groups.len()+self.free.len()+limit.saturating_sub(self.cells.len())/8;
        if needed>available{return None;}
        self.free.extend(old_groups);
        let mut groups=Vec::with_capacity(needed);
        for _ in 0..needed {
            let i=self.free.pop().unwrap_or_else(||{let i=self.cells.len();self.cells.resize(i+8,0);i});
            groups.push(i);
        }
        let remap=|v:u32|->u32{
            if branch(v){(groups[(v as usize-1)/8]+1) as u32}else{v}
        };
        for (g,&base) in groups.iter().enumerate(){
            for i in 0..8 {self.cells[base+i]=remap(local[g*8+i]);}
        }
        let entry=remap(encoded);
        if old==0 && entry!=0 {self.active+=1;self.pages[coarse]+=1;}
        if old!=0 && entry==0 {self.active-=1;self.pages[coarse]-=1;}
        if old&0x8000_0000!=0 {self.uniform-=1;}
        if entry&0x8000_0000!=0 {self.uniform+=1;}
        self.pages[page]=entry;
        groups.sort_unstable();
        // Merge adjacent groups into fewer queue writes.
        let mut ranges:Vec<std::ops::Range<usize>>=Vec::new();
        for i in groups {
            if let Some(last)=ranges.last_mut(){if last.end==i {last.end+=8;continue;}}
            ranges.push(i..i+8);
        }
        Some(Update{page,coarse,ranges})
    }
    /// Preflight all roots, including intermediate allocation order, before any mutation.
    pub fn update_roots(&mut self,w:&World,roots:&[[i64;3]],limit:usize)->Option<Vec<Update>> {
        let mut available=self.free.len()+limit.saturating_sub(self.cells.len())/8;
        let mut plans=Vec::new();
        let mut seen=std::collections::HashSet::new();
        fn count(v:u32,cells:&[u32])->usize {
            if v==0 || v&0x8000_0000!=0{return 0;}
            let i=v as usize-1;
            1+cells[i..i+8].iter().map(|&c|count(c,cells)).sum::<usize>()
        }
        for &b in roots {
            if !seen.insert(b){return None;}
            let (page,_)=indices_at(b,self.min,self.tiles)?;
            let old=count(self.pages[page],&self.cells);
            let mut local=Vec::new();w.encode_root(b,&mut local);
            plans.push((local.len()/8,old,b));
        }
        // Reclaim shrinking roots first, then allocate growing roots.
        plans.sort_by_key(|&(new,old,_)|new as i64-old as i64);
        for &(new,old,_) in &plans {
            available+=old;
            if new>available{return None;}
            available-=new;
        }
        Some(plans.into_iter().map(|(_,_,b)|self.update_root(w,b,limit).expect("preflight verified")).collect())
    }
    pub fn active(&self)->usize{self.active}
    pub fn uniform(&self)->usize{self.uniform}
    pub fn bytes(&self)->usize{(self.pages.len()+self.cells.len())*4}
}
#[cfg(test)]
mod tests {
    use super::*;
    fn indices(b:[i64;3])->Option<(usize,usize)>{indices_at(b,[-1,-1],4)}
    fn sample(p:&Pool,xyz:[usize;3])->u32 {
        let [x,y,z]=xyz;
        let mut v=p.pages[indices([(x/32) as i64,(y/32) as i64,(z/32) as i64]).unwrap().0];
        for bit in (0..5).rev(){
            if v==0 || v&0x8000_0000!=0 {break;}
            let i=((x>>bit)&1)|(((y>>bit)&1)<<1)|(((z>>bit)&1)<<2);
            v=p.cells[v as usize-1+i];
        }
        v&0xffff
    }
    #[test] fn variable_window_pages(){
        for tiles in [2,4,8,16]{
            let n=tiles*16;
            let min=[-7,3];
            let last=[min[0]*16+n-1,31,min[1]*16+n-1];
            let (p,c)=indices_at(last,min,tiles).unwrap();
            assert_eq!(p,(n*n*32-1) as usize);
            assert_eq!(c,page_words(tiles)-1);
            assert!(indices_at([last[0]+1,31,last[2]],min,tiles).is_none());
        }
    }
    #[test] fn signed_region_pages(){
        let mut w=World::default();
        w.set_cell([-512,0,-512],5,3);
        w.set_cell([0,0,0],5,4);
        w.set_cell([1504,0,1504],5,2);
        let mut p=Pool::from_world(&w);
        let (a,c)=indices([-16,0,-16]).unwrap();
        assert_eq!(p.pages[a],0x80000003);
        assert_eq!(p.pages[c],1);
        assert_eq!(p.active(),3);
        w.set_cell([-512,0,-512],5,0);
        p.update_roots(&w,&[[-16,0,-16]],1024).unwrap();
        assert_eq!(p.pages[a],0);assert_eq!(p.pages[c],0);
        assert!(indices([-17,0,0]).is_none());
        assert!(indices([48,0,0]).is_none());
    }
    #[test] fn incremental_reuse_and_rejection(){
        let mut w=World::default();
        w.set_cell([0;3],5,3);
        w.set_cell([32,0,0],5,4);
        let mut p=Pool::from_world(&w);
        let other=p.pages[indices([1,0,0]).unwrap().0];
        w.set([7,9,11],0);
        assert!(p.update_root(&w,[0;3],1).is_none());
        assert_eq!(sample(&p,[7,9,11]),3);
        let u=p.update_root(&w,[0;3],1024).unwrap();
        assert_eq!(u.ranges.iter().map(|r|r.len()).sum::<usize>(),40);
        assert_eq!(sample(&p,[7,9,11]),0);
        assert_eq!(p.pages[indices([1,0,0]).unwrap().0],other);
        let high=p.cells.len();
        w.set([7,9,11],3);
        p.update_root(&w,[0;3],1024).unwrap();
        assert_eq!(p.uniform(),2);
        w.set([39,9,11],0);
        p.update_root(&w,[1,0,0],1024).unwrap();
        assert_eq!(p.cells.len(),high);
        assert_eq!(sample(&p,[39,9,11]),0);
        assert_eq!(sample(&p,[7,9,11]),3);
    }
    #[test] fn multi_root_box_atomic_capacity(){
        let mut w=World::default();let mut p=Pool::from_world(&w);
        let roots=w.fill_box([16,16,16],[48,48,48],3);
        assert_eq!(roots.len(),8);
        assert!(p.update_roots(&w,&roots,1).is_none());
        assert_eq!(p.active(),0);
        assert!(p.pages.iter().all(|&v|v==0));
        p.update_roots(&w,&roots,1024).unwrap();
        assert_eq!(p.active(),8);
        for z in 15..49 {for y in 15..49 {for x in 15..49 {
            assert_eq!(sample(&p,[x,y,z]),u32::from(w.get([x as i64,y as i64,z as i64])));
        }}}
        w.fill_box([16,16,16],[48,48,48],0);
        p.update_roots(&w,&roots,1024).unwrap();
        assert_eq!(p.active(),0);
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
