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
/// A preflighted transition; no live cache changes until commit.
pub struct WindowPlan{
    pages:Vec<u32>, freed:Vec<usize>, incoming:Vec<[i64;3]>,
    min:[i64;2], tiles:i64, active:usize, uniform:usize,
    pub required_words:usize, pub retained:usize, pub departing:usize,
}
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
    /// Remap page entries for overlapping roots, preserving their arena offsets.
    /// Count incoming allocation needs before modifying the live cache.
    pub fn plan_window(&self,world:&World,incoming:&World,min:[i64;2],tiles:i64)->Option<WindowPlan>{
        if !(2..=MAX_TILES).contains(&tiles){return None;}
        let mut plan=WindowPlan{pages:vec![0;page_words(tiles)],freed:Vec::new(),incoming:Vec::new(),min,tiles,active:0,uniform:0,required_words:0,retained:0,departing:0};
        fn collect(v:u32,cells:&[u32],out:&mut Vec<usize>){
            if v!=0 && v&0x8000_0000==0{
                let i=v as usize-1;out.push(i);
                for &c in &cells[i..i+8]{collect(c,cells,out);}
            }
        }
        for b in world.roots(){
            let (old,_)=indices_at(b,self.min,self.tiles)?;
            let entry=self.pages[old];
            if let Some((page,coarse))=indices_at(b,min,tiles){
                if entry!=0{
                    plan.pages[page]=entry;plan.pages[coarse]+=1;plan.active+=1;plan.retained+=1;
                    if entry&0x8000_0000!=0{plan.uniform+=1;}
                }
            }else{
                collect(entry,&self.cells,&mut plan.freed);
                plan.departing+=1;
            }
        }
        let mut groups=0usize;
        for b in incoming.roots(){
            let (page,_)=indices_at(b,min,tiles)?;
            if indices_at(b,self.min,self.tiles).is_some()||plan.pages[page]!=0{return None;}
            groups=groups.checked_add(incoming.root_node_count(b).saturating_sub(1)/8)?;
            plan.incoming.push(b);
        }
        let extra=groups.saturating_sub(self.free.len()+plan.freed.len());
        plan.required_words=self.cells.len().checked_add(extra.checked_mul(8)?)?;
        Some(plan)
    }
    /// Apply a plan against the unchanged source and incoming worlds.
    /// Only incoming node groups need uploading; pages are remapped as a batch.
    pub fn commit_window(&mut self,plan:WindowPlan,incoming:&World,limit:usize)->Option<Vec<std::ops::Range<usize>>>{
        if plan.required_words>limit{return None;}
        self.pages=plan.pages;self.free.extend(plan.freed);
        self.min=plan.min;self.tiles=plan.tiles;self.active=plan.active;self.uniform=plan.uniform;
        let mut ranges=Vec::new();
        for b in plan.incoming{
            let u=self.update_root(incoming,b,limit).expect("window allocation preflight");
            ranges.extend(u.ranges);
        }
        ranges.sort_unstable_by_key(|r|r.start);
        let mut merged:Vec<std::ops::Range<usize>>=Vec::new();
        for r in ranges{
            if let Some(last)=merged.last_mut(){if last.end==r.start{last.end=r.end;continue;}}
            merged.push(r);
        }
        Some(merged)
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
    use gigavox::{EDGE, ROOT_LEVEL, residency::TILE_CELLS};
    fn indices(b:[i64;3])->Option<(usize,usize)>{indices_at(b,[-1,-1],4)}
    fn sample(p:&Pool,xyz:[usize;3])->u32 {
        let [x,y,z]=xyz;
        let mut v=p.pages[indices([(x/EDGE) as i64,(y/EDGE) as i64,(z/EDGE) as i64]).unwrap().0];
        for bit in (0..ROOT_LEVEL).rev(){
            if v==0 || v&0x8000_0000!=0 {break;}
            let i=((x>>bit)&1)|(((y>>bit)&1)<<1)|(((z>>bit)&1)<<2);
            v=p.cells[v as usize-1+i];
        }
        v&0xffff
    }
    #[test] fn remap_preserves_overlap_and_reuses_departing_groups(){
        let mut w=World::default();
        w.set([-TILE_CELLS+1,5,0],3);w.set([7,9,11],4);
        let mut p=Pool::from_window(&w,[-1,-1],4);
        let entry=p.pages[indices_at([0,0,0],[-1,-1],4).unwrap().0];
        let high=p.cells.len();
        let mut incoming=World::default();incoming.set([3*TILE_CELLS+1,5,0],2);
        let plan=p.plan_window(&w,&incoming,[0,-1],4).unwrap();
        assert_eq!(plan.retained,1);assert_eq!(plan.departing,1);
        assert_eq!(plan.required_words,high);
        assert!(p.commit_window(plan,&incoming,high-1).is_none());
        assert_eq!(p.pages[indices_at([0,0,0],[-1,-1],4).unwrap().0],entry);
        let plan=p.plan_window(&w,&incoming,[0,-1],4).unwrap();
        let changed=p.commit_window(plan,&incoming,high).unwrap();
        assert_eq!(p.cells.len(),high);
        assert_eq!(p.pages[indices_at([0,0,0],[0,-1],4).unwrap().0],entry);
        assert_eq!(changed.iter().map(|r|r.len()).sum::<usize>(),8 * ROOT_LEVEL as usize);
        w.retain_window([0,-1],[4,3]);w.merge_region(incoming);
        assert_eq!(w.get([-TILE_CELLS+1,5,0]),0);assert_eq!(w.get([7,9,11]),4);assert_eq!(w.get([3*TILE_CELLS+1,5,0]),2);
        let reference=Pool::from_window(&w,[0,-1],4);
        assert_eq!(p.active(),reference.active());assert_eq!(p.uniform(),reference.uniform());
        let read=|pool:&Pool,xyz:[i64;3]|{
            let b=xyz.map(|v|v.div_euclid(EDGE as i64));
            let mut v=pool.pages[indices_at(b,[0,-1],4).unwrap().0];
            for bit in (0..ROOT_LEVEL).rev(){
                if v==0||v&0x8000_0000!=0{break;}
                let i=((xyz[0]>>bit)&1)|(((xyz[1]>>bit)&1)<<1)|(((xyz[2]>>bit)&1)<<2);
                v=pool.cells[v as usize-1+i as usize];
            }
            v&0xffff
        };
        for x in [0,7,8,3*TILE_CELLS,3*TILE_CELLS+1,3*TILE_CELLS+2]{for y in 0..12{for z in 0..12{
            assert_eq!(read(&p,[x,y,z]),read(&reference,[x,y,z]));
        }}}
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
        w.set_cell([-TILE_CELLS,0,-TILE_CELLS],ROOT_LEVEL,3);
        w.set_cell([0,0,0],ROOT_LEVEL,4);
        w.set_cell([3*TILE_CELLS-EDGE as i64,0,3*TILE_CELLS-EDGE as i64],ROOT_LEVEL,2);
        let mut p=Pool::from_world(&w);
        let (a,c)=indices([-16,0,-16]).unwrap();
        assert_eq!(p.pages[a],0x80000003);
        assert_eq!(p.pages[c],1);
        assert_eq!(p.active(),3);
        w.set_cell([-TILE_CELLS,0,-TILE_CELLS],ROOT_LEVEL,0);
        p.update_roots(&w,&[[-16,0,-16]],1024).unwrap();
        assert_eq!(p.pages[a],0);assert_eq!(p.pages[c],0);
        assert!(indices([-17,0,0]).is_none());
        assert!(indices([48,0,0]).is_none());
    }
    #[test] fn incremental_reuse_and_rejection(){
        let mut w=World::default();
        w.set_cell([0;3],ROOT_LEVEL,3);
        w.set_cell([EDGE as i64,0,0],ROOT_LEVEL,4);
        let mut p=Pool::from_world(&w);
        let other=p.pages[indices([1,0,0]).unwrap().0];
        w.set([7,9,11],0);
        assert!(p.update_root(&w,[0;3],1).is_none());
        assert_eq!(sample(&p,[7,9,11]),3);
        let u=p.update_root(&w,[0;3],1024).unwrap();
        assert_eq!(u.ranges.iter().map(|r|r.len()).sum::<usize>(),8 * ROOT_LEVEL as usize);
        assert_eq!(sample(&p,[7,9,11]),0);
        assert_eq!(p.pages[indices([1,0,0]).unwrap().0],other);
        let high=p.cells.len();
        w.set([7,9,11],3);
        p.update_root(&w,[0;3],1024).unwrap();
        assert_eq!(p.uniform(),2);
        w.set([EDGE as i64+7,9,11],0);
        p.update_root(&w,[1,0,0],1024).unwrap();
        assert_eq!(p.cells.len(),high);
        assert_eq!(sample(&p,[EDGE+7,9,11]),0);
        assert_eq!(sample(&p,[7,9,11]),3);
    }
    #[test] fn multi_root_box_atomic_capacity(){
        let mut w=World::default();let mut p=Pool::from_world(&w);
        let roots=w.fill_box([112,112,112],[144,144,144],3);
        assert_eq!(roots.len(),8);
        assert!(p.update_roots(&w,&roots,1).is_none());
        assert_eq!(p.active(),0);
        assert!(p.pages.iter().all(|&v|v==0));
        p.update_roots(&w,&roots,1024).unwrap();
        assert_eq!(p.active(),8);
        for z in 111..145 {for y in 111..145 {for x in 111..145 {
            assert_eq!(sample(&p,[x,y,z]),u32::from(w.get([x as i64,y as i64,z as i64])));
        }}}
        w.fill_box([112,112,112],[144,144,144],0);
        p.update_roots(&w,&roots,1024).unwrap();
        assert_eq!(p.active(),0);
    }
    #[test] fn micro_edit_matches_gpu_tree(){
        let mut w=World::default();
        w.set_cell([0;3],ROOT_LEVEL,3);
        w.set_cell([7,9,11],0,0);
        w.set_cell([8,8,8],1,4);
        let p=Pool::from_world(&w);
        for z in 0..32 {for y in 0..32 {for x in 0..32 {
            assert_eq!(sample(&p,[x,y,z]),u32::from(w.get([x as i64,y as i64,z as i64])));
        }}}
        assert!(p.cells.len()<512);
    }
}
