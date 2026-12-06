//! CPU integration runs away from the render thread; GPU publication is separate.
use crate::gpu_bricks::Pool;
use gigavox::{World,residency::{EditJournal,replay_incoming}};
use std::{ops::Range,time::Instant};

pub struct Integration {
    pub world:World,
    pub pool:Pool,
    pub result:Option<Prepared>,
}
pub struct Prepared{
    pub ranges:Vec<Range<usize>>,
    pub retained:usize,
    pub departing:usize,
    pub nodes:usize,
    pub replay_ms:f64,
    pub plan_ms:f64,
    pub encode_ms:f64,
    pub merge_ms:f64,
}
/// Own the CPU snapshot exclusively until the caller publishes it.
/// Rejection returns the unchanged world and cache.
pub fn integrate(mut world:World,mut pool:Pool,mut incoming:World,journal:EditJournal,old:[i64;2],old_tiles:i64,next:[i64;2],next_tiles:i64,limit:usize)->Integration{
    let start=Instant::now();
    replay_incoming(&mut incoming,&journal,old,old_tiles,next,next_tiles);
    let replay_ms=start.elapsed().as_secs_f64()*1000.0;
    let start=Instant::now();
    let Some(plan)=pool.plan_window(&world,&incoming,next,next_tiles).filter(|p|p.required_words<=limit) else {
        return Integration{world,pool,result:None};
    };
    let plan_ms=start.elapsed().as_secs_f64()*1000.0;
    let retained=plan.retained;let departing=plan.departing;
    let start=Instant::now();
    let ranges=pool.commit_window(plan,&incoming,limit).expect("preflighted integration");
    let encode_ms=start.elapsed().as_secs_f64()*1000.0;
    let start=Instant::now();
    world.retain_window(next,[next[0]+next_tiles,next[1]+next_tiles]);
    world.merge_region(incoming);
    let nodes=world.node_count();
    let merge_ms=start.elapsed().as_secs_f64()*1000.0;
    // Small gaps are cheaper to upload than a separate queue write. The
    // authoritative CPU cache includes correct retained words in each gap.
    let mut merged:Vec<Range<usize>>=Vec::new();
    for r in ranges{
        if let Some(last)=merged.last_mut(){if r.start<=last.end.saturating_add(256){last.end=last.end.max(r.end);continue;}}
        merged.push(r);
    }
    Integration{world,pool,result:Some(Prepared{ranges:merged,retained,departing,nodes,replay_ms,plan_ms,encode_ms,merge_ms})}
}
/// Produce at most max_words and max_writes of upload work per call.
pub struct UploadCursor{ranges:Vec<Range<usize>>,index:usize,position:usize}
impl UploadCursor{
    pub fn new(ranges:Vec<Range<usize>>)->Self{
        let position=ranges.first().map_or(0,|r|r.start);
        Self{ranges,index:0,position}
    }
    pub fn done(&self)->bool{self.index==self.ranges.len()}
    pub fn take(&mut self,mut max_words:usize,max_writes:usize)->Vec<Range<usize>>{
        let mut batch=Vec::new();
        while !self.done()&&max_words>0&&batch.len()<max_writes{
            let end=self.ranges[self.index].end;
            let n=(end-self.position).min(max_words);
            if n>0{batch.push(self.position..self.position+n);self.position+=n;max_words-=n;}
            if self.position==end{
                self.index+=1;
                self.position=self.ranges.get(self.index).map_or(0,|r|r.start);
            }
        }
        batch
    }
}
#[cfg(test)]
mod tests{
    use gigavox::residency::TILE_CELLS;
    use super::*;
    #[test]fn upload_budget_and_exact_coverage(){
        let mut c=UploadCursor::new(vec![2..11,20..31,50..53]);
        assert_eq!(c.take(5,2),vec![2..7]);
        assert_eq!(c.take(8,2),vec![7..11,20..24]);
        assert_eq!(c.take(100,1),vec![24..31]);
        assert_eq!(c.take(100,1),vec![50..53]);
        assert!(c.done());assert!(c.take(100,1).is_empty());
    }
    #[test]fn integration_preserves_overlap_and_replays_incoming(){
        let mut world=World::default();world.set([7,9,11],4);world.set([-TILE_CELLS+1,5,0],3);
        let pool=Pool::from_window(&world,[-1,-1],4);
        let mut incoming=World::default();incoming.set([3*TILE_CELLS+1,5,0],2);
        let mut journal=EditJournal::new();
        gigavox::residency::record_edit(&mut journal,[3*TILE_CELLS+1,5,0],[3*TILE_CELLS+2,6,1],3);
        let i=integrate(world,pool,incoming,journal,[-1,-1],4,[0,-1],4,1024);
        let p=i.result.unwrap();
        assert_eq!(p.retained,1);assert_eq!(p.departing,1);
        assert_eq!(i.world.get([7,9,11]),4);assert_eq!(i.world.get([-TILE_CELLS+1,5,0]),0);
        assert_eq!(i.world.get([3*TILE_CELLS+1,5,0]),3);
        assert_eq!(p.nodes,i.world.node_count());
        assert_eq!(i.pool.active(),2);
    }
    #[test]fn staged_upload_reconstructs_complete_cache_without_changing_old_snapshot(){
        let mut world=World::default();
        world.set([-TILE_CELLS+1,5,0],3);world.set([7,9,11],4);
        let pool=Pool::from_window(&world,[-1,-1],4);
        let old_nodes=pool.cells.clone();let old_pages=pool.pages.clone();
        let mut incoming=World::default();
        incoming.set([3*TILE_CELLS+1,5,0],2);incoming.set([3*TILE_CELLS+gigavox::EDGE as i64+1,8,2],3);
        let i=integrate(world,pool,incoming,EditJournal::new(),[-1,-1],4,[0,-1],4,2048);
        let prepared=i.result.unwrap();
        let mut staging=old_nodes.clone();staging.resize(i.pool.cells.len(),0);
        let mut cursor=UploadCursor::new(prepared.ranges);
        while !cursor.done(){
            for range in cursor.take(17,2){staging[range.clone()].copy_from_slice(&i.pool.cells[range]);}
        }
        assert_eq!(staging,i.pool.cells);
        let mut staging_pages=vec![0;i.pool.pages.len()];
        for (dst,src) in staging_pages.chunks_mut(71).zip(i.pool.pages.chunks(71)){dst.copy_from_slice(src);}
        assert_eq!(staging_pages,i.pool.pages);
        assert_ne!(old_pages,staging_pages);
        assert_ne!(old_nodes,staging);
    }
    #[test]fn rejection_preserves_cpu_snapshot(){
        let mut world=World::default();world.set([7,9,11],4);
        let pool=Pool::from_window(&world,[-1,-1],4);
        let before=pool.cells.clone();
        let mut incoming=World::default();incoming.set([3*TILE_CELLS+1,5,0],2);
        let i=integrate(world,pool,incoming,EditJournal::new(),[-1,-1],4,[0,-1],4,1);
        assert!(i.result.is_none());assert_eq!(i.pool.cells,before);
        assert_eq!(i.world.get([7,9,11]),4);assert_eq!(i.world.get([3*TILE_CELLS+1,5,0]),0);
    }
}
