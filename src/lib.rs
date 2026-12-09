//! CPU reference storage; not the final GPU representation.
use std::collections::HashMap;

pub mod volume;
pub mod material;
pub mod changes;
pub mod attributes;
pub mod objects;
pub mod terrain;
pub mod terrain_color;
pub mod micro_demo;
pub mod micro_tree;
pub mod artistry;
pub mod residency;
pub mod save;
pub mod forest;
pub mod fluid;
pub mod volume_fluid;
pub mod meadow;
pub mod ravine;
pub mod voxel_matter;
pub mod rigid;
pub mod detachment;
pub mod forest_sim;

pub const ROOT_LEVEL: u32 = 7;
pub const EDGE: usize = 1 << ROOT_LEVEL;
pub const SUBUNITS: i64 = 16;

pub type Position = [i64; 3];
pub type Material = u16;
pub const AIR: Material = 0;

/// Aligned origin of the level-sized cell containing a finest-grid position.
pub fn cell_origin(p: Position, level: u32) -> Option<Position> {
    if level > 62 {
        return None;
    }
    let edge = 1_i64 << level;
    Some(p.map(|v| v.div_euclid(edge) * edge))
}

// Sparse independently addressed 128³ finest-grid roots (8 world units). Each root is an adaptive octree.
#[derive(Clone, Debug, PartialEq, Eq)]
enum Node {
    Leaf(Material),
    Branch(Box<[Node; 8]>),
}
impl Node {
    fn get(&self, p: Position, level: u32) -> Material {
        match self {
            Self::Leaf(m) => *m,
            Self::Branch(children) => children[child_index(p, level)].get(p, level-1),
        }
    }
    fn set(&mut self, p: Position, level: u32, target: u32, material: Material) {
        if level == target { *self=Self::Leaf(material); return; }
        if let Self::Leaf(m)=self {
            if *m==material {return;}
            let old=*m;
            *self=Self::Branch(Box::new(std::array::from_fn(|_|Self::Leaf(old))));
        }
        if let Self::Branch(children)=self {
            children[child_index(p,level)].set(p,level-1,target,material);
            if let Self::Leaf(m)=children[0] {
                if children.iter().all(|n|matches!(n,Self::Leaf(v) if *v==m)) {
                    *self=Self::Leaf(m);
                }
            }
        }
    }
    fn leaf_level(&self,p:Position,level:u32)->u32 {
        match self {
            Self::Leaf(_)=>level,
            Self::Branch(c)=>c[child_index(p,level)].leaf_level(p,level-1),
        }
    }
    fn nodes(&self)->usize {
        match self {Self::Leaf(_)=>1,Self::Branch(c)=>1+c.iter().map(Self::nodes).sum::<usize>()}
    }
}
fn child_index(p:Position,level:u32)->usize {
    let bit=level-1;
    ((p[0]>>bit)&1) as usize | (((p[1]>>bit)&1) as usize)<<1 | (((p[2]>>bit)&1) as usize)<<2
}
#[derive(Default)]
pub struct World {
    bricks: HashMap<Position, Node>,
    revision: u64,
}
fn root(p:Position)->Position {p.map(|v|v.div_euclid(EDGE as i64))}
impl World {
    pub fn revision(&self) -> u64 { self.revision }
    pub fn get(&self,p:Position)->Material {
        self.bricks.get(&root(p)).map_or(AIR,|n|n.get(p,ROOT_LEVEL))
    }
    pub fn set(&mut self,p:Position,material:Material) {self.set_cell(p,0,material);}
    /// Replace the aligned cube containing p. Levels 0..=5 are supported.
    /// Returns false for unsupported levels; does not modify the world.
    pub fn set_cell(&mut self,p:Position,level:u32,material:Material)->bool {
        if level>ROOT_LEVEL{return false;}
        self.revision = self.revision.wrapping_add(1);
        let key=root(p);
        let node=self.bricks.entry(key).or_insert(Node::Leaf(AIR));
        node.set(p,ROOT_LEVEL,level,material);
        if matches!(node,Node::Leaf(AIR)){self.bricks.remove(&key);}
        true
    }
    /// Fill a half-open box with maximal aligned octree cells.
    /// Caller supplies valid, ordered bounds; returns roots touched.
    pub fn fill_box(&mut self,lo:Position,hi:Position,m:Material)->Vec<Position>{
        if (0..3).any(|a|lo[a]>=hi[a]){return Vec::new();}
        fn fill(w:&mut World,p:Position,level:u32,lo:Position,hi:Position,m:Material){
            let e=1i64<<level;
            if (0..3).any(|a|p[a]>=hi[a] || p[a] as i128+e as i128<=lo[a] as i128){return;}
            if (0..3).all(|a|p[a]>=lo[a] && p[a] as i128+e as i128<=hi[a] as i128){
                w.set_cell(p,level,m);return;
            }
            if level==0{return;}
            let h=e/2;
            for i in 0..8 {
                fill(w,[p[0]+(i&1)*h,p[1]+((i>>1)&1)*h,p[2]+((i>>2)&1)*h],level-1,lo,hi,m);
            }
        }
        let a=root(lo);let b=root(hi.map(|v|v-1));
        let mut touched=Vec::new();
        for z in a[2]..=b[2]{for y in a[1]..=b[1]{for x in a[0]..=b[0]{
            let r=[x,y,z];fill(self,r.map(|v|v*EDGE as i64),ROOT_LEVEL,lo,hi,m);touched.push(r);
        }}}
        touched
    }
    pub fn leaf_level(&self,p:Position)->u32 {
        self.bricks.get(&root(p)).map_or(ROOT_LEVEL,|n|n.leaf_level(p,ROOT_LEVEL))
    }
    /// Test a shape against solid leaves. The predicate must also accept any
    /// ancestor cube of an intersecting leaf so empty branches can be pruned.
    pub fn intersects_solid(
        &self,
        bounds: volume::Bounds,
        intersects_cube: impl Fn(Position, i64) -> bool,
    ) -> bool {
        fn visit(node: &Node, origin: Position, edge: i64, intersects: &impl Fn(Position, i64) -> bool) -> bool {
            if matches!(node, Node::Leaf(AIR)) || !intersects(origin, edge) {
                return false;
            }
            match node {
                Node::Leaf(_) => true,
                Node::Branch(children) => {
                    let half = edge / 2;
                    children.iter().enumerate().any(|(i, child)| {
                        let corner = std::array::from_fn(|axis| origin[axis] + ((i >> axis) & 1) as i64 * half);
                        visit(child, corner, half, intersects)
                    })
                }
            }
        }

        let lo = root(bounds.lo());
        let hi = root(bounds.hi().map(|v| v - 1));
        for z in lo[2]..=hi[2] {
            for y in lo[1]..=hi[1] {
                for x in lo[0]..=hi[0] {
                    let key = [x, y, z];
                    if let Some(node) = self.bricks.get(&key) {
                        if visit(node, key.map(|v| v * EDGE as i64), EDGE as i64, &intersects_cube) {
                            return true;
                        }
                    }
                }
            }
        }
        false
    }
    pub fn node_count(&self)->usize {self.bricks.values().map(Node::nodes).sum()}
    /// Encode a sparse root into a shared GPU arena. Leaf high bit, branch index+1.
    pub fn encode_root(&self,b:Position,arena:&mut Vec<u32>)->u32 {
        fn encode(n:&Node,a:&mut Vec<u32>)->u32 {
            match n {
                Node::Leaf(m)=>if *m==0 {0}else{0x8000_0000|u32::from(*m)},
                Node::Branch(c)=>{
                    let base=a.len();a.resize(base+8,0);
                    for (i,n) in c.iter().enumerate(){let v=encode(n,a);a[base+i]=v;}
                    u32::try_from(base+1).expect("GPU arena index overflow")
                }
            }
        }
        self.bricks.get(&b).map_or(0,|n|encode(n,arena))
    }
    pub fn root_node_count(&self,b:Position)->usize{self.bricks.get(&b).map_or(0,Node::nodes)}
    /// Transfer independently generated, disjoint roots into the resident world.
    pub fn merge_region(&mut self,other:World){self.bricks.extend(other.bricks);self.revision=self.revision.wrapping_add(1);}
    /// Drop roots outside a half-open tile window, keeping overlapping nodes in place.
    pub fn retain_window(&mut self,min:[i64;2],max:[i64;2]){
        self.revision=self.revision.wrapping_add(1);
        self.bricks.retain(|b,_|{
            let x=b[0].div_euclid(16);let z=b[2].div_euclid(16);
            x>=min[0]&&x<max[0]&&z>=min[1]&&z<max[1]
        });
    }
    pub fn clone_window(&self,min:[i64;2],max:[i64;2])->World{
        World{revision:self.revision,bricks:self.bricks.iter().filter(|(b,_)|{
            let x=b[0].div_euclid(16);let z=b[2].div_euclid(16);
            x>=min[0]&&x<max[0]&&z>=min[1]&&z<max[1]
        }).map(|(b,n)|(*b,n.clone())).collect()}
    }
    pub fn roots(&self)->impl Iterator<Item=Position>+'_ {self.bricks.keys().copied()}
    pub fn brick_count(&self)->usize {self.bricks.len()}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_and_reclaim() {
        let mut w = World::default();
        assert_eq!(w.get([0; 3]), AIR);
        w.set([0; 3], AIR);
        assert_eq!(w.brick_count(), 0);
        w.set([0; 3], 1);
        w.set([31; 3], 2);
        assert_eq!(w.brick_count(), 1);
        w.set([0; 3], AIR);
        assert_eq!(w.get([31; 3]), 2);
        w.set([31; 3], AIR);
        assert_eq!(w.brick_count(), 0);
    }

    #[test]
    fn negative_and_positive_boundaries() {
        let mut w = World::default();
        for (i, x) in [-129, -128, -1, 0, 127, 128].into_iter().enumerate() {
            w.set([x, 0, 0], i as u16 + 1);
        }
        assert_eq!(w.brick_count(), 4);
        for (i, x) in [-129, -128, -1, 0, 127, 128].into_iter().enumerate() {
            assert_eq!(w.get([x, 0, 0]), i as u16 + 1);
        }
    }

    #[test]
    fn adaptive_split_merge_and_negative_roots() {
        let mut w=World::default();
        assert!(w.set_cell([-1,-1,-1],ROOT_LEVEL,7));
        assert_eq!(w.node_count(),1);
        assert_eq!(w.get([-128,-128,-128]),7);
        assert_eq!(w.get([0,-1,-1]),AIR);
        w.set_cell([-1,-1,-1],1,0);
        assert_eq!(w.leaf_level([-2,-2,-2]),1);
        assert_eq!(w.get([-3,-2,-2]),7);
        assert_eq!(w.node_count(),49);
        w.set_cell([-1,-1,-1],1,7);
        assert_eq!(w.node_count(),1);
        assert_eq!(w.leaf_level([-1,-1,-1]),ROOT_LEVEL);
        assert!(!w.set_cell([0;3],ROOT_LEVEL+1,1));
    }
    #[test]
    fn unaligned_box_crosses_roots(){
        let mut w=World::default();
        let lo=[-3,125,126];let hi=[29,157,158];
        let roots=w.fill_box(lo,hi,3);
        assert_eq!(roots.len(),8);
        for z in 125..159 {for y in 124..158 {for x in -4..30 {
            let p=[x,y,z];
            assert_eq!(w.get(p),if (0..3).all(|a|p[a]>=lo[a]&&p[a]<hi[a]){3}else{0});
        }}}
        w.fill_box(lo,hi,0);assert_eq!(w.brick_count(),0);
    }
    #[test]
    fn multiscale_alignment() {
        assert_eq!(cell_origin([-1, 7, 8], 3), Some([-8, 0, 8]));
        assert_eq!(cell_origin([i64::MIN, i64::MAX, 0], 62),
                   Some([i64::MIN, 1_i64 << 62, 0]));
        assert_eq!(cell_origin([0; 3], 63), None);
    }
}
