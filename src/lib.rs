//! CPU reference storage; not the final GPU representation.
use std::collections::HashMap;

pub const EDGE: usize = 8;
pub const CELLS: usize = EDGE * EDGE * EDGE;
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

// Sparse independently addressed 8³ roots. Each root is an adaptive octree.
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
}
fn root(p:Position)->Position {p.map(|v|v.div_euclid(EDGE as i64))}
impl World {
    pub fn get(&self,p:Position)->Material {
        self.bricks.get(&root(p)).map_or(AIR,|n|n.get(p,3))
    }
    pub fn set(&mut self,p:Position,material:Material) {self.set_cell(p,0,material);}
    /// Replace the aligned cube containing p. Levels 0..=3 are supported.
    /// Returns false for unsupported levels; does not modify the world.
    pub fn set_cell(&mut self,p:Position,level:u32,material:Material)->bool {
        if level>3{return false;}
        let key=root(p);
        let node=self.bricks.entry(key).or_insert(Node::Leaf(AIR));
        node.set(p,3,level,material);
        if matches!(node,Node::Leaf(AIR)){self.bricks.remove(&key);}
        true
    }
    pub fn leaf_level(&self,p:Position)->u32 {
        self.bricks.get(&root(p)).map_or(3,|n|n.leaf_level(p,3))
    }
    pub fn node_count(&self)->usize {self.bricks.values().map(Node::nodes).sum()}
    /// Expand a single root for the legacy GPU brick cache.
    pub fn brick(&self,b:Position)->[Material;CELLS] {
        let Some(n)=self.bricks.get(&b) else {return [AIR;CELLS];};
        if let Node::Leaf(m)=n{return [*m;CELLS];}
        std::array::from_fn(|i| {
            let p=[(i%8) as i64,((i/8)%8) as i64,(i/64) as i64];
            n.get(p,3)
        })
    }
    pub fn bricks(&self)->impl Iterator<Item=(Position,[Material;CELLS])>+'_ {
        self.bricks.keys().copied().map(|b|(b,self.brick(b)))
    }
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
        w.set([7; 3], 2);
        assert_eq!(w.brick_count(), 1);
        w.set([0; 3], AIR);
        assert_eq!(w.get([7; 3]), 2);
        w.set([7; 3], AIR);
        assert_eq!(w.brick_count(), 0);
    }

    #[test]
    fn negative_and_positive_boundaries() {
        let mut w = World::default();
        for (i, x) in [-9, -8, -1, 0, 7, 8].into_iter().enumerate() {
            w.set([x, 0, 0], i as u16 + 1);
        }
        assert_eq!(w.brick_count(), 4);
        for (i, x) in [-9, -8, -1, 0, 7, 8].into_iter().enumerate() {
            assert_eq!(w.get([x, 0, 0]), i as u16 + 1);
        }
    }

    #[test]
    fn adaptive_split_merge_and_negative_roots() {
        let mut w=World::default();
        assert!(w.set_cell([-1,-1,-1],3,7));
        assert_eq!(w.node_count(),1);
        assert_eq!(w.get([-8,-8,-8]),7);
        assert_eq!(w.get([0,-1,-1]),AIR);
        w.set_cell([-1,-1,-1],1,0);
        assert_eq!(w.leaf_level([-2,-2,-2]),1);
        assert_eq!(w.get([-3,-2,-2]),7);
        assert_eq!(w.node_count(),17);
        w.set_cell([-1,-1,-1],1,7);
        assert_eq!(w.node_count(),1);
        assert_eq!(w.leaf_level([-1,-1,-1]),3);
        assert!(!w.set_cell([0;3],4,1));
    }
    #[test]
    fn multiscale_alignment() {
        assert_eq!(cell_origin([-1, 7, 8], 3), Some([-8, 0, 8]));
        assert_eq!(cell_origin([i64::MIN, i64::MAX, 0], 62),
                   Some([i64::MIN, 1_i64 << 62, 0]));
        assert_eq!(cell_origin([0; 3], 63), None);
    }
}
