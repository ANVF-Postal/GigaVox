//! Identify face-connected components exposed by a cut for conversion to moving bodies.
use crate::{root, Material, Node, Position, World, EDGE};
use std::collections::{HashSet, VecDeque};

#[derive(Clone, Copy)]
pub struct Leaf {
    pub lo: Position,
    pub edge: i64,
    pub material: Material,
}

impl Leaf {
    pub fn hi(self) -> Position {
        self.lo.map(|v| v + self.edge)
    }
}

fn leaves(world: &World, lo: Position, hi: Position, visit: &mut impl FnMut(Leaf)) {
    fn walk(
        node: &Node,
        p: Position,
        edge: i64,
        lo: Position,
        hi: Position,
        visit: &mut impl FnMut(Leaf),
    ) {
        if (0..3).any(|a| p[a] >= hi[a] || p[a] + edge <= lo[a]) {
            return;
        }
        match node {
            Node::Leaf(0) => (),
            Node::Leaf(m) => visit(Leaf {
                lo: p,
                edge,
                material: *m,
            }),
            Node::Branch(children) => {
                for (i, child) in children.iter().enumerate() {
                    let q = std::array::from_fn(|a| p[a] + (((i >> a) & 1) as i64) * (edge / 2));
                    walk(child, q, edge / 2, lo, hi, visit);
                }
            }
        }
    }
    let a = root(lo);
    let b = root(hi.map(|v| v - 1));
    for z in a[2]..=b[2] {
        for y in a[1]..=b[1] {
            for x in a[0]..=b[0] {
                let k = [x, y, z];
                if let Some(n) = world.bricks.get(&k) {
                    walk(n, k.map(|v| v * EDGE as i64), EDGE as i64, lo, hi, visit);
                }
            }
        }
    }
}

fn neighbours(world: &World, lo: Position, hi: Position, visit: &mut impl FnMut(Leaf)) {
    for axis in 0..3 {
        let (mut a, mut b) = (lo, hi);
        b[axis] = lo[axis];
        a[axis] -= 1;
        leaves(world, a, b, visit);
        a = lo;
        b = hi;
        a[axis] = hi[axis];
        b[axis] += 1;
        leaves(world, a, b, visit);
    }
}

fn column_grounded(world: &World, mut p: Position) -> bool {
    while p[1] > 0 {
        p[1] -= 1;
        if world.get(p) == 0 {
            return false;
        }
        let edge = 1i64 << world.leaf_level(p);
        p[1] = p[1].div_euclid(edge) * edge;
    }
    true
}

/// Enumerate unsupported components adjacent to a completed terrain cut.
pub fn disconnected(
    world: &World,
    lo: Position,
    hi: Position,
    window: [i64; 2],
    tiles: i64,
) -> Vec<Vec<Leaf>> {
    disconnected_after_cuts(world, [(lo, hi)], window, tiles)
}

/// Revisit multiple saved cuts against the same terrain snapshot.
pub fn disconnected_after_cuts(
    world: &World,
    cuts: impl IntoIterator<Item = (Position, Position)>,
    window: [i64; 2],
    tiles: i64,
) -> Vec<Vec<Leaf>> {
    use crate::residency::TILE_CELLS;
    let mut seeds = Vec::new();
    for (lo, hi) in cuts {
        neighbours(world, lo, hi, &mut |leaf| seeds.push(leaf));
    }
    components(world, seeds, |leaf| {
        column_grounded(world, leaf.lo)
            || [0, 2].into_iter().zip(window).any(|(a, t)| {
                leaf.lo[a] <= t * TILE_CELLS || leaf.hi()[a] >= (t + tiles) * TILE_CELLS
            })
    })
}

pub(crate) fn body_fragments(world: &World, lo: Position, hi: Position) -> Vec<Vec<Leaf>> {
    let mut seeds = Vec::new();
    neighbours(world, lo, hi, &mut |leaf| seeds.push(leaf));
    components(world, seeds, |_| false)
}

fn components(
    world: &World,
    mut seeds: Vec<Leaf>,
    supported: impl Fn(Leaf) -> bool,
) -> Vec<Vec<Leaf>> {
    seeds.sort_unstable_by_key(|leaf| (leaf.lo[1], leaf.lo[0], leaf.lo[2]));
    seeds.dedup_by_key(|leaf| leaf.lo);
    let mut seen = HashSet::new();
    let mut components = Vec::new();
    for seed in seeds {
        if !seen.insert(seed.lo) {
            continue;
        }
        let mut local = HashSet::from([seed.lo]);
        let mut queue = VecDeque::from([seed]);
        let mut component = Vec::new();
        let mut anchored = false;
        while let Some(leaf) = queue.pop_front() {
            if supported(leaf) {
                anchored = true;
                break;
            }
            neighbours(world, leaf.lo, leaf.hi(), &mut |n| {
                if local.insert(n.lo) {
                    if seen.insert(n.lo) {
                        queue.push_back(n);
                    } else {
                        anchored = true;
                    }
                }
            });
            component.push(leaf);
            if anchored {
                break;
            }
        }
        if anchored || component.is_empty() {
            continue;
        }
        components.push(component);
    }
    components
}
