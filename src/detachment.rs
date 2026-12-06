//! Identify face-connected components exposed by a cut and settle small islands.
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
    pub fn shifted(self, dy: i64) -> Self {
        let mut p = self;
        p.lo[1] += dy;
        p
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

pub struct Drop {
    pub leaves: Vec<Leaf>,
    pub distance: i64,
    pub landed: Vec<crate::felling::Span>,
}

impl Drop {
    /// Replay in this order because a landing can overlap the original shape.
    pub fn edits(&self) -> impl Iterator<Item = (Position, Position, Material)> + '_ {
        let clear = self.leaves.iter().map(|l| (l.lo, l.hi(), 0));
        clear.chain(self.landed.iter().copied())
    }

    pub fn undo(&self, world: &mut World) {
        for &(lo, hi, _) in &self.landed {
            world.fill_box(lo, hi, 0);
        }
        for &leaf in &self.leaves {
            world.set_cell(leaf.lo, leaf.edge.trailing_zeros(), leaf.material);
        }
    }
}

pub fn settle(
    world: &mut World,
    lo: Position,
    hi: Position,
    window: [i64; 2],
    tiles: i64,
    intersects_player: impl Fn(Position, Position) -> bool,
) -> Vec<Drop> {
    use crate::residency::TILE_CELLS;
    let mut seeds = Vec::new();
    neighbours(world, lo, hi, &mut |leaf| seeds.push(leaf));
    let mut seen = HashSet::new();
    let mut drops = Vec::new();
    for seed in seeds {
        if seen.len() > 32000 {
            break;
        }
        if world.get(seed.lo) != seed.material || !seen.insert(seed.lo) {
            continue;
        }
        let mut local = HashSet::from([seed.lo]);
        let mut queue = VecDeque::from([seed]);
        let mut component = Vec::new();
        let mut anchored = false;
        while let Some(leaf) = queue.pop_front() {
            if component.len() >= 12000
                || column_grounded(world, leaf.lo)
                || [0, 2].into_iter().zip(window).any(|(a, t)| {
                    leaf.lo[a] <= t * TILE_CELLS || leaf.hi()[a] >= (t + tiles) * TILE_CELLS
                })
            {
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
        for &leaf in &component {
            world.set_cell(leaf.lo, leaf.edge.trailing_zeros(), 0);
        }
        if let Some(landed) =
            crate::felling::landing(world, &component, window, tiles, &intersects_player)
        {
            for &(a, b, m) in &landed {
                world.fill_box(a, b, m);
            }
            drops.push(Drop {
                leaves: component,
                distance: 0,
                landed,
            });
            continue;
        }
        let mut distance = component.iter().map(|v| v.lo[1]).min().unwrap();
        for &leaf in &component {
            let mut clear = 0;
            let mut blocked = distance + 1;
            while clear + 1 < blocked {
                let d = (clear + blocked) / 2;
                let a = leaf.shifted(-d).lo;
                let mut b = leaf.hi();
                b[1] = leaf.lo[1];
                let bounds = crate::volume::Bounds::new(a, b).unwrap();
                if intersects_player(a, b)
                    || world.intersects_solid(bounds, |p, e| {
                        (0..3).all(|i| p[i] < b[i] && p[i] + e > a[i])
                    })
                {
                    blocked = d;
                } else {
                    clear = d;
                }
            }
            distance = clear;
            if distance == 0 {
                break;
            }
        }
        for &leaf in &component {
            let dst = leaf.shifted(-distance);
            world.fill_box(dst.lo, dst.hi(), dst.material);
        }
        if distance > 0 {
            let landed = component
                .iter()
                .map(|leaf| {
                    let dst = leaf.shifted(-distance);
                    (dst.lo, dst.hi(), dst.material)
                })
                .collect();
            drops.push(Drop {
                landed,
                leaves: component,
                distance,
            });
        }
    }
    drops
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn cut_trunk_drops_connected_crown_and_preserves_leaf_materials() {
        let mut w = World::default();
        w.fill_box([-16, 0, -16], [16, 16, 16], 3);
        w.fill_box([0, 16, 0], [4, 32, 4], 4);
        w.fill_box([-4, 32, -4], [8, 36, 8], 6);
        w.fill_box([0, 20, 0], [4, 24, 4], 0);
        let drops = settle(&mut w, [0, 20, 0], [4, 24, 4], [-1, -1], 4, |_, _| false);
        assert_eq!(drops.len(), 1);
        assert_eq!(drops[0].distance, 4);
        assert_eq!(w.get([-3, 28, -3]), 6);
        assert_eq!(w.get([0, 20, 0]), 4);
        assert_eq!(w.get([0, 34, 0]), 0);
        drops[0].undo(&mut w);
        assert_eq!(w.get([-3, 32, -3]), 6);
        assert_eq!(w.get([0, 20, 0]), 0);
    }
}
