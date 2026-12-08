//! Derived GPU cache: 4^3 dense colored bricks beneath an occupancy hierarchy.
//! Each node is [relative child/brick word offset, representative RGBA8].
//! Empty nodes have zero representative. Leaves preserve every packed sample.
use crate::Position;

const BRICK: usize = 4;
pub struct MicroTree {
    edge: usize,
    words: Vec<u32>,
}
fn mean(values: impl IntoIterator<Item = u32>) -> u32 {
    let mut sum = [0u32; 3];
    let mut count = 0u32;
    for v in values {
        if v == 0 {
            continue;
        }
        for (i, s) in sum.iter_mut().enumerate() {
            *s += (v >> (8 * i)) & 255;
        }
        count += 1;
    }
    if count == 0 {
        return 0;
    }
    0xff000000 | (sum[0] / count) | ((sum[1] / count) << 8) | ((sum[2] / count) << 16)
}
fn index(edge: usize, p: [usize; 3]) -> usize {
    p[0] + edge * (p[1] + edge * p[2])
}
impl MicroTree {
    pub fn build(edge: usize, dense: &[u32]) -> Self {
        assert!((4..=256).contains(&edge) && edge.is_power_of_two());
        assert_eq!(dense.len(), edge.pow(3));
        Self::build_region(edge, [edge; 3], |p| dense[index(edge, p)])
    }
    /// Build the cubic render tree from a rectangular source, skipping its empty padding.
    pub(crate) fn build_region(
        edge: usize,
        extent: [usize; 3],
        sample: impl Fn([usize; 3]) -> u32,
    ) -> Self {
        assert!((4..=256).contains(&edge) && edge.is_power_of_two());
        assert!(extent.iter().all(|&n| n <= edge));
        fn build_node(
            words: &mut Vec<u32>,
            extent: [usize; 3],
            sample: &impl Fn([usize; 3]) -> u32,
            p: [usize; 3],
            span: usize,
        ) -> [u32; 2] {
            if (0..3).any(|a| p[a] >= extent[a]) {
                return [0, 0];
            }
            if span == BRICK {
                let mut brick = [0u32; 64];
                for z in 0..BRICK {
                    for y in 0..BRICK {
                        for x in 0..BRICK {
                            let q = [p[0] + x, p[1] + y, p[2] + z];
                            if (0..3).all(|a| q[a] < extent[a]) {
                                brick[index(BRICK, [x, y, z])] = sample(q);
                            }
                        }
                    }
                }
                let color = mean(brick);
                if color == 0 {
                    return [0, 0];
                }
                let offset = words.len() as u32;
                words.extend(brick);
                return [offset, color];
            }
            let half = span / 2;
            let children: [_; 8] = std::array::from_fn(|i| {
                let q = std::array::from_fn(|a| p[a] + ((i >> a) & 1) * half);
                build_node(words, extent, sample, q, half)
            });
            let color = mean(children.iter().map(|v| v[1]));
            if color == 0 {
                return [0, 0];
            }
            let offset = words.len() as u32;
            for child in children {
                words.extend(child);
            }
            [offset, color]
        }
        let mut words = vec![0; 2];
        let root = build_node(&mut words, extent, &sample, [0; 3], edge);
        words[..2].copy_from_slice(&root);
        Self { edge, words }
    }
    /// Encode only occupied bricks for sparse, moving particle samples.
    pub fn from_points(edge: usize, points: impl Iterator<Item = ([u32; 3], u32)>) -> Self {
        use std::collections::BTreeMap;
        let mut bricks = BTreeMap::new();
        for (p, color) in points {
            let p = p.map(|v| v as usize);
            if p.iter().any(|&v| v >= edge) {
                continue;
            }
            bricks.entry(p.map(|v| v / 4)).or_insert([0u32; 64])[index(4, p.map(|v| v % 4))] =
                color;
        }
        Self::from_bricks(edge, bricks.into_iter())
    }

    pub(crate) fn from_bricks(
        edge: usize,
        bricks: impl Iterator<Item = ([usize; 3], [u32; 64])>,
    ) -> Self {
        use std::collections::BTreeMap;
        let mut words = vec![0; 2];
        let mut nodes = BTreeMap::new();
        for (p, brick) in bricks {
            nodes.insert(p, [words.len() as u32, mean(brick)]);
            words.extend(brick);
        }
        let mut span = 4;
        while span < edge {
            let mut groups = BTreeMap::new();
            for (p, node) in nodes {
                let i = (p[0] & 1) + 2 * (p[1] & 1) + 4 * (p[2] & 1);
                groups.entry(p.map(|v| v / 2)).or_insert([[0; 2]; 8])[i] = node;
            }
            nodes = BTreeMap::new();
            for (p, children) in groups {
                nodes.insert(p, [words.len() as u32, mean(children.iter().map(|c| c[1]))]);
                for c in children {
                    words.extend(c);
                }
            }
            span *= 2;
        }
        if let Some(root) = nodes.get(&[0; 3]) {
            words[..2].copy_from_slice(root);
        }
        Self { edge, words }
    }
    pub fn words(&self) -> &[u32] {
        &self.words
    }
    fn checked(&self, p: Position) -> Option<[usize; 3]> {
        p.iter()
            .all(|&v| v >= 0 && v < self.edge as i64)
            .then(|| p.map(|v| v as usize))
    }
    /// Return the fine sample, or a derived representative at the requested
    /// minimum span (power of two, at least one). No source geometry is altered.
    pub fn sample(&self, p: Position, min_span: usize) -> Option<(u32, usize)> {
        let p = self.checked(p)?;
        let mut node = 0;
        let mut span = self.edge;
        loop {
            let ptr = self.words[node] as usize;
            let color = self.words[node + 1];
            if color == 0 || span <= min_span {
                return Some((color, span));
            }
            if span == BRICK {
                if min_span == 2 {
                    let q = p.map(|v| v % 4 / 2 * 2);
                    let color = mean((0..8).map(|i| {
                        self.words[ptr + index(4, std::array::from_fn(|a| q[a] + ((i >> a) & 1)))]
                    }));
                    return Some((color, 2));
                }
                return Some((self.words[ptr + index(4, p.map(|v| v % 4))], 1));
            }
            span /= 2;
            let child = (p[0] / span & 1) | ((p[1] / span & 1) << 1) | ((p[2] / span & 1) << 2);
            node = ptr + child * 2;
        }
    }
    /// Stable allocation for removals: return only changed word indices.
    /// Empty brick slots are retained until a future compaction/rebuild.
    pub fn remove(&mut self, p: Position) -> Option<Vec<usize>> {
        let p = self.checked(p)?;
        let mut path = Vec::new();
        let mut node = 0;
        let mut span = self.edge;
        loop {
            let ptr = self.words[node] as usize;
            if self.words[node + 1] == 0 {
                return Some(Vec::new());
            }
            path.push((node, span));
            if span == BRICK {
                let sample = ptr + index(4, p.map(|v| v % 4));
                if self.words[sample] == 0 {
                    return Some(Vec::new());
                }
                self.words[sample] = 0;
                let mut changed = vec![sample];
                for (n, s) in path.into_iter().rev() {
                    let base = self.words[n] as usize;
                    let color = if s == BRICK {
                        mean(self.words[base..base + 64].iter().copied())
                    } else {
                        mean((0..8).map(|i| self.words[base + i * 2 + 1]))
                    };
                    if self.words[n + 1] != color {
                        self.words[n + 1] = color;
                        changed.push(n + 1);
                    }
                }
                return Some(changed);
            }
            span /= 2;
            let child = (p[0] / span & 1) | ((p[1] / span & 1) << 1) | ((p[2] / span & 1) << 2);
            node = ptr + child * 2;
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn exact_roundtrip_and_sparse_payload() {
        let edge = 32;
        let mut dense = vec![0; edge * edge * edge];
        for z in 0..edge {
            for y in 0..edge {
                for x in 0..edge {
                    if (x + y + z) % 11 == 0 && x < 9 && y < 13 {
                        dense[index(edge, [x, y, z])] = 0xff000000 | ((x * 17 + y * 3 + z) as u32);
                    }
                }
            }
        }
        let tree = MicroTree::build(edge, &dense);
        assert!(tree.words().len() < dense.len());
        for z in 0..edge {
            for y in 0..edge {
                for x in 0..edge {
                    assert_eq!(
                        tree.sample([x as i64, y as i64, z as i64], 1).unwrap().0,
                        dense[index(edge, [x, y, z])]
                    );
                }
            }
        }
        assert_eq!(tree.sample([-1, 0, 0], 1), None);
    }
    #[test]
    fn crystal_cache_preserves_samples_and_compresses() {
        let object = crate::micro_demo::exhibit(glam::DVec3::ZERO);
        let dense = crate::micro_demo::packed(&object);
        let mut tree = MicroTree::build(64, &dense);
        assert!(tree.words().len() < dense.len());
        for (i, &v) in dense.iter().enumerate() {
            let p = [(i % 64) as i64, ((i / 64) % 64) as i64, (i / 4096) as i64];
            assert_eq!(tree.sample(p, 1).unwrap().0, v);
        }
        let mut edited = dense.clone();
        for (i, v) in edited
            .iter_mut()
            .enumerate()
            .filter(|(i, v)| *i % 19 == 0 && **v != 0)
        {
            let p = [(i % 64) as i64, ((i / 64) % 64) as i64, (i / 4096) as i64];
            *v = 0;
            assert!(tree.remove(p).unwrap().len() <= 6);
        }
        for (i, &v) in edited.iter().enumerate() {
            let p = [(i % 64) as i64, ((i / 64) % 64) as i64, (i / 4096) as i64];
            assert_eq!(tree.sample(p, 1).unwrap().0, v);
        }
        let rebuilt = MicroTree::build(64, &edited);
        for span in [2, 4, 8, 16, 32, 64] {
            for z in (0..64).step_by(span) {
                for y in (0..64).step_by(span) {
                    for x in (0..64).step_by(span) {
                        let p = [x as i64, y as i64, z as i64];
                        assert_eq!(
                            tree.sample(p, span).unwrap().0,
                            rebuilt.sample(p, span).unwrap().0
                        );
                    }
                }
            }
        }
    }
    #[test]
    fn removal_updates_lod_and_only_changed_words() {
        let mut dense = vec![0; 8usize.pow(3)];
        let p = [1, 2, 3];
        dense[index(8, [1, 2, 3])] = 0xff112233;
        let mut tree = MicroTree::build(8, &dense);
        let before = tree.words().to_vec();
        for span in [1, 2, 4, 8] {
            assert_eq!(tree.sample(p, span).unwrap().0, 0xff112233);
        }
        let changed = tree.remove(p).unwrap();
        assert_eq!(changed.len(), 3);
        for (i, (&a, &b)) in before.iter().zip(tree.words()).enumerate() {
            assert_eq!(a != b, changed.contains(&i));
        }
        for span in [1, 2, 4, 8] {
            assert_eq!(tree.sample(p, span).unwrap().0, 0);
        }
        assert!(tree.remove(p).unwrap().is_empty());
    }
}
