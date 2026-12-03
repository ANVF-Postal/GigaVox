//! Representation-independent material samples on explicit integer lattices.
use crate::{Material, Position, World, AIR};
use std::num::NonZeroU32;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VolumeError {
    InvalidBounds, OutsideBounds, SizeOverflow, BudgetExceeded, AllocationFailed,
    LatticeMismatch, RevisionExhausted, StaleRevision,
}

/// Half-open nonempty bounds. Private fields preserve the invariant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bounds { lo: Position, hi: Position }
impl Bounds {
    pub fn new(lo: Position, hi: Position) -> Result<Self, VolumeError> {
        if (0..3).any(|i| lo[i] >= hi[i]) { return Err(VolumeError::InvalidBounds); }
        Ok(Self { lo, hi })
    }
    pub fn lo(self) -> Position { self.lo }
    pub fn hi(self) -> Position { self.hi }
    pub fn contains(self, p: Position) -> bool {
        (0..3).all(|i| self.lo[i] <= p[i] && p[i] < self.hi[i])
    }
    pub fn contains_box(self, b: Self) -> bool {
        (0..3).all(|i| self.lo[i] <= b.lo[i] && b.hi[i] <= self.hi[i])
    }
    pub fn dimensions(self) -> Result<[usize; 3], VolumeError> {
        let mut d = [0; 3];
        for (i, v) in d.iter_mut().enumerate() {
            *v = usize::try_from(i128::from(self.hi[i]) - i128::from(self.lo[i]))
                .map_err(|_| VolumeError::SizeOverflow)?;
        }
        Ok(d)
    }
    pub fn sample_count(self) -> Result<usize, VolumeError> {
        self.dimensions()?.into_iter().try_fold(1usize, |a,b| a.checked_mul(b).ok_or(VolumeError::SizeOverflow))
    }
    pub fn positions(self) -> impl Iterator<Item = Position> {
        (self.lo[2]..self.hi[2]).flat_map(move |z|
            (self.lo[1]..self.hi[1]).flat_map(move |y|
                (self.lo[0]..self.hi[0]).map(move |x| [x,y,z])))
    }
}

/// Exact pitch of 1 / samples_per_metre metres; no implicit resampling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Pitch(NonZeroU32);
impl Pitch {
    pub fn new(samples_per_metre: u32) -> Option<Self> { NonZeroU32::new(samples_per_metre).map(Self) }
    pub fn terrain() -> Self { Self::new(crate::SUBUNITS as u32).expect("nonzero terrain scale") }
    pub fn samples_per_metre(self) -> u32 { self.0.get() }
    pub fn metres(self) -> f64 { 1.0 / f64::from(self.0.get()) }
}

/// Global static lattice or independently identified local coordinate frame.
/// Poses are intentionally not part of the sample storage contract.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Frame { Terrain, Local(u64) }
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Descriptor { pub bounds: Bounds, pub pitch: Pitch, pub frame: Frame }

pub trait ReadVolume {
    fn descriptor(&self) -> Descriptor;
    /// None outside the descriptor; Some(AIR) is a valid empty sample.
    fn sample(&self, p: Position) -> Option<Material>;
}
pub trait EditVolume: ReadVolume {
    /// Rejected fills leave storage unchanged.
    fn fill(&mut self, bounds: Bounds, material: Material) -> Result<(), VolumeError>;
}

pub struct DenseVolume {
    desc: Descriptor,
    dims: [usize; 3],
    cells: Vec<Material>,
}
impl DenseVolume {
    pub fn new(desc: Descriptor, byte_budget: usize) -> Result<Self, VolumeError> {
        let dims = desc.bounds.dimensions()?;
        let count = desc.bounds.sample_count()?;
        let bytes = count.checked_mul(std::mem::size_of::<Material>()).ok_or(VolumeError::SizeOverflow)?;
        if bytes > byte_budget { return Err(VolumeError::BudgetExceeded); }
        let mut cells = Vec::new();
        cells.try_reserve_exact(count).map_err(|_| VolumeError::AllocationFailed)?;
        cells.resize(count, AIR);
        Ok(Self { desc, dims, cells })
    }
    fn index(&self, p: Position) -> Option<usize> {
        if !self.desc.bounds.contains(p) { return None; }
        let lo = self.desc.bounds.lo();
        let [x,y,z] = std::array::from_fn(|i| (i128::from(p[i])-i128::from(lo[i])) as usize);
        Some(x + self.dims[0] * (y + self.dims[1] * z))
    }
    pub fn set(&mut self, p: Position, m: Material) -> Result<(), VolumeError> {
        let i = self.index(p).ok_or(VolumeError::OutsideBounds)?;
        self.cells[i] = m;
        Ok(())
    }
    pub fn samples(&self) -> &[Material] { &self.cells }
    pub fn payload_bytes(&self) -> usize { self.cells.len() * std::mem::size_of::<Material>() }
}
impl ReadVolume for DenseVolume {
    fn descriptor(&self) -> Descriptor { self.desc }
    fn sample(&self, p: Position) -> Option<Material> { self.index(p).map(|i| self.cells[i]) }
}
impl EditVolume for DenseVolume {
    fn fill(&mut self, b: Bounds, m: Material) -> Result<(), VolumeError> {
        if !self.desc.bounds.contains_box(b) { return Err(VolumeError::OutsideBounds); }
        for p in b.positions() { self.set(p,m)?; }
        Ok(())
    }
}

/// Bounded view of existing authoritative terrain. No octree pointers exposed.
pub struct TerrainView<'a> { world: &'a World, desc: Descriptor }
impl<'a> TerrainView<'a> {
    pub fn new(world: &'a World, bounds: Bounds) -> Self {
        Self { world, desc: Descriptor { bounds, pitch: Pitch::terrain(), frame: Frame::Terrain } }
    }
}
impl ReadVolume for TerrainView<'_> {
    fn descriptor(&self) -> Descriptor { self.desc }
    fn sample(&self, p: Position) -> Option<Material> {
        self.desc.bounds.contains(p).then(|| self.world.get(p))
    }
}
pub struct TerrainEdit<'a> { world: &'a mut World, desc: Descriptor }
impl<'a> TerrainEdit<'a> {
    pub fn new(world: &'a mut World, bounds: Bounds) -> Self {
        Self { world, desc: Descriptor { bounds, pitch: Pitch::terrain(), frame: Frame::Terrain } }
    }
}
impl ReadVolume for TerrainEdit<'_> {
    fn descriptor(&self) -> Descriptor { self.desc }
    fn sample(&self, p: Position) -> Option<Material> {
        self.desc.bounds.contains(p).then(|| self.world.get(p))
    }
}
impl EditVolume for TerrainEdit<'_> {
    fn fill(&mut self, b: Bounds, m: Material) -> Result<(), VolumeError> {
        if !self.desc.bounds.contains_box(b) { return Err(VolumeError::OutsideBounds); }
        self.world.fill_box(b.lo(), b.hi(), m);
        Ok(())
    }
}

/// Exact material-only extraction. Frame, pitch and sample coordinates retained.
pub fn extract(src: &impl ReadVolume, b: Bounds, byte_budget: usize) -> Result<DenseVolume, VolumeError> {
    let desc = src.descriptor();
    if !desc.bounds.contains_box(b) { return Err(VolumeError::OutsideBounds); }
    let mut dst = DenseVolume::new(Descriptor { bounds: b, ..desc }, byte_budget)?;
    for p in b.positions() {
        dst.set(p, src.sample(p).ok_or(VolumeError::OutsideBounds)?)?;
    }
    Ok(dst)
}

/// Paste exact material samples, including air. Validate destination bounds and
/// lattice before changing anything. X runs reduce repeated sparse-tree edits.
/// Built-in destinations cannot reject an in-bounds run; external implementations
/// may reject later runs, so this is not a generic multi-operation transaction.
pub fn paste(src: &DenseVolume, dst: &mut impl EditVolume) -> Result<(), VolumeError> {
    let s = src.descriptor();
    let d = dst.descriptor();
    if s.pitch != d.pitch || s.frame != d.frame { return Err(VolumeError::LatticeMismatch); }
    if !d.bounds.contains_box(s.bounds) { return Err(VolumeError::OutsideBounds); }
    let [lx,ly,lz] = s.bounds.lo();
    let [hx,hy,hz] = s.bounds.hi();
    for z in lz..hz { for y in ly..hy {
        let mut x = lx;
        while x < hx {
            let m = src.sample([x,y,z]).expect("validated source");
            let mut end = x+1;
            while end < hx && src.sample([end,y,z]) == Some(m) { end += 1; }
            dst.fill(Bounds::new([x,y,z],[end,y+1,z+1])?,m)?;
            x = end;
        }
    }}
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn bounds() -> Bounds { Bounds::new([-3,29,30],[4,35,37]).unwrap() }
    #[test]
    fn exact_signed_roundtrip_including_air() {
        let b = bounds();
        let mut a = World::default();
        a.fill_box(b.lo(), b.hi(), 3);
        a.set([-1,32,32], AIR);
        a.set([2,34,36], u16::MAX);
        let dense = extract(&TerrainView::new(&a,b),b,4096).unwrap();
        let mut target = World::default();
        target.fill_box(b.lo(),b.hi(),2);
        target.set([4,34,36],7);
        paste(&dense,&mut TerrainEdit::new(&mut target,b)).unwrap();
        for p in b.positions() { assert_eq!(a.get(p),target.get(p)); }
        assert_eq!(target.get([4,34,36]),7);
    }
    #[test]
    fn bounds_and_budget() {
        assert_eq!(Bounds::new([0;3],[0;3]),Err(VolumeError::InvalidBounds));
        let huge = Bounds::new([i64::MIN;3],[i64::MAX;3]).unwrap();
        assert_eq!(huge.sample_count(),Err(VolumeError::SizeOverflow));
        let desc = Descriptor { bounds: bounds(), pitch: Pitch::terrain(), frame: Frame::Terrain };
        assert!(matches!(DenseVolume::new(desc,1),Err(VolumeError::BudgetExceeded)));
        let mut d = DenseVolume::new(desc,4096).unwrap();
        assert_eq!(d.sample([-3,29,30]),Some(AIR));
        assert_eq!(d.sample([4,29,30]),None);
        assert_eq!(d.fill(Bounds::new([-4,29,30],[0,30,31]).unwrap(),2),Err(VolumeError::OutsideBounds));
        assert!(d.samples().iter().all(|&m| m == AIR));
    }
    #[test]
    fn local_pitch_and_frame_not_implicitly_converted() {
        let b = bounds();
        let desc = Descriptor { bounds:b, pitch:Pitch::new(64).unwrap(), frame:Frame::Local(42) };
        let mut local = DenseVolume::new(desc,4096).unwrap();
        local.fill(b,3).unwrap();
        assert_eq!(desc.pitch.metres(),0.015625);
        let mut w = World::default();
        assert_eq!(paste(&local,&mut TerrainEdit::new(&mut w,b)),Err(VolumeError::LatticeMismatch));
        assert_eq!(w.brick_count(),0);
        let copy = extract(&local,b,4096).unwrap();
        assert_eq!(copy.descriptor(),desc);
        assert_eq!(copy.samples(),local.samples());
    }
}
