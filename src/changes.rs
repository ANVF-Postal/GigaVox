//! Revisioned accepted edits, independent of render cache encoding.
use crate::{Material, Position, EDGE};
use crate::volume::{Bounds, EditVolume, VolumeError};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Fill { pub bounds: Bounds, pub material: Material }
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Revision(u64);
impl Revision { pub fn value(self) -> u64 { self.0 } }
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Change {
    pub before: Revision,
    pub after: Revision,
    pub fill: Fill,
}
impl Change {
    /// Root coordinates for terrain cache invalidation, not voxel positions.
    pub fn terrain_roots(&self) -> impl Iterator<Item=Position> {
        let lo = self.fill.bounds.lo().map(|v| v.div_euclid(EDGE as i64));
        let hi = self.fill.bounds.hi().map(|v| (v-1).div_euclid(EDGE as i64));
        (lo[2]..=hi[2]).flat_map(move |z| (lo[1]..=hi[1]).flat_map(move |y|
            (lo[0]..=hi[0]).map(move |x| [x,y,z])))
    }
}
#[derive(Default)]
pub struct ChangeTracker { current: Revision }
impl ChangeTracker {
    pub fn current(&self) -> Revision { self.current }
    pub fn is_current(&self, revision: Revision) -> bool { self.current == revision }
    /// Prepare before mutation; publish only after all required caches accept it.
    pub fn prepare(&self, expected: Revision, fill: Fill) -> Result<Change,VolumeError> {
        if !self.is_current(expected) { return Err(VolumeError::StaleRevision); }
        let after = Revision(expected.0.checked_add(1).ok_or(VolumeError::RevisionExhausted)?);
        Ok(Change { before:expected,after,fill })
    }
    pub fn publish(&mut self, change: &Change) -> Result<(),VolumeError> {
        if self.current != change.before { return Err(VolumeError::StaleRevision); }
        if self.current.0.checked_add(1) != Some(change.after.0) { return Err(VolumeError::StaleRevision); }
        self.current = change.after;
        Ok(())
    }
    /// Single-owner CPU fill: rejection leaves revision unchanged.
    pub fn apply(&mut self, dst: &mut impl EditVolume, expected: Revision, fill: Fill) -> Result<Change,VolumeError> {
        let change = self.prepare(expected,fill)?;
        dst.fill(fill.bounds,fill.material)?;
        self.publish(&change)?;
        Ok(change)
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::{World,volume::TerrainEdit};
    #[test]
    fn rejects_stale_and_invalid_edits_without_advancing() {
        let mut w = World::default();
        let mut t = ChangeTracker::default();
        let b = Bounds::new([-32;3],[32;3]).unwrap();
        let fill = Fill { bounds:Bounds::new([-1;3],[1;3]).unwrap(),material:3 };
        let zero = t.current();
        let c = t.apply(&mut TerrainEdit::new(&mut w,b),zero,fill).unwrap();
        assert_eq!(c.after.value(),1);
        assert_eq!(c.terrain_roots().count(),8);
        assert_eq!(t.apply(&mut TerrainEdit::new(&mut w,b),zero,fill),Err(VolumeError::StaleRevision));
        let outside = Fill { bounds:Bounds::new([32;3],[33;3]).unwrap(),material:2 };
        assert_eq!(t.apply(&mut TerrainEdit::new(&mut w,b),c.after,outside),Err(VolumeError::OutsideBounds));
        assert_eq!(t.current(),c.after);
        assert_eq!(w.get([32;3]),0);
        assert_eq!(w.get([-1;3]),3);
    }
}
