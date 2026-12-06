//! Stable material IDs and shared definitions; no per-voxel property duplication.
use crate::{Material, AIR};
use std::collections::BTreeMap;

#[derive(Debug, Clone, PartialEq)]
pub struct MaterialDefinition {
    pub name: String,
    pub albedo: [f32; 3],
    pub roughness: f32,
    pub density_kg_m3: f32,
    pub friction: f32,
    pub restitution: f32,
    pub emissive: [f32; 3],
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MaterialError { ReservedAir, DuplicateId, InvalidProperties }
#[derive(Default)]
pub struct MaterialRegistry { entries: BTreeMap<Material, MaterialDefinition> }
impl MaterialRegistry {
    pub fn register(&mut self, id: Material, d: MaterialDefinition) -> Result<(), MaterialError> {
        if id == AIR { return Err(MaterialError::ReservedAir); }
        if self.entries.contains_key(&id) { return Err(MaterialError::DuplicateId); }
        let unit = |v: f32| v.is_finite() && (0.0..=1.0).contains(&v);
        let nonnegative = |v: f32| v.is_finite() && v >= 0.0;
        if d.name.trim().is_empty() || !d.albedo.into_iter().all(unit) ||
            !unit(d.roughness) || !nonnegative(d.density_kg_m3) ||
            !nonnegative(d.friction) || !unit(d.restitution) ||
            !d.emissive.into_iter().all(nonnegative) {
            return Err(MaterialError::InvalidProperties);
        }
        self.entries.insert(id,d);
        Ok(())
    }
    pub fn get(&self,id: Material) -> Option<&MaterialDefinition> { self.entries.get(&id) }
    pub fn is_known(&self,id: Material) -> bool { id == AIR || self.entries.contains_key(&id) }
    pub fn iter(&self) -> impl Iterator<Item=(Material,&MaterialDefinition)> {
        self.entries.iter().map(|(&id,d)| (id,d))
    }
    /// Prototype defaults, not calibrated physical material measurements.
    pub fn sandbox() -> Self {
        let mut r = Self::default();
        for (id,name,albedo,density) in [
            (1,"Grass",[0.22,0.55,0.16],1100.0),
            (2,"Soil",[0.42,0.26,0.12],1600.0),
            (3,"Stone",[0.52,0.54,0.57],2600.0),
            (4,"Wood",[0.66,0.32,0.11],650.0),
            (5,"Luminous",[0.8,0.32,0.06],2400.0),
            (6,"Pine needles",[0.085,0.28,0.17],350.0),
            (7,"Young pine needles",[0.20,0.40,0.20],350.0),
        ] {
            r.register(id,MaterialDefinition { name:name.into(),albedo,roughness:0.85,
                density_kg_m3:density,friction:0.65,restitution:0.1,emissive:if id==5 {[1.0,0.55,0.12]}else{[0.0;3]} })
                .expect("valid built-in definition");
        }
        r
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stable_ids_and_validation() {
        let mut r = MaterialRegistry::sandbox();
        assert!(r.is_known(AIR));
        assert!(r.get(AIR).is_none());
        assert!(!r.is_known(99));
        let d = r.get(3).unwrap().clone();
        assert_eq!(r.register(AIR,d.clone()),Err(MaterialError::ReservedAir));
        assert_eq!(r.register(3,d.clone()),Err(MaterialError::DuplicateId));
        let mut bad = d.clone(); bad.density_kg_m3 = f32::NAN;
        assert_eq!(r.register(99,bad),Err(MaterialError::InvalidProperties));
        r.register(99,d).unwrap();
        assert_eq!(r.iter().count(),8);
        assert_eq!(r.get(5).unwrap().emissive,[1.0,0.55,0.12]);
    }
}
