use gigavox::{World, AIR};
use gigavox::volume::{Bounds, DenseVolume, Descriptor, Frame, Pitch, ReadVolume, EditVolume, TerrainView, TerrainEdit, extract, paste};
use gigavox::material::MaterialRegistry;
use gigavox::changes::{ChangeTracker, Fill};
use gigavox::objects::{VoxelObject,Pose};
use glam::{DVec3,DQuat};

fn main() {
    let mut world = World::default();
    let bounds = Bounds::new([-4;3],[4;3]).unwrap();
    let mut tracker = ChangeTracker::default();
    let revision = tracker.current();
    let change = tracker.apply(&mut TerrainEdit::new(&mut world,bounds),revision,
        Fill { bounds,material:3 }).unwrap();
    let mut dense = extract(&TerrainView::new(&world,bounds),bounds,4096).unwrap();
    dense.set([0;3],AIR).unwrap();
    paste(&dense,&mut TerrainEdit::new(&mut world,bounds)).unwrap();
    assert_eq!(world.get([0;3]),AIR);
    let materials = MaterialRegistry::sandbox();
    let desc = Descriptor { bounds:Bounds::new([0;3],[64;3]).unwrap(),pitch:Pitch::new(64).unwrap(),frame:Frame::Local(1) };
    let mut local = DenseVolume::new(desc,1024*1024).unwrap();
    local.fill(Bounds::new([0;3],[8;3]).unwrap(),4).unwrap();
    println!("GigaVox {} — Matter Framework CPU demo",env!("CARGO_PKG_VERSION"));
    println!("Revision {} touched {} roots",change.after.value(),change.terrain_roots().count());
    println!("Exact terrain round trip: {} samples, {} bytes; carved sample {}",dense.samples().len(),dense.payload_bytes(),world.get([0;3]));
    println!("Local volume: {} cm pitch, {} samples, {} bytes",local.descriptor().pitch.metres()*100.0,local.samples().len(),local.payload_bytes());
    println!("Registered materials: {}",materials.iter().count());
    let pose=Pose::new(DVec3::new(10.0,2.0,-5.0),DQuat::from_rotation_y(std::f64::consts::FRAC_PI_2)).unwrap();
    let mut object=VoxelObject::new(1,pose,local,2*1024*1024).unwrap();
    object.attributes_mut().enable_color().unwrap();
    object.attributes_mut().enable_normal().unwrap();
    object.attributes_mut().color_mut().unwrap().set([0;3],[220,100,40,255]).unwrap();
    let origin=pose.point_to_world(DVec3::new(-1.0,0.05,0.05));
    let direction=pose.point_to_world(DVec3::new(0.0,0.05,0.05))-origin;
    let hit=object.raycast(origin,direction,3.0).unwrap();
    let mass=object.mass(&materials).unwrap().unwrap();
    println!("Independent object {}: hit {:?} at {:.3} m, mass {:.4} kg, optional channels {} bytes",object.id(),hit.cell,hit.distance_m,mass.kg,object.attributes().bytes());
    println!("Run cargo run --release --bin viewer for the interactive terrain.");
}
