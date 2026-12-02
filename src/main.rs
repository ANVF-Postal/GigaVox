use gigavox::World;

fn main() {
    let mut world = World::default();
    world.set([0, 0, 0], 1);
    world.set([-1, 0, 0], 2);
    println!("GigaVox {} — CPU foundation", env!("CARGO_PKG_VERSION"));
    println!("Allocated bricks: {}", world.brick_count());
    println!("Sample materials: {}, {}", world.get([0, 0, 0]), world.get([-1, 0, 0]));
    println!("Renderer not implemented yet.");
}
