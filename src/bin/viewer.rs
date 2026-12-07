#[path = "../tool_menu.rs"]
mod tool_menu;
use gigavox::fluid;
use gigavox::{
    artistry::{self, Natural},
    micro_demo,
    micro_tree::MicroTree,
    objects::{ObjectHit, Pose, VoxelObject},
};
use glam::{DQuat, DVec3, Vec3};
use std::{collections::HashSet, sync::Arc, time::Instant};
use winit::{
    event::{DeviceEvent, MouseButton, MouseScrollDelta},
    window::CursorGrabMode,
};
#[path = "../gpu_bricks.rs"]
mod gpu_bricks;
#[path = "../picking.rs"]
mod picking;
use gpu_bricks::{page_words, Pool, MAX_TILES};
#[path = "../streaming.rs"]
mod streaming;
use streaming::{Integration, Prepared, UploadCursor};
#[path = "../player.rs"]
mod player;
use gigavox::changes::{ChangeTracker, Fill};
use gigavox::material::MaterialRegistry;
use gigavox::ravine::generate as generate_region;
use gigavox::residency::{generate_incoming, in_window, record_edit, terrain_height, EditJournal};
use gigavox::volume::{Bounds, ReadVolume};
use gigavox::{brook, forest, ravine, rigid, World};
use player::{Player, Terrain};
use winit::{
    event::{ElementState, Event, WindowEvent},
    event_loop::EventLoop,
    keyboard::{KeyCode, PhysicalKey},
    window::WindowBuilder,
};

// Upload at most 4 MiB and 64 queue writes per redraw, excluding the GPU copy.
const UPLOAD_WORDS: usize = 1024 * 1024;
const UPLOAD_WRITES: usize = 64;
struct UploadState {
    next: [i64; 2],
    tiles: i64,
    prepared: Prepared,
    cursor: UploadCursor,
    page_position: usize,
    node_bytes: usize,
    frames: usize,
    max_batch_ms: f64,
    start: Instant,
}
const MAX_OBJECTS: usize = 8 + rigid::SLOTS;
const LIGHT_OFFSET: usize = 6 + MAX_OBJECTS * 4;
const CAMERA_VECTORS: usize = LIGHT_OFFSET + 5;
const CAMERA_BYTES: u64 = (CAMERA_VECTORS * 16) as u64;

fn terrain_shader() -> String {
    format!(
        "const ROOT_EDGE: i32 = {};\nconst ROOT_LEVEL: u32 = {}u;\n{}\n{}",
        gigavox::EDGE,
        gigavox::ROOT_LEVEL,
        gigavox::terrain_color::shader_source(),
        include_str!("../first_light.wgsl")
    )
}

const TERRAIN_SCALE: f32 = gigavox::SUBUNITS as f32;
const FLY_REACH_M: f32 = 512.0;
const WALK_REACH_M: f32 = 6.0;

fn detail_plot_eye() -> Vec3 {
    Vec3::new(
        -3.0,
        ravine::top(-48, -48) as f32 / TERRAIN_SCALE + 1.8,
        -3.0,
    )
}
fn spring_view() -> (Vec3, Vec3) {
    (
        Vec3::new(5.0, 13.4, 1.0),
        Vec3::new(-0.2, -0.75, 1.0).normalize(),
    )
}
fn pine_view() -> (Vec3, Vec3) {
    let y = ravine::top(96, -64) as f32 / TERRAIN_SCALE;
    (Vec3::new(5.83, y + 0.75, -6.0), Vec3::Z)
}

fn initial_world(journal: &EditJournal) -> World {
    let mut world = World::default();
    for rz in -1..3 {
        for rx in -1..3 {
            generate_region(&mut world, rx, rz);
            gigavox::residency::replay_region(&mut world, journal, [rx, rz]);
        }
    }
    world
}

fn prepare_body(
    leaves: &[gigavox::detachment::Leaf],
    id: u64,
    slot: usize,
    offset: usize,
    limit: usize,
) -> Option<(rigid::Body, MicroTree)> {
    if slot >= rigid::SLOTS {
        return None;
    }
    let (mut body, mesh) = rigid::Body::from_leaves(leaves, id)?;
    if mesh.words().len() > limit.saturating_sub(offset) {
        return None;
    }
    body.render_offset = offset;
    Some((body, mesh))
}

fn main() {
    pollster::block_on(run());
}
async fn run() {
    let water_demo = std::env::args_os().any(|arg| arg == "--water-demo");
    let save_path = std::env::var_os("GIGAVOX_SAVE")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| "spring-ravine.save".into());
    let mut journal = if water_demo {
        EditJournal::default()
    } else {
        match gigavox::save::load(&save_path) {
            Ok(journal) => journal,
            Err(error) => {
                eprintln!("Cannot load {}: {error}", save_path.display());
                return;
            }
        }
    };
    let mut saved_journal = journal.clone();
    let mut save_dirty = false;
    let events = EventLoop::new().unwrap();
    let window = Arc::new(
        WindowBuilder::new()
            .with_title("GigaVox | First Light")
            .with_inner_size(winit::dpi::LogicalSize::new(960, 540))
            .build(&events)
            .unwrap(),
    );
    let instance = wgpu::Instance::default();
    let surface = instance.create_surface(window.clone()).unwrap();
    let adapter = instance
        .request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            compatible_surface: Some(&surface),
            force_fallback_adapter: false,
        })
        .await
        .expect("No compatible GPU");
    println!("GPU: {:?}", adapter.get_info());
    let (device, queue) = adapter
        .request_device(
            &wgpu::DeviceDescriptor {
                label: Some("GigaVox"),
                required_features: wgpu::Features::empty(),
                required_limits: wgpu::Limits::default(),
            },
            None,
        )
        .await
        .expect("GPU device creation failed");
    let size = window.inner_size();
    let mut config = surface
        .get_default_config(&adapter, size.width.max(1), size.height.max(1))
        .unwrap();
    let caps = surface.get_capabilities(&adapter);
    if let Some(format) = caps.formats.iter().copied().find(|f| f.is_srgb()) {
        config.format = format;
    }
    surface.configure(&device, &config);
    let (mut world, mut fluid) = if water_demo {
        fluid::dam_demo()
    } else {
        (initial_world(&journal), fluid::Fluid::default())
    };
    let mut window_min = [-1i64, -1i64];
    let mut tiles = 4i64;
    let mut requested_tiles = tiles;
    // Bounded arena reserve; child groups are recycled on root-local edits.
    let limits = device.limits();
    let max_arena_words = (u64::from(limits.max_storage_buffer_binding_size)
        .min(limits.max_buffer_size)
        / 4) as usize;
    // The crystals are resolution test fixtures. Natural assets share PITCH.
    let detail_caps = [0usize, 32, 16, 8];
    let detail_names = ["Native", "32/m", "16/m", "8/m"];
    let mut detail = 0usize;
    let origins = [
        DVec3::new(128.0, terrain_height(128, 128) as f64 + 3.0, 128.0),
        DVec3::new(131.0, terrain_height(131, 128) as f64 + 3.0, 128.0),
        DVec3::new(134.0, terrain_height(134, 128) as f64 + 3.0, 128.0),
        DVec3::new(138.0, terrain_height(140, 130) as f64 + 1.0, 128.0),
        DVec3::new(143.0, terrain_height(143, 128) as f64 + 1.0, 128.0),
        DVec3::new(145.0, terrain_height(145, 128) as f64 + 1.0, 128.0),
    ];
    let names = [
        "Blue crystal",
        "Amber crystal",
        "Violet crystal",
        "Branching tree",
        "Mossy rock",
        "Fern",
    ];
    let mut exhibits = vec![
        micro_demo::exhibit(origins[0]),
        micro_demo::crystal(2, origins[1], 256),
        micro_demo::crystal(3, origins[2], 32),
        artistry::generate(Natural::Tree, 4, origins[3], 42),
        artistry::generate(Natural::Rock, 5, origins[4], 43),
        artistry::generate(Natural::Fern, 6, origins[5], 44),
    ];
    assert!(exhibits.len() + 2 + rigid::SLOTS == MAX_OBJECTS);
    let edges: Vec<usize> = exhibits
        .iter()
        .map(|o| o.volume().descriptor().bounds.dimensions().unwrap()[0])
        .collect();
    let pitches: Vec<usize> = exhibits
        .iter()
        .map(|o| o.volume().descriptor().pitch.samples_per_metre() as usize)
        .collect();
    let mut exhibit_angles = vec![0.45f64, 0.45, 0.45, 0.0, 0.0, 0.0];
    let mut active_exhibit = 0usize;
    let mut show_exhibit = false;
    let mut trees: Vec<_> = exhibits
        .iter()
        .zip(&edges)
        .map(|(obj, &edge)| MicroTree::build(edge, &micro_demo::packed(obj)))
        .collect();
    let mut offsets = vec![0usize; exhibits.len()];
    let mut object_data = Vec::<u32>::new();
    for (i, obj) in exhibits.iter().enumerate() {
        offsets[i] = object_data.len();
        object_data.extend_from_slice(trees[i].words());
        println!(
            "Asset {} {}: {}^3, {:.4} mm pitch, {} sparse GPU bytes vs {} dense bytes",
            obj.id(),
            names[i],
            edges[i],
            1000.0 / pitches[i] as f64,
            trees[i].words().len() * 4,
            edges[i].pow(3) * 4
        );
    }
    let water_slot = exhibits.len();
    let mut water = brook::Brook::new();
    let mut water_dirty = true;
    let water_offset = object_data.len();
    let water_capacity = brook::Brook::max_mesh_words().max(fluid::MESH_WORDS);
    object_data.resize(water_offset + water_capacity, 0);

    let mut water_clock = 0.0;
    let grass_slot = water_slot + 1;
    let grass_capacity = MicroTree::build(
        gigavox::meadow::EDGE,
        &vec![1; gigavox::meadow::EDGE.pow(3)],
    )
    .words()
    .len();
    let grass_base = object_data.len();
    object_data.resize(grass_base + gigavox::meadow::FRAMES * grass_capacity, 0);
    let mut grass_dirty = true;
    let body_base = object_data.len();
    let mut body_end = body_base;
    let mut body_meshes = Vec::new();
    let body_limit = (body_end + rigid::ARENA_WORDS)
        .min(max_arena_words)
        .min(1 << 24);
    let mut bodies: Vec<rigid::Body> = Vec::new();
    let saved_cuts = saved_journal
        .iter()
        .filter(|(tile, _)| in_window(**tile, window_min, tiles))
        .flat_map(|(_, edits)| {
            edits
                .iter()
                .filter_map(|&(lo, hi, material)| (material == 0).then_some((lo, hi)))
        });
    let unsupported =
        gigavox::detachment::disconnected_after_cuts(&world, saved_cuts, window_min, tiles);
    for leaves in unsupported {
        let Some((body, mesh)) = prepare_body(
            &leaves,
            100 + bodies.len() as u64,
            bodies.len(),
            body_end,
            body_limit,
        ) else {
            eprintln!("A disconnected piece in the save exceeds the rigid-body capacity");
            continue;
        };
        for leaf in leaves {
            world.set_cell(leaf.lo, leaf.edge.trailing_zeros(), 0);
            record_edit(&mut journal, leaf.lo, leaf.hi(), 0);
        }
        body_end += mesh.words().len();
        object_data.extend_from_slice(mesh.words());
        bodies.push(body);
        body_meshes.push(mesh);
    }
    let mut held_body: Option<usize> = None;
    let mut grip_target: Option<DVec3> = None;
    let mut physics_time = 0.0;

    assert!(
        object_data.len() <= max_arena_words && object_data.len() <= 1 << 24,
        "Object cache exceeds binding or exact offset limit"
    );
    let object_buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("Independent microvoxel arena"),
        size: (body_limit * 4) as u64,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&object_buffer, 0, bytemuck::cast_slice(&object_data));
    println!("Micro Matter arena: {} bytes; F7 visit, F10 select next, F8 rotate selected, F9 toggle all",object_data.len()*4);
    drop(object_data);
    let mut pool = Pool::from_window(&world, window_min, tiles);
    let mut pending: Option<([i64; 2], i64, std::sync::mpsc::Receiver<(World, usize)>)> = None;
    let mut integrating: Option<(
        [i64; 2],
        i64,
        Instant,
        std::sync::mpsc::Receiver<Integration>,
    )> = None;
    let mut uploading: Option<UploadState> = None;
    let mut spare: Option<(wgpu::Buffer, wgpu::Buffer)> = None;
    let mut held_counts = (0usize, 0usize);
    println!("CPU bricks: {}; GPU bricks: {} active ({} uniform); GPU node words: {}; used GPU payload: {} bytes including page tables",world.brick_count(),pool.active(),pool.uniform(),pool.cells.len(),pool.bytes());
    assert!(
        pool.cells.len() <= max_arena_words,
        "Initial terrain exceeds GPU storage binding limit"
    );
    let tight = std::env::var_os("GIGAVOX_TIGHT_ARENA").is_some();
    let mut arena_words = if tight {
        pool.cells.len()
    } else {
        (pool.cells.len() + 262144)
            .next_power_of_two()
            .min(max_arena_words)
    };
    let mut grid = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("Adaptive node arena"),
        size: (arena_words * 4) as u64,
        usage: wgpu::BufferUsages::STORAGE
            | wgpu::BufferUsages::COPY_DST
            | wgpu::BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });
    queue.write_buffer(&grid, 0, bytemuck::cast_slice(&pool.cells));
    println!("Reserved node arena: {} bytes", arena_words * 4);
    let mut pages = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("Page table"),
        size: (page_words(MAX_TILES) * 4) as u64,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&pages, 0, bytemuck::cast_slice(&pool.pages));
    let camera = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("Camera"),
        size: CAMERA_BYTES,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("Voxel DDA"),
        source: wgpu::ShaderSource::Wgsl(terrain_shader().into()),
    });
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label: Some("Raycast"),
        layout: None,
        vertex: wgpu::VertexState {
            module: &shader,
            entry_point: "vs",
            buffers: &[],
        },
        fragment: Some(wgpu::FragmentState {
            module: &shader,
            entry_point: "fs",
            targets: &[Some(wgpu::ColorTargetState {
                format: config.format,
                blend: None,
                write_mask: wgpu::ColorWrites::ALL,
            })],
        }),
        primitive: Default::default(),
        depth_stencil: None,
        multisample: Default::default(),
        multiview: None,
    });
    let mut bind = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: None,
        layout: &pipeline.get_bind_group_layout(0),
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: grid.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: camera.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: pages.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: object_buffer.as_entire_binding(),
            },
        ],
    });
    let start = Instant::now();
    let mut report = Instant::now();
    let mut frames = 0u32;
    let mut nodes = world.node_count();
    let mut edit_bytes = 0usize;
    let mut orbit = true;
    let mut angle = 0.6f32;
    let mut last = Instant::now();
    let mut minimized = false;
    let mut free = true;
    let mut player: Option<Player> = None;
    let mut captured = false;
    let mut keys = HashSet::new();
    let mut eye = detail_plot_eye();
    let mut yaw = std::f32::consts::FRAC_PI_4;
    let mut pitch = -0.25f32;
    if water_demo {
        eye = Vec3::new(1.8, 4.8, -1.2);
        let aim = (Vec3::new(1.2, 1.35, 0.25) - eye).normalize();
        yaw = aim.z.atan2(aim.x);
        pitch = aim.y.asin();
    }
    let mut speed = 3.0f32;
    let mut material = 3u16;
    let materials = MaterialRegistry::sandbox();
    let lamp = materials.get(5).expect("luminous material");
    let lamp_color = lamp.albedo;
    let lamp_emission = lamp.emissive;
    let shadow_ranges = [0.0f32, 64.0, 256.0, 1024.0];
    let mut shadow_level = 2usize;
    let ao_counts = [0u32, 2, 4, 8];
    let mut ao_level = 1usize;
    let mut sun_azimuth = 35.0f32;
    let elevations = [15.0f32, 35.0, 55.0, 75.0];
    let mut sun_elevation = 2usize;
    let mut changes = ChangeTracker::default();
    let mut vsync = true;
    let mut reference = false;
    let mut terrain_lod = false;
    let mut lod_anchor: Option<[f32; 2]> = None;
    let mut streaming = !water_demo;
    let mut brush = if water_demo {
        3
    } else {
        gigavox::SUBUNITS.trailing_zeros()
    };
    let mut snap = 0u32;
    let mut aligned = true;
    let can_uncap = caps.present_modes.contains(&wgpu::PresentMode::Immediate);
    println!("Tab: orbit/free flight; P: walk/free flight; WASD: move; Space: jump or pause orbit; E/Q: fly up/down; Shift: move faster; wheel: flight speed; 1-5: material; H: shadow range; J: AO samples; K: rotate sun; L: sun elevation; left/right: remove/place; middle: grab/throw; hold Alt: steady the grip while aiming a cut; F1: visit forest clearing; T: visit a cuttable pine; I: visit spring waterfall; Ctrl+S: save terrain; F2: toggle VSync (if supported); F3: toggle reference traversal; F4: toggle streaming; F5/F6: decrease/increase view distance; F7: visit selected exhibit; F8: rotate selected; F9: toggle all; F10: select next; F11: cycle object detail; F12: toggle terrain LOD; Z/X: brush size; C/V: snap size; G: aligned/flexible brush; Esc: toggle mouse look and tools");
    let gui = egui::Context::default();
    let mut gui_input = egui_winit::State::new(
        gui.clone(),
        egui::ViewportId::ROOT,
        window.as_ref(),
        Some(window.scale_factor() as f32),
        None,
    );
    let mut gui_renderer = egui_wgpu::Renderer::new(&device, config.format, None, 1);
    let mut menu = tool_menu::Menu::default();
    menu.particles = true;
    menu.spring = !water_demo;

    let mut fluid_time = 0.;
    let mut fluid_ms = 0.;
    let mut spraying = false;
    let mut cursor = Vec3::new(config.width as f32 * 0.5, config.height as f32 * 0.5, 0.);
    let mut previous_solver = true;
    events.run(move |event, target| {
        macro_rules! command { ($key:expr) => {{ let key=$key; match key {
                                KeyCode::Escape => {
                                    if captured { release(&window); captured=false; keys.clear(); }
                                    else { free=true; captured=capture(&window); }
                                    spraying=false;
                                },
                                KeyCode::Tab => {
                                    free=!free; keys.clear();
                                    player = None;
                                    if !free {eye=Vec3::new(angle.cos()*18.0,19.0,angle.sin()*18.0);}
                                    if free {
                                        let f=(Vec3::new(3.5,10.0,4.0)-eye).normalize();
                                        yaw=f.z.atan2(f.x); pitch=f.y.asin();
                                        captured=capture(&window);
                                    } else { release(&window); captured=false; }
                                },
                                KeyCode::Space => {
                                    if let Some(player) = &mut player {
                                        player.queue_jump();
                                    } else if !free {
                                        orbit = !orbit;
                                    }
                                },
                                KeyCode::KeyS if keys.contains(&KeyCode::ControlLeft) || keys.contains(&KeyCode::ControlRight) => {
                                    keys.remove(&KeyCode::KeyS);
                                    if save_dirty {
                                        save_dirty = !save_terrain(&save_path, &saved_journal);
                                    }
                                },
                                KeyCode::KeyP if free => {
                                    if player.take().is_some() {
                                        keys.clear();
                                    } else if integrating.is_none() && uploading.is_none() {
                                        let terrain = Terrain { world: &world, window: window_min, tiles };
                                        player = Player::from_eye(eye.as_dvec3(), &terrain);
                                        if let Some(player) = &player {
                                            eye = player.eye().as_vec3();
                                            keys.clear();
                                            captured = capture(&window);
                                        } else {
                                            println!("Walking needs room for a 2 m capsule inside the loaded terrain");
                                        }
                                    }
                                },
                                KeyCode::F1 => {
                                    player = None;
                                    free = true;
                                    keys.clear();
                                    captured = capture(&window);
                                    eye = detail_plot_eye();
                                    yaw = std::f32::consts::FRAC_PI_4;
                                    pitch = -0.3;
                                    speed = 3.0;
                                },
                                KeyCode::KeyI | KeyCode::KeyT => {

                                    player = None;
                                    free = true;
                                    keys.clear();
                                    captured = capture(&window);
                                    let at_pine = key == KeyCode::KeyT;
                                    let (target_eye, direction) = if at_pine { pine_view() } else { spring_view() };
                                    eye = target_eye;
                                    yaw = direction.z.atan2(direction.x);
                                    pitch = direction.y.asin();
                                    speed = 3.0;
                                    brush = 3;
                                    aligned = !at_pine;
                                    if at_pine { snap = 0; }
                                },
                                KeyCode::F2 if can_uncap && !minimized => {
                                    vsync=!vsync;
                                    config.present_mode=if vsync {wgpu::PresentMode::Fifo}else{wgpu::PresentMode::Immediate};
                                    surface.configure(&device,&config);
                                },
                                KeyCode::F7 => {
                                    player = None;
                                    free=true;keys.clear();captured=capture(&window);
                                    let size=edges[active_exhibit] as f64/pitches[active_exhibit] as f64;
                                    let target=exhibits[active_exhibit].pose().point_to_world(DVec3::new(0.5,0.45,0.5)*size).as_vec3();
                                    eye=target+Vec3::new(2.2,0.6,2.2)*(size as f32).max(1.0);
                                    let f=(target-eye).normalize();yaw=f.z.atan2(f.x);pitch=f.y.asin();speed=0.8;
                                    println!("Asset {}: {} at {:?}, {}^3, {} samples/m",active_exhibit+1,names[active_exhibit],origins[active_exhibit],edges[active_exhibit],pitches[active_exhibit]);
                                },
                                KeyCode::F8 => {
                                    exhibit_angles[active_exhibit]+=std::f64::consts::FRAC_PI_8;
                                    exhibits[active_exhibit].set_pose(Pose::new(origins[active_exhibit],DQuat::from_rotation_y(exhibit_angles[active_exhibit])).unwrap());
                                },
                                KeyCode::F9 => {show_exhibit=!show_exhibit;},
                                KeyCode::F12 => { terrain_lod = !terrain_lod; println!("Terrain distance LOD: {terrain_lod}"); },
                                KeyCode::F11 => {detail=(detail+1)%detail_caps.len();println!("Object detail: {}; edits require Native or hidden objects",detail_names[detail]);},
                                KeyCode::F10 => {active_exhibit=(active_exhibit+1)%exhibits.len();println!("Selected {}: {} ({}^3); F7 visits",active_exhibit+1,names[active_exhibit],edges[active_exhibit]);},
                                KeyCode::F5 => {requested_tiles=(requested_tiles-2).max(2);println!("Requested window: {requested_tiles} x {requested_tiles} tiles");},
                                KeyCode::F6 => {requested_tiles=(requested_tiles+2).min(MAX_TILES);println!("Requested window: {requested_tiles} x {requested_tiles} tiles");},
                                KeyCode::F4 if !water_demo => {streaming=!streaming;println!("Streaming: {streaming}; an integration already started will finish");},
                                KeyCode::F3 => { reference=!reference; println!("Traversal: {}",if reference {"per-cell reference"} else {"hierarchical"}); },
                                KeyCode::KeyZ => brush=brush.saturating_sub(1),
                                KeyCode::KeyX => brush=(brush+1).min(gigavox::ROOT_LEVEL),
                                KeyCode::KeyG => aligned=!aligned,
                                KeyCode::KeyC => snap=snap.saturating_sub(1),
                                KeyCode::KeyV => snap=(snap+1).min(5),
                                KeyCode::Digit1 => material=1,
                                KeyCode::Digit2 => material=2,
                                KeyCode::Digit3 => material=3,
                                KeyCode::Digit4 => material=4,
                                KeyCode::Digit5 => material=5,
                                KeyCode::KeyH => {shadow_level=(shadow_level+1)%shadow_ranges.len();println!("Sun shadow range: {} m (0=off)",shadow_ranges[shadow_level]);},
                                KeyCode::KeyJ => {ao_level=(ao_level+1)%ao_counts.len();println!("AO rays: {} (0=off)",ao_counts[ao_level]);},
                                KeyCode::KeyK => {sun_azimuth=(sun_azimuth+45.0)%360.0;println!("Sun azimuth: {sun_azimuth:.0} deg");},
                                KeyCode::KeyL => {sun_elevation=(sun_elevation+1)%elevations.len();println!("Sun elevation: {} deg",elevations[sun_elevation]);},
                                _=>{}
                            } }}; }
        match event {
            Event::DeviceEvent {event:DeviceEvent::MouseMotion {delta:(dx,dy)},..} if captured => {
                yaw += dx as f32 * 0.0025;
                pitch = (pitch - dy as f32 * 0.0025).clamp(-1.553,1.553);
            },
            Event::WindowEvent {window_id,event} if window_id==window.id() => {
                if let WindowEvent::CursorMoved{position,..}=&event{cursor=Vec3::new(position.x as f32,position.y as f32,0.);}
                if matches!(event,WindowEvent::MouseInput{state:ElementState::Released,button:MouseButton::Left,..}){spraying=false;}
                if !captured {
                    let response=gui_input.on_window_event(&window,&event);
                    if response.consumed && matches!(event, WindowEvent::MouseInput{..}|WindowEvent::MouseWheel{..}) {spraying=false;return;}
                }
                match event {
                WindowEvent::CloseRequested => target.exit(),
                WindowEvent::KeyboardInput {event,..} => {
                    if let PhysicalKey::Code(key) = event.physical_key {
                        if event.state == ElementState::Released { keys.remove(&key); }
                        else {
                            keys.insert(key);
                            if !event.repeat { command!(key)}
                        }
                    }
                },
                WindowEvent::Focused(false) => { spraying=false;keys.clear(); release(&window); captured=false; },
                WindowEvent::MouseWheel {delta,..} if captured && player.is_none() => {
                    let amount=match delta {MouseScrollDelta::LineDelta(_,y)=>y,MouseScrollDelta::PixelDelta(p)=>p.y as f32/120.0};
                    speed=(speed*1.2f32.powf(amount)).clamp(0.05,80.0);
                },
                WindowEvent::MouseInput {state:ElementState::Pressed,button,..} if free => {
                    let reach = if player.is_some() { WALK_REACH_M } else if terrain_lod && !reference { 24.0 } else { FLY_REACH_M };
                    let aim=aim_direction(direction(yaw,pitch),cursor,&config,captured);
                    if integrating.is_some() || uploading.is_some(){println!("World handoff in progress; retry edit after publication");}
                    else if button==MouseButton::Left && menu.tool==tool_menu::Tool::Spray {spraying=true;}
                    else if button == MouseButton::Middle {
                        let forward = aim;
                        if let Some(index) = held_body.take() {
                            bodies[index].throw(forward.as_dvec3());
                        } else if let Some((index, hit)) = visible_hit(
                            bodies.iter().map(|body| &body.object), &world, eye, forward, window_min, tiles, 6.0
                        ) {
                            let anchor = bodies[index].object.pose().point_to_local(hit.position);
                            bodies[index].grabbed = Some((anchor, hit.distance_m.clamp(2.0, 4.5)));
                            held_body = Some(index);
                        }
                    }
                    else if let Some((index,hit)) = visible_hit(bodies.iter().map(|body| &body.object), &world, eye, aim, window_min, tiles, reach) {
                        if button == MouseButton::Left {
                            let pose=bodies[index].object.pose();
                            let local_direction=pose.direction_to_local(aim.as_dvec3());
                            let before=pose.point_to_local(hit.position)*f64::from(TERRAIN_SCALE)-local_direction*1e-6;
                            let face=picking::Hit{cell:hit.cell,previous:Some(before.floor().as_i64vec3().to_array())};
                            let lo=brush_origin(&face,brush,snap,aligned,false).unwrap();
                            let cut=Bounds::new(lo,lo.map(|v|v+(1i64<<brush))).unwrap();
                            let first_id=bodies.iter().map(|b|b.object.id()).max().unwrap().max(1000)+1;
                            if let Some(parts)=bodies[index].cut(cut,first_id,rigid::SLOTS+1-bodies.len()) {
                                let new_words:usize=parts.iter().map(|(_,m)|m.words().len()).sum();
                                if body_end-body_meshes[index].words().len()+new_words<=body_limit {
                                    bodies.remove(index);
                                    body_meshes.remove(index);
                                    for (body,mesh) in parts { bodies.push(body);body_meshes.push(mesh); }
                                    // Pack surviving mesh ranges together so repeated carving reuses storage.
                                    body_end=body_base;
                                    for (body,mesh) in bodies.iter_mut().zip(&body_meshes) {
                                        if body.render_offset != body_end {
                                            queue.write_buffer(&object_buffer,(body_end*4) as u64,bytemuck::cast_slice(mesh.words()));
                                            body.render_offset=body_end;
                                        }
                                        body_end+=mesh.words().len();
                                    }
                                    held_body=bodies.iter().position(|b|b.grabbed.is_some());
                                } else {eprintln!("Body cut exceeds the mesh budget");}
                            } else { eprintln!("Body cut exceeds the fragment budget"); }
                        }
                    }
                    else if detail!=0 && show_exhibit {println!("Switch F11 to Native detail or hide exhibits (F9) before editing");}
                    else if let Some((i,h))=visible_object_hit(&exhibits,show_exhibit,&world,eye,aim,window_min,tiles,reach){
                        if button==MouseButton::Left{
                            exhibits[i].set(h.cell,0).expect("valid picked sample");
                            let changed=trees[i].remove(h.cell).expect("valid picked index");
                            for &index in &changed{queue.write_buffer(&object_buffer,((offsets[i]+index)*4) as u64,bytemuck::bytes_of(&trees[i].words()[index]));}
                            edit_bytes=changed.len()*4;
                            active_exhibit=i;
                            println!("Object {}: microvoxel removed at {:?}; {edit_bytes} B uploaded (sample and hierarchy summaries)",exhibits[i].id(),h.cell);
                        }
                    }
                    else if let Some(hit)=picking::pick_window(&world,eye*TERRAIN_SCALE,aim,reach*TERRAIN_SCALE,window_min,tiles) {
                        let edge=1i64<<brush;
                        let placing=button==MouseButton::Right;
                        if placing || button==MouseButton::Left {
                            if let Some(origin)=brush_origin(&hit,brush,snap,aligned,placing) {
                            let m=if placing {material}else{0};
                            let hi=origin.map(|v|v+edge);
                            let fits=picking::inside_window(origin,window_min,tiles)&&picking::inside_window(hi.map(|v|v-1),window_min,tiles);
                            let empty=!placing || (0..edge).all(|z|(0..edge).all(|y|(0..edge).all(|x|world.get([origin[0]+x,origin[1]+y,origin[2]+z])==0)));
                            let overlaps_player = placing && player.as_ref().is_some_and(|p| p.overlaps_box(origin, hi));
                            if overlaps_player { println!("Placement intersects the player capsule"); }
                            if fits && empty && !overlaps_player {
                                // Save the affected aligned cube for rollback if arena capacity is exceeded.
                                let mut old=Vec::new();
                                for z in 0..edge {for y in 0..edge {for x in 0..edge {
                                    let q=[origin[0]+x,origin[1]+y,origin[2]+z];
                                    old.push((q,world.get(q)));
                                }}}
                                let lo_root=origin.map(|v|v.div_euclid(gigavox::EDGE as i64));
                                let hi_root=hi.map(|v|(v-1).div_euclid(gigavox::EDGE as i64));
                                let mut previous_nodes=0;
                                for z in lo_root[2]..=hi_root[2]{for y in lo_root[1]..=hi_root[1]{for x in lo_root[0]..=hi_root[0]{previous_nodes+=world.root_node_count([x,y,z]);}}}
                                let change=changes.prepare(changes.current(),Fill{bounds:Bounds::new(origin,hi).expect("valid brush"),material:m}).expect("edit revision available");
                                let mut roots=world.fill_box(origin,hi,m);
                                let mut detached = Vec::new();
                                let mut next_body_offset = body_end;
                                let mut body_capacity_exceeded = false;
                                if !placing {
                                    let components = gigavox::detachment::disconnected(&world, origin, hi, window_min, tiles);
                                    for leaves in components {
                                        let slot = bodies.len() + detached.len();
                                        let Some((body, mesh)) = prepare_body(&leaves,bodies.iter().map(|b|b.object.id()).max().unwrap_or(99)+1+detached.len() as u64,slot,next_body_offset,body_limit) else {
                                            body_capacity_exceeded = true;
                                            break;
                                        };
                                        next_body_offset += mesh.words().len();
                                        for leaf in &leaves {
                                            world.set_cell(leaf.lo, leaf.edge.trailing_zeros(), 0);
                                            roots.push(leaf.lo.map(|v| v.div_euclid(gigavox::EDGE as i64)));
                                        }
                                        detached.push((leaves, body, mesh));
                                    }
                                }
                                roots.sort_unstable();roots.dedup();
                                let mut updates = if body_capacity_exceeded { None } else {
                                    pool.update_roots(&world,&roots,arena_words)
                                };
                                let mut grew=false;
                                let mut attempted_words=arena_words;
                                // Failed preflight leaves the CPU-side GPU cache untouched.
                                while !body_capacity_exceeded && updates.is_none() {
                                    let Some(next)=next_arena_words(attempted_words,max_arena_words) else {break;};
                                    attempted_words=next;
                                    // Allocate before committing any cache changes. Preserve old
                                    // buffer and bindings if the device rejects the allocation.
                                    device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
                                    device.push_error_scope(wgpu::ErrorFilter::Validation);
                                    let candidate=device.create_buffer(&wgpu::BufferDescriptor{
                                        label:Some("Grown adaptive node arena"),size:(next*4) as u64,
                                        usage:wgpu::BufferUsages::STORAGE|wgpu::BufferUsages::COPY_DST|wgpu::BufferUsages::COPY_SRC,
                                        mapped_at_creation:false
                                    });
                                    let validation=pollster::block_on(device.pop_error_scope());
                                    let oom=pollster::block_on(device.pop_error_scope());
                                    if let Some(err)=validation.or(oom) {
                                        eprintln!("GPU arena growth failed: {err}");break;
                                    }
                                    let result=pool.update_roots(&world,&roots,next);
                                    if result.is_none() {
                                        // A single edit can require more than one doubling.
                                        // Keep the previous live buffer until a retry succeeds.
                                        drop(candidate);
                                        continue;
                                    }
                                    let old_words=arena_words;
                                    arena_words=next;
                                    grid=candidate;
                                    bind=device.create_bind_group(&wgpu::BindGroupDescriptor{
                                        label:Some("Grown arena bindings"),layout:&pipeline.get_bind_group_layout(0),entries:&[
                                            wgpu::BindGroupEntry{binding:0,resource:grid.as_entire_binding()},
                                            wgpu::BindGroupEntry{binding:1,resource:camera.as_entire_binding()},
                                            wgpu::BindGroupEntry{binding:2,resource:pages.as_entire_binding()},
        wgpu::BindGroupEntry{binding:3,resource:object_buffer.as_entire_binding()},
                                        ]
                                    });
                                    updates=result;grew=true;
                                    println!("GPU arena grew: {} -> {} bytes",old_words*4,arena_words*4);
                                }
                                if let Some(updates)=updates {
                                    nodes=if detached.is_empty() {nodes-previous_nodes+roots.iter().map(|&r|world.root_node_count(r)).sum::<usize>()} else {world.node_count()};
                                    changes.publish(&change).expect("single-owner edit revision");
                                    record_edit(&mut journal,origin,hi,m);
                                    record_edit(&mut saved_journal,origin,hi,m);
                                    let did_detach = !detached.is_empty();
                                    for body in &mut bodies { body.wake(); }
                                    for (leaves, body, mesh) in detached {
                                        for leaf in leaves {
                                            record_edit(&mut journal,leaf.lo,leaf.hi(),0);
                                        }
                                        let offset = body.render_offset;
                                        queue.write_buffer(&object_buffer, (offset*4) as u64, bytemuck::cast_slice(mesh.words()));
                                        bodies.push(body);
                                        body_meshes.push(mesh);
                                    }
                                    body_end = next_body_offset;
                                    let grass = gigavox::meadow::origin();
                                    grass_dirty |= did_detach || (0..3).all(|a| hi[a]>grass[a] && origin[a]<grass[a]+gigavox::meadow::EDGE as i64);
                                    water_dirty |= did_detach;
                                    fluid.terrain_changed();
                                    save_dirty = !water_demo;
                                    let pool_min = ravine::SPRING;
                                    let pool_edge = brook::CELL * brook::EDGE as i64;
                                    water_dirty |= (0..3).all(|axis| hi[axis] > pool_min[axis] && origin[axis] < pool_min[axis] + pool_edge);
                                    edit_bytes=0;
                                    if grew {
                                        queue.write_buffer(&grid,0,bytemuck::cast_slice(&pool.cells));
                                        edit_bytes=pool.cells.len()*4;
                                    }
                                    for update in updates {
                                        edit_bytes+=8;
                                        for range in update.ranges {
                                            if !grew {
                                                edit_bytes+=range.len()*4;
                                                queue.write_buffer(&grid,(range.start*4) as u64,bytemuck::cast_slice(&pool.cells[range]));
                                            }
                                        }
                                        for index in [update.page,update.coarse] {
                                            queue.write_buffer(&pages,(index*4) as u64,bytemuck::bytes_of(&pool.pages[index]));
                                        }
                                    }
                                    println!("Edit revision {}: {} roots, origin {origin:?}, brush {:.4} m, material {m}, {edit_bytes} B uploaded",change.after.value(),roots.len(),edge as f32/TERRAIN_SCALE);
                                } else {
                                    for (leaves, _, _) in detached {
                                        for leaf in leaves {world.set_cell(leaf.lo,leaf.edge.trailing_zeros(),leaf.material);}
                                    }
                                    for (q,v) in old {world.set(q,v);}
                                    if body_capacity_exceeded {
                                        eprintln!("Cut would detach a piece beyond the rigid-body size, count, or mesh budget; edit rejected");
                                    } else {
                                        eprintln!("Adaptive arena device limit or allocation failure; edit rejected");
                                    }
                                }
                            }
                            }
                        }
                    }
                },
                WindowEvent::Resized(s) => {
                    minimized=s.width==0 || s.height==0;
                    if !minimized { config.width=s.width;config.height=s.height;surface.configure(&device,&config); }
                },
                WindowEvent::RedrawRequested if !minimized => {
                    let now=Instant::now();let dt=now.duration_since(last).as_secs_f32().min(0.1);last=now;
                    let forward;
                    if free {
                        forward=direction(yaw,pitch);
                        let right=forward.cross(Vec3::Y).normalize();
                        if let Some(player) = &mut player {
                            if integrating.is_none() && uploading.is_none() {
                                let horizontal = direction(yaw, 0.0);
                                let mut movement = Vec3::ZERO;
                                if captured {
                                    for (key, delta) in [(KeyCode::KeyW, horizontal), (KeyCode::KeyS, -horizontal),
                                        (KeyCode::KeyD, right), (KeyCode::KeyA, -right)] {
                                        if keys.contains(&key) { movement += delta; }
                                    }
                                }
                                let sprint = captured && (keys.contains(&KeyCode::ShiftLeft) || keys.contains(&KeyCode::ShiftRight));
                                let movement = movement.normalize_or_zero().as_dvec3() * if sprint { 6.0 } else { 3.5 };
                                let terrain = Terrain { world: &world, window: window_min, tiles };
                                player.advance(&terrain, movement, f64::from(dt));
                                eye = player.eye().as_vec3();
                            }
                        } else if captured {
                            let mut movement=Vec3::ZERO;
                            for (key,v) in [(KeyCode::KeyW,forward),(KeyCode::KeyS,-forward),(KeyCode::KeyD,right),(KeyCode::KeyA,-right),(KeyCode::KeyE,Vec3::Y),(KeyCode::KeyQ,-Vec3::Y)] {
                                if keys.contains(&key) { movement+=v; }
                            }
                            let boost=if keys.contains(&KeyCode::ShiftLeft)||keys.contains(&KeyCode::ShiftRight){3.0}else{1.0};
                            eye+=movement.normalize_or_zero()*speed*boost*dt;
                            eye=eye.clamp(Vec3::new(-32768.0,-4096.0,-32768.0),Vec3::new(32768.0,4096.0,32768.0));
                        }
                    } else {
                        if orbit {angle+=dt*0.25;}
                        eye=Vec3::new(angle.cos()*18.0,19.0,angle.sin()*18.0);
                        forward=(Vec3::new(3.5,10.0,4.0)-eye).normalize();
                    }
                    // Keep the old window live while a worker generates only incoming tiles.
                    // Edits made during generation are replayed at commit time.
                    // Stage 1: generation completes while normal editing remains enabled.
                    if let Some((next,next_tiles,rx))=pending.take(){
                        match rx.try_recv(){
                            Ok((incoming,incoming_nodes))=>{
                                if streaming{
                                    let handoff_start=Instant::now();
                                    // Reserve a second arena before transferring CPU ownership.
                                    // Upper bound ignores reuse, but is capped at the device limit.
                                    let upper=pool.cells.len().saturating_add(incoming_nodes).saturating_add(262144);
                                    let desired=arena_words.max(upper.next_power_of_two().min(max_arena_words));
                                    if spare.as_ref().is_some_and(|(b,_)|b.size()<(desired*4) as u64){spare=None;}
                                    if spare.is_none(){
                                        device.push_error_scope(wgpu::ErrorFilter::OutOfMemory);
                                        device.push_error_scope(wgpu::ErrorFilter::Validation);
                                        let b=device.create_buffer(&wgpu::BufferDescriptor{label:Some("Staging node arena"),size:(desired*4) as u64,usage:wgpu::BufferUsages::STORAGE|wgpu::BufferUsages::COPY_SRC|wgpu::BufferUsages::COPY_DST,mapped_at_creation:false});
                                        let p=device.create_buffer(&wgpu::BufferDescriptor{label:Some("Staging pages"),size:(page_words(MAX_TILES)*4) as u64,usage:wgpu::BufferUsages::STORAGE|wgpu::BufferUsages::COPY_DST,mapped_at_creation:false});
                                        let validation=pollster::block_on(device.pop_error_scope());
                                        let oom=pollster::block_on(device.pop_error_scope());
                                        if validation.or(oom).is_none(){spare=Some((b,p));}
                                    }
                                    if let Some((staging,_))=&spare{
                                        let limit=(staging.size()/4) as usize;
                                        let copy_bytes=pool.cells.len()*4;
                                        let mut copy=device.create_command_encoder(&wgpu::CommandEncoderDescriptor{label:Some("Snapshot retained nodes")});
                                        copy.copy_buffer_to_buffer(&grid,0,staging,0,copy_bytes as u64);
                                        queue.submit(Some(copy.finish()));
                                        let old=window_min;let old_tiles=tiles;
                                        // Only journal entries for incoming tiles can affect this job.
                                        let snapshot:EditJournal=journal.iter().filter(|(k,_)|in_window(**k,next,next_tiles)&&!in_window(**k,old,old_tiles)).map(|(k,v)|(*k,v.clone())).collect();
                                        held_counts=(pool.active(),pool.uniform());
                                        let owned_world=std::mem::take(&mut world);
                                        let owned_pool=std::mem::replace(&mut pool,Pool::from_window(&World::default(),[0,0],2));
                                        let (tx,rx)=std::sync::mpsc::channel();
                                        std::thread::spawn(move || {
                                            let result=streaming::integrate(owned_world,owned_pool,incoming,snapshot,old,old_tiles,next,next_tiles,limit);
                                            let _=tx.send(result);
                                        });
                                        integrating=Some((next,next_tiles,handoff_start,rx));
                                        println!("Stream handoff dispatched: {:.2} ms CPU; GPU copy {copy_bytes} B; staging {} MiB nodes + {} B pages",handoff_start.elapsed().as_secs_f64()*1000.0,limit*4/1048576,page_words(MAX_TILES)*4);
                                    }else{
                                        eprintln!("Staging allocation failed; old world retained; streaming disabled");
                                        requested_tiles=tiles;streaming=false;
                                        std::thread::spawn(move || drop(incoming));
                                    }
                                }else{std::thread::spawn(move || drop(incoming));}
                            },
                            Err(std::sync::mpsc::TryRecvError::Empty)=>pending=Some((next,next_tiles,rx)),
                            Err(std::sync::mpsc::TryRecvError::Disconnected)=>{eprintln!("Terrain generation worker disconnected");streaming=false;}
                        }
                    }
                    // Stage 2: receive complete CPU snapshot (old GPU remains visible).
                    if let Some((next,next_tiles,handoff_start,rx))=integrating.take(){
                        match rx.try_recv(){
                            Ok(result)=>{
                                world=result.world;pool=result.pool;
                                if let Some(mut prepared)=result.result{
                                    let cursor=UploadCursor::new(std::mem::take(&mut prepared.ranges));
                                    uploading=Some(UploadState{next,tiles:next_tiles,prepared,cursor,page_position:0,node_bytes:0,frames:0,max_batch_ms:0.0,start:handoff_start});
                                }else{
                                    eprintln!("Streaming capacity rejected; old world retained");
                                    requested_tiles=tiles;streaming=false;
                                }
                            },
                            Err(std::sync::mpsc::TryRecvError::Empty)=>integrating=Some((next,next_tiles,handoff_start,rx)),
                            Err(std::sync::mpsc::TryRecvError::Disconnected)=>{
                                eprintln!("Integration worker lost the CPU snapshot; exiting rather than risk edits against an inconsistent world");
                                target.exit();return;
                            }
                        }
                    }
                    // Stage 3: upload bounded batches into the invisible snapshot.
                    if let Some(mut upload)=uploading.take(){
                        let batch_start=Instant::now();
                        let (staging,staging_pages)=spare.as_ref().expect("allocated staging snapshot");
                        let mut words=UPLOAD_WORDS;
                        let mut writes=0usize;
                        for range in upload.cursor.take(words,UPLOAD_WRITES){
                            let n=range.len();words-=n;writes+=1;upload.node_bytes+=n*4;
                            queue.write_buffer(staging,(range.start*4) as u64,bytemuck::cast_slice(&pool.cells[range]));
                        }
                        if upload.cursor.done() && writes<UPLOAD_WRITES && words>0{
                            let end=pool.pages.len().min(upload.page_position+words);
                            if end>upload.page_position{
                                queue.write_buffer(staging_pages,(upload.page_position*4) as u64,bytemuck::cast_slice(&pool.pages[upload.page_position..end]));
                                upload.page_position=end;
                            }
                        }
                        upload.frames+=1;
                        upload.max_batch_ms=upload.max_batch_ms.max(batch_start.elapsed().as_secs_f64()*1000.0);
                        if upload.cursor.done() && upload.page_position==pool.pages.len(){
                            // All writes precede the next render on this queue. Publish
                            // the node and page buffers together, then permit edits again.
                            let (new_grid,new_pages)=spare.take().expect("staged snapshot");
                            let old_grid=std::mem::replace(&mut grid,new_grid);
                            let old_pages=std::mem::replace(&mut pages,new_pages);
                            spare=Some((old_grid,old_pages));
                            arena_words=(grid.size()/4) as usize;
                            bind=device.create_bind_group(&wgpu::BindGroupDescriptor{label:Some("Published streaming snapshot"),layout:&pipeline.get_bind_group_layout(0),entries:&[
                                wgpu::BindGroupEntry{binding:0,resource:grid.as_entire_binding()},
                                wgpu::BindGroupEntry{binding:1,resource:camera.as_entire_binding()},
                                wgpu::BindGroupEntry{binding:2,resource:pages.as_entire_binding()},
                                wgpu::BindGroupEntry{binding:3,resource:object_buffer.as_entire_binding()},
                            ]});
                            window_min=upload.next;tiles=upload.tiles;nodes=upload.prepared.nodes;
                            let p=upload.prepared;
                            fluid.terrain_changed();
                            println!("Stream published: retained {}, departed {}; worker replay {:.2} ms, plan {:.2} ms, encode {:.2} ms, merge/recount {:.2} ms; {} upload frames, max batch CPU {:.2} ms; handoff {:.2} ms elapsed; node upload {} B, pages {} B",p.retained,p.departing,p.replay_ms,p.plan_ms,p.encode_ms,p.merge_ms,upload.frames,upload.max_batch_ms,upload.start.elapsed().as_secs_f64()*1000.0,upload.node_bytes,pool.pages.len()*4);
                            println!("Resident window moved to {window_min:?}; {tiles} x {tiles} tiles; {} roots; {} used bytes; {} reserved node bytes; {} journal tiles",pool.active(),pool.bytes(),arena_words*4,journal.len());
                        }else{uploading=Some(upload);}
                    }
                    if streaming && pending.is_none() && integrating.is_none() && uploading.is_none() && (free || requested_tiles!=tiles){
                        let region=[(eye.x.floor() as i64).div_euclid(128),(eye.z.floor() as i64).div_euclid(128)];
                        let next_tiles=requested_tiles;
                        let margin=next_tiles/2-1;
                        let next=if player.is_some() {
                            // Center on the nearest tile boundary so walking can
                            // request the next tiles before meeting a resident edge.
                            [eye.x, eye.z].map(|v| ((v + 64.0) / 128.0).floor() as i64 - next_tiles / 2)
                        } else if free {[region[0]-margin,region[1]-margin]}else{[window_min[0]+tiles/2-next_tiles/2,window_min[1]+tiles/2-next_tiles/2]};
                        if next!=window_min || next_tiles!=tiles {
                            let old=window_min;let old_tiles=tiles;
                            let (tx,rx)=std::sync::mpsc::channel();
                            std::thread::spawn(move || {
                                let start=Instant::now();
                                let incoming=generate_incoming(old,old_tiles,next,next_tiles);
                                let n=incoming.node_count();
                                println!("Terrain worker: {:.2} ms",start.elapsed().as_secs_f64()*1000.0);
                                let _=tx.send((incoming,n));
                            });
                            pending=Some((next,next_tiles,rx));
                        }
                    }
                    let right=forward.cross(Vec3::Y).normalize();
                    let up=right.cross(forward);
                    let handoff=integrating.is_some()||uploading.is_some();
                    let grass_visible = !water_demo && in_window([0,-1],window_min,tiles);
                    let water_visible = in_window([0,0],window_min,tiles);
                    if !captured || !free {
                        if let Some(index) = held_body.take() { bodies[index].grabbed = None; }
                    }
                    if !handoff {
                        // Bound catch-up work so a slow frame cannot trigger more slow frames.
                        physics_time = (physics_time + f64::from(dt)).min(4.0 * rigid::STEP);
                        while physics_time >= rigid::STEP {
                            if keys.contains(&KeyCode::AltLeft) || keys.contains(&KeyCode::AltRight) {
                                if let Some((_,distance))=held_body.and_then(|i|bodies[i].grabbed) {
                                    grip_target.get_or_insert(eye.as_dvec3()+forward.as_dvec3()*distance);
                                } else {grip_target=None;}
                            } else {grip_target=None;}
                            let previous:Vec<_>=bodies.iter().map(|b|b.object.pose()).collect();
                            for body in &mut bodies {
                                let p = body.object.pose().point_to_world(DVec3::ZERO);
                                let tile = [p.x,p.z].map(|v| (v.floor() as i64).div_euclid(128));
                                if in_window(tile,window_min,tiles) || body.grabbed.is_some() {
                                    let grip_eye=grip_target.zip(body.grabbed).map_or(eye.as_dvec3(),|(target,(_,distance))|target-forward.as_dvec3()*distance);
                                    body.tick(&world,grip_eye,forward.as_dvec3());
                                }
                            }
                            rigid::collide(&world,&mut bodies,&previous);
                            physics_time -= rigid::STEP;
                        }
                        if grass_visible && grass_dirty {
                            for frame in 0..gigavox::meadow::FRAMES {
                                let mesh = gigavox::meadow::mesh(&world,frame);
                                queue.write_buffer(&object_buffer, ((grass_base + frame*grass_capacity)*4) as u64, bytemuck::cast_slice(mesh.words()));
                            }
                            grass_dirty = false;
                        }
                        if menu.particles {
                            fluid_time=(fluid_time+dt).min(4.*fluid::DT);
                            let begin=Instant::now();
                            let mut steps=0;
                            let aim=aim_direction(forward,cursor,&config,captured);
                            while fluid_time>=fluid::DT {
                                if menu.spring && fluid.count()<fluid::LIMIT/2 {fluid.emit(&world,Vec3::new(0.2,10.85,4.),Vec3::new(1.8,0.,0.),1);}
                                if spraying && free && (captured || !gui.is_pointer_over_area()) {
                                    let start=eye+aim*0.16;
                                    if picking::pick_window(&world,eye*TERRAIN_SCALE,aim,0.16*TERRAIN_SCALE,window_min,tiles).is_none(){
                                        fluid.emit(&world,start,aim*6.5,3);
                                    }
                                }
                                fluid.step(&world);steps+=1;fluid_time-=fluid::DT;
                            }
                            if steps>0 || !previous_solver {
                                if steps>0 {fluid_ms=begin.elapsed().as_secs_f32()*1000./steps as f32;}
                                if let Some(mesh)=fluid.take_mesh(&world,!previous_solver) {
                                    queue.write_buffer(&object_buffer,(water_offset*4) as u64,bytemuck::cast_slice(mesh.words()));
                                }
                            }
                        }else if water_visible {
                            if water_dirty || previous_solver {
                                water.refresh_terrain(&world);
                                water_dirty = false;
                            }
                            water_clock += f64::from(dt);
                            while water_clock >= 0.1 {
                                water.refresh_bodies(&bodies);
                                water.tick();
                                for body in &mut bodies {body.apply_water(&water,0.1);}
                                water_clock -= 0.1;
                            }
                            if let Some(mesh) = water.take_mesh() {
                                assert!(mesh.words().len() <= water_capacity);
                                queue.write_buffer(&object_buffer, (water_offset * 4) as u64, bytemuck::cast_slice(mesh.words()));
                            }
                        }
                    }
                    if !handoff {previous_solver=menu.particles;}
                    let editing=!handoff && (detail==0 || !show_exhibit);
                    let reach = if player.is_some() { WALK_REACH_M } else if terrain_lod && !reference { 24.0 } else { FLY_REACH_M };
                    let aim=aim_direction(forward,cursor,&config,captured);
                    let object_hit=if free && editing {visible_object_hit(&exhibits,show_exhibit,&world,eye,aim,window_min,tiles,reach)}else{None};
                    let body_hit = free && editing && visible_hit(bodies.iter().map(|body| &body.object),
                        &world, eye, aim, window_min, tiles, reach).is_some();
                    let selected=if free && editing && object_hit.is_none() && !body_hit {picking::pick_window(&world,eye*TERRAIN_SCALE,aim,reach*TERRAIN_SCALE,window_min,tiles)}else{None};
                    let selection=selected.map_or([-1.0,-1.0,-1.0,0.0],|h|{
                        let p=brush_origin(&h,brush,snap,aligned,false).unwrap_or(h.cell);
                        [p[0] as f32,p[1] as f32,p[2] as f32,(1u32<<brush) as f32]
                    });
                    let mut data=[[0.0f32;4];CAMERA_VECTORS];
                    data[..6].copy_from_slice(&[[config.width as f32,config.height as f32,if free && captured {1.0}else{0.0},if reference {1.0}else{0.0}],(eye*TERRAIN_SCALE).extend(-window_min[0] as f32*gigavox::residency::TILE_CELLS as f32).to_array(),forward.extend(-window_min[1] as f32*gigavox::residency::TILE_CELLS as f32).to_array(),right.extend(tiles as f32).to_array(),up.extend(0.0).to_array(),selection]);
                    for (i,obj) in exhibits.iter().enumerate(){
                        let pose=obj.pose();
                        let origin=pose.point_to_world(DVec3::ZERO);
                        let axis=|d| (pose.point_to_world(d)-origin).as_vec3();
                        let j=6+i*4;
                        data[j]=(origin.as_vec3()*TERRAIN_SCALE).extend(if show_exhibit{pitches[i] as f32/TERRAIN_SCALE}else{0.0}).to_array();
                        data[j+1]=axis(DVec3::X).extend(edges[i] as f32).to_array();
                        data[j+2]=axis(DVec3::Y).extend(offsets[i] as f32).to_array();
                        let span=if detail_caps[detail]==0{1}else{(pitches[i]/detail_caps[detail]).max(1)};
                        data[j+3]=axis(DVec3::Z).extend(span as f32).to_array();
                    }
                    for (slot, origin, edge, pitch, offset, visible) in [
                        (grass_slot, forest::metres(gigavox::meadow::origin()), gigavox::meadow::EDGE, 16.0, grass_base + (start.elapsed().as_millis() as usize / 220 % gigavox::meadow::FRAMES)*grass_capacity, grass_visible),
                        (water_slot, if menu.particles {fluid::ORIGIN.as_dvec3()}else{forest::metres(ravine::SPRING)}, if menu.particles{fluid::EDGE}else{brook::EDGE}, if menu.particles {TERRAIN_SCALE}else{4.0}, water_offset, menu.particles || water_visible),
                    ] {
                        let j = 6 + slot * 4;
                        data[j] = (origin.as_vec3() * TERRAIN_SCALE).extend(if visible { pitch / TERRAIN_SCALE } else { 0.0 }).to_array();
                        data[j+1] = Vec3::X.extend(edge as f32).to_array();
                        data[j+2] = Vec3::Y.extend(offset as f32).to_array();
                        data[j+3] = Vec3::Z.extend(1.0).to_array();
                    }
                    for (i, body) in bodies.iter().enumerate() {
                        let pose = body.object.pose();
                        let origin = pose.point_to_world(DVec3::ZERO);
                        let rotation = pose.rotation();
                        let j = 6 + (grass_slot + 1 + i) * 4;
                        data[j] = (origin.as_vec3()*TERRAIN_SCALE).extend(1.0).to_array();
                        data[j+1] = (rotation*DVec3::X).as_vec3().extend(body.render_edge as f32).to_array();
                        data[j+2] = (rotation*DVec3::Y).as_vec3().extend(body.render_offset as f32).to_array();
                        data[j+3] = (rotation*DVec3::Z).as_vec3().extend(1.0).to_array();
                    }
                    data[LIGHT_OFFSET]=sun_direction(sun_azimuth,elevations[sun_elevation]).extend((grass_slot+1+bodies.len()) as f32).to_array();
                    data[LIGHT_OFFSET+1]=[shadow_ranges[shadow_level]*TERRAIN_SCALE,ao_counts[ao_level] as f32,2.0*TERRAIN_SCALE,0.75];
                    data[LIGHT_OFFSET+2]=[lamp_emission[0],lamp_emission[1],lamp_emission[2],0.0];
                    data[LIGHT_OFFSET+3]=[lamp_color[0],lamp_color[1],lamp_color[2],water_slot as f32];
                    let region_metres = gigavox::EDGE as f32 / TERRAIN_SCALE;
                    let anchor = lod_anchor.get_or_insert([f32::INFINITY; 2]);
                    for (value, coordinate) in anchor.iter_mut().zip([eye.x, eye.z]) {
                        if (*value - coordinate).abs() > region_metres / 2.0 + 1.0 {
                            *value = (coordinate / region_metres).round() * region_metres;
                        }
                    }
                    data[LIGHT_OFFSET+4] = [anchor[0]*TERRAIN_SCALE, anchor[1]*TERRAIN_SCALE,
                        if terrain_lod && !reference {1.0} else {0.0}, 0.0];
                    queue.write_buffer(&camera,0,bytemuck::cast_slice(&data));
                    let frame=match surface.get_current_texture() {
                        Ok(f)=>f,
                        Err(wgpu::SurfaceError::Lost|wgpu::SurfaceError::Outdated)=>{surface.configure(&device,&config);return;},
                        Err(wgpu::SurfaceError::OutOfMemory)=>{target.exit();return;},
                        Err(wgpu::SurfaceError::Timeout)=>return,
                    };
                    let view=frame.texture.create_view(&Default::default());
                    let mut encoder=device.create_command_encoder(&Default::default());
                    {
                        let mut pass=encoder.begin_render_pass(&wgpu::RenderPassDescriptor {label:None,color_attachments:&[Some(wgpu::RenderPassColorAttachment {view:&view,resolve_target:None,ops:wgpu::Operations {load:wgpu::LoadOp::Clear(wgpu::Color::BLACK),store:wgpu::StoreOp::Store}})],depth_stencil_attachment:None,occlusion_query_set:None,timestamp_writes:None});
                        pass.set_pipeline(&pipeline);pass.set_bind_group(0,&bind,&[]);pass.draw(0..3,0..1);
                    }
                    let input=gui_input.take_egui_input(&window);
                    let mut action=None;
                    let output=gui.run(input,|ctx|{action=menu.draw(ctx,captured,&materials,&mut material,&mut brush,fluid.litres(),fluid_ms);});
                    if !captured {gui_input.handle_platform_output(&window,output.platform_output);}
                    for (id,delta) in &output.textures_delta.set {gui_renderer.update_texture(&device,&queue,*id,delta);}
                    let jobs=gui.tessellate(output.shapes,output.pixels_per_point);
                    let screen=egui_wgpu::ScreenDescriptor{size_in_pixels:[config.width,config.height],pixels_per_point:output.pixels_per_point};
                    let pre=gui_renderer.update_buffers(&device,&queue,&mut encoder,&jobs,&screen);
                    {
                        let mut pass=encoder.begin_render_pass(&wgpu::RenderPassDescriptor{label:Some("Tools"),color_attachments:&[Some(wgpu::RenderPassColorAttachment{view:&view,resolve_target:None,ops:wgpu::Operations{load:wgpu::LoadOp::Load,store:wgpu::StoreOp::Store}})],depth_stencil_attachment:None,occlusion_query_set:None,timestamp_writes:None});
                        gui_renderer.render(&mut pass,&jobs,&screen);
                    }
                    queue.submit(pre);
                    for id in &output.textures_delta.free {gui_renderer.free_texture(id);}
                    match action {
                        Some(tool_menu::Action::Key(key))=>{command!(key);release(&window);captured=false;},
                        Some(tool_menu::Action::Capture)=>{free=true;captured=capture(&window);},
                        Some(tool_menu::Action::Save) if water_demo=>{println!("The water demo is temporary");},
                        Some(tool_menu::Action::Save)=>{save_dirty=!save_terrain(&save_path,&saved_journal);},
                        Some(tool_menu::Action::Clear)=>{fluid=fluid::Fluid::default();},
                        Some(tool_menu::Action::Quit)=>target.exit(),
                        None=>{}
                    }
                    queue.submit(Some(encoder.finish()));frame.present();frames+=1;
                    if report.elapsed().as_secs_f32()>=1.0 {
                        let fps=frames as f32/report.elapsed().as_secs_f32();
                        window.set_title(&format!("GigaVox | {fps:.1} FPS | {}x{} | {} | material {material} ({}) | brush {:.4} m | {} | region ({}, {}) | view {tiles}x{tiles} ({} m; target {requested_tiles}) | stream {} | nodes {nodes} | object {} {} ({}^3) | detail {} | shadow {}m | AO {} | edit {edit_bytes} B | flight speed {speed:.1} | {} bricks ({} uniform) | {} | {} | {:.0}s",config.width,config.height,if player.is_some() {"Walk"} else if free {"Fly"} else {"Orbit"},materials.get(material).map_or("Unknown",|d|d.name.as_str()),(1u32<<brush) as f32/TERRAIN_SCALE,if aligned {"Aligned".to_string()}else{format!("Snap {:.4} m",(1u32<<snap.min(brush)) as f32/TERRAIN_SCALE)},(eye.x.floor() as i64).div_euclid(128),(eye.z.floor() as i64).div_euclid(128),tiles*128,if uploading.is_some(){"Uploading"}else if integrating.is_some(){"Integrating"}else if pending.is_some(){"Generating"}else if streaming{"Ready"}else{"Off"},active_exhibit+1,names[active_exhibit],edges[active_exhibit],detail_names[detail],shadow_ranges[shadow_level],ao_counts[ao_level],if handoff{held_counts.0}else{pool.active()},if handoff{held_counts.1}else{pool.uniform()},if vsync {"VSync"}else{"Uncapped"},if reference {"Cell DDA"}else{"Sparse DDA"},start.elapsed().as_secs_f32()));
                        frames=0;report=Instant::now();
                    }
                },
                _=>{}
            }
            }
            Event::LoopExiting if save_dirty => { save_terrain(&save_path, &saved_journal); },
            Event::AboutToWait if !minimized=>window.request_redraw(),
            _=>{}
        }
    }).unwrap();
}

fn save_terrain(path: &std::path::Path, journal: &EditJournal) -> bool {
    match gigavox::save::store(path, journal) {
        Ok(()) => {
            println!("Saved terrain edits to {}", path.display());
            true
        }
        Err(error) => {
            eprintln!(
                "Could not save terrain edits to {}: {error}",
                path.display()
            );
            false
        }
    }
}

// Placement touches the hit face exactly; tangential coordinates snap to
// an independent grid. Flexible removal is anchored inward at the hit face.
// Compare the CPU object hit to the first terrain cell's entry distance.
fn sun_direction(azimuth: f32, elevation: f32) -> Vec3 {
    let a = azimuth.to_radians();
    let e = elevation.to_radians();
    Vec3::new(e.cos() * a.cos(), e.sin(), e.cos() * a.sin())
}
fn visible_object_hit(
    objects: &[VoxelObject],
    enabled: bool,
    world: &World,
    eye: Vec3,
    dir: Vec3,
    min: [i64; 2],
    tiles: i64,
    reach: f32,
) -> Option<(usize, ObjectHit)> {
    if !enabled {
        return None;
    }
    visible_hit(objects.iter(), world, eye, dir, min, tiles, reach)
}
fn visible_hit<'a>(
    objects: impl Iterator<Item = &'a VoxelObject>,
    world: &World,
    eye: Vec3,
    dir: Vec3,
    min: [i64; 2],
    tiles: i64,
    reach: f32,
) -> Option<(usize, ObjectHit)> {
    let (index, hit) = objects
        .enumerate()
        .filter_map(|(i, obj)| {
            obj.raycast(eye.as_dvec3(), dir.as_dvec3(), f64::from(reach))
                .map(|h| (i, h))
        })
        .min_by(|a, b| a.1.distance_m.total_cmp(&b.1.distance_m))?;
    if let Some(terrain) = picking::pick_window(
        world,
        eye * TERRAIN_SCALE,
        dir,
        reach * TERRAIN_SCALE,
        min,
        tiles,
    ) {
        let mut near = 0.0f64;
        for a in 0..3 {
            let d = f64::from(dir[a]);
            if d.abs() > 1e-9 {
                let lo = terrain.cell[a] as f64 / f64::from(TERRAIN_SCALE);
                let t0 = (lo - f64::from(eye[a])) / d;
                let t1 = (lo + 1.0 / f64::from(TERRAIN_SCALE) - f64::from(eye[a])) / d;
                near = near.max(t0.min(t1));
            }
        }
        if near < hit.distance_m {
            return None;
        }
    }
    Some((index, hit))
}
fn next_arena_words(current: usize, maximum: usize) -> Option<usize> {
    if current >= maximum {
        None
    } else {
        Some(current.saturating_mul(2).max(1).min(maximum))
    }
}
fn brush_origin(
    hit: &picking::Hit,
    brush: u32,
    snap: u32,
    aligned: bool,
    placing: bool,
) -> Option<[i64; 3]> {
    let edge = 1i64 << brush;
    let mut p = gigavox::cell_origin(hit.cell, if aligned { brush } else { snap.min(brush) })?;
    if aligned && !placing {
        return Some(p);
    }
    if let Some(prev) = hit.previous {
        for a in 0..3 {
            let d = prev[a] - hit.cell[a];
            if d != 0 {
                p[a] = if aligned {
                    p[a] + d * edge
                } else if placing {
                    if d > 0 {
                        hit.cell[a] + 1
                    } else {
                        hit.cell[a] - edge
                    }
                } else {
                    if d > 0 {
                        hit.cell[a] - edge + 1
                    } else {
                        hit.cell[a]
                    }
                };
                break;
            }
        }
    } else if placing {
        return None;
    }
    Some(p)
}
fn aim_direction(
    forward: Vec3,
    cursor: Vec3,
    config: &wgpu::SurfaceConfiguration,
    captured: bool,
) -> Vec3 {
    if captured {
        return forward;
    }
    let right = forward.cross(Vec3::Y).normalize();
    let up = right.cross(forward);
    let u = (2. * cursor.x - config.width as f32) / config.height as f32;
    let v = (2. * cursor.y - config.height as f32) / config.height as f32;
    (forward + 0.7 * (right * u - up * v)).normalize()
}
fn direction(yaw: f32, pitch: f32) -> Vec3 {
    Vec3::new(
        pitch.cos() * yaw.cos(),
        pitch.sin(),
        pitch.cos() * yaw.sin(),
    )
}
fn capture(window: &winit::window::Window) -> bool {
    let ok = window
        .set_cursor_grab(CursorGrabMode::Locked)
        .or_else(|_| window.set_cursor_grab(CursorGrabMode::Confined))
        .is_ok();
    window.set_cursor_visible(!ok);
    if !ok {
        eprintln!("Mouse capture failed; click to retry");
    }
    ok
}
fn release(window: &winit::window::Window) {
    let _ = window.set_cursor_grab(CursorGrabMode::None);
    window.set_cursor_visible(true);
}

#[cfg(test)]
mod brush_tests {
    use super::*;
    #[test]
    fn forest_startup_replays_edits_and_fits_default_gpu_binding() {
        let mut edits = EditJournal::new();
        record_edit(&mut edits, [-1, 24, -1], [1, 25, 1], 0);
        record_edit(&mut edits, [-1, 25, -1], [1, 26, 1], 5);
        let world = initial_world(&edits);
        assert_eq!(world.get([-1, 24, -1]), 0);
        assert_eq!(world.get([0, 25, 0]), 5);
        let pool = Pool::from_window(&world, [-1, -1], 4);
        let limit = wgpu::Limits::default().max_storage_buffer_binding_size as usize;
        assert!(pool.cells.len() * 4 < limit);
        assert!(pool.pages.len() * 4 < limit);
        println!(
            "Living Forest default terrain GPU payload: {} bytes",
            pool.bytes()
        );
    }
    #[test]
    fn pine_shortcut_severs_a_generated_crown_with_one_cut() {
        let mut world = World::default();
        generate_region(&mut world, 0, -1);
        let (eye, direction) = pine_view();
        let hit = picking::pick_window(
            &world,
            eye * TERRAIN_SCALE,
            direction,
            WALK_REACH_M * TERRAIN_SCALE,
            [0, -1],
            1,
        )
        .unwrap();
        let lo = brush_origin(&hit, 3, 0, false, false).unwrap();
        let hi = lo.map(|v| v + 8);
        assert_eq!(world.get(hit.cell), 4);
        world.fill_box(lo, hi, 0);
        let components = gigavox::detachment::disconnected(&world, lo, hi, [0, -1], 1);
        let crown = components
            .iter()
            .find(|leaves| leaves.iter().any(|l| l.material == 6))
            .unwrap();
        let (mut body, mesh) = rigid::Body::from_leaves(crown, 100).unwrap();
        assert!(mesh.words().len() <= rigid::ARENA_WORDS);
        for leaf in crown {
            world.set_cell(leaf.lo, leaf.edge.trailing_zeros(), 0);
        }
        let initial = body.object.pose();
        for _ in 0..120 {
            body.tick(&world, DVec3::ZERO, DVec3::Z);
        }
        assert!(
            body.object
                .pose()
                .point_to_world(DVec3::ZERO)
                .distance(initial.point_to_world(DVec3::ZERO))
                > 0.1
        );
        assert!(
            body.object
                .pose()
                .rotation()
                .angle_between(initial.rotation())
                > 0.1
        );
    }

    #[test]
    fn can_enter_walking_mode_at_the_detail_plot() {
        let mut world = World::default();
        generate_region(&mut world, -1, -1);
        let terrain = Terrain {
            world: &world,
            window: [-1, -1],
            tiles: 4,
        };
        let mut player = Player::from_eye(detail_plot_eye().as_dvec3(), &terrain).unwrap();
        for _ in 0..10 {
            player.advance(&terrain, DVec3::ZERO, 0.1);
        }
        let settled = player.eye();
        player.advance(&terrain, DVec3::ZERO, 0.1);
        assert_eq!(player.eye(), settled);
        assert!((settled.y - f64::from(detail_plot_eye().y)).abs() < 1.0);
    }
    #[test]
    fn closest_object_and_terrain_occlusion() {
        let mut world = World::default();
        let a = micro_demo::crystal(2, DVec3::new(2.0, 0.0, 0.0), 32);
        let b = micro_demo::crystal(3, DVec3::ZERO, 32);
        let origin = Vec3::new(-2.0, 0.05, 0.25);
        let direction = Vec3::X;
        let objects = [a, b];
        let (i, hit) = visible_object_hit(
            &objects,
            true,
            &world,
            origin,
            direction,
            [-1, -1],
            4,
            FLY_REACH_M,
        )
        .unwrap();
        assert_eq!(i, 1);
        assert!(hit.distance_m < 3.0);
        world.fill_box([-16, 0, 0], [-12, 4, 8], 3);
        assert!(visible_object_hit(
            &objects,
            true,
            &world,
            origin,
            direction,
            [-1, -1],
            4,
            FLY_REACH_M
        )
        .is_none());
        assert!(visible_object_hit(
            &objects,
            false,
            &World::default(),
            origin,
            direction,
            [-1, -1],
            4,
            FLY_REACH_M
        )
        .is_none());
    }
    #[test]
    fn sun_direction_is_normalized_and_above_horizon() {
        for azimuth in [0.0, 35.0, 90.0, 180.0, 315.0] {
            for elevation in [15.0, 35.0, 55.0, 75.0] {
                let d = sun_direction(azimuth, elevation);
                assert!((d.length() - 1.0).abs() < 1e-6);
                assert!(d.y > 0.0);
            }
        }
    }
    #[test]
    fn wgsl_parses_and_validates() {
        let source = terrain_shader();
        let module = naga::front::wgsl::parse_str(&source)
            .unwrap_or_else(|e| panic!("{}", e.emit_to_string(&source)));
        naga::valid::Validator::new(
            naga::valid::ValidationFlags::all(),
            naga::valid::Capabilities::all(),
        )
        .validate(&module)
        .expect("valid WGSL");
        let (_, camera) = module
            .types
            .iter()
            .find(|(_, ty)| ty.name.as_deref() == Some("Camera"))
            .expect("Camera type");
        let naga::TypeInner::Struct { members, span } = &camera.inner else {
            panic!("Camera must be a struct")
        };
        assert_eq!(u64::from(*span), CAMERA_BYTES);
        for (name, offset) in [
            ("objects", 96),
            ("sun", 4704),
            ("lighting", 4720),
            ("lamp", 4736),
            ("lamp_color", 4752),
            ("lod", 4768),
        ] {
            assert_eq!(
                members
                    .iter()
                    .find(|m| m.name.as_deref() == Some(name))
                    .unwrap()
                    .offset,
                offset
            );
        }
    }
    #[test]
    fn journal_clips_and_restores_across_signed_tiles() {
        use gigavox::residency::TILE_CELLS;
        let mut j = EditJournal::new();
        record_edit(&mut j, [-2, 4, TILE_CELLS - 2], [2, 8, TILE_CELLS + 2], 3);
        assert_eq!(j.len(), 4);
        let mut w = World::default();
        for edits in j.values() {
            for &(lo, hi, m) in edits {
                w.fill_box(lo, hi, m);
            }
        }
        for z in TILE_CELLS - 3..TILE_CELLS + 3 {
            for x in -3..3 {
                assert_eq!(
                    w.get([x, 4, z]),
                    if (-2..2).contains(&x) && (TILE_CELLS - 2..TILE_CELLS + 2).contains(&z) {
                        3
                    } else {
                        0
                    }
                );
            }
        }
        let subset = w.clone_window([0, 1], [1, 2]);
        assert_eq!(subset.get([0, 4, TILE_CELLS]), 3);
        assert_eq!(subset.get([-1, 4, TILE_CELLS]), 0);
    }
    #[test]
    fn arena_growth_is_bounded() {
        assert_eq!(next_arena_words(8, 32), Some(16));
        assert_eq!(next_arena_words(24, 32), Some(32));
        assert_eq!(next_arena_words(32, 32), None);
    }
    #[test]
    fn adjacent_regions_are_order_independent() {
        let mut a = World::default();
        let mut b = World::default();
        generate_region(&mut a, -1, 0);
        generate_region(&mut a, 0, 0);
        generate_region(&mut b, 0, 0);
        generate_region(&mut b, -1, 0);
        for z in 0..128 {
            for x in -3..3 {
                for y in 0..105 {
                    let p = [
                        x * gigavox::SUBUNITS,
                        y * gigavox::SUBUNITS,
                        z * gigavox::SUBUNITS,
                    ];
                    assert_eq!(a.get(p), b.get(p));
                    if z >= ravine::RADIUS {
                        assert_eq!(a.get(p), 0);
                    }
                }
            }
        }
        assert_eq!(a.node_count(), b.node_count());
    }
    #[test]
    fn flexible_face_placement() {
        let hit = picking::Hit {
            cell: [35, 45, 63],
            previous: Some([35, 46, 63]),
        };
        assert_eq!(brush_origin(&hit, 5, 0, false, true), Some([35, 46, 63]));
        assert_eq!(brush_origin(&hit, 5, 2, false, true), Some([32, 46, 60]));
        assert_eq!(brush_origin(&hit, 5, 0, true, true), Some([32, 64, 32]));
        assert_eq!(brush_origin(&hit, 5, 0, false, false), Some([35, 14, 63]));
    }
    #[test]
    fn flexible_negative_face() {
        let hit = picking::Hit {
            cell: [35, 45, 63],
            previous: Some([34, 45, 63]),
        };
        assert_eq!(brush_origin(&hit, 5, 0, false, true), Some([3, 45, 63]));
        assert_eq!(brush_origin(&hit, 5, 0, false, false), Some([35, 45, 63]));
    }
}
