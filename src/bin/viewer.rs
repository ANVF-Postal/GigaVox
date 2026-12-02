use std::{collections::HashSet, sync::Arc, time::Instant};
use glam::Vec3;
use winit::{event::{DeviceEvent, MouseButton, MouseScrollDelta}, window::CursorGrabMode};
#[path = "../picking.rs"] mod picking;
use gigavox::World;
use wgpu::util::DeviceExt;
use winit::{event::{Event, WindowEvent, ElementState}, event_loop::EventLoop, keyboard::{KeyCode, PhysicalKey}, window::WindowBuilder};

fn main() {
    pollster::block_on(run());
}
async fn run() {
    let events = EventLoop::new().unwrap();
    let window = Arc::new(WindowBuilder::new().with_title("GigaVox | First Light").with_inner_size(winit::dpi::LogicalSize::new(960, 540)).build(&events).unwrap());
    let instance = wgpu::Instance::default();
    let surface = instance.create_surface(window.clone()).unwrap();
    let adapter = instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        compatible_surface: Some(&surface), force_fallback_adapter: false,
    }).await.expect("No compatible GPU");
    println!("GPU: {:?}", adapter.get_info());
    let (device, queue) = adapter.request_device(&wgpu::DeviceDescriptor {
        label: Some("GigaVox"), required_features: wgpu::Features::empty(), required_limits: wgpu::Limits::default(),
    }, None).await.expect("GPU device creation failed");
    let size = window.inner_size();
    let mut config = surface.get_default_config(&adapter, size.width.max(1), size.height.max(1)).unwrap();
    let caps = surface.get_capabilities(&adapter);
    if let Some(format) = caps.formats.iter().copied().find(|f| f.is_srgb()) { config.format = format; }
    surface.configure(&device, &config);
    let mut world = World::default();
    for z in 0..32i64 { for x in 0..32i64 {
        let h = (5.0 + 2.0*(x as f32*0.25).sin() + 2.0*(z as f32*0.23).cos()) as i64;
        for y in 0..=h { world.set([x,y,z], if y==h {1} else {2}); }
    }}
    for z in 12..20 { for x in 12..20 { for y in 8..15 {
        if x==12 || x==19 || z==12 || z==19 || y==14 {
            world.set([x,y,z], if y==14 {4} else {3});
        }
    }}}
    let mut cells = Vec::<u32>::with_capacity(32*32*32);
    for z in 0..32 { for y in 0..32 { for x in 0..32 { cells.push(world.get([x,y,z]) as u32); }}}
    println!("CPU bricks: {}; GPU grid: {} bytes",world.brick_count(), cells.len()*4);
    let grid = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {label:Some("Grid"), contents:bytemuck::cast_slice(&cells), usage:wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_DST});
    let camera = device.create_buffer(&wgpu::BufferDescriptor {label:Some("Camera"),size:96,usage:wgpu::BufferUsages::UNIFORM|wgpu::BufferUsages::COPY_DST,mapped_at_creation:false});
    let shader = device.create_shader_module(wgpu::ShaderModuleDescriptor {label:Some("Voxel DDA"),source:wgpu::ShaderSource::Wgsl(include_str!("../first_light.wgsl").into())});
    let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
        label:Some("Raycast"),layout:None,
        vertex:wgpu::VertexState {module:&shader,entry_point:"vs",buffers:&[]},
        fragment:Some(wgpu::FragmentState {module:&shader,entry_point:"fs",targets:&[Some(wgpu::ColorTargetState {format:config.format,blend:None,write_mask:wgpu::ColorWrites::ALL})]}),
        primitive:Default::default(),depth_stencil:None,multisample:Default::default(),multiview:None,
    });
    let bind = device.create_bind_group(&wgpu::BindGroupDescriptor {label:None,layout:&pipeline.get_bind_group_layout(0),entries:&[
        wgpu::BindGroupEntry {binding:0,resource:grid.as_entire_binding()},
        wgpu::BindGroupEntry {binding:1,resource:camera.as_entire_binding()},
    ]});
    let start = Instant::now();
    let mut report = Instant::now();
    let mut frames = 0u32;
    let mut orbit = true;
    let mut angle = 0.6f32;
    let mut last = Instant::now();
    let mut minimized = false;
    let mut free = false;
    let mut captured = false;
    let mut keys = HashSet::new();
    let mut eye = Vec3::new(16.0+angle.cos()*38.0,25.0,16.0+angle.sin()*38.0);
    let initial = (Vec3::new(16.0,7.0,16.0)-eye).normalize();
    let mut yaw = initial.z.atan2(initial.x);
    let mut pitch = initial.y.asin();
    let mut speed = 8.0f32;
    let mut material = 3u16;
    println!("Tab: toggle free flight; WASD, E/Q: move; Shift: boost; wheel: speed; 1-4: material; left/right: remove/place; Space: pause orbit; Esc: release mouse or exit");
    events.run(move |event, target| {
        match event {
            Event::DeviceEvent {event:DeviceEvent::MouseMotion {delta:(dx,dy)},..} if captured => {
                yaw += dx as f32 * 0.0025;
                pitch = (pitch - dy as f32 * 0.0025).clamp(-1.553,1.553);
            },
            Event::WindowEvent {window_id,event} if window_id==window.id() => match event {
                WindowEvent::CloseRequested => target.exit(),
                WindowEvent::KeyboardInput {event,..} => {
                    if let PhysicalKey::Code(key) = event.physical_key {
                        if event.state == ElementState::Released { keys.remove(&key); }
                        else {
                            keys.insert(key);
                            if !event.repeat { match key {
                                KeyCode::Escape => {
                                    if captured { release(&window); captured=false; keys.clear(); }
                                    else { target.exit(); }
                                },
                                KeyCode::Tab => {
                                    free=!free; keys.clear();
                                    if free {
                                        let f=(Vec3::new(16.0,7.0,16.0)-eye).normalize();
                                        yaw=f.z.atan2(f.x); pitch=f.y.asin();
                                        captured=capture(&window);
                                    } else { release(&window); captured=false; }
                                },
                                KeyCode::Space if !free => orbit=!orbit,
                                KeyCode::Digit1 => material=1,
                                KeyCode::Digit2 => material=2,
                                KeyCode::Digit3 => material=3,
                                KeyCode::Digit4 => material=4,
                                _=>{}
                            }}
                        }
                    }
                },
                WindowEvent::Focused(false) => { keys.clear(); release(&window); captured=false; },
                WindowEvent::MouseWheel {delta,..} if captured => {
                    let amount=match delta {MouseScrollDelta::LineDelta(_,y)=>y,MouseScrollDelta::PixelDelta(p)=>p.y as f32/120.0};
                    speed=(speed*1.2f32.powf(amount)).clamp(0.5,80.0);
                },
                WindowEvent::MouseInput {state:ElementState::Pressed,button,..} if free => {
                    if !captured { captured=capture(&window); }
                    else if let Some(hit)=picking::pick(&world,eye,direction(yaw,pitch),64.0) {
                        let edit=match button {
                            MouseButton::Left=>Some((hit.cell,0)),
                            MouseButton::Right=>hit.previous.map(|p|(p,material)),
                            _=>None,
                        };
                        if let Some((p,m))=edit {
                            if picking::inside(p) && (m==0 || world.get(p)==0) {
                                world.set(p,m);
                                let index=(p[0]+32*(p[1]+32*p[2])) as u64;
                                queue.write_buffer(&grid,index*4,bytemuck::bytes_of(&(m as u32)));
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
                        if captured {
                            let mut movement=Vec3::ZERO;
                            for (key,v) in [(KeyCode::KeyW,forward),(KeyCode::KeyS,-forward),(KeyCode::KeyD,right),(KeyCode::KeyA,-right),(KeyCode::KeyE,Vec3::Y),(KeyCode::KeyQ,-Vec3::Y)] {
                                if keys.contains(&key) { movement+=v; }
                            }
                            let boost=if keys.contains(&KeyCode::ShiftLeft)||keys.contains(&KeyCode::ShiftRight){3.0}else{1.0};
                            eye+=movement.normalize_or_zero()*speed*boost*dt;
                            eye=eye.clamp(Vec3::splat(-4096.0),Vec3::splat(4096.0));
                        }
                    } else {
                        if orbit {angle+=dt*0.25;}
                        eye=Vec3::new(16.0+angle.cos()*38.0,25.0,16.0+angle.sin()*38.0);
                        forward=(Vec3::new(16.0,7.0,16.0)-eye).normalize();
                    }
                    let right=forward.cross(Vec3::Y).normalize();
                    let up=right.cross(forward);
                    let selected=if free {picking::pick(&world,eye,forward,64.0)}else{None};
                    let selection=selected.map_or([-1.0,-1.0,-1.0,0.0],|h|[h.cell[0] as f32,h.cell[1] as f32,h.cell[2] as f32,1.0]);
                    let data:[[f32;4];6]=[[config.width as f32,config.height as f32,if free {1.0}else{0.0},0.0],eye.extend(0.0).to_array(),forward.extend(0.0).to_array(),right.extend(0.0).to_array(),up.extend(0.0).to_array(),selection];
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
                    queue.submit(Some(encoder.finish()));frame.present();frames+=1;
                    if report.elapsed().as_secs_f32()>=1.0 {
                        let fps=frames as f32/report.elapsed().as_secs_f32();
                        window.set_title(&format!("GigaVox | {fps:.1} FPS | {}x{} | {} | material {material} | speed {speed:.1} | {:.0}s",config.width,config.height,if free {"Fly"} else {"Orbit"},start.elapsed().as_secs_f32()));
                        frames=0;report=Instant::now();
                    }
                },
                _=>{}
            },
            Event::AboutToWait if !minimized=>window.request_redraw(),
            _=>{}
        }
    }).unwrap();
}

fn direction(yaw:f32,pitch:f32)->Vec3 { Vec3::new(pitch.cos()*yaw.cos(),pitch.sin(),pitch.cos()*yaw.sin()) }
fn capture(window:&winit::window::Window)->bool {
    let ok=window.set_cursor_grab(CursorGrabMode::Locked).or_else(|_|window.set_cursor_grab(CursorGrabMode::Confined)).is_ok();
    window.set_cursor_visible(!ok);
    if !ok { eprintln!("Mouse capture failed; click to retry"); }
    ok
}
fn release(window:&winit::window::Window) { let _=window.set_cursor_grab(CursorGrabMode::None);window.set_cursor_visible(true); }
