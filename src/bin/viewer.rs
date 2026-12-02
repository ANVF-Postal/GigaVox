use std::{sync::Arc, time::Instant};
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
    let grid = device.create_buffer_init(&wgpu::util::BufferInitDescriptor {label:Some("Grid"), contents:bytemuck::cast_slice(&cells), usage:wgpu::BufferUsages::STORAGE});
    let camera = device.create_buffer(&wgpu::BufferDescriptor {label:Some("Camera"),size:80,usage:wgpu::BufferUsages::UNIFORM|wgpu::BufferUsages::COPY_DST,mapped_at_creation:false});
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
    println!("Space: pause orbit; Esc: exit");
    events.run(move |event, target| {
        match event {
            Event::WindowEvent {window_id,event} if window_id==window.id() => match event {
                WindowEvent::CloseRequested => target.exit(),
                WindowEvent::KeyboardInput {event,..} if event.state==ElementState::Pressed && !event.repeat => match event.physical_key {
                    PhysicalKey::Code(KeyCode::Escape)=>target.exit(),
                    PhysicalKey::Code(KeyCode::Space)=>orbit=!orbit,
                    _=>{}
                },
                WindowEvent::Resized(s) => {
                    minimized=s.width==0 || s.height==0;
                    if !minimized { config.width=s.width;config.height=s.height;surface.configure(&device,&config); }
                },
                WindowEvent::RedrawRequested if !minimized => {
                    let now=Instant::now();let dt=now.duration_since(last).as_secs_f32().min(0.1);last=now;
                    if orbit {angle+=dt*0.25;}
                    let eye=glam::Vec3::new(16.0+angle.cos()*38.0,25.0,16.0+angle.sin()*38.0);
                    let forward=(glam::Vec3::new(16.0,7.0,16.0)-eye).normalize();
                    let right=forward.cross(glam::Vec3::Y).normalize();
                    let up=right.cross(forward);
                    let data:[[f32;4];5]=[[config.width as f32,config.height as f32,0.0,0.0],eye.extend(0.0).to_array(),forward.extend(0.0).to_array(),right.extend(0.0).to_array(),up.extend(0.0).to_array()];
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
                        window.set_title(&format!("GigaVox | First Light | {fps:.1} FPS | {}x{} | {:.0}s",config.width,config.height,start.elapsed().as_secs_f32()));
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
