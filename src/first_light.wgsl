@group(0) @binding(0) var<storage, read> cells: array<u32>;
@group(0) @binding(2) var<storage, read> pages: array<u32>;
struct Camera { viewport: vec4<f32>, eye: vec4<f32>, forward: vec4<f32>, right: vec4<f32>, up: vec4<f32>, selection: vec4<f32> }
@group(0) @binding(1) var<uniform> cam: Camera;

@vertex fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    var p = array<vec2<f32>,3>(vec2<f32>(-1.0,-1.0),vec2<f32>(3.0,-1.0),vec2<f32>(-1.0,3.0));
    return vec4<f32>(p[i],0.0,1.0);
}
fn page_at(p: vec3<i32>) -> u32 {
    let b = p / 32;
    let n=i32(cam.right.w)*16;
    return pages[u32(b.x + n*(b.y + 32*b.z))];
}
// Return material and the edge of the terminal cell in finest units.
fn sample_cell(p: vec3<i32>, page: u32) -> vec2<u32> {
    var v=page;
    var level=5u;
    loop {
        if v==0u || (v&0x80000000u)!=0u || level==0u {break;}
        level-=1u;
        let q=vec3<u32>(p)>>vec3<u32>(level);
        let i=(q.x&1u)|((q.y&1u)<<1u)|((q.z&1u)<<2u);
        v=cells[v-1u+i];
    }
    return vec2<u32>(v&0xffffu,1u<<level);
}
@fragment fn fs(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let cross = abs(pos.xy-cam.viewport.xy*0.5);
    if cam.viewport.z > 0.5 && ((cross.x < 1.0 && cross.y < 7.0) || (cross.y < 1.0 && cross.x < 7.0)) {
        return vec4<f32>(1.0,1.0,1.0,1.0);
    }
    let uv = (2.0*pos.xy-cam.viewport.xy)/cam.viewport.y;
    let rd = normalize(cam.forward.xyz + 0.7*(uv.x*cam.right.xyz-uv.y*cam.up.xyz));
    // Translate the signed resident window to nonnegative shader-local coordinates.
    let offset=vec3<f32>(cam.eye.w,0.0,cam.forward.w);
    let n=i32(cam.right.w)*16;
    let extent=vec3<f32>(f32(n*32),1024.0,f32(n*32));
    let ro = cam.eye.xyz+offset;
    var safe = rd;
    for(var a=0u;a<3u;a++){ if abs(safe[a])<0.000001 { safe[a]=select(-0.000001,0.000001,safe[a]>=0.0); } }
    let inv = 1.0/safe;
    let t0 = (vec3<f32>(0.0)-ro)*inv;
    let t1 = (extent-ro)*inv;
    let lo = min(t0,t1);
    let hi = max(t0,t1);
    let entry = max(max(lo.x,lo.y),lo.z);
    let exit = min(min(hi.x,hi.y),hi.z);
    let sky = mix(vec3<f32>(0.65,0.77,0.87),vec3<f32>(0.18,0.39,0.67),clamp(rd.y,0.0,1.0));
    if exit <= max(entry,0.0) { return vec4<f32>(sky,1.0); }
    // Slab test has established a nonzero interval in the world. Snap the
    // entry face exactly, rather than hoping an epsilon moves inside it.
    var start = ro + safe*max(entry,0.0);
    var entry_axis = 0u;
    if lo.y > lo[entry_axis] { entry_axis=1u; }
    if lo.z > lo[entry_axis] { entry_axis=2u; }
    if entry >= 0.0 {
        start[entry_axis] = select(extent[entry_axis],0.0,safe[entry_axis]>0.0);
    }
    var p = vec3<i32>(select(ceil(start)-vec3<f32>(1.0),floor(start),safe>vec3<f32>(0.0)));
    // Clamp only after a successful slab intersection.
    if entry >= 0.0 { p=clamp(p,vec3<i32>(0),vec3<i32>(extent)-vec3<i32>(1)); }
    let step = vec3<i32>(sign(safe));
    let delta = abs(inv);
    var side = (vec3<f32>(p)+select(vec3<f32>(0.0),vec3<f32>(1.0),safe>vec3<f32>(0.0))-start)*inv;
    var normal = vec3<f32>(0.0,1.0,0.0);
    if entry >= 0.0 { normal=vec3<f32>(0.0); normal[entry_axis]=-f32(step[entry_axis]); }
    for(var i=0u;i<u32(n*64+1027);i++){
        if any(p<vec3<i32>(0)) || any(p>=vec3<i32>(extent)){break;}
        let region = p / 128;
        let empty_region = pages[u32(n*32*n + region.x + (n/4)*(region.y + 8*region.z))] == 0u;
        let page = page_at(p);
        let sampled=sample_cell(p,page);
        if cam.viewport.w < 0.5 && sampled.x == 0u && (empty_region || sampled.y>1u) {
            // Advance to the next brick boundary. Reconstruct cell DDA there.
            let span = select(i32(sampled.y),128,empty_region);
            let b = p / span;
            let edge = vec3<f32>(b*span)+select(vec3<f32>(0.0),vec3<f32>(f32(span)),safe>vec3<f32>(0.0));
            let boundary = (edge-start)*inv;
            var axis=0u;
            if boundary.y<boundary[axis]{axis=1u;}
            if boundary.z<boundary[axis]{axis=2u;}
            let t=boundary[axis];
            let q=start+safe*t;
            var next=vec3<i32>(select(ceil(q)-vec3<f32>(1.0),floor(q),safe>vec3<f32>(0.0)));
            // Force progress on the crossed axis, even at floating-point boundaries.
            next[axis]=select(b[axis]*span-1,(b[axis]+1)*span,step[axis]>0);
            p=next;
            side=(vec3<f32>(p)+select(vec3<f32>(0.0),vec3<f32>(1.0),safe>vec3<f32>(0.0))-start)*inv;
            normal=vec3<f32>(0.0);
            normal[axis]=-f32(step[axis]);
            continue;
        }
        let m=sampled.x;
        if m != 0u {
            var color = vec3<f32>(0.36,0.27,0.18);
            if m==1u {color=vec3<f32>(0.19,0.43,0.12);}
            if m==3u {color=vec3<f32>(0.56,0.59,0.63);}
            if m==4u {color=vec3<f32>(0.65,0.29,0.09);}
            let light = 0.35+0.65*max(dot(normal,normalize(vec3<f32>(0.6,1.0,0.4))),0.0);
            if cam.selection.w > 0.5 && all(p >= vec3<i32>(cam.selection.xyz+offset)) && all(p < vec3<i32>(cam.selection.xyz+offset)+vec3<i32>(i32(cam.selection.w))) {
                color = mix(color,vec3<f32>(1.0,0.85,0.2),0.45);
            }
            return vec4<f32>(color*light,1.0);
        }
        var axis=0u;
        if side.y<side[axis]{axis=1u;}
        if side.z<side[axis]{axis=2u;}
        p[axis]+=step[axis];
        side[axis]+=delta[axis];
        normal=vec3<f32>(0.0);
        normal[axis]=-f32(step[axis]);
    }
    return vec4<f32>(sky,1.0);
}
