@group(0) @binding(0) var<storage, read> cells: array<u32>;
@group(0) @binding(2) var<storage, read> pages: array<u32>;
struct Object { origin:vec4<f32>, x:vec4<f32>, y:vec4<f32>, z:vec4<f32> }
struct Camera { viewport: vec4<f32>, eye: vec4<f32>, forward: vec4<f32>, right: vec4<f32>, up: vec4<f32>, selection: vec4<f32>, objects:array<Object,72>, sun:vec4<f32>, lighting:vec4<f32>, lamp:vec4<f32>, lamp_color:vec4<f32>, lod:vec4<f32> }
@group(0) @binding(3) var<storage,read> object_cells: array<u32>;
@group(0) @binding(1) var<uniform> cam: Camera;

@vertex fn vs(@builtin(vertex_index) i: u32) -> @builtin(position) vec4<f32> {
    var p = array<vec2<f32>,3>(vec2<f32>(-1.0,-1.0),vec2<f32>(3.0,-1.0),vec2<f32>(-1.0,3.0));
    return vec4<f32>(p[i],0.0,1.0);
}
fn page_at(p: vec3<i32>) -> u32 {
    let b = p / ROOT_EDGE;
    let n=i32(cam.right.w)*16;
    return pages[u32(b.x + n*(b.y + 32*b.z))];
}
// Return material and the edge of the terminal cell in finest units.
fn sample_cell(p: vec3<i32>, page: u32) -> vec2<u32> {
    var v=page;
    var level=ROOT_LEVEL;
    loop {
        if v==0u || (v&0x80000000u)!=0u || level==0u {break;}
        level-=1u;
        let q=vec3<u32>(p)>>vec3<u32>(level);
        let i=(q.x&1u)|((q.y&1u)<<1u)|((q.z&1u)<<2u);
        v=cells[v-1u+i];
    }
    return vec2<u32>(v&0xffffu,1u<<level);
}
// Relative pointers are word offsets within each object's sparse tree.
// Return packed color and aligned span, including empty-space spans.
fn object_sample(p:vec3<i32>,edge:i32,base:u32,min_span:i32)->vec2<u32>{
    var span=edge;
    var node=base;
    while span>=4{
        let child_base=base+object_cells[node];
        let color=object_cells[node+1u];
        if color==0u || span<=min_span{return vec2<u32>(color,u32(span));}
        if span==4{
            let q=p%vec3<i32>(4);
            if min_span==2{
                let start=(q/2)*2;
                var sum=vec3<u32>(0u);
                var count=0u;
                for(var i=0u;i<8u;i++){
                    let c=start+vec3<i32>(i32(i&1u),i32((i>>1u)&1u),i32((i>>2u)&1u));
                    let v=object_cells[child_base+u32(c.x+4*(c.y+4*c.z))];
                    if v!=0u{
                        sum+=vec3<u32>(v&255u,(v>>8u)&255u,(v>>16u)&255u);
                        count+=1u;
                    }
                }
                if count==0u{return vec2<u32>(0u,2u);}
                let rgb=sum/count;
                return vec2<u32>(0xff000000u|rgb.x|(rgb.y<<8u)|(rgb.z<<16u),2u);
            }
            return vec2<u32>(object_cells[child_base+u32(q.x+4*(q.y+4*q.z))],1u);
        }
        span/=2;
        let q=(p/span)&vec3<i32>(1);
        node=child_base+u32(2*(q.x+2*q.y+4*q.z));
    }
    return vec2<u32>(0u,1u);
}
struct SurfaceHit {
    color:vec3<f32>,
    t:f32,
    normal:vec3<f32>,
    voxel:f32,
    emission:vec3<f32>,
    water:bool,
}
fn no_hit()->SurfaceHit{
    return SurfaceHit(vec3<f32>(0.0),-1.0,vec3<f32>(0.0,1.0,0.0),1.0,vec3<f32>(0.0),false);
}
// Object-space ray parameter is in terrain finest units.
// Each object's samples per terrain unit and packed offset are explicit.
fn object_hit(eye:vec3<f32>,rd:vec3<f32>,obj:Object,reach:f32,reference:bool)->SurfaceHit{
    let miss=no_hit();
    if obj.origin.w<=0.0{return miss;}
    let edge=i32(obj.x.w);
    // origin.w stores samples per terrain unit, zero for hidden objects.
    let scale=obj.origin.w;
    let base=u32(obj.y.w);
    let rel=eye-obj.origin.xyz;
    let o=scale*vec3<f32>(dot(rel,obj.x.xyz),dot(rel,obj.y.xyz),dot(rel,obj.z.xyz));
    var d=scale*vec3<f32>(dot(rd,obj.x.xyz),dot(rd,obj.y.xyz),dot(rd,obj.z.xyz));
    var enter=0.0;
    var exit=reach;
    var axis=0u;
    var face=vec3<f32>(0.0,1.0,0.0);
    for(var a=0u;a<3u;a++){
        if abs(d[a])<1e-7{
            if o[a]<0.0||o[a]>=f32(edge){return miss;}
            d[a]=0.0;
        }else{
            let t0=-o[a]/d[a];let t1=(f32(edge)-o[a])/d[a];
            let near=min(t0,t1);
            if near>enter{enter=near;axis=a;face=vec3<f32>(0.0);face[a]=-sign(d[a]);}
            exit=min(exit,max(t0,t1));
        }
    }
    if exit<=enter{return miss;}
    var start=o+d*enter;
    if enter>0.0{start[axis]=select(f32(edge),0.0,d[axis]>0.0);}
    var p=clamp(vec3<i32>(select(floor(start),ceil(start)-vec3<f32>(1.0),d<vec3<f32>(0.0))),vec3<i32>(0),vec3<i32>(edge-1));
    let step=vec3<i32>(sign(d));
    let min_span=max(1,i32(obj.z.w));
    var t=enter;
    for(var i=0u;i<u32(edge*3+3);i++){
        if any(p<vec3<i32>(0))||any(p>=vec3<i32>(edge)){break;}
        let sampled=object_sample(p,edge,base,min_span);
        let v=sampled.x;
        if v!=0u{
            let rgb=vec3<f32>(f32(v&255u),f32((v>>8u)&255u),f32((v>>16u)&255u))/255.0;
            let n=face.x*obj.x.xyz+face.y*obj.y.xyz+face.z*obj.z.xyz;
            return SurfaceHit(rgb,t,n,f32(min_span)/scale,vec3<f32>(0.0),false);
        }
        // F3 uses fine cell steps as a reference in native detail.
        let span=select(i32(sampled.y),min_span,reference);
        let block=p/span;
        var side=vec3<f32>(1e20);
        for(var a=0u;a<3u;a++){
            if d[a]!=0.0{
                let boundary=f32(block[a]*span+select(0,span,d[a]>0.0));
                side[a]=(boundary-start[a])/d[a];
            }
        }
        let next=min(side.x,min(side.y,side.z));
        if enter+next>=exit{break;}
        let at=start+d*next;
        var q=vec3<i32>(select(floor(at),ceil(at)-vec3<f32>(1.0),d<vec3<f32>(0.0)));
        face=vec3<f32>(0.0);
        for(var a=0u;a<3u;a++){
            if side[a]<=next{
                q[a]=select(block[a]*span-1,(block[a]+1)*span,step[a]>0);
                if all(face==vec3<f32>(0.0)){face[a]=-f32(step[a]);}
            }else{
                q[a]=clamp(q[a],block[a]*span,(block[a]+1)*span-1);
            }
        }
        p=q;
        t=max(t,enter+next);
    }
    return miss;
}
// Align the distance bands to every coarse sample grid. Rays can then skip
// whole sampled cells without crossing into a different tier mid-cell.
fn terrain_span(p: vec3<i32>, camera: vec3<i32>) -> i32 {
    let distance = max(max(p.x - camera.x, camera.x - p.x - 1), max(p.z - camera.z, camera.z - p.z - 1));
    if distance >= 16 * ROOT_EDGE { return ROOT_EDGE; }
    if distance >= 8 * ROOT_EDGE { return ROOT_EDGE / 2; }
    if distance >= 4 * ROOT_EDGE { return ROOT_EDGE / 8; }
    return 1;
}

fn terrain_hit(eye:vec3<f32>,rd:vec3<f32>,reach:f32,reference:bool,primary:bool)->SurfaceHit{
    let offset=vec3<f32>(cam.eye.w,0.0,cam.forward.w);
    let n=i32(cam.right.w)*16;
    let extent=vec3<f32>(f32(n*ROOT_EDGE),f32(32*ROOT_EDGE),f32(n*ROOT_EDGE));
    let ro = eye+offset;
    let viewer = vec3<i32>(vec3<f32>(cam.lod.x, 0.0, cam.lod.y) + offset);
    let distance_lod = !reference && cam.lod.z > 0.5;
    var safe = rd;
    for(var a=0u;a<3u;a++){ if abs(safe[a])<0.000001 { safe[a]=select(-0.000001,0.000001,safe[a]>=0.0); } }
    let inv = 1.0/safe;
    let t0 = (vec3<f32>(0.0)-ro)*inv;
    let t1 = (extent-ro)*inv;
    let lo = min(t0,t1);
    let hi = max(t0,t1);
    let entry = max(max(lo.x,lo.y),lo.z);
    let exit = min(reach,min(min(hi.x,hi.y),hi.z));
    if exit <= max(entry,0.0) { return no_hit(); }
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
    var travel=max(entry,0.0);
    for(var i=0u;i<u32((n*2+32)*ROOT_EDGE+3);i++){
        if travel>=exit {break;}
        if any(p<vec3<i32>(0)) || any(p>=vec3<i32>(extent)){break;}
        let region = p / (4*ROOT_EDGE);
        let empty_region = pages[u32(n*32*n + region.x + (n/4)*(region.y + 8*region.z))] == 0u;
        let page = page_at(p);
        // Sample the centre of the same aligned cube for camera and light rays.
        let span_lod = select(1, terrain_span(p, viewer), distance_lod);
        let sample_at = (p / span_lod) * span_lod + vec3<i32>(span_lod / 2);
        let sampled = sample_cell(sample_at, page);
        let empty_span = max(span_lod, i32(sampled.y));
        if !reference && sampled.x == 0u && (empty_region || empty_span>1) {
            // Advance to the next brick boundary. Reconstruct cell DDA there.
            let span = select(empty_span,4*ROOT_EDGE,empty_region);
            let b = p / span;
            let edge = vec3<f32>(b*span)+select(vec3<f32>(0.0),vec3<f32>(f32(span)),safe>vec3<f32>(0.0));
            let boundary = (edge-start)*inv;
            var axis=0u;
            if boundary.y<boundary[axis]{axis=1u;}
            if boundary.z<boundary[axis]{axis=2u;}
            let t=boundary[axis];
            travel=max(entry,0.0)+t;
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
            var color = terrain_color(p - vec3<i32>(offset), m);
            if m==5u {color=floor(cam.lamp_color.xyz*255.0+0.5)/255.0;}
            let emission=select(vec3<f32>(0.0),cam.lamp.xyz,m==5u);
            if primary && cam.selection.w > 0.5 && all(p >= vec3<i32>(cam.selection.xyz+offset)) && all(p < vec3<i32>(cam.selection.xyz+offset)+vec3<i32>(i32(cam.selection.w))) {
                color = mix(color,vec3<f32>(1.0,0.85,0.2),0.45);
            }
            return SurfaceHit(color,travel,normal,f32(span_lod),emission,false);
        }
        var axis=0u;
        if side.y<side[axis]{axis=1u;}
        if side.z<side[axis]{axis=2u;}
        travel=max(entry,0.0)+side[axis];
        p[axis]+=step[axis];
        side[axis]+=delta[axis];
        normal=vec3<f32>(0.0);
        normal[axis]=-f32(step[axis]);
    }
    return no_hit();
}

fn scene_hit(eye:vec3<f32>,rd:vec3<f32>,reach:f32,primary:bool,skip_water:bool)->SurfaceHit{
    let reference=primary && cam.viewport.w>=0.5;
    var nearest=no_hit();
    var limit=reach;
    for(var j=0u;j<min(u32(cam.sun.w),72u);j++){
        let water=j==u32(cam.lamp_color.w);
        if skip_water && water { continue; }
        let h=object_hit(eye,rd,cam.objects[j],limit,reference);
        if h.t>=0.0 && h.t<limit{
            nearest=h;
            nearest.water=water;
            limit=h.t;
        }
    }
    let terrain=terrain_hit(eye,rd,limit,reference,primary);
    if terrain.t>=0.0{return terrain;}
    return nearest;
}
// All ray distances use terrain finest units.
// Secondary queries use the same geometry and never call the lighting routine.
fn blocked(eye:vec3<f32>,rd:vec3<f32>,reach:f32)->bool{
    if terrain_hit(eye,rd,reach,false,false).t>=0.0{return true;}
    for(var j=0u;j<min(u32(cam.sun.w),72u);j++){
        if object_hit(eye,rd,cam.objects[j],reach,false).t>=0.0{return true;}
    }
    return false;
}
fn shade(h:SurfaceHit,eye:vec3<f32>,rd:vec3<f32>)->vec3<f32>{
    let normal=normalize(h.normal);
    let sun=cam.sun.xyz;
    let cosine=max(dot(normal,sun),0.0);
    let pos=eye+rd*h.t;
    // Small outward offset, scaled to the actual rendered sample pitch.
    let origin=pos+normal*max(0.0005,h.voxel*0.04);
    var visible=1.0;
    if cam.lighting.x>0.0 && cosine>0.0{
        if blocked(origin,sun,cam.lighting.x){visible=0.0;}
    }
    var ao=1.0;
    let count=u32(cam.lighting.y);
    if count>0u{
        let tangent=normalize(cross(normal,select(vec3<f32>(0.0,1.0,0.0),vec3<f32>(1.0,0.0,0.0),abs(normal.y)>0.9)));
        let bitangent=cross(normal,tangent);
        let reach=clamp(h.voxel*8.0,f32(ROOT_EDGE)/64.0,cam.lighting.z);
        var hits=0u;
        for(var i=0u;i<8u;i++){
            if i>=count{break;}
            // Fixed cosine-weighted hemisphere pattern, no temporal noise.
            let u=(f32(i)+0.5)/f32(count);
            let phi=f32(i)*2.39996323;
            let ray=normalize(tangent*(sqrt(u)*cos(phi))+bitangent*(sqrt(u)*sin(phi))+normal*sqrt(1.0-u));
            if blocked(origin,ray,reach){hits+=1u;}
        }
        ao=1.0-cam.lighting.w*f32(hits)/f32(count);
    }
    return h.color*(0.35*ao+0.65*cosine*visible)+h.emission;
}
@fragment fn fs(@builtin(position) pos:vec4<f32>)->@location(0) vec4<f32>{
    let crosshair=abs(pos.xy-cam.viewport.xy*0.5);
    if cam.viewport.z>0.5 && ((crosshair.x<1.0 && crosshair.y<7.0)||(crosshair.y<1.0 && crosshair.x<7.0)){
        return vec4<f32>(1.0);
    }
    let uv=(2.0*pos.xy-cam.viewport.xy)/cam.viewport.y;
    let rd=normalize(cam.forward.xyz+0.7*(uv.x*cam.right.xyz-uv.y*cam.up.xyz));
    let h=scene_hit(cam.eye.xyz,rd,1e20,true,false);
    let horizon = vec3<f32>(0.62,0.73,0.80);
    let sky=mix(horizon,vec3<f32>(0.18,0.39,0.67),clamp(rd.y,0.0,1.0));
    if h.t>=0.0 {
        let fog = 0.88 * smoothstep(f32(ROOT_EDGE)*4.0, f32(ROOT_EDGE)*54.0, h.t);
        var color=shade(h,cam.eye.xyz,rd);
        if h.water {
            let n=normalize(h.normal);
            let transmitted=refract(rd,n,1.0/1.333);
            let start=cam.eye.xyz+rd*h.t+transmitted*0.02;
            let bed=scene_hit(start,transmitted,24.0,false,true);
            if bed.t>=0.0 {
                let through=exp(-vec3<f32>(0.19,0.085,0.06)*bed.t);
                color=mix(color,bed.color*(0.48+0.52*max(dot(bed.normal,cam.sun.xyz),0.0)),through);
            }
            let reflection=reflect(rd,n);
            let reflected_sky=mix(horizon,vec3<f32>(0.18,0.39,0.67),clamp(reflection.y,0.0,1.0));
            let fresnel=0.02+0.98*pow(1.0-clamp(dot(-rd,n),0.0,1.0),5.0);
            color=mix(color,reflected_sky,fresnel);
        }
        return vec4<f32>(mix(color,horizon,fog),1.0);
    }
    return vec4<f32>(sky,1.0);
}
