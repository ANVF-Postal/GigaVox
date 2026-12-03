@group(0) @binding(0) var<storage, read> cells: array<u32>;
@group(0) @binding(2) var<storage, read> pages: array<u32>;
struct Object { origin:vec4<f32>, x:vec4<f32>, y:vec4<f32>, z:vec4<f32> }
struct Camera { viewport: vec4<f32>, eye: vec4<f32>, forward: vec4<f32>, right: vec4<f32>, up: vec4<f32>, selection: vec4<f32>, objects:array<Object,3> }
@group(0) @binding(3) var<storage,read> object_cells: array<u32>;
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
// Relative pointers are word offsets within each object's sparse tree.
// Return packed color and aligned span, including empty-space spans.
fn object_sample(p:vec3<i32>,edge:i32,base:u32,min_span:i32)->vec2<u32>{
    var span=edge;
    var node=base;
    for(var depth=0u;depth<8u;depth++){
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
// Object-space ray parameter is in terrain finest units (0.25 m).
// Each object's samples per terrain unit and packed offset are explicit.
fn object_hit(eye:vec3<f32>,rd:vec3<f32>,obj:Object)->vec4<f32>{
    let miss=vec4<f32>(0.0,0.0,0.0,-1.0);
    if obj.origin.w<0.5{return miss;}
    let edge=i32(obj.x.w);
    let scale=f32(edge)*0.25;
    let base=u32(obj.y.w);
    let rel=eye-obj.origin.xyz;
    let o=scale*vec3<f32>(dot(rel,obj.x.xyz),dot(rel,obj.y.xyz),dot(rel,obj.z.xyz));
    var d=scale*vec3<f32>(dot(rd,obj.x.xyz),dot(rd,obj.y.xyz),dot(rd,obj.z.xyz));
    var enter=0.0;
    var exit=1e20;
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
            let light=0.35+0.65*max(dot(n,normalize(vec3<f32>(0.6,1.0,0.4))),0.0);
            return vec4<f32>(rgb*light,t);
        }
        // F3 uses fine cell steps as a reference in native detail.
        let span=select(i32(sampled.y),min_span,cam.viewport.w>=0.5);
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
@fragment fn fs(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let cross = abs(pos.xy-cam.viewport.xy*0.5);
    if cam.viewport.z > 0.5 && ((cross.x < 1.0 && cross.y < 7.0) || (cross.y < 1.0 && cross.x < 7.0)) {
        return vec4<f32>(1.0,1.0,1.0,1.0);
    }
    let uv = (2.0*pos.xy-cam.viewport.xy)/cam.viewport.y;
    let rd = normalize(cam.forward.xyz + 0.7*(uv.x*cam.right.xyz-uv.y*cam.up.xyz));
    // Translate the signed resident window to nonnegative shader-local coordinates.
    var micro=vec4<f32>(0.0,0.0,0.0,-1.0);
    for(var j=0u;j<3u;j++){
        let h=object_hit(cam.eye.xyz,rd,cam.objects[j]);
        if h.w>=0.0 && (micro.w<0.0 || h.w<micro.w){micro=h;}
    }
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
    if exit <= max(entry,0.0) { return vec4<f32>(select(sky,micro.xyz,micro.w>=0.0),1.0); }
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
    for(var i=0u;i<u32(n*64+1027);i++){
        if micro.w>=0.0 && micro.w<=travel {return vec4<f32>(micro.xyz,1.0);}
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
        travel=max(entry,0.0)+side[axis];
        p[axis]+=step[axis];
        side[axis]+=delta[axis];
        normal=vec3<f32>(0.0);
        normal[axis]=-f32(step[axis]);
    }
    return vec4<f32>(select(sky,micro.xyz,micro.w>=0.0),1.0);
}
