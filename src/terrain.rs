//! Seeded two-dimensional gradient noise. Sample global metre coordinates.
pub const GENERATOR_VERSION:u32=3;
pub const SEED:u64=0x47696761566f7832;
fn hash(x:i64,z:i64,seed:u64)->u64{
    let mut h=seed^(x as u64).wrapping_mul(0x9e3779b97f4a7c15)^(z as u64).wrapping_mul(0xbf58476d1ce4e5b9);
    h=(h^(h>>30)).wrapping_mul(0xbf58476d1ce4e5b9);
    h=(h^(h>>27)).wrapping_mul(0x94d049bb133111eb);
    h^(h>>31)
}
fn gradient(x:i64,z:i64,dx:f64,dz:f64,seed:u64)->f64{
    let q=std::f64::consts::FRAC_1_SQRT_2;
    match hash(x,z,seed)&7{0=>dx,1=>-dx,2=>dz,3=>-dz,4=>(dx+dz)*q,5=>(dx-dz)*q,6=>(-dx+dz)*q,_=>(-dx-dz)*q}
}
fn fade(t:f64)->f64{t*t*t*(t*(t*6.0-15.0)+10.0)}
fn lerp(a:f64,b:f64,t:f64)->f64{a+(b-a)*t}
fn noise(x:f64,z:f64,seed:u64)->f64{
    let ix=x.floor() as i64;let iz=z.floor() as i64;
    let dx=x-ix as f64;let dz=z-iz as f64;
    let a=lerp(gradient(ix,iz,dx,dz,seed),gradient(ix+1,iz,dx-1.0,dz,seed),fade(dx));
    let b=lerp(gradient(ix,iz+1,dx,dz-1.0,seed),gradient(ix+1,iz+1,dx-1.0,dz-1.0,seed),fade(dx));
    lerp(a,b,fade(dz))
}
pub fn height(x:i64,z:i64)->i64{
    surface_height(x as f64, z as f64).round() as i64
}

pub(crate) fn surface_height(x: f64, z: f64) -> f64 {
    let broad=noise(x/320.0,z/320.0,SEED);
    let hills=noise(x/105.0,z/105.0,SEED^1);
    let detail=noise(x/32.0,z/32.0,SEED^2);
    (40.0+72.0*broad+35.0*hills+9.0*detail).clamp(5.0,95.0)
}

pub(crate) fn surface_variation(x: f64, z: f64) -> f64 {
    0.8 * noise(x / 2.0, z / 2.0, SEED ^ 3)
}
pub fn tree_seed(x:i64,z:i64)->bool{
    let h=height(x,z);
    (19..55).contains(&h)&&hash(x,z,SEED^3)%307==0
}
#[cfg(test)]
mod tests{
    use super::*;
    #[test] fn signed_noise_is_continuous_and_seeded(){
        assert!((noise(-0.000001,0.37,SEED)-noise(0.000001,0.37,SEED)).abs()<0.00001);
        assert_eq!(height(-128,17),height(-128,17));
        assert_ne!(noise(0.31,0.47,SEED),noise(0.31,0.47,SEED^5));
        let mut lo=95;let mut hi=5;
        for z in (-1024..1024).step_by(17){for x in (-1024..1024).step_by(17){
            let h=height(x,z);lo=lo.min(h);hi=hi.max(h);
            assert!((h-height(x+1,z)).abs()<=5);
        }}
        assert!(hi-lo>30);
    }
}
