//! Default terrain appearance, sampled in world coordinates before detachment.
use crate::{Material, Position};

// RGB endpoints are appearance defaults. Material IDs and physical properties
// live in the material volume and registry.
const PALETTES: [[[u8; 3]; 2]; 8] = [
    [[0; 3]; 2],
    [[40, 92, 24], [57, 124, 38]],
    [[83, 60, 38], [100, 76, 53]],
    [[69, 74, 82], [179, 168, 143]],
    [[145, 62, 18], [178, 84, 32]],
    [[204, 82, 15]; 2],
    [[16, 58, 34], [28, 86, 51]],
    [[41, 87, 41], [62, 116, 61]],
];

const HASH: [u32; 4] = [1597334677, 3812015801, 2798796415, 2246822519];

fn grain(cell: Position) -> f32 {
    let [x, y, z] = cell.map(|v| v as u32);
    let h = x.wrapping_mul(HASH[0]) ^ y.wrapping_mul(HASH[1]) ^ z.wrapping_mul(HASH[2]);
    ((h ^ (h >> 15)).wrapping_mul(HASH[3]) >> 24) as f32 / 255.0
}

/// The same world-space recipe used by the viewer for static terrain.
pub fn sample(cell: Position, material: Material) -> [u8; 3] {
    let [dark, light] = PALETTES
        .get(usize::from(material))
        .copied()
        .unwrap_or(PALETTES[2]);
    let mut tone = 0.55 * grain(cell) + 0.45 * grain(cell.map(|v| v.div_euclid(4)));
    if material == 3 {
        let [x, y, z] = cell.map(|v| v as f32);
        let strata = (y * 0.48 + (x * 0.09).sin() + (z * 0.08).cos()).sin();
        tone =
            0.5 * grain(cell) + 0.3 * grain(cell.map(|v| v.div_euclid(4))) + 0.1 * (1.0 + strata);
    }
    std::array::from_fn(|i| {
        (f32::from(dark[i]) + f32::from(light[i] - dark[i]) * tone).round() as u8
    })
}

pub fn shader_source() -> String {
    use std::fmt::Write;
    let mut source = String::new();
    for (channel, name) in ["terrain_dark", "terrain_light"].into_iter().enumerate() {
        writeln!(
            source,
            "fn {name}(material: u32) -> vec3<f32> {{ switch material {{"
        )
        .unwrap();
        for (id, palette) in PALETTES.iter().enumerate() {
            let [r, g, b] = palette[channel];
            if id != 2 {
                writeln!(
                    source,
                    "case {id}u: {{ return vec3<f32>({r}.0,{g}.0,{b}.0); }}"
                )
                .unwrap();
            }
        }
        let [r, g, b] = PALETTES[2][channel];
        writeln!(
            source,
            "default: {{ return vec3<f32>({r}.0,{g}.0,{b}.0); }} }} }}"
        )
        .unwrap();
    }
    let [x, y, z, mix] = HASH;
    write!(
        source,
        r#"
fn terrain_grain(cell: vec3<i32>) -> f32 {{
    let q = bitcast<vec3<u32>>(cell);
    var h = q.x * {x}u ^ q.y * {y}u ^ q.z * {z}u;
    h = (h ^ (h >> 15u)) * {mix}u;
    return f32(h >> 24u) / 255.0;
}}
fn terrain_color(cell: vec3<i32>, material: u32) -> vec3<f32> {{
    let coarse = cell >> vec3<u32>(2u);
    let fine_grain = terrain_grain(cell);
    let broad_grain = terrain_grain(coarse);
    var tone = 0.55 * fine_grain + 0.45 * broad_grain;
    if material == 3u {{
        let p = vec3<f32>(cell);
        let strata = sin(p.y * 0.48 + sin(p.x * 0.09) + cos(p.z * 0.08));
        tone = 0.5 * fine_grain + 0.3 * broad_grain + 0.1 * (1.0 + strata);
    }}
    let dark = terrain_dark(material);
    return floor(dark + (terrain_light(material) - dark) * tone + 0.5) / 255.0;
}}
"#
    )
    .unwrap();
    source
}
