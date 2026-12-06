//! Rotate a severed stem around its forward edge until terrain arrests the fall.
use crate::{detachment::Leaf, volume::Bounds, Position, World};
use glam::DVec3;
pub type Span = (Position, Position, u16);

pub fn landing(
    world: &World,
    leaves: &[Leaf],
    window: [i64; 2],
    tiles: i64,
    player: &impl Fn(Position, Position) -> bool,
) -> Option<Vec<Span>> {
    let mut lo = [i64::MAX; 3];
    let mut hi = [i64::MIN; 3];
    for l in leaves {
        for a in 0..3 {
            lo[a] = lo[a].min(l.lo[a]);
            hi[a] = hi[a].max(l.hi()[a]);
        }
    }
    let height = hi[1] - lo[1];
    if height < 24
        || height > 128
        || hi[0] - lo[0] > 2 * height
        || hi[2] - lo[2] > 2 * height
        || !leaves.iter().any(|l| l.material == 4 && l.lo[1] == lo[1])
    {
        return None;
    }
    let foot = leaves
        .iter()
        .filter(|l| l.lo[1] == lo[1])
        .max_by_key(|l| l.hi()[2])?;
    let pivot = DVec3::new(0., lo[1] as f64, foot.hi()[2] as f64);
    let rotate = |p: DVec3, s: f64, c: f64| {
        let q = p - pivot;
        pivot + DVec3::new(q.x, c * q.y - s * q.z, s * q.y + c * q.z)
    };
    let bounds = |leaf: &Leaf, s: f64, c: f64| {
        let half = leaf.edge as f64 * 0.5;
        let centre = rotate(
            DVec3::from_array(leaf.lo.map(|v| v as f64)) + DVec3::splat(half),
            s,
            c,
        );
        let extent = DVec3::new(half, half * (s + c), half * (s + c));
        (
            (centre - extent).floor().as_i64vec3().to_array(),
            (centre + extent).ceil().as_i64vec3().to_array(),
        )
    };
    let mut last = 0.;
    let steps = (height * 2) as usize;
    for i in 1..=steps {
        let angle = std::f64::consts::FRAC_PI_2 * i as f64 / steps as f64;
        let (s, c) = angle.sin_cos();
        let hit = leaves.iter().any(|l| {
            let (a, b) = bounds(l, s, c);
            let outside = [0, 2].into_iter().zip(window).any(|(axis, t)| {
                a[axis] < t * crate::residency::TILE_CELLS
                    || b[axis] > (t + tiles) * crate::residency::TILE_CELLS
            });
            a[1] < 0
                || outside
                || player(a, b)
                || world.intersects_solid(Bounds::new(a, b).unwrap(), |p, e| {
                    (0..3).all(|k| p[k] < b[k] && p[k] + e > a[k])
                })
        });
        if hit {
            break;
        }
        last = angle;
    }
    if last < 0.1 {
        return None;
    }
    let (s, c) = last.sin_cos();
    let mut spans = Vec::new();
    for l in leaves {
        let (a, b) = bounds(l, s, c);
        for z in a[2]..b[2] {
            for y in a[1]..b[1] {
                // Rotation about X preserves each run of samples along that axis.
                let q = rotate(
                    DVec3::new(l.lo[0] as f64 + 0.5, y as f64 + 0.5, z as f64 + 0.5),
                    -s,
                    c,
                );
                if q.y >= l.lo[1] as f64
                    && q.y < (l.lo[1] + l.edge) as f64
                    && q.z >= l.lo[2] as f64
                    && q.z < (l.lo[2] + l.edge) as f64
                {
                    spans.push(([l.lo[0], y, z], [l.hi()[0], y + 1, z + 1], l.material));
                }
            }
        }
    }
    // Once rotation stops, gravity closes any gap left beneath the new pose.
    let mut fall = spans.iter().map(|(a, _, _)| a[1]).min()?;
    for &(a, b, _) in &spans {
        let mut clear = 0;
        let mut blocked = fall + 1;
        while clear + 1 < blocked {
            let d = (clear + blocked) / 2;
            let low = [a[0], a[1] - d, a[2]];
            let high = [b[0], a[1], b[2]];
            if player(low, high)
                || world.intersects_solid(Bounds::new(low, high).unwrap(), |p, e| {
                    (0..3).all(|k| p[k] < high[k] && p[k] + e > low[k])
                })
            {
                blocked = d;
            } else {
                clear = d;
            }
        }
        fall = clear;
        if fall == 0 {
            break;
        }
    }
    for (a, b, _) in &mut spans {
        a[1] -= fall;
        b[1] -= fall;
    }
    Some(spans)
}
