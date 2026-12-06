//! Session-local detached voxel bodies with fixed-step terrain contacts.
use crate::{
    detachment::Leaf,
    micro_tree::MicroTree,
    objects::{Pose, VoxelObject},
    volume::{Bounds, DenseVolume, Descriptor, EditVolume, Frame, Pitch},
    World, SUBUNITS,
};
use glam::{DQuat, DVec3};

pub const SLOTS: usize = 8;
pub const EDGE: usize = 64;
pub const WORDS: usize = 2 + EDGE.pow(3) + 16 * (1 + 8 + 64 + 512);
pub const STEP: f64 = 1.0 / 120.0;
const PITCH: f64 = SUBUNITS as f64;

pub struct Body {
    pub object: VoxelObject,
    pub grabbed: Option<(DVec3, f64)>,
    centre: DVec3,
    samples: Vec<DVec3>,
    radius_squared: f64,
    velocity: DVec3,
    spin: DVec3,
    quiet_contacts: u16,
}

impl Body {
    pub fn from_leaves(leaves: &[Leaf], id: u64) -> Option<(Self, MicroTree)> {
        let min = std::array::from_fn(|a| leaves.iter().map(|l| l.lo[a]).min().unwrap());
        let max: [i64; 3] =
            std::array::from_fn(|a| leaves.iter().map(|l| l.hi()[a]).max().unwrap());
        if (0..3).any(|a| max[a] - min[a] > EDGE as i64) {
            return None;
        }
        let desc = Descriptor {
            bounds: Bounds::new([0; 3], [EDGE as i64; 3]).unwrap(),
            pitch: Pitch::new(SUBUNITS as u32).unwrap(),
            frame: Frame::Local(id),
        };
        let mut volume = DenseVolume::new(desc, EDGE.pow(3) * 2).unwrap();
        let mut colors = vec![0; EDGE.pow(3)];
        let mut samples = Vec::new();
        let mut moment = DVec3::ZERO;
        let mut mass = 0.;
        for l in leaves {
            let lo = std::array::from_fn(|a| l.lo[a] - min[a]);
            let hi = lo.map(|v| v + l.edge);
            let bounds = Bounds::new(lo, hi).unwrap();
            volume.fill(bounds, l.material).unwrap();
            let color = match l.material {
                1 => 0xff286b35,
                2 => 0xff355276,
                4 => 0xff24518d,
                5 => 0xff52cfff,
                6 => 0xff245831,
                7 => 0xff337442,
                _ => 0xff807973,
            };
            for [x, y, z] in bounds.positions() {
                colors[x as usize + EDGE * (y as usize + EDGE * z as usize)] = color;
            }
            let base = DVec3::from_array(lo.map(|v| v as f64));
            let edge = l.edge as f64;
            let weight = edge.powi(3)
                * match l.material {
                    4 => 0.3,
                    6 | 7 => 0.08,
                    _ => 1.,
                };
            moment += (base + DVec3::splat(edge * 0.5)) / PITCH * weight;
            mass += weight;
            for i in 0..8 {
                let corner = DVec3::from_array(std::array::from_fn(|a| {
                    if i & (1 << a) == 0 {
                        0.02
                    } else {
                        edge - 0.02
                    }
                }));
                samples.push((base + corner) / PITCH);
            }
        }
        let centre = moment / mass;
        let radius_squared = samples
            .iter()
            .map(|p| p.distance_squared(centre))
            .fold(0.01, f64::max);
        let origin = DVec3::from_array(min.map(|v| v as f64)) / PITCH;
        let object =
            VoxelObject::new(id, Pose::new(origin, DQuat::IDENTITY).unwrap(), volume, 0).unwrap();
        let body = Self {
            object,
            centre,
            samples,
            radius_squared,
            velocity: DVec3::ZERO,
            spin: DVec3::new(0.35, 0., 0.16),
            grabbed: None,
            quiet_contacts: 0,
        };
        Some((body, MicroTree::build(EDGE, &colors)))
    }

    pub fn wake(&mut self) {
        self.quiet_contacts = 0;
    }

    pub fn throw(&mut self, forward: DVec3) {
        self.grabbed = None;
        self.wake();
        self.velocity = forward * 9.0 + DVec3::Y * 1.2;
        self.spin += DVec3::Y * 1.5;
    }

    pub fn tick(&mut self, world: &World, eye: DVec3, forward: DVec3) {
        if self.grabbed.is_some() {
            self.wake();
        }
        if self.quiet_contacts >= 60 {
            return;
        }
        let start = self.object.pose();
        let centre = start.point_to_world(self.centre);
        if let Some((anchor, distance)) = self.grabbed {
            let error = eye + forward * distance - start.point_to_world(anchor);
            self.velocity += (error * 42. - self.velocity * 12.) * STEP;
            self.spin *= 0.94;
        } else {
            self.velocity.y -= 9.81 * STEP;
        }
        self.velocity = self.velocity.clamp_length_max(12.);
        self.spin = self.spin.clamp_length_max(7.);
        let pose_at = |fraction: f64| {
            let rotation =
                DQuat::from_scaled_axis(self.spin * (STEP * fraction)) * start.rotation();
            Pose::new(
                centre + self.velocity * (STEP * fraction) - rotation * self.centre,
                rotation,
            )
            .unwrap()
        };
        let solid = |p: DVec3| {
            let cell = (p * PITCH).floor().as_i64vec3().to_array();
            cell[1] < 0 || world.get(cell) != 0
        };
        let collision = |pose: Pose| {
            self.samples
                .iter()
                .copied()
                .find(|&p| solid(pose.point_to_world(p)))
        };
        let mut clear = 0.;
        let travel =
            (self.velocity.length() + self.spin.length() * self.radius_squared.sqrt()) * STEP;
        let probes = (travel * PITCH * 2.).ceil().clamp(1., 16.) as u32;
        let hit = (1..=probes).find_map(|i| {
            let fraction = f64::from(i) / f64::from(probes);
            if let Some(contact) = collision(pose_at(fraction)) {
                Some((fraction, contact))
            } else {
                clear = fraction;
                None
            }
        });
        let Some((mut blocked, mut contact)) = hit else {
            self.object.set_pose(pose_at(1.));
            if self.velocity.length() > 0.25 {
                self.quiet_contacts = 0;
            }
            return;
        };
        for _ in 0..7 {
            let mid = (clear + blocked) * 0.5;
            if let Some(sample) = collision(pose_at(mid)) {
                blocked = mid;
                contact = sample;
            } else {
                clear = mid;
            }
        }
        let next = pose_at(clear);
        let before = next.point_to_world(contact);
        let after = pose_at(blocked).point_to_world(contact);
        self.object.set_pose(next);
        let displacement = after - before;
        let mut normal = DVec3::ZERO;
        for a in 0..3 {
            let mut probe = before;
            probe[a] = after[a];
            if solid(probe) {
                normal[a] = -displacement[a].signum();
            }
        }
        if normal == DVec3::ZERO {
            normal = -displacement.normalize_or_zero();
        }
        if normal == DVec3::ZERO {
            normal = DVec3::Y;
        }
        normal = normal.normalize();
        let arm = before - next.point_to_world(self.centre);
        let speed = (self.velocity + self.spin.cross(arm)).dot(normal);
        let inverse_inertia = 2.5 / self.radius_squared;
        let lever = arm.cross(normal);
        let impulse = (-speed).max(0.) * 1.15 / (1. + lever.length_squared() * inverse_inertia);
        self.velocity = (self.velocity + normal * impulse) * 0.90;
        self.spin = (self.spin + lever * impulse * inverse_inertia) * 0.86;
        if self.velocity.length() < 0.25 && self.spin.length() < 0.4 && normal.y > 0.25 {
            self.quiet_contacts += 1;
            if self.quiet_contacts >= 60 {
                self.velocity = DVec3::ZERO;
                self.spin = DVec3::ZERO;
            }
        } else {
            self.quiet_contacts = 0;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detachment::disconnected;

    #[test]
    fn built_span_detaches_only_when_last_support_is_cut() {
        let mut world = World::default();
        world.fill_box([0, 0, 0], [32, 4, 24], 3);
        world.fill_box([4, 4, 4], [8, 20, 8], 4);
        world.fill_box([20, 4, 4], [24, 20, 8], 4);
        world.fill_box([4, 20, 4], [24, 24, 8], 4);
        let cut = |world: &mut World, x| {
            let lo = [x, 16, 4];
            let hi = [x + 4, 20, 8];
            world.fill_box(lo, hi, 0);
            disconnected(world, lo, hi, [-1, -1], 2)
        };
        assert!(cut(&mut world, 4).is_empty());
        let pieces = cut(&mut world, 20);
        assert_eq!(pieces.len(), 1);
        let (mut body, _) = Body::from_leaves(&pieces[0], 100).unwrap();
        for leaf in &pieces[0] {
            world.set_cell(leaf.lo, leaf.edge.trailing_zeros(), 0);
        }
        let initial = body.object.pose();
        for _ in 0..240 {
            body.tick(&world, DVec3::ZERO, DVec3::X);
        }
        let landed = body.object.pose();
        assert!(landed.point_to_world(body.centre).y < initial.point_to_world(body.centre).y);
        assert!(body.samples.iter().all(|&p| world.get(
            (landed.point_to_world(p) * PITCH)
                .floor()
                .as_i64vec3()
                .to_array()
        ) == 0));
    }

    #[test]
    fn held_body_follows_the_aim_and_throw_stops_at_a_thin_wall() {
        let mut world = World::default();
        world.fill_box([-64, 0, -64], [64, 4, 64], 3);
        world.fill_box([32, 4, -64], [33, 64, 64], 3);
        let (mut body, _) = Body::from_leaves(
            &[Leaf {
                lo: [8, 22, 0],
                edge: 4,
                material: 3,
            }],
            100,
        )
        .unwrap();
        body.grabbed = Some((body.centre, 2.));
        let eye = DVec3::new(0., 1.5, -2.);
        for _ in 0..240 {
            body.tick(&world, eye, DVec3::Z);
        }
        assert!(
            body.object
                .pose()
                .point_to_world(body.centre)
                .distance(eye + 2. * DVec3::Z)
                < 0.1
        );
        body.throw(DVec3::X);
        for _ in 0..120 {
            body.tick(&world, eye, DVec3::Z);
        }
        let centre = body.object.pose().point_to_world(body.centre);
        assert!(centre.x > 1. && centre.x < 2., "{centre:?}");
        assert!(body.grabbed.is_none());
    }
}
