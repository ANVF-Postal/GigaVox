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

// A local hierarchy avoids scanning the entire crown for every impact probe.
struct ContactBounds {
    centre: DVec3,
    half: DVec3,
    points: std::ops::Range<usize>,
    children: Option<Box<[ContactBounds; 2]>>,
}

impl ContactBounds {
    fn build(points: &mut [DVec3], start: usize) -> Self {
        let min = points
            .iter()
            .copied()
            .fold(DVec3::splat(f64::INFINITY), DVec3::min);
        let max = points
            .iter()
            .copied()
            .fold(DVec3::splat(f64::NEG_INFINITY), DVec3::max);
        let half = (max - min) * 0.5;
        let range = start..start + points.len();
        let children = if points.len() > 24 {
            let axis = (0..3).max_by(|&a, &b| half[a].total_cmp(&half[b])).unwrap();
            let mid = points.len() / 2;
            points.select_nth_unstable_by(mid, |a, b| a[axis].total_cmp(&b[axis]));
            let (left, right) = points.split_at_mut(mid);
            Some(Box::new([
                Self::build(left, start),
                Self::build(right, start + mid),
            ]))
        } else {
            None
        };
        Self {
            centre: (min + max) * 0.5,
            half,
            points: range,
            children,
        }
    }

    fn hit(&self, world: &World, transform: &ContactPose, points: &[DVec3]) -> Option<DVec3> {
        let centre = transform.point(self.centre);
        let ext = transform.abs_x * self.half.x
            + transform.abs_y * self.half.y
            + transform.abs_z * self.half.z;
        let lo = ((centre - ext) * PITCH - DVec3::splat(1e-9))
            .floor()
            .as_i64vec3()
            .to_array();
        let hi = ((centre + ext) * PITCH + DVec3::splat(1e-9))
            .floor()
            .as_i64vec3()
            .to_array()
            .map(|v| v + 1);
        if lo[1] >= 0
            && !world.intersects_solid(Bounds::new(lo, hi).unwrap(), |p, e| {
                (0..3).all(|a| p[a] < hi[a] && p[a] + e > lo[a])
            })
        {
            return None;
        }
        if let Some(children) = &self.children {
            return children
                .iter()
                .find_map(|child| child.hit(world, transform, points));
        }
        points[self.points.clone()]
            .iter()
            .copied()
            .find(|&p| solid(world, transform.point(p)))
    }
}

struct ContactPose {
    pose: Pose,
    abs_x: DVec3,
    abs_y: DVec3,
    abs_z: DVec3,
}

impl ContactPose {
    fn new(pose: Pose) -> Self {
        let rotation = pose.rotation();
        Self {
            pose,
            abs_x: (rotation * DVec3::X).abs(),
            abs_y: (rotation * DVec3::Y).abs(),
            abs_z: (rotation * DVec3::Z).abs(),
        }
    }

    fn point(&self, p: DVec3) -> DVec3 {
        self.pose.point_to_world(p)
    }
}

fn solid(world: &World, p: DVec3) -> bool {
    let cell = (p * PITCH).floor().as_i64vec3().to_array();
    cell[1] < 0 || world.get(cell) != 0
}

pub struct Body {
    pub object: VoxelObject,
    pub grabbed: Option<(DVec3, f64)>,
    centre: DVec3,
    samples: Vec<DVec3>,
    contacts: ContactBounds,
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
        let contacts = ContactBounds::build(&mut samples, 0);
        let body = Self {
            contacts,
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
        let collision = |pose| {
            self.contacts
                .hit(world, &ContactPose::new(pose), &self.samples)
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
        for _ in 0..5 {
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
            if solid(world, probe) {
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
        self.velocity += normal * impulse;
        self.spin += lever * impulse * inverse_inertia;
        let tangent = self.velocity - normal * self.velocity.dot(normal);
        let friction = (impulse * 0.45).min(tangent.length());
        self.velocity -= tangent.normalize_or_zero() * friction;
        self.spin *= 0.93;

        // Resolve the rest of the step along the surface. Retrying the full
        // down-and-forward move at time zero would pin the body at first touch.
        let mut slide = next;
        let travel = self.velocity * STEP * (1. - clear);
        for axis in [0, 2, 1] {
            let mut delta = DVec3::ZERO;
            delta[axis] = travel[axis];
            if delta[axis].abs() < 1e-7 {
                continue;
            }
            let probes = (delta[axis].abs() * PITCH * 2.).ceil() as u32;
            let origin = slide.point_to_world(DVec3::ZERO);
            for step in 1..=probes {
                let candidate = Pose::new(
                    origin + delta * (f64::from(step) / f64::from(probes)),
                    next.rotation(),
                )
                .unwrap();
                if collision(candidate).is_some() {
                    self.velocity[axis] = 0.;
                    break;
                }
                slide = candidate;
            }
        }
        self.object.set_pose(slide);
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
    fn thrown_ravine_crown_continues_past_first_ground_contact() {
        let mut ravine = World::default();
        crate::ravine::generate(&mut ravine, 0, -1);
        let tree_base = crate::ravine::top(96, -64);
        let lo = [93, tree_base + 10, -67];
        let hi = [99, tree_base + 18, -61];
        ravine.fill_box(lo, hi, 0);
        let pieces = disconnected(&ravine, lo, hi, [0, -1], 1);
        let crown = pieces
            .iter()
            .find(|piece| piece.iter().any(|l| l.material == 6))
            .unwrap();
        let (mut body, _) = Body::from_leaves(crown, 100).unwrap();
        let mut ground = World::default();
        ground.fill_box([-512, 0, -512], [512, 8, 512], 3);
        body.object
            .set_pose(Pose::new(DVec3::new(0., 2., 0.), DQuat::from_rotation_z(0.42)).unwrap());
        body.throw(DVec3::X);
        let mut impact = None;
        for step in 0..240 {
            let vy = body.velocity.y;
            body.tick(&ground, DVec3::ZERO, DVec3::X);
            let pose = body.object.pose();
            assert!(body
                .samples
                .iter()
                .all(|p| !solid(&ground, pose.point_to_world(*p))));
            if impact.is_none() && body.velocity.y > vy - 9.81 * STEP + 0.01 {
                impact = Some((step, pose.point_to_world(body.centre)));
            }
        }
        let (step, first) = impact.expect("the crown hit the slab");
        assert!(step < 180);
        let last = body.object.pose().point_to_world(body.centre);
        assert!(
            last.x > first.x + 0.25,
            "first contact {first:?}, after landing {last:?}"
        );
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
