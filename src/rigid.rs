//! Session-local detached voxel bodies with fixed-step terrain contacts.
use crate::{
    detachment::Leaf,
    micro_tree::MicroTree,
    objects::{Pose, VoxelObject},
    volume::{Bounds, DenseVolume, Descriptor, EditVolume, Frame, Pitch},
    World, SUBUNITS,
};
use glam::{DQuat, DVec3};

pub const SLOTS: usize = 64;
pub const MAX_EDGE: usize = 256;
pub const ARENA_WORDS: usize = 8 * 1024 * 1024;
pub const STEP: f64 = 1.0 / 120.0;
const SLEEP_STEPS: u16 = 120;
const REST_SPEED: f64 = 0.08;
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

    fn first_overlap<T>(
        &self,
        relative: &ContactPose,
        extent: DVec3,
        samples: &[DVec3],
        test: &impl Fn(DVec3) -> Option<T>,
    ) -> Option<T> {
        let centre = relative.point(self.centre);
        let half = relative.abs_x * self.half.x
            + relative.abs_y * self.half.y
            + relative.abs_z * self.half.z;
        if (centre + half).cmplt(DVec3::ZERO).any() || (centre - half).cmpge(extent).any() {
            return None;
        }
        if let Some(children) = &self.children {
            return children
                .iter()
                .find_map(|child| child.first_overlap(relative, extent, samples, test));
        }
        samples[self.points.clone()].iter().copied().find_map(test)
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
    pub render_edge: usize,
    pub render_offset: usize,
    pub grabbed: Option<(DVec3, f64)>,
    centre: DVec3,
    mass: f64,
    local_leaves: Vec<Leaf>,
    samples: Vec<DVec3>,
    contacts: ContactBounds,
    radius_squared: f64,
    velocity: DVec3,
    spin: DVec3,
    quiet_contacts: u16,
}

impl Body {
    pub fn from_leaves(leaves: &[Leaf], id: u64) -> Option<(Self, MicroTree)> {
        Self::from_colored_leaves(leaves, id, crate::terrain_color::sample)
    }

    /// Capture appearance in the source frame, separately from the material IDs.
    pub fn from_colored_leaves(
        leaves: &[Leaf],
        id: u64,
        source_color: impl Fn(crate::Position, crate::Material) -> [u8; 3],
    ) -> Option<(Self, MicroTree)> {
        if leaves.is_empty() {
            return None;
        }
        let min = std::array::from_fn(|a| leaves.iter().map(|l| l.lo[a]).min().unwrap());
        let max: [i64; 3] =
            std::array::from_fn(|a| leaves.iter().map(|l| l.hi()[a]).max().unwrap());
        if (0..3).any(|a| max[a] - min[a] > MAX_EDGE as i64) {
            return None;
        }
        let dimensions = std::array::from_fn(|a| max[a] - min[a]);
        let extent = dimensions.map(|n| n as usize);
        let render_edge = extent.into_iter().max().unwrap().next_power_of_two().max(4);
        let desc = Descriptor {
            bounds: Bounds::new([0; 3], dimensions).unwrap(),
            pitch: Pitch::new(SUBUNITS as u32).unwrap(),
            frame: Frame::Local(id),
        };
        let mut volume = DenseVolume::new(desc, extent.iter().product::<usize>() * 2).ok()?;
        let mut samples = Vec::new();
        let mut moment = DVec3::ZERO;
        let mut mass = 0.;
        for l in leaves {
            let lo = std::array::from_fn(|a| l.lo[a] - min[a]);
            let hi = lo.map(|v| v + l.edge);
            let bounds = Bounds::new(lo, hi).unwrap();
            volume.fill(bounds, l.material).unwrap();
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
        let color_budget = desc.bounds.sample_count().ok()?.checked_mul(4)?;
        let mut object = VoxelObject::new(
            id,
            Pose::new(origin, DQuat::IDENTITY).ok()?,
            volume,
            color_budget,
        )
        .ok()?;
        object.attributes_mut().enable_color().ok()?;
        let colors = object.attributes_mut().color_mut().unwrap();
        for leaf in leaves {
            let lo = std::array::from_fn(|axis| leaf.lo[axis] - min[axis]);
            let bounds = Bounds::new(lo, lo.map(|v| v + leaf.edge)).unwrap();
            for local in bounds.positions() {
                let world = std::array::from_fn(|axis| local[axis] + min[axis]);
                let [r, g, b] = source_color(world, leaf.material);
                colors.set(local, [r, g, b, 255]).ok()?;
            }
        }
        let colors = object.attributes().color().unwrap();
        let mesh = MicroTree::build_region(render_edge, extent, |p| {
            u32::from_le_bytes(colors.get(p.map(|v| v as i64)).unwrap_or([0; 4]))
        });
        let contacts = ContactBounds::build(&mut samples, 0);
        let local_leaves = leaves
            .iter()
            .map(|leaf| Leaf {
                lo: std::array::from_fn(|a| leaf.lo[a] - min[a]),
                ..*leaf
            })
            .collect();
        let body = Self {
            mass,
            local_leaves,
            contacts,
            render_edge,
            render_offset: 0,
            object,
            centre,
            samples,
            radius_squared,
            velocity: DVec3::ZERO,
            spin: DVec3::new(0.35, 0., 0.16),
            grabbed: None,
            quiet_contacts: 0,
        };
        Some((body, mesh))
    }

    /// Rebuild connected remnants in the parent's local grid before publishing any edit.
    pub fn cut(
        &self,
        cut: Bounds,
        first_id: u64,
        capacity: usize,
    ) -> Option<Vec<(Body, MicroTree)>> {
        let mut local = World::default();
        for leaf in &self.local_leaves {
            local.fill_box(leaf.lo, leaf.hi(), leaf.material);
        }
        local.fill_box(cut.lo(), cut.hi(), 0);
        let components = crate::detachment::body_fragments(&local, cut.lo(), cut.hi());
        if components.len() > capacity {
            return None;
        }
        let colors = self.object.attributes().color()?;
        let pose = self.object.pose();
        let mut result = Vec::with_capacity(components.len());
        let mut nearest = None;
        let mut best = f64::INFINITY;
        for leaves in components {
            let (mut child, mesh) =
                Self::from_colored_leaves(&leaves, first_id + result.len() as u64, |p, _| {
                    let [r, g, b, _] = colors.get(p).unwrap();
                    [r, g, b]
                })?;
            let offset = child.object.pose().point_to_world(DVec3::ZERO);
            child
                .object
                .set_pose(Pose::new(pose.point_to_world(offset), pose.rotation()).ok()?);
            child.velocity = self.velocity
                + self
                    .spin
                    .cross(pose.rotation() * (offset + child.centre - self.centre));
            child.spin = self.spin;
            if let Some((anchor, distance)) = self.grabbed {
                for leaf in &leaves {
                    let low = DVec3::from_array(leaf.lo.map(|v| v as f64)) / PITCH;
                    let high = DVec3::from_array(leaf.hi().map(|v| v as f64)) / PITCH;
                    let point = anchor.clamp(low + DVec3::splat(1e-7), high - DVec3::splat(1e-7));
                    let d = point.distance_squared(anchor);
                    if d < best {
                        best = d;
                        nearest = Some((result.len(), point - offset, distance));
                    }
                }
            }
            result.push((child, mesh));
        }
        if let Some((i, anchor, distance)) = nearest {
            result[i].0.grabbed = Some((anchor, distance));
        }
        Some(result)
    }

    pub fn apply_water(&mut self, water: &crate::brook::Brook, dt: f64) {
        let mut change = DVec3::ZERO;
        let mut torque = DVec3::ZERO;
        let pose = self.object.pose();
        let bounds = self.object.world_bounds();
        let lo = DVec3::from_array(crate::ravine::SPRING.map(|v| v as f64)) / PITCH;
        let hi = lo + DVec3::splat((crate::brook::EDGE as i64 * crate::brook::CELL) as f64 / PITCH);
        if bounds.min.cmpge(hi).any() || bounds.max.cmple(lo).any() {
            return;
        }
        for leaf in &self.local_leaves {
            let centre = (DVec3::from_array(leaf.lo.map(|v| v as f64))
                + DVec3::splat(leaf.edge as f64 * 0.5))
                / PITCH;
            let (wet, flow) = water.water_at(pose.point_to_world(centre));
            if wet == 0. {
                continue;
            }
            let arm = pose.rotation() * (centre - self.centre);
            let relative = flow - self.velocity - self.spin.cross(arm);
            let impulse = (DVec3::Y * 9.81 + relative * 2.)
                * (wet * dt * (leaf.edge as f64).powi(3) * (1000. / 2600.) / self.mass);
            change += impulse;
            torque += arm.cross(impulse);
        }
        if change.length_squared() > 1e-10 {
            self.wake();
            self.velocity += change;
            self.spin += torque * (2.5 / self.radius_squared);
        }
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
        if self.quiet_contacts >= SLEEP_STEPS {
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
            if self.velocity.length() + self.spin.length() * self.radius_squared.sqrt() > REST_SPEED
            {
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
        let friction = (impulse * 0.32).min(tangent.length());
        self.velocity -= tangent.normalize_or_zero() * friction;
        self.spin *= 0.985;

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
        if self.velocity.length() + self.spin.length() * self.radius_squared.sqrt() < REST_SPEED
            && normal.y > 0.25
        {
            self.quiet_contacts += 1;
            if self.quiet_contacts >= SLEEP_STEPS {
                self.velocity = DVec3::ZERO;
                self.spin = DVec3::ZERO;
            }
        } else {
            self.quiet_contacts = 0;
        }
    }
}

// Probe actual occupied cells in the other body's local frame. Its bounding box
// is only a broad phase, so a log can pass through an opening in a rock.
fn pair_contact(a: &Body, pa: Pose, b: &Body, pb: Pose) -> Option<(DVec3, DVec3)> {
    use crate::volume::ReadVolume;
    let volume = b.object.volume();
    let relative_pose = Pose::new(
        pb.point_to_local(pa.point_to_world(DVec3::ZERO)),
        pb.rotation().conjugate() * pa.rotation(),
    )
    .unwrap();
    let extent = DVec3::from_array(volume.descriptor().bounds.hi().map(|n| n as f64)) / PITCH;
    a.contacts.first_overlap(
        &ContactPose::new(relative_pose),
        extent,
        &a.samples,
        &|sample| {
            let point = pa.point_to_world(sample);
            let local = pb.point_to_local(point) * PITCH;
            let cell = local.floor().as_i64vec3().to_array();
            if volume.sample(cell).unwrap_or(0) == 0 {
                return None;
            }
            let relative = pb.direction_to_local(
                a.velocity + a.spin.cross(point - pa.point_to_world(a.centre))
                    - b.velocity
                    - b.spin.cross(point - pb.point_to_world(b.centre)),
            );
            let fraction = local - local.floor();
            let mut best = f64::INFINITY;
            let mut normal = DVec3::ZERO;
            for axis in 0..3 {
                for side in [-1, 1] {
                    let mut adjacent = cell;
                    adjacent[axis] += side;
                    if volume.sample(adjacent).unwrap_or(0) != 0 {
                        continue;
                    }
                    let depth = if side < 0 {
                        fraction[axis]
                    } else {
                        1. - fraction[axis]
                    };
                    let approach = -relative[axis] * side as f64;
                    if approach <= 1e-8 {
                        continue;
                    }
                    let entry_time = depth / approach;
                    if entry_time < best {
                        best = entry_time;
                        normal = DVec3::ZERO;
                        normal[axis] = side as f64;
                    }
                }
            }
            best.is_finite().then_some((point, pb.rotation() * normal))
        },
    )
}

fn interpolate(a: Pose, b: Pose, t: f64) -> Pose {
    Pose::new(
        a.point_to_world(DVec3::ZERO)
            .lerp(b.point_to_world(DVec3::ZERO), t),
        a.rotation().slerp(b.rotation(), t),
    )
    .unwrap()
}

fn advance_pair(world: &World, a: &mut Body, b: &mut Body, time: f64) {
    let speed =
        |body: &Body| body.velocity.length() + body.spin.length() * body.radius_squared.sqrt();
    let steps = ((speed(a) + speed(b)) * time * PITCH * 2.)
        .ceil()
        .clamp(1., 64.) as usize;
    let dt = time / steps as f64;
    let common = (a.mass * a.velocity + b.mass * b.velocity) / (a.mass + b.mass);
    for _ in 0..steps {
        let propose = |body: &Body, velocity: DVec3, spin: DVec3| {
            let pose = body.object.pose();
            let rot = DQuat::from_scaled_axis(spin * dt) * pose.rotation();
            Pose::new(
                pose.point_to_world(body.centre) + velocity * dt - rot * body.centre,
                rot,
            )
            .unwrap()
        };
        let clear = |body: &Body, p: Pose| {
            body.contacts
                .hit(world, &ContactPose::new(p), &body.samples)
                .is_none()
        };
        let pa = propose(a, a.velocity, a.spin);
        let pb = propose(b, b.velocity, b.spin);
        if clear(a, pa)
            && clear(b, pb)
            && pair_contact(a, pa, b, pb).is_none()
            && pair_contact(b, pb, a, pa).is_none()
        {
            a.object.set_pose(pa);
            b.object.set_pose(pb);
        } else {
            // Preserve shared translation without increasing overlap. Resolve
            // axes separately so a supporting floor still permits sliding.
            for axis in [0, 2, 1] {
                if common[axis].abs() < 1e-8 {
                    continue;
                }
                let mut velocity = DVec3::ZERO;
                velocity[axis] = common[axis];
                let pa = propose(a, velocity, DVec3::ZERO);
                let pb = propose(b, velocity, DVec3::ZERO);
                if clear(a, pa) && clear(b, pb) {
                    a.object.set_pose(pa);
                    b.object.set_pose(pb);
                }
            }
        }
    }
}

/// Resolve swept pairs after terrain integration. Contact impulses act at the
/// sampled point and transfer both linear and angular momentum.
pub fn collide(world: &World, bodies: &mut [Body], previous: &[Pose]) {
    for i in 0..bodies.len() {
        let (left, right) = bodies.split_at_mut(i + 1);
        let a = &mut left[i];
        for (k, b) in right.iter_mut().enumerate() {
            let j = i + 1 + k;
            let pa = a.object.pose();
            let pb = b.object.pose();
            let old_a = previous[i];
            let old_b = previous[j];
            let ca = pa.point_to_world(a.centre);
            let cb = pb.point_to_world(b.centre);
            let travel = |old: Pose, new: Pose, body: &Body| {
                old.point_to_world(DVec3::ZERO)
                    .distance(new.point_to_world(DVec3::ZERO))
                    + old.rotation().angle_between(new.rotation()).abs()
                        * (body.radius_squared.sqrt() + body.centre.length())
            };
            let motion = travel(old_a, pa, a) + travel(old_b, pb, b);
            if motion < 1e-9
                || ca.distance(cb) > a.radius_squared.sqrt() + b.radius_squared.sqrt() + motion
            {
                continue;
            }
            let steps = (motion * PITCH * 2.).ceil().clamp(1., 64.) as usize;
            for step in 1..=steps {
                let t = step as f64 / steps as f64;
                let at = interpolate(old_a, pa, t);
                let bt = interpolate(old_b, pb, t);
                let contact = pair_contact(a, at, b, bt)
                    .or_else(|| pair_contact(b, bt, a, at).map(|(p, n)| (p, -n)));
                let Some((point, n)) = contact else { continue };
                let ra = point - at.point_to_world(a.centre);
                let rb = point - bt.point_to_world(b.centre);
                let closing = n.dot(a.velocity + a.spin.cross(ra) - b.velocity - b.spin.cross(rb));
                if closing >= 0. {
                    continue;
                }
                let ia = 2.5 / (a.mass * a.radius_squared);
                let ib = 2.5 / (b.mass * b.radius_squared);
                let impulse = n
                    * (-1.15 * closing
                        / (1. / a.mass
                            + 1. / b.mass
                            + ra.cross(n).length_squared() * ia
                            + rb.cross(n).length_squared() * ib));
                let clear = (step - 1) as f64 / steps as f64;
                a.object.set_pose(interpolate(old_a, pa, clear));
                b.object.set_pose(interpolate(old_b, pb, clear));
                a.velocity += impulse / a.mass;
                b.velocity -= impulse / b.mass;
                a.spin += ra.cross(impulse) * ia;
                b.spin -= rb.cross(impulse) * ib;
                // Consume the remaining time with the post-impact velocities.
                // A persistent contact may constrain relative motion while the
                // pair still has substantial common motion along the surface.
                advance_pair(world, a, b, STEP * (1. - clear));
                a.wake();
                b.wake();
                break;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detachment::disconnected;
    use crate::volume::ReadVolume;

    #[test]
    fn second_cut_splits_a_rotated_held_body_without_losing_motion_or_color() {
        let leaves: Vec<_> = (0..3)
            .map(|i| Leaf {
                lo: [i * 4, 0, 0],
                edge: 4,
                material: 4,
            })
            .collect();
        let (mut log, _) =
            Body::from_colored_leaves(&leaves, 100, |p, _| [42 + p[0] as u8, 91, 53]).unwrap();
        let pose = Pose::new(DVec3::new(2., 4., -3.), DQuat::from_rotation_y(0.9)).unwrap();
        log.object.set_pose(pose);
        log.spin = DVec3::Z;
        log.velocity = DVec3::X * 4.;
        log.grabbed = Some((DVec3::new(0.62, 0.1, 0.1), 3.));
        let notch = Bounds::new([4, 0, 0], [8, 3, 4]).unwrap();
        let mut notched = log.cut(notch, 101, 2).unwrap();
        assert_eq!(notched.len(), 1);
        let log = notched.remove(0).0;
        let cut = Bounds::new([4, 3, 0], [8, 4, 4]).unwrap();
        assert!(log.cut(cut, 102, 1).is_none());
        let parts = log.cut(cut, 102, 2).unwrap();
        assert_eq!(parts.len(), 2);
        assert_eq!(parts.iter().filter(|p| p.0.grabbed.is_some()).count(), 1);
        for (b, mesh) in parts {
            let base = pose.point_to_local(b.object.pose().point_to_world(DVec3::ZERO));
            assert_eq!(b.grabbed.is_some(), base.x > 0.25);
            assert_eq!(
                mesh.sample([0; 3], 1).unwrap().0.to_le_bytes(),
                [42 + (base.x * PITCH).round() as u8, 91, 53, 255]
            );
            assert_eq!(b.spin, log.spin);
            let arm = pose.rotation() * (base + b.centre - log.centre);
            assert!(b.velocity.distance(log.velocity + log.spin.cross(arm)) < 1e-8);
        }
    }

    #[test]
    fn touching_bodies_keep_shared_sideways_motion_on_impact() {
        let world = World::default();
        let mut bodies: Vec<_> = [0, 4]
            .into_iter()
            .enumerate()
            .map(|(i, x)| {
                let mut b = Body::from_leaves(
                    &[Leaf {
                        lo: [x, 32, 0],
                        edge: 4,
                        material: 4,
                    }],
                    100 + i as u64,
                )
                .unwrap()
                .0;
                b.velocity = DVec3::new(if i == 0 { 0.5 } else { -0.5 }, 0., 1.);
                b.spin = DVec3::ZERO;
                b
            })
            .collect();
        let poses: Vec<_> = bodies.iter().map(|b| b.object.pose()).collect();
        for b in &mut bodies {
            b.tick(&world, DVec3::ZERO, DVec3::Z);
        }
        collide(&world, &mut bodies, &poses);
        assert!(bodies[0].velocity.x < 0.5);
        for (body, old) in bodies.iter().zip(poses) {
            let dz = body.object.pose().point_to_world(body.centre).z
                - old.point_to_world(body.centre).z;
            assert!((dz - STEP).abs() < 1e-5, "sideways displacement {dz}");
        }
    }

    #[test]
    fn thrown_piece_transfers_momentum_to_another_body() {
        let leaf = Leaf {
            lo: [0, 32, 0],
            edge: 4,
            material: 4,
        };
        let mut bodies = vec![
            Body::from_leaves(&[leaf], 100).unwrap().0,
            Body::from_leaves(
                &[Leaf {
                    lo: [9, 32, 0],
                    ..leaf
                }],
                101,
            )
            .unwrap()
            .0,
        ];
        bodies[0].velocity = DVec3::X * 9.;
        let world = World::default();
        for _ in 0..12 {
            let poses: Vec<_> = bodies.iter().map(|b| b.object.pose()).collect();
            for b in &mut bodies {
                b.tick(&world, DVec3::ZERO, DVec3::X);
            }
            collide(&world, &mut bodies, &poses);
        }
        assert!(bodies[1].velocity.x > 1.);
        assert!(bodies[0].velocity.x < 8.);
        assert!((bodies[0].velocity.x + bodies[1].velocity.x - 9.).abs() < 1e-6);
    }

    #[test]
    fn detached_material_and_color_are_independent() {
        let leaf = Leaf {
            lo: [-20, 16, -12],
            edge: 4,
            material: 3,
        };
        let (mut body, mesh) = Body::from_leaves(&[leaf], 100).unwrap();
        let mut different = false;
        let first = mesh.sample([0; 3], 1).unwrap().0;
        for local in Bounds::new([0; 3], [4; 3]).unwrap().positions() {
            let world = std::array::from_fn(|a| leaf.lo[a] + local[a]);
            let [r, g, b] = crate::terrain_color::sample(world, leaf.material);
            let rgba = [r, g, b, 255];
            let packed = mesh.sample(local, 1).unwrap().0;
            assert_eq!(packed, u32::from_le_bytes(rgba));
            assert_eq!(
                body.object.attributes().color().unwrap().get(local),
                Some(rgba)
            );
            different |= packed != first;
        }
        assert!(different);
        let moved = Pose::new(DVec3::new(8., 2., 3.), DQuat::from_rotation_x(1.)).unwrap();
        body.object.set_pose(moved);
        assert_eq!(
            body.object.attributes().color().unwrap().get([0; 3]),
            Some(first.to_le_bytes())
        );

        let leaves = [Leaf {
            material: 1,
            ..leaf
        }];
        let (body, mesh) = Body::from_colored_leaves(&leaves, 101, |cell, _| {
            if cell[0] == leaf.lo[0] {
                [255, 138, 25]
            } else {
                [255, 212, 58]
            }
        })
        .unwrap();
        assert_eq!(body.object.volume().sample([0; 3]), Some(1));
        assert_eq!(body.object.volume().sample([1, 0, 0]), Some(1));
        assert_ne!(mesh.sample([0; 3], 1), mesh.sample([1, 0, 0], 1));
    }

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
    fn detached_rock_shelf_keeps_all_fine_voxels_above_old_search_limit() {
        let mut world = World::default();
        world.fill_box([8, 0, 8], [12, 48, 12], 3);
        for z in 8..40 {
            for y in 48..54 {
                for x in 8..120 {
                    world.set([x, y, z], 2 + ((x + y + z) % 2) as u16);
                }
            }
        }
        let lo = [8, 44, 8];
        let hi = [12, 48, 12];
        world.fill_box(lo, hi, 0);
        let pieces = disconnected(&world, lo, hi, [-1, -1], 2);
        assert_eq!(pieces.len(), 1);
        assert_eq!(pieces[0].len(), 112 * 32 * 6);
        let (body, mesh) = Body::from_leaves(&pieces[0], 100).unwrap();
        assert_eq!(body.render_edge, 128);
        assert_eq!(body.object.volume().sample([111, 5, 31]), Some(3));
        assert_ne!(mesh.sample([111, 5, 31], 1).unwrap().0, 0);
        assert_eq!(mesh.sample([111, 6, 31], 1).unwrap().0, 0);
    }

    #[test]
    fn severed_ravine_arch_converts_to_a_single_large_body() {
        let mut world = World::default();
        crate::ravine::generate(&mut world, 0, 0);
        // Clear the side contacts where the natural banks rise beside the arch.
        for (lo, hi) in [
            ([71, 166, 11], [72, 256, 119]),
            ([106, 166, 11], [107, 256, 119]),
            ([72, 166, 11], [106, 256, 12]),
            ([72, 166, 118], [106, 256, 119]),
        ] {
            world.fill_box(lo, hi, 0);
        }
        // Cut across the feet below the vault, leaving the upper arch intact.
        let lo = [71, 158, 11];
        let hi = [107, 166, 119];
        world.fill_box(lo, hi, 0);
        let pieces = disconnected(&world, lo, hi, [-1, -1], 4);
        let arch = pieces
            .iter()
            .max_by_key(|piece| piece.len())
            .expect("unsupported arch");
        let (mut body, _) = Body::from_leaves(arch, 100).unwrap();
        assert!(body.render_edge > 64);
        for leaf in arch {
            world.set_cell(leaf.lo, leaf.edge.trailing_zeros(), 0);
        }
        let start = body.object.pose().point_to_world(body.centre);
        for _ in 0..24 {
            body.tick(&world, DVec3::ZERO, DVec3::X);
        }
        let end = body.object.pose().point_to_world(body.centre);
        assert!(end.y < start.y - 0.02, "{start:?} -> {end:?}");
        let pieces = body
            .cut(Bounds::new([0, 0, 45], [128, 128, 46]).unwrap(), 101, 64)
            .unwrap();
        assert!(pieces.len() >= 2);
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
