//! Floor levelling, contact detection (feet and hands) and contact locking (two-bone IK).

use crate::skeleton::{Skeleton, BONE_COUNT, EFFECTORS};
use glam::{DQuat, DVec3};
use serde::Serialize;

#[derive(Clone, Debug)]
pub struct Motion {
    pub fps: f64,
    pub skeleton: Skeleton,
    /// Hips position per frame (internal space, metres; floor at y = 0 after `level_ground`).
    pub root: Vec<DVec3>,
    /// Global bone rotations per frame, relative to the T-pose.
    pub global: Vec<[DQuat; BONE_COUNT]>,
}

#[derive(Clone, Debug, Serialize, PartialEq)]
pub struct Contact {
    /// Index into `skeleton::EFFECTORS` (0 foot.L, 1 foot.R, 2 hand.L, 3 hand.R).
    pub effector: usize,
    /// Inclusive frame range.
    pub start: usize,
    pub end: usize,
}

#[derive(Clone, Debug)]
pub struct ContactParams {
    /// Foot counts as "down" when its lowest point is within this height of the floor (fraction of standing hips height).
    pub height_frac: f64,
    /// ...and its ankle moves slower than this (standing hips heights per second).
    pub speed_frac: f64,
    /// Contacts shorter than this are discarded; gaps shorter than this are closed (seconds).
    pub min_duration_s: f64,
    /// Blend time into and out of a locked contact (seconds).
    pub blend_s: f64,
}

impl Default for ContactParams {
    fn default() -> Self {
        ContactParams { height_frac: 0.07, speed_frac: 0.6, min_duration_s: 0.12, blend_s: 0.15 }
    }
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct GroundStats {
    /// Ground tilt that was removed, degrees (mostly camera pitch/roll).
    pub tilt_deg: f64,
    pub tilt_clamped: bool,
    pub floor_shift_m: f64,
    /// How many (frame, limb) samples were treated as resting on the ground.
    pub support_samples: usize,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct CleanupStats {
    /// Mean horizontal speed of planted feet/hands during their contacts, before and after locking (m/s).
    pub foot_slide_before_m_s: f64,
    pub foot_slide_after_m_s: f64,
    /// Deepest foot/hand contact point below the floor before and after (m).
    pub penetration_before_m: f64,
    pub penetration_after_m: f64,
    /// Frames where a locked foot/hand was out of the limb's reach and the target was pulled in.
    pub reach_clamped_frames: usize,
    pub max_reach_error_m: f64,
}

impl Motion {
    pub fn len(&self) -> usize {
        self.root.len()
    }
    pub fn is_empty(&self) -> bool {
        self.root.is_empty()
    }

    /// Position of an effector's end joint (ankle or wrist).
    fn end_pos(&self, f: usize, e: usize) -> DVec3 {
        self.skeleton.fk(self.root[f], &self.global[f])[EFFECTORS[e].chain.2.idx()]
    }

    /// Lowest contact point of an effector at a frame.
    fn low(&self, f: usize, e: usize) -> f64 {
        let [a, b] = self.skeleton.effector_points(e, self.end_pos(f, e), self.global[f][EFFECTORS[e].chain.2.idx()]);
        a.y.min(b.y)
    }

    fn lowest(&self, f: usize) -> f64 {
        (0..EFFECTORS.len()).map(|e| self.low(f, e)).fold(f64::INFINITY, f64::min)
    }

    /// Level the ground and put it at y = 0.
    ///
    /// A single camera is rarely level, so "down" in the estimate is tilted.
    /// This finds support samples (feet/hands that are low and not moving),
    /// fits a plane through them, rotates the whole motion so that plane is
    /// horizontal, and shifts it to y = 0. The fit is damped toward "no tilt",
    /// so a performer standing on one spot (which says little about the
    /// plane) is left almost unrotated. `conf` is per frame, per effector
    /// confidence (0..1); occluded limbs count less.
    pub fn level_ground(&mut self, conf: &[[f64; 4]], p: &ContactParams, fit_tilt: bool) -> GroundStats {
        const MAX_TILT_DEG: f64 = 25.0;
        let n = self.len();
        let hh = self.skeleton.standing_hips_height();

        // (frame, effector, weight) of support samples: slow and near the lowest level seen.
        let find_support = |m: &Motion| -> Vec<(usize, usize, f64)> {
            let mut lows: Vec<f64> = (0..n).map(|f| m.lowest(f)).collect();
            lows.sort_by(|a, b| a.partial_cmp(b).unwrap());
            let rough = lows[(n as f64 * 0.05) as usize];
            let mut support = Vec::new();
            for e in 0..EFFECTORS.len() {
                let ends: Vec<DVec3> = (0..n).map(|f| m.end_pos(f, e)).collect();
                for f in 0..n {
                    let (a, b) = (f.saturating_sub(1), (f + 1).min(n - 1));
                    let speed = if b > a { (ends[b] - ends[a]).length() * m.fps / (b - a) as f64 } else { 0.0 };
                    if speed < p.speed_frac * hh && m.low(f, e) < rough + 0.25 * hh {
                        support.push((f, e, conf[f][e].max(0.02)));
                    }
                }
            }
            support
        };
        let points = |m: &Motion, support: &[(usize, usize, f64)]| -> Vec<(DVec3, f64)> {
            let mut out = Vec::new();
            for &(f, e, w) in support {
                let pts = m.skeleton.effector_points(e, m.end_pos(f, e), m.global[f][EFFECTORS[e].chain.2.idx()]);
                // Both points of a flat foot/hand count (on a straight walk the
                // heel-to-toe direction is the only evidence of sideways
                // tilt). When one end is clearly raised (heel-off, toe-up),
                // only the lower one is support.
                let lowest = pts[0].y.min(pts[1].y);
                for q in pts {
                    if q.y < lowest + 0.10 * hh {
                        out.push((q, w));
                    }
                }
            }
            out
        };

        let mut stats = GroundStats::default();
        let mut total = DQuat::IDENTITY;
        // A tilted ground hides distant footprints from the "near the lowest
        // level" test, so fit, level, and look again a few times.
        for _pass in 0..4 {
            let support = find_support(self);
            if !fit_tilt || support.len() < 8 {
                break;
            }
            let pts = points(self, &support);
            let wsum: f64 = pts.iter().map(|x| x.1).sum();
            let mean = pts.iter().fold(DVec3::ZERO, |s, (q, w)| s + *q * *w) / wsum;
            let (mut sxx, mut sxz, mut szz, mut sxy, mut szy) = (0.0, 0.0, 0.0, 0.0, 0.0);
            for (q, w) in &pts {
                let d = *q - mean;
                sxx += w * d.x * d.x;
                sxz += w * d.x * d.z;
                szz += w * d.z * d.z;
                sxy += w * d.x * d.y;
                szy += w * d.z * d.y;
            }
            // Damping: support must spread well beyond ~4 % of hips height
            // along a direction before the slope along it is believed.
            let lambda = wsum * (0.04 * hh).powi(2);
            let (axx, azz) = (sxx + lambda, szz + lambda);
            let det = axx * azz - sxz * sxz;
            if det <= 1e-12 {
                break;
            }
            let slope_x = (sxy * azz - szy * sxz) / det;
            let slope_z = (szy * axx - sxy * sxz) / det;
            let normal = DVec3::new(-slope_x, 1.0, -slope_z).normalize();
            let mut fix = DQuat::from_rotation_arc(normal, DVec3::Y);
            let step_deg = normal.y.clamp(-1.0, 1.0).acos().to_degrees();
            let so_far = (total * DVec3::Y).y.clamp(-1.0, 1.0).acos().to_degrees();
            if so_far + step_deg > MAX_TILT_DEG {
                fix = DQuat::IDENTITY.slerp(fix, ((MAX_TILT_DEG - so_far) / step_deg).clamp(0.0, 1.0));
                stats.tilt_clamped = true;
            }
            let pivot = self.root[0];
            for (g, r) in self.global.iter_mut().zip(self.root.iter_mut()) {
                for q in g.iter_mut() {
                    *q = (fix * *q).normalize();
                }
                *r = pivot + fix * (*r - pivot);
            }
            total = (fix * total).normalize();
            if step_deg < 0.2 || stats.tilt_clamped {
                break;
            }
        }
        stats.tilt_deg = (total * DVec3::Y).y.clamp(-1.0, 1.0).acos().to_degrees();
        let support = find_support(self);
        stats.support_samples = support.len();

        // Floor height: weighted median of the support points, else the rough estimate.
        let mut hs: Vec<(f64, f64)> = points(self, &support).into_iter().map(|(q, w)| (q.y, w)).collect();
        let floor = if hs.is_empty() {
            let mut lows: Vec<f64> = (0..n).map(|f| self.lowest(f)).collect();
            lows.sort_by(|a, b| a.partial_cmp(b).unwrap());
            lows[(n as f64 * 0.05) as usize]
        } else {
            hs.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
            let half = 0.5 * hs.iter().map(|x| x.1).sum::<f64>();
            let mut acc = 0.0;
            hs.iter().find(|x| { acc += x.1; acc >= half }).unwrap().0
        };
        for r in self.root.iter_mut() {
            r.y -= floor;
        }
        stats.floor_shift_m = -floor;
        stats
    }

    /// Detect foot and hand contacts from height above the floor and speed,
    /// with gap closing and a minimum duration.
    pub fn detect_contacts(&self, p: &ContactParams) -> Vec<Contact> {
        let n = self.len();
        let hh = self.skeleton.standing_hips_height();
        let min_len = ((p.min_duration_s * self.fps).round() as usize).max(2);
        let mut out = Vec::new();
        for side in 0..EFFECTORS.len() {
            let ankles: Vec<DVec3> = (0..n).map(|f| self.end_pos(f, side)).collect();
            let mut down = vec![false; n];
            for f in 0..n {
                let a = ankles[f.saturating_sub(1)];
                let b = ankles[(f + 1).min(n - 1)];
                let dt = ((f + 1).min(n - 1) - f.saturating_sub(1)) as f64 / self.fps;
                let speed = if dt > 0.0 { (b - a).length() / dt } else { 0.0 };
                down[f] = self.low(f, side) < p.height_frac * hh && speed < p.speed_frac * hh;
            }
            // Close short gaps, then drop short runs.
            let mut runs = runs_of(&down);
            let mut merged: Vec<(usize, usize)> = Vec::new();
            for r in runs.drain(..) {
                match merged.last_mut() {
                    Some(last) if r.0 - last.1 - 1 < min_len => last.1 = r.1,
                    _ => merged.push(r),
                }
            }
            for (s, e) in merged {
                if e - s + 1 >= min_len {
                    out.push(Contact { effector: side, start: s, end: e });
                }
            }
        }
        out
    }

    fn slide(&self, contacts: &[Contact]) -> f64 {
        let (mut sum, mut count) = (0.0, 0usize);
        for c in contacts {
            for f in c.start..c.end {
                let d = self.end_pos(f + 1, c.effector) - self.end_pos(f, c.effector);
                sum += DVec3::new(d.x, 0.0, d.z).length() * self.fps;
                count += 1;
            }
        }
        if count == 0 { 0.0 } else { sum / count as f64 }
    }

    fn penetration(&self) -> f64 {
        (0..self.len()).map(|f| -self.lowest(f)).fold(0.0, f64::max)
    }

    /// Pin each contacting foot or hand to one spot for the duration of its
    /// contact, blend in and out, and push any that dips under the floor back
    /// up. Limb rotations are re-solved with analytic two-bone IK that keeps
    /// the knee's/elbow's original bend direction; the foot/hand keeps its
    /// orientation.
    pub fn lock_feet(&mut self, contacts: &[Contact], p: &ContactParams) -> CleanupStats {
        let n = self.len();
        let mut stats = CleanupStats {
            foot_slide_before_m_s: self.slide(contacts),
            penetration_before_m: self.penetration(),
            ..Default::default()
        };
        let blend = ((p.blend_s * self.fps).round() as usize).max(1);
        for side in 0..EFFECTORS.len() {
            let ankles: Vec<DVec3> = (0..n).map(|f| self.end_pos(f, side)).collect();
            // Per-frame positional correction and its weight.
            let mut offset = vec![DVec3::ZERO; n];
            let mut weight = vec![0.0f64; n];
            for c in contacts.iter().filter(|c| c.effector == side) {
                let mut xs: Vec<DVec3> = ankles[c.start..=c.end].to_vec();
                let target = DVec3::new(med(&mut xs, 0), med(&mut xs, 1), med(&mut xs, 2));
                for f in c.start..=c.end {
                    offset[f] = target - ankles[f];
                    weight[f] = 1.0;
                }
                // Ease the boundary correction in before and out after the contact.
                for k in 1..=blend {
                    let w = ease(1.0 - k as f64 / (blend + 1) as f64);
                    if c.start >= k && w > weight[c.start - k] {
                        weight[c.start - k] = w;
                        offset[c.start - k] = (target - ankles[c.start]) * w;
                    }
                    if c.end + k < n && w > weight[c.end + k] {
                        weight[c.end + k] = w;
                        offset[c.end + k] = (target - ankles[c.end]) * w;
                    }
                }
            }
            let (ub, lb, fb) = EFFECTORS[side].chain;
            let (l1, l2) = self.skeleton.limb_lengths(side);
            for f in 0..n {
                let pos = self.skeleton.fk(self.root[f], &self.global[f]);
                let (hip, knee, ankle) = (pos[ub.idx()], pos[lb.idx()], pos[fb.idx()]);
                let mut target = ankle + offset[f];
                // Keep the contact points on or above the floor.
                let [h, t] = self.skeleton.effector_points(side, target, self.global[f][fb.idx()]);
                let low = h.y.min(t.y);
                // While planted, the lowest contact point sits exactly on the
                // floor (eased in and out); otherwise it only may not go below.
                let snap = low * weight[f];
                target.y -= snap;
                if low - snap < 0.0 {
                    target.y -= low - snap;
                }
                if (target - ankle).length() < 1e-7 {
                    continue;
                }
                let reach = (target - hip).length();
                let max_reach = 0.999 * (l1 + l2);
                if reach > max_reach {
                    stats.reach_clamped_frames += 1;
                    stats.max_reach_error_m = stats.max_reach_error_m.max(reach - max_reach);
                }
                let (new_knee, new_ankle) = two_bone_ik(hip, knee, target, l1, l2);
                let d1 = arc(knee - hip, new_knee - hip);
                let d2 = arc(ankle - knee, new_ankle - new_knee);
                self.global[f][ub.idx()] = (d1 * self.global[f][ub.idx()]).normalize();
                self.global[f][lb.idx()] = (d2 * self.global[f][lb.idx()]).normalize();
            }
        }
        // Keep quaternion signs continuous after the edits.
        for f in 1..n {
            for b in 0..BONE_COUNT {
                if self.global[f][b].dot(self.global[f - 1][b]) < 0.0 {
                    self.global[f][b] = -self.global[f][b];
                }
            }
        }
        stats.foot_slide_after_m_s = self.slide(contacts);
        stats.penetration_after_m = self.penetration();
        stats
    }
}

fn runs_of(flags: &[bool]) -> Vec<(usize, usize)> {
    let mut out = Vec::new();
    let mut start = None;
    for (i, &d) in flags.iter().enumerate() {
        match (d, start) {
            (true, None) => start = Some(i),
            (false, Some(s)) => {
                out.push((s, i - 1));
                start = None;
            }
            _ => {}
        }
    }
    if let Some(s) = start {
        out.push((s, flags.len() - 1));
    }
    out
}

fn med(v: &mut [DVec3], axis: usize) -> f64 {
    v.sort_by(|a, b| a[axis].partial_cmp(&b[axis]).unwrap());
    v[v.len() / 2][axis]
}

fn ease(t: f64) -> f64 {
    t * t * (3.0 - 2.0 * t)
}

fn arc(from: DVec3, to: DVec3) -> DQuat {
    match (from.try_normalize(), to.try_normalize()) {
        (Some(a), Some(b)) => DQuat::from_rotation_arc(a, b),
        _ => DQuat::IDENTITY,
    }
}

/// Analytic two-bone IK. Returns the new (knee, ankle); the knee stays on the
/// side of the hip->target line where it currently is. A target beyond reach
/// is pulled in to 99.9 % of the leg length.
pub fn two_bone_ik(hip: DVec3, knee: DVec3, target: DVec3, l1: f64, l2: f64) -> (DVec3, DVec3) {
    let to = target - hip;
    let d = to.length().clamp((l1 - l2).abs() + 1e-6, 0.999 * (l1 + l2));
    let dir = to.try_normalize().unwrap_or(-DVec3::Y);
    let k = knee - hip;
    let pole = (k - dir * k.dot(dir)).try_normalize().unwrap_or_else(|| dir.any_orthonormal_vector());
    let cos_a = ((l1 * l1 + d * d - l2 * l2) / (2.0 * l1 * d)).clamp(-1.0, 1.0);
    let sin_a = (1.0 - cos_a * cos_a).sqrt();
    (hip + dir * (l1 * cos_a) + pole * (l1 * sin_a), hip + dir * d)
}
