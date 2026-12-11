//! Input: per-frame pose landmarks ("jm-landmarks/1", see extract_landmarks.py)
//! -> a uniformly sampled, gap-filled, smoothed track in internal space.

use glam::{DVec2, DVec3};
use serde::{Deserialize, Serialize};

pub const LM: usize = 33;

// MediaPipe Pose landmark indices.
pub const NOSE: usize = 0;
pub const L_EAR: usize = 7;
pub const R_EAR: usize = 8;
pub const L_SHOULDER: usize = 11;
pub const R_SHOULDER: usize = 12;
pub const L_ELBOW: usize = 13;
pub const R_ELBOW: usize = 14;
pub const L_WRIST: usize = 15;
pub const R_WRIST: usize = 16;
pub const L_PINKY: usize = 17;
pub const R_PINKY: usize = 18;
pub const L_INDEX: usize = 19;
pub const R_INDEX: usize = 20;
pub const L_HIP: usize = 23;
pub const R_HIP: usize = 24;
pub const L_KNEE: usize = 25;
pub const R_KNEE: usize = 26;
pub const L_ANKLE: usize = 27;
pub const R_ANKLE: usize = 28;
pub const L_HEEL: usize = 29;
pub const R_HEEL: usize = 30;
pub const L_TOE: usize = 31;
pub const R_TOE: usize = 32;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LandmarkDoc {
    pub schema: String,
    #[serde(default)]
    pub backend: String,
    #[serde(default)]
    pub source: String,
    pub fps: f64,
    pub width: u32,
    pub height: u32,
    pub frames: Vec<RawFrame>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RawFrame {
    pub t: f64,
    /// [x, y, z, visibility] * 33; metres, hip-centred, x right, y down, z away from camera.
    pub world: Option<Vec<[f64; 4]>>,
    /// [x, y, z, visibility] * 33; x, y normalised to the frame, y down.
    pub image: Option<Vec<[f64; 4]>>,
}

/// Uniformly sampled landmarks in internal space (+Y up, facing +Z when
/// facing the camera, left = +X).
#[derive(Clone, Debug)]
pub struct Track {
    pub fps: f64,
    /// Hip-centred 3D landmarks, metres.
    pub world: Vec<[DVec3; LM]>,
    /// Pixel coordinates (y down).
    pub image: Vec<[DVec2; LM]>,
    pub vis: Vec<[f64; LM]>,
    pub width: f64,
    pub height: f64,
    pub stats: InputStats,
}

#[derive(Clone, Debug, Default, Serialize)]
pub struct InputStats {
    pub source_frames: usize,
    pub source_fps: f64,
    pub frames_without_person: usize,
    pub leading_frames_dropped: usize,
    pub trailing_frames_dropped: usize,
    /// Longest stretch with no detection that had to be bridged by interpolation.
    pub longest_gap_s: f64,
    /// Frames where the estimator's front/back confusion was undone, for the
    /// upper body (arms, shoulders, face) and the lower body (hips, legs).
    pub flipped_frames_upper: usize,
    pub flipped_frames_lower: usize,
}

/// MediaPipe camera-aligned (x right, y down, z away) -> internal (x, up, toward camera).
/// A proper rotation (180 degrees about X), so handedness is preserved.
pub fn mp_to_internal(p: [f64; 4]) -> DVec3 {
    DVec3::new(p[0], -p[1], -p[2])
}

impl Track {
    pub fn len(&self) -> usize {
        self.world.len()
    }
    pub fn is_empty(&self) -> bool {
        self.world.is_empty()
    }

    /// Resample to `fps_out` between the first and last detected frame.
    /// Frames with no detection are bridged by linear interpolation.
    pub fn from_doc(doc: &LandmarkDoc, fps_out: f64) -> Result<Track, String> {
        if doc.schema != "jm-landmarks/1" {
            return Err(format!("unsupported landmark schema '{}', expected jm-landmarks/1", doc.schema));
        }
        if !(fps_out > 0.0) {
            return Err("output fps must be positive".into());
        }
        let mut times = Vec::new();
        let mut world = Vec::new();
        let mut image = Vec::new();
        let mut vis = Vec::new();
        let (w, h) = (doc.width as f64, doc.height as f64);
        for (i, f) in doc.frames.iter().enumerate() {
            let (Some(wl), Some(il)) = (&f.world, &f.image) else { continue };
            if wl.len() != LM || il.len() != LM {
                return Err(format!("frame {i}: expected {LM} landmarks, got {}", wl.len()));
            }
            let mut wv = [DVec3::ZERO; LM];
            let mut iv = [DVec2::ZERO; LM];
            let mut vv = [0.0; LM];
            for k in 0..LM {
                wv[k] = mp_to_internal(wl[k]);
                iv[k] = DVec2::new(il[k][0] * w, il[k][1] * h);
                vv[k] = wl[k][3].clamp(0.0, 1.0);
            }
            let hip = 0.5 * (wv[L_HIP] + wv[R_HIP]);
            for p in wv.iter_mut() {
                *p -= hip;
            }
            if let Some(&last) = times.last() {
                if f.t <= last {
                    return Err(format!("frame {i}: timestamps must increase"));
                }
            }
            times.push(f.t);
            world.push(wv);
            image.push(iv);
            vis.push(vv);
        }
        if times.len() < 4 {
            return Err(format!("only {} frames contain a detected person; need at least 4", times.len()));
        }
        let first_idx = doc.frames.iter().position(|f| f.world.is_some()).unwrap();
        let last_idx = doc.frames.iter().rposition(|f| f.world.is_some()).unwrap();
        let mut stats = InputStats {
            source_frames: doc.frames.len(),
            source_fps: doc.fps,
            frames_without_person: doc.frames.len() - times.len(),
            leading_frames_dropped: first_idx,
            trailing_frames_dropped: doc.frames.len() - 1 - last_idx,
            longest_gap_s: 0.0,
            flipped_frames_upper: 0,
            flipped_frames_lower: 0,
        };
        let nominal = 1.0 / doc.fps.max(1e-6);
        for p in times.windows(2) {
            let gap = p[1] - p[0];
            if gap > 1.5 * nominal {
                stats.longest_gap_s = stats.longest_gap_s.max(gap);
            }
        }
        let t0 = times[0];
        let t1 = *times.last().unwrap();
        let n = ((t1 - t0) * fps_out + 1e-6).floor() as usize + 1;
        let mut out = Track {
            fps: fps_out,
            world: Vec::with_capacity(n),
            image: Vec::with_capacity(n),
            vis: Vec::with_capacity(n),
            width: w,
            height: h,
            stats,
        };
        let mut j = 0usize;
        for k in 0..n {
            let t = t0 + k as f64 / fps_out;
            while j + 2 < times.len() && times[j + 1] < t {
                j += 1;
            }
            let a = ((t - times[j]) / (times[j + 1] - times[j])).clamp(0.0, 1.0);
            let mut wv = [DVec3::ZERO; LM];
            let mut iv = [DVec2::ZERO; LM];
            let mut vv = [0.0; LM];
            for m in 0..LM {
                wv[m] = world[j][m].lerp(world[j + 1][m], a);
                iv[m] = image[j][m].lerp(image[j + 1][m], a);
                vv[m] = vis[j][m] + (vis[j + 1][m] - vis[j][m]) * a;
            }
            out.world.push(wv);
            out.image.push(iv);
            out.vis.push(vv);
        }
        Ok(out)
    }

    /// Zero-phase low-pass on the 3D landmarks.
    pub fn smooth(&mut self, cutoff_hz: f64) {
        let n = self.len();
        let mut buf = vec![0.0; n];
        for m in 0..LM {
            for axis in 0..3 {
                for f in 0..n {
                    buf[f] = self.world[f][m][axis];
                }
                crate::filter::lowpass_zero_phase(&mut buf, self.fps, cutoff_hz);
                for f in 0..n {
                    self.world[f][m][axis] = buf[f];
                }
            }
        }
    }
}

/// Left/right landmark pairs of the upper and lower body.
const UPPER_PAIRS: [(usize, usize); 11] =
    [(1, 4), (2, 5), (3, 6), (L_EAR, R_EAR), (9, 10), (L_SHOULDER, R_SHOULDER), (L_ELBOW, R_ELBOW), (L_WRIST, R_WRIST), (L_PINKY, R_PINKY), (L_INDEX, R_INDEX), (21, 22)];
const LOWER_PAIRS: [(usize, usize); 5] = [(L_HIP, R_HIP), (L_KNEE, R_KNEE), (L_ANKLE, R_ANKLE), (L_HEEL, R_HEEL), (L_TOE, R_TOE)];

impl Track {
    /// Undo the estimator's front/back confusion.
    ///
    /// A single camera cannot always tell a person seen from the front from
    /// one seen from behind. When the estimator guesses wrong for a stretch
    /// (typically while the performer turns around) it reports the mirror
    /// solution: left and right labels swapped and depth inverted. In the
    /// result that looks like the body snapping half a turn in one frame.
    ///
    /// For the upper and lower body separately, this picks per frame either
    /// the reported pose or its mirror so that the whole sequence is as
    /// continuous as possible (Viterbi over two states per frame), with a
    /// small preference for what the estimator said. Because only continuity
    /// is used, it corrects stretches that disagree with the majority of the
    /// clip; if the estimator is wrong for most of the clip, the minority
    /// (correct) part is what gets mirrored.
    ///
    /// Call before smoothing. Returns (upper frames flipped, lower frames flipped).
    pub fn repair_flips(&mut self) -> (usize, usize) {
        let upper_members: Vec<usize> = (0..=22).collect();
        let lower_members: Vec<usize> = (23..LM).collect();
        let up = self.repair_group(&UPPER_PAIRS, &upper_members, (L_SHOULDER, R_SHOULDER));
        let low = self.repair_group(&LOWER_PAIRS, &lower_members, (L_HIP, R_HIP));
        self.stats.flipped_frames_upper = up;
        self.stats.flipped_frames_lower = low;
        (up, low)
    }

    /// Mirror solution of one frame for a group: swap labels, invert depth about the group's anchor.
    fn mirrored(world: &[DVec3; LM], pairs: &[(usize, usize)], members: &[usize], anchor: (usize, usize)) -> [DVec3; LM] {
        let mut out = *world;
        for &(a, b) in pairs {
            out.swap(a, b);
        }
        let zref = 0.5 * (world[anchor.0].z + world[anchor.1].z);
        for &m in members {
            out[m].z = 2.0 * zref - out[m].z;
        }
        out
    }

    fn repair_group(&mut self, pairs: &[(usize, usize)], members: &[usize], anchor: (usize, usize)) -> usize {
        let n = self.len();
        if n < 2 {
            return 0;
        }
        let alt: Vec<[DVec3; LM]> = self.world.iter().map(|w| Self::mirrored(w, pairs, members, anchor)).collect();
        let pose = |f: usize, state: usize| if state == 0 { &self.world[f] } else { &alt[f] };
        let step = |f: usize, s0: usize, s1: usize| -> f64 {
            let (a, b) = (pose(f - 1, s0), pose(f, s1));
            members.iter().map(|&m| (a[m] - b[m]).length_squared()).sum()
        };
        // Cost of choosing the mirror at a frame: as if every landmark moved 3 cm.
        let prior = members.len() as f64 * 0.03f64.powi(2);
        let mut cost = [0.0, prior];
        let mut back: Vec<[usize; 2]> = vec![[0, 0]; n];
        for f in 1..n {
            let mut next = [0.0; 2];
            for s1 in 0..2 {
                let via0 = cost[0] + step(f, 0, s1);
                let via1 = cost[1] + step(f, 1, s1);
                back[f][s1] = if via1 < via0 { 1 } else { 0 };
                next[s1] = via0.min(via1) + if s1 == 1 { prior } else { 0.0 };
            }
            cost = next;
        }
        let mut state = if cost[1] < cost[0] { 1 } else { 0 };
        let mut flipped = 0;
        for f in (0..n).rev() {
            if state == 1 {
                flipped += 1;
                self.world[f] = alt[f];
                for &(a, b) in pairs {
                    self.image[f].swap(a, b);
                    self.vis[f].swap(a, b);
                }
            }
            state = back[f][state];
        }
        flipped
    }
}
