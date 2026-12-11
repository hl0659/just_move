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
