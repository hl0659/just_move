//! MP4 previews: H.264 (OpenH264, compiled from source into the binary) in a small hand-written MP4
//! container. No ffmpeg or Blender needed. Frames come in as packed 8-bit RGB.
use openh264::encoder::{BitRate, Encoder, EncoderConfig, FrameRate, FrameType, IntraFramePeriod, QpRange, RateControlMode, VuiConfig};
use openh264::formats::{RgbSliceU8, YUVBuffer};
use openh264::OpenH264API;

pub struct Mp4 { w: usize, h: usize, fps: f64, enc: Encoder, sps: Vec<u8>, pps: Vec<u8>, samples: Vec<Vec<u8>>, sync: Vec<u32> }

/// Strip the Annex B start code from one NAL unit as OpenH264 hands it out.
fn strip_start(n: &[u8]) -> &[u8] {
    let z = n.iter().take_while(|&&b| b == 0).count();
    if z >= 2 && n.get(z) == Some(&1) { &n[z + 1..] } else { n }
}

impl Mp4 {
    /// `w` and `h` must be even (4:2:0 chroma).
    pub fn new(w: usize, h: usize, fps: f64) -> Result<Mp4, String> {
        if w % 2 != 0 || h % 2 != 0 || w < 16 || h < 16 { return Err(format!("video size {w}x{h} must be even and at least 16 px")); }
        if w > 4096 || h > 2304 { return Err(format!("video size {w}x{h} is too large (max 4096x2304)")); }
        if !(1.0..=120.0).contains(&fps) { return Err(format!("fps {fps} out of range 1..120")); }
        // generous bitrate: previews are flat-shaded and compress well; quality first
        let bps = ((w * h) as f64 * fps * 0.25).clamp(500_000.0, 40_000_000.0) as u32;
        let cfg = EncoderConfig::new()
            .bitrate(BitRate::from_bps(bps))
            .max_frame_rate(FrameRate::from_hz(fps as f32))
            .rate_control_mode(RateControlMode::Off)
            .skip_frames(false)
            .qp(QpRange::new(18, 26))
            .intra_frame_period(IntraFramePeriod::from_num_frames((fps.round() as u32 * 2).max(1)))
            .vui(VuiConfig::bt601());
        let enc = Encoder::with_api_config(OpenH264API::from_source(), cfg).map_err(|e| format!("H.264 encoder: {e}"))?;
        Ok(Mp4 { w, h, fps, enc, sps: vec![], pps: vec![], samples: vec![], sync: vec![] })
    }

    pub fn push(&mut self, rgb: &[u8]) -> Result<(), String> {
        if rgb.len() != self.w * self.h * 3 { return Err("frame has the wrong size".into()); }
        let yuv = YUVBuffer::from_rgb8_source(RgbSliceU8::new(rgb, (self.w, self.h)));
        let bs = self.enc.encode(&yuv).map_err(|e| format!("H.264 encode: {e}"))?;
        let ft = bs.frame_type();
        if matches!(ft, FrameType::Skip | FrameType::Invalid) { return Err(format!("encoder returned a {ft:?} frame")); }
        let mut sample = vec![];
        for l in 0..bs.num_layers() {
            let layer = bs.layer(l).ok_or("missing layer")?;
            for i in 0..layer.nal_count() {
                let nal = strip_start(layer.nal_unit(i).ok_or("missing NAL unit")?);
                if nal.is_empty() { continue; }
                match nal[0] & 0x1f {
                    7 => { if self.sps.is_empty() { self.sps = nal.to_vec(); } }
                    8 => { if self.pps.is_empty() { self.pps = nal.to_vec(); } }
                    _ => { sample.extend_from_slice(&(nal.len() as u32).to_be_bytes()); sample.extend_from_slice(nal); }
                }
            }
        }
        if sample.is_empty() { return Err("encoder produced an empty frame".into()); }
        if matches!(ft, FrameType::IDR) { self.sync.push(self.samples.len() as u32 + 1); }
        self.samples.push(sample);
        Ok(())
    }

    pub fn frames(&self) -> usize { self.samples.len() }

    /// The finished .mp4 file (moov before mdat, so it plays while still downloading).
    pub fn finish(self) -> Result<Vec<u8>, String> {
        if self.samples.is_empty() { return Err("no frames".into()); }
        if self.sps.len() < 4 || self.pps.is_empty() { return Err("encoder gave no SPS/PPS".into()); }
        let timescale = (self.fps * 1000.0).round() as u32;
        let n = self.samples.len() as u32;
        let dur_media = n as u64 * 1000;
        let dur_ms = (n as f64 / self.fps * 1000.0).round() as u32;
        let ftyp = bx(b"ftyp", &[b"isom".as_slice(), &512u32.to_be_bytes(), b"isom", b"iso2", b"avc1", b"mp41"].concat());
        let moov_with = |chunk_off: u32| self.moov(timescale, dur_media as u32, dur_ms, chunk_off);
        let moov_len = moov_with(0).len();
        let data_len: usize = self.samples.iter().map(|s| s.len()).sum();
        let off = (ftyp.len() + moov_len + 8) as u32;
        let mut out = ftyp;
        out.extend(moov_with(off));
        out.extend(((data_len + 8) as u32).to_be_bytes());
        out.extend(b"mdat");
        for s in &self.samples { out.extend_from_slice(s); }
        Ok(out)
    }

    fn moov(&self, timescale: u32, dur_media: u32, dur_ms: u32, chunk_off: u32) -> Vec<u8> {
        const MATRIX: [u32; 9] = [0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000];
        let m: Vec<u8> = MATRIX.iter().flat_map(|x| x.to_be_bytes()).collect();
        let (w, h) = (self.w as u32, self.h as u32);
        let mvhd = fbx(b"mvhd", 0, &[&0u32.to_be_bytes()[..], &0u32.to_be_bytes(), &1000u32.to_be_bytes(), &dur_ms.to_be_bytes(), &0x10000u32.to_be_bytes(), &0x0100u16.to_be_bytes(), &[0u8; 10], &m, &[0u8; 24], &2u32.to_be_bytes()].concat());
        let tkhd = fbx(b"tkhd", 3, &[&0u32.to_be_bytes()[..], &0u32.to_be_bytes(), &1u32.to_be_bytes(), &[0u8; 4], &dur_ms.to_be_bytes(), &[0u8; 8], &[0u8; 8], &m, &(w << 16).to_be_bytes(), &(h << 16).to_be_bytes()].concat());
        let mdhd = fbx(b"mdhd", 0, &[&0u32.to_be_bytes()[..], &0u32.to_be_bytes(), &timescale.to_be_bytes(), &dur_media.to_be_bytes(), &0x55c4u16.to_be_bytes(), &[0u8; 2]].concat());
        let hdlr = fbx(b"hdlr", 0, &[&[0u8; 4][..], b"vide", &[0u8; 12], b"Just Move preview\0"].concat());
        let vmhd = fbx(b"vmhd", 1, &[0u8; 8]);
        let dinf = bx(b"dinf", &fbx(b"dref", 0, &[&1u32.to_be_bytes()[..], &fbx(b"url ", 1, &[])].concat()));
        let avcc = bx(b"avcC", &[&[1u8, self.sps[1], self.sps[2], self.sps[3], 0xff, 0xe1][..], &(self.sps.len() as u16).to_be_bytes(), &self.sps, &[1u8], &(self.pps.len() as u16).to_be_bytes(), &self.pps].concat());
        let mut name = [0u8; 32];
        name[0] = 9; name[1..10].copy_from_slice(b"Just Move");
        let avc1 = bx(b"avc1", &[&[0u8; 6][..], &1u16.to_be_bytes(), &[0u8; 16], &(w as u16).to_be_bytes(), &(h as u16).to_be_bytes(), &0x480000u32.to_be_bytes(), &0x480000u32.to_be_bytes(), &[0u8; 4], &1u16.to_be_bytes(), &name, &0x18u16.to_be_bytes(), &0xffffu16.to_be_bytes(), &avcc].concat());
        let n = self.samples.len() as u32;
        let stsd = fbx(b"stsd", 0, &[&1u32.to_be_bytes()[..], &avc1].concat());
        let stts = fbx(b"stts", 0, &[&1u32.to_be_bytes()[..], &n.to_be_bytes(), &1000u32.to_be_bytes()].concat());
        let stss = fbx(b"stss", 0, &[(self.sync.len() as u32).to_be_bytes().to_vec(), self.sync.iter().flat_map(|x| x.to_be_bytes()).collect()].concat());
        let stsc = fbx(b"stsc", 0, &[&1u32.to_be_bytes()[..], &1u32.to_be_bytes(), &n.to_be_bytes(), &1u32.to_be_bytes()].concat());
        let stsz = fbx(b"stsz", 0, &[0u32.to_be_bytes().to_vec(), n.to_be_bytes().to_vec(), self.samples.iter().flat_map(|s| (s.len() as u32).to_be_bytes()).collect()].concat());
        let stco = fbx(b"stco", 0, &[&1u32.to_be_bytes()[..], &chunk_off.to_be_bytes()].concat());
        let stbl = bx(b"stbl", &[stsd, stts, stss, stsc, stsz, stco].concat());
        let minf = bx(b"minf", &[vmhd, dinf, stbl].concat());
        let mdia = bx(b"mdia", &[mdhd, hdlr, minf].concat());
        let trak = bx(b"trak", &[tkhd, mdia].concat());
        bx(b"moov", &[mvhd, trak].concat())
    }
}

fn bx(kind: &[u8; 4], body: &[u8]) -> Vec<u8> {
    let mut v = ((body.len() + 8) as u32).to_be_bytes().to_vec();
    v.extend_from_slice(kind);
    v.extend_from_slice(body);
    v
}
fn fbx(kind: &[u8; 4], flags: u32, body: &[u8]) -> Vec<u8> { bx(kind, &[&(flags & 0xff_ffff).to_be_bytes()[..], body].concat()) }

/// Decode a PNG (any bit depth / colour type Blender writes) to packed RGB8.
pub fn png_rgb(path: &std::path::Path) -> Result<(usize, usize, Vec<u8>), String> {
    let f = std::fs::File::open(path).map_err(|e| format!("cannot read {}: {e}", path.display()))?;
    let mut dec = png::Decoder::new(std::io::BufReader::new(f));
    dec.set_transformations(png::Transformations::EXPAND | png::Transformations::STRIP_16);
    let mut r = dec.read_info().map_err(|e| format!("{}: {e}", path.display()))?;
    let mut buf = vec![0; r.output_buffer_size()];
    let info = r.next_frame(&mut buf).map_err(|e| format!("{}: {e}", path.display()))?;
    let (w, h) = (info.width as usize, info.height as usize);
    let ch = match info.color_type { png::ColorType::Rgb => 3, png::ColorType::Rgba => 4, png::ColorType::Grayscale => 1, png::ColorType::GrayscaleAlpha => 2, png::ColorType::Indexed => return Err("indexed PNG not expanded".into()) };
    let mut out = Vec::with_capacity(w * h * 3);
    for p in buf[..w * h * ch].chunks(ch) { if ch >= 3 { out.extend_from_slice(&p[..3]); } else { out.extend_from_slice(&[p[0], p[0], p[0]]); } }
    Ok((w, h, out))
}

/// Open a file with the system's default application (the user's video player). Best effort.
pub fn open_with_system(path: &std::path::Path) -> Result<(), String> {
    let p = path.as_os_str();
    let r = if cfg!(target_os = "windows") { std::process::Command::new("cmd").arg("/C").arg("start").arg("").arg(p).spawn() }
        else if cfg!(target_os = "macos") { std::process::Command::new("open").arg(p).spawn() }
        else { std::process::Command::new("xdg-open").arg(p).spawn() };
    r.map(|_| ()).map_err(|e| format!("could not open the video player: {e}"))
}
