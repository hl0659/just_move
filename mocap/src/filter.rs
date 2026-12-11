//! Zero-phase 2nd-order Butterworth low-pass (forward + backward pass).

/// Filters in place. Does nothing if the cutoff is at or above ~Nyquist or
/// the signal is too short. Running the filter twice makes the effective
/// -3 dB point a little lower than `cutoff_hz` (about 0.8x); that is accepted.
pub fn lowpass_zero_phase(x: &mut [f64], fs: f64, cutoff_hz: f64) {
    let n = x.len();
    if n < 4 || !(cutoff_hz > 0.0) || cutoff_hz >= 0.45 * fs {
        return;
    }
    let w = (std::f64::consts::PI * cutoff_hz / fs).tan();
    let k1 = std::f64::consts::SQRT_2 * w;
    let k2 = w * w;
    let a0 = k2 / (1.0 + k1 + k2);
    let a1 = 2.0 * a0;
    let a2 = a0;
    let b1 = 2.0 * a0 * (1.0 / k2 - 1.0);
    let b2 = 1.0 - (a0 + a1 + a2 + b1);

    // Odd-reflection padding to suppress edge transients.
    let pad = ((2.0 * fs / cutoff_hz).ceil() as usize).clamp(3, n - 1);
    let mut y = Vec::with_capacity(n + 2 * pad);
    for i in (1..=pad).rev() {
        y.push(2.0 * x[0] - x[i]);
    }
    y.extend_from_slice(x);
    for i in 1..=pad {
        y.push(2.0 * x[n - 1] - x[n - 1 - i]);
    }
    let pass = |s: &mut [f64]| {
        let (mut x1, mut x2, mut y1, mut y2) = (s[0], s[0], s[0], s[0]);
        for v in s.iter_mut() {
            let x0 = *v;
            let y0 = a0 * x0 + a1 * x1 + a2 * x2 + b1 * y1 + b2 * y2;
            x2 = x1;
            x1 = x0;
            y2 = y1;
            y1 = y0;
            *v = y0;
        }
    };
    pass(&mut y);
    y.reverse();
    pass(&mut y);
    y.reverse();
    x.copy_from_slice(&y[pad..pad + n]);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keeps_constant_and_slow_signal_removes_fast() {
        let fs = 30.0;
        let n = 300;
        let mut dc = vec![2.5; n];
        lowpass_zero_phase(&mut dc, fs, 6.0);
        assert!(dc.iter().all(|v| (v - 2.5).abs() < 1e-9));

        let slow: Vec<f64> = (0..n).map(|i| (2.0 * std::f64::consts::PI * 0.5 * i as f64 / fs).sin()).collect();
        let mut s = slow.clone();
        lowpass_zero_phase(&mut s, fs, 6.0);
        let err = s.iter().zip(&slow).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        assert!(err < 0.01, "slow signal distorted by {err}");

        let mut fast: Vec<f64> = (0..n).map(|i| (2.0 * std::f64::consts::PI * 13.0 * i as f64 / fs).sin()).collect();
        lowpass_zero_phase(&mut fast, fs, 6.0);
        let amp = fast[50..250].iter().fold(0.0f64, |m, v| m.max(v.abs()));
        assert!(amp < 0.1, "13 Hz jitter only reduced to {amp}");
    }
}
