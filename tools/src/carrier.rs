//! Measure the CC1200's CW carrier from an RTL-SDR capture and work out the
//! board's `cc1200_cal` (`mise run sdr-cw`).
//!
//! The capture is `rtl_sdr`'s raw output: interleaved I and Q bytes, 127.5
//! meaning zero. The receiver is tuned [`TUNE_OFFSET_HZ`] below the carrier
//! so the carrier stays clear of the RTL2832's DC spike at the center.
//! Averaged Hann-windowed spectra of [`FFT_LEN`] points give 15.6 Hz bins at
//! 1.024 Msps; a parabola through the log power of the peak bin and its two
//! neighbors places the carrier to a few hertz.
//!
//! The calibration follows AltOS: the frequency word for `f` kHz is
//! `cal * f / 434550`, and the radio's output is proportional to the word,
//! so a carrier commanded at `f` and measured at `m` gives the new
//! calibration `cal * f / m`. One step of `cal` is about 76 Hz at 434.550 MHz.
//!
//! The answer is only as good as the receiver's own clock: the RTL-SDR Blog
//! V4's TCXO is specified to 1 ppm, about 435 Hz at 434.550 MHz.

use std::f64::consts::PI;
use std::fs;

use boyant_proto::config::Config;

/// Points per spectrum: 15.6 Hz bins at 1.024 Msps.
pub const FFT_LEN: usize = 1 << 16;
/// How far below the carrier the receiver tunes.
pub const TUNE_OFFSET_HZ: u32 = 100_000;
/// Bins this close to the center are the receiver's DC spike, not a signal.
const DC_GUARD_HZ: f64 = 2_000.0;

/// What the capture showed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Measurement {
    /// The strongest signal's offset from the tuned center, Hz.
    pub offset_hz: f64,
    /// Its power over the median bin, dB.
    pub snr_db: f64,
    /// The fraction of samples at 0 or 255: above about 0.1 % the receiver
    /// is overloaded and needs more attenuation or less gain.
    pub clipped: f64,
}

/// The calibration that moves a carrier measured at `measured_hz`, when
/// commanded at `commanded_hz` with `cal`, onto the commanded frequency.
pub fn new_cal(cal: u32, commanded_hz: f64, measured_hz: f64) -> u32 {
    (f64::from(cal) * commanded_hz / measured_hz).round() as u32
}

/// Find the strongest signal in an `rtl_sdr` capture taken at `rate_hz`
/// samples a second. The first spectrum's worth of samples is skipped: the
/// tuner is still settling there.
pub fn measure(iq: &[u8], rate_hz: f64) -> Result<Measurement, String> {
    let samples = iq.len() / 2;
    let blocks = (samples / FFT_LEN).saturating_sub(1);
    if blocks == 0 {
        return Err(format!(
            "capture too short: {samples} samples, at least {} needed",
            2 * FFT_LEN
        ));
    }
    let clipped = iq.iter().filter(|&&b| b == 0 || b == 255).count() as f64 / iq.len() as f64;

    let window: Vec<f64> = (0..FFT_LEN)
        .map(|n| 0.5 - 0.5 * (2.0 * PI * n as f64 / FFT_LEN as f64).cos())
        .collect();
    let mut power = vec![0.0f64; FFT_LEN];
    let mut re = vec![0.0f64; FFT_LEN];
    let mut im = vec![0.0f64; FFT_LEN];
    for b in 1..=blocks {
        let block = &iq[2 * b * FFT_LEN..2 * (b + 1) * FFT_LEN];
        for n in 0..FFT_LEN {
            re[n] = (f64::from(block[2 * n]) - 127.5) * window[n];
            im[n] = (f64::from(block[2 * n + 1]) - 127.5) * window[n];
        }
        fft(&mut re, &mut im);
        for k in 0..FFT_LEN {
            power[k] += re[k] * re[k] + im[k] * im[k];
        }
    }

    // Bin k holds the frequency (k - FFT_LEN/2) * bin after this shift.
    power.rotate_left(FFT_LEN / 2);
    let bin_hz = rate_hz / FFT_LEN as f64;
    let freq = |k: usize| (k as f64 - (FFT_LEN / 2) as f64) * bin_hz;
    let peak = (1..FFT_LEN - 1)
        .filter(|&k| freq(k).abs() > DC_GUARD_HZ)
        .max_by(|&a, &b| power[a].total_cmp(&power[b]))
        .ok_or("no bins outside the DC guard")?;

    let db = |k: usize| 10.0 * power[k].max(f64::MIN_POSITIVE).log10();
    let (l, c, r) = (db(peak - 1), db(peak), db(peak + 1));
    let curve = l - 2.0 * c + r;
    let delta = if curve < 0.0 { 0.5 * (l - r) / curve } else { 0.0 };

    let mut sorted = power.clone();
    sorted.sort_by(f64::total_cmp);
    let median = sorted[FFT_LEN / 2].max(f64::MIN_POSITIVE);

    Ok(Measurement {
        offset_hz: freq(peak) + delta * bin_hz,
        snr_db: 10.0 * (power[peak] / median).log10(),
        clipped,
    })
}

/// In-place radix-2 FFT; the length must be a power of two.
fn fft(re: &mut [f64], im: &mut [f64]) {
    let n = re.len();
    let bits = n.trailing_zeros();
    for i in 0..n {
        let j = i.reverse_bits() >> (usize::BITS - bits);
        if j > i {
            re.swap(i, j);
            im.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let step = -2.0 * PI / len as f64;
        for start in (0..n).step_by(len) {
            for k in 0..len / 2 {
                let (s, c) = (step * k as f64).sin_cos();
                let (a, b) = (start + k, start + k + len / 2);
                let tr = re[b] * c - im[b] * s;
                let ti = re[b] * s + im[b] * c;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
        len *= 2;
    }
}

fn load_config(toml: Option<&str>) -> Config {
    match toml.and_then(|t| fs::read_to_string(t).ok()) {
        Some(text) => Config::parse(&text).0,
        None => Config::default(),
    }
}

/// Split `--freq-khz <khz>` out of `args`: the positional arguments, and
/// the frequency it gives, which stands in for the config's
/// `cc1200_freq_khz` (the `cw-2m` build's 144.390 MHz is outside the
/// config's range).
pub fn split_freq(args: &[String]) -> Result<(Vec<String>, Option<u32>), String> {
    let mut rest = Vec::new();
    let mut freq = None;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if a == "--freq-khz" {
            let v = it.next().ok_or("--freq-khz needs a value")?;
            freq = Some(v.parse().map_err(|_| format!("bad --freq-khz {v}"))?);
        } else {
            rest.push(a.clone());
        }
    }
    Ok((rest, freq))
}

/// `carrier-tune [<toml>] [--freq-khz <khz>]`: the frequency, in Hz, to
/// tune the receiver to.
pub fn run_tune(args: &[String]) -> Result<(), String> {
    let (rest, freq) = split_freq(args)?;
    let cfg = load_config(rest.first().map(String::as_str));
    println!("{}", freq.unwrap_or(cfg.cc1200_freq_khz) * 1000 - TUNE_OFFSET_HZ);
    Ok(())
}

/// `carrier <capture> <rate_hz> [<toml>] [--freq-khz <khz>]`: measure the
/// carrier in a capture tuned by `carrier-tune` and print the calibration.
pub fn run(args: &[String]) -> Result<(), String> {
    let (args, freq) = split_freq(args)?;
    let (Some(path), Some(rate)) = (args.first(), args.get(1)) else {
        return Err("carrier needs <capture> <rate_hz> [<toml>] [--freq-khz <khz>]".into());
    };
    let rate: f64 = rate.parse().map_err(|_| format!("bad sample rate {rate}"))?;
    let mut cfg = load_config(args.get(2).map(String::as_str));
    if let Some(f) = freq {
        cfg.cc1200_freq_khz = f;
    }
    let iq = fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let m = measure(&iq, rate)?;

    let commanded = f64::from(cfg.cc1200_freq_khz) * 1000.0;
    let center = commanded - f64::from(TUNE_OFFSET_HZ);
    let measured = center + m.offset_hz;
    let error = measured - commanded;
    println!("commanded    {:.3} MHz (cc1200_freq_khz {})", commanded / 1e6, cfg.cc1200_freq_khz);
    println!("measured     {:.6} MHz", measured / 1e6);
    println!("error        {:+.0} Hz ({:+.2} ppm)", error, error / commanded * 1e6);
    println!("snr          {:.1} dB", m.snr_db);
    println!("clipped      {:.3} %", m.clipped * 100.0);
    // new_cal scales the word by the measured error, which holds in any
    // band: the word sets the VCO, and every band divides the VCO.
    println!("cc1200_cal   {} now, {} measured", cfg.cc1200_cal, new_cal(cfg.cc1200_cal, commanded, measured));

    if m.clipped > 0.001 {
        eprintln!("warning: the receiver is clipping; add attenuation or lower the gain and measure again");
    }
    if m.snr_db < 20.0 {
        eprintln!("warning: no clear carrier; is the cw build running and the cable connected?");
    }
    if error.abs() > 50_000.0 {
        eprintln!("warning: the peak is more than 50 kHz off; check that it is the carrier and not a spur");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An `rtl_sdr`-style capture of a tone at `offset_hz` with peak
    /// amplitude `amp` (in steps of the 8-bit ADC) plus a little noise.
    fn tone(offset_hz: f64, rate_hz: f64, amp: f64, samples: usize) -> Vec<u8> {
        let mut seed = 0x1234_5678u32;
        let mut noise = || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            f64::from(seed) / f64::from(u32::MAX) - 0.5
        };
        let mut iq = Vec::with_capacity(2 * samples);
        for n in 0..samples {
            let ph = 2.0 * PI * offset_hz * n as f64 / rate_hz;
            for v in [amp * ph.cos(), amp * ph.sin()] {
                iq.push((127.5 + v + 2.0 * noise()).round().clamp(0.0, 255.0) as u8);
            }
        }
        iq
    }

    #[test]
    fn finds_an_offset_tone_to_a_few_hertz() {
        let rate = 1_024_000.0;
        for offset in [100_000.0, 100_007.3, 87_654.3, -42_000.9] {
            let m = measure(&tone(offset, rate, 40.0, 4 * FFT_LEN), rate).unwrap();
            assert!((m.offset_hz - offset).abs() < 2.0, "{offset}: {m:?}");
            assert!(m.snr_db > 40.0, "{m:?}");
            assert_eq!(m.clipped, 0.0);
        }
    }

    #[test]
    fn flags_clipping() {
        let rate = 1_024_000.0;
        let m = measure(&tone(100_000.0, rate, 200.0, 3 * FFT_LEN), rate).unwrap();
        assert!(m.clipped > 0.1, "{m:?}");
    }

    #[test]
    fn rejects_a_short_capture() {
        assert!(measure(&[127; 2 * FFT_LEN], 1_024_000.0).is_err());
    }

    #[test]
    fn freq_override_comes_out_of_the_arguments() {
        let args: Vec<String> = ["cap.iq", "--freq-khz", "144390", "1024000", "c.toml"]
            .iter()
            .map(|s| s.to_string())
            .collect();
        let (rest, freq) = split_freq(&args).unwrap();
        assert_eq!(rest, ["cap.iq", "1024000", "c.toml"]);
        assert_eq!(freq, Some(144_390));
        assert!(split_freq(&["--freq-khz".to_string()]).is_err());
    }

    #[test]
    fn calibration_follows_altos() {
        // AltOS: cal * 434550 / measured_khz.
        assert_eq!(new_cal(5_695_717, 434_550_000.0, 434_560_000.0), 5_695_586);
        assert_eq!(new_cal(5_695_717, 434_550_000.0, 434_550_000.0), 5_695_717);
        // A carrier low by 1 kHz needs a larger word.
        assert!(new_cal(5_695_717, 434_550_000.0, 434_549_000.0) > 5_695_717);
    }
}
