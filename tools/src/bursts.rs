//! Find the CC1200's telemetry packets in an RTL-SDR capture and measure
//! each one (`mise run sdr-downlink`).
//!
//! The capture is `rtl_sdr`'s raw output: interleaved I and Q bytes, 127.5
//! meaning zero, tuned [`TUNE_OFFSET_HZ`] below the downlink frequency so
//! the signal stays clear of the RTL2832's DC spike. The samples are mixed
//! down by that offset, low-pass filtered to +/-[`CUTOFF_HZ`] and decimated
//! by [`DECIMATE`]. A packet is a run of power at least [`DETECT_DB`] over
//! the noise floor (the median power, since packets fill a tiny part of the
//! capture); its edges are where the power falls 6 dB below the packet's own
//! median.
//!
//! Inside a packet an FM discriminator (the phase step between neighboring
//! samples) gives the instantaneous frequency. Its mean is the carrier's
//! offset from the commanded frequency: the preamble alternates and the
//! FEC-coded payload is close to balanced, so the two FSK tones carry about
//! equal weight. The median distance from that mean is the deviation. For
//! 2-GFSK that reads a little under the configured deviation, since the
//! Gaussian filter rounds the shortest runs of symbols off before they
//! reach the full swing.

use std::f64::consts::PI;
use std::fs;

use boyant_cc1200::setup::{Rate, PACKET_LEN};
use boyant_cc1200::timing::{packet_airtime_us, packet_symbols};
use boyant_proto::config::Config;

use crate::carrier::TUNE_OFFSET_HZ;

/// Decimation from the capture rate: 1.024 Msps becomes 256 ksps, 6.7
/// samples per symbol at 38400 baud.
pub const DECIMATE: usize = 4;
/// Low-pass cutoff around the carrier: a 38400-baud packet with 20.5 kHz
/// deviation occupies about +/-40 kHz (Carson's rule), and the margin keeps
/// an uncalibrated carrier a few kHz off inside the passband.
pub const CUTOFF_HZ: f64 = 60_000.0;
/// Low-pass filter taps (Hamming-windowed sinc).
const TAPS: usize = 49;
/// Power smoothing before detection, decimated samples: 62.5 us at 256 ksps.
const SMOOTH: usize = 16;
/// A packet's power over the noise floor, dB.
pub const DETECT_DB: f64 = 10.0;
/// Runs shorter than this are noise or interference, not a packet, s.
const MIN_BURST_S: f64 = 0.5e-3;
/// Runs closer than this are one packet with a dip in it, s.
const MERGE_GAP_S: f64 = 0.5e-3;
/// Fraction of each packet's length skipped at both ends when measuring
/// frequency: the power amplifier's ramp and the filter's edges.
const EDGE_TRIM: f64 = 0.05;

/// One packet in the capture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Burst {
    /// Its start, seconds from the start of the capture.
    pub start_s: f64,
    /// Its length, seconds.
    pub len_s: f64,
    /// Its power over the noise floor in the filtered band, dB.
    pub snr_db: f64,
    /// Its carrier's offset from the commanded frequency, Hz.
    pub offset_hz: f64,
    /// The median frequency swing from that carrier, Hz.
    pub deviation_hz: f64,
}

/// What a capture showed.
#[derive(Debug, Clone, PartialEq)]
pub struct Analysis {
    /// Every packet found, in time order.
    pub bursts: Vec<Burst>,
    /// The noise floor's power relative to a full-scale sine, dB.
    pub floor_dbfs: f64,
    /// The fraction of samples at 0 or 255: above about 0.1 % the receiver
    /// is overloaded and needs more attenuation or less gain.
    pub clipped: f64,
    /// The capture's length, s.
    pub duration_s: f64,
}

/// The deviation the driver configures for each rate: DEVIATION_M and the
/// exponent in MODCFG_DEV_E with the 40 MHz crystal, as AltOS sets them
/// (20.5 kHz at 38400 baud, 5.13 kHz at 9600, 1.5 kHz at 2400).
pub fn configured_deviation_hz(rate: Rate) -> f64 {
    let fxosc = 40e6;
    let (m, e) = match rate {
        Rate::Baud38400 => (13.0, 3),
        Rate::Baud9600 => (13.0, 1),
        Rate::Baud2400 => (79.0, 0),
    };
    if e == 0 {
        fxosc * m / f64::from(1u32 << 21)
    } else {
        fxosc * (256.0 + m) * f64::from(1u32 << e) / f64::from(1u32 << 22)
    }
}

/// Low-pass taps for `cutoff_hz` at `rate_hz`, normalized to unit DC gain.
fn lowpass(rate_hz: f64, cutoff_hz: f64) -> Vec<f64> {
    let fc = cutoff_hz / rate_hz;
    let mid = (TAPS - 1) as f64 / 2.0;
    let mut h: Vec<f64> = (0..TAPS)
        .map(|n| {
            let t = n as f64 - mid;
            let sinc = if t == 0.0 { 2.0 * fc } else { (2.0 * PI * fc * t).sin() / (PI * t) };
            sinc * (0.54 - 0.46 * (2.0 * PI * n as f64 / (TAPS - 1) as f64).cos())
        })
        .collect();
    let sum: f64 = h.iter().sum();
    h.iter_mut().for_each(|v| *v /= sum);
    h
}

/// Mix the capture down by `mix_hz`, low-pass it and decimate it by
/// [`DECIMATE`]: complex samples at `rate_hz / DECIMATE`.
fn baseband(iq: &[u8], rate_hz: f64, mix_hz: f64) -> Vec<(f32, f32)> {
    let taps = lowpass(rate_hz, CUTOFF_HZ);
    let samples = iq.len() / 2;
    let mut out = Vec::with_capacity(samples / DECIMATE + 1);
    // The newest TAPS mixed samples, written round-robin at `head`.
    let mut ring = vec![(0.0f64, 0.0f64); TAPS];
    let mut head = 0;
    // The mixer's phasor, rotated by `step` each sample and renormalized
    // now and then so rounding cannot grow or shrink it.
    let (ss, sc) = (-2.0 * PI * mix_hz / rate_hz).sin_cos();
    let (mut pr, mut pi) = (1.0f64, 0.0f64);
    for n in 0..samples {
        let i = f64::from(iq[2 * n]) - 127.5;
        let q = f64::from(iq[2 * n + 1]) - 127.5;
        ring[head] = (i * pr - q * pi, i * pi + q * pr);
        head = (head + 1) % TAPS;
        (pr, pi) = (pr * sc - pi * ss, pr * ss + pi * sc);
        if n % 1024 == 0 {
            let norm = (pr * pr + pi * pi).sqrt();
            pr /= norm;
            pi /= norm;
        }
        if n >= TAPS && n % DECIMATE == 0 {
            let (mut ar, mut ai) = (0.0, 0.0);
            for (k, h) in taps.iter().enumerate() {
                let (r, j) = ring[(head + k) % TAPS];
                ar += h * r;
                ai += h * j;
            }
            out.push((ar as f32, ai as f32));
        }
    }
    out
}

/// Find and measure the packets in an `rtl_sdr` capture taken at `rate_hz`
/// samples a second, with the commanded frequency `mix_hz` above the
/// tuned center.
pub fn analyze(iq: &[u8], rate_hz: f64, mix_hz: f64) -> Result<Analysis, String> {
    let fs = rate_hz / DECIMATE as f64;
    let y = baseband(iq, rate_hz, mix_hz);
    if y.len() < 64 * SMOOTH {
        return Err(format!("capture too short: {} samples", iq.len() / 2));
    }
    let clipped = iq.iter().filter(|&&b| b == 0 || b == 255).count() as f64 / iq.len() as f64;

    // Smoothed power, centered on each sample.
    let p: Vec<f64> = y.iter().map(|&(r, i)| f64::from(r * r + i * i)).collect();
    let mut smooth = vec![0.0f64; p.len()];
    let mut acc: f64 = p[..SMOOTH].iter().sum();
    for n in 0..p.len() - SMOOTH {
        smooth[n + SMOOTH / 2] = acc / SMOOTH as f64;
        acc += p[n + SMOOTH] - p[n];
    }
    let mut sorted = smooth[SMOOTH..smooth.len() - SMOOTH].to_vec();
    sorted.sort_by(f64::total_cmp);
    let floor = sorted[sorted.len() / 2].max(f64::MIN_POSITIVE);
    let threshold = floor * 10f64.powf(DETECT_DB / 10.0);

    // Runs above the threshold, merged across short dips.
    let mut runs: Vec<(usize, usize)> = Vec::new();
    let mut n = 0;
    while n < smooth.len() {
        if smooth[n] > threshold {
            let start = n;
            while n < smooth.len() && smooth[n] > threshold {
                n += 1;
            }
            match runs.last_mut() {
                Some(last) if ((start - last.1) as f64) < MERGE_GAP_S * fs => last.1 = n,
                _ => runs.push((start, n)),
            }
        } else {
            n += 1;
        }
    }

    let mut bursts = Vec::new();
    for (a, b) in runs {
        if ((b - a) as f64) < MIN_BURST_S * fs {
            continue;
        }
        // Edges: 6 dB below the run's median power, searched outward.
        let mut inside = smooth[a..b].to_vec();
        inside.sort_by(f64::total_cmp);
        let level = inside[inside.len() / 2];
        let edge = level / 4.0;
        let mut s = a;
        while s > 0 && smooth[s - 1] > edge {
            s -= 1;
        }
        let mut e = b;
        while e < smooth.len() && smooth[e] > edge {
            e += 1;
        }
        while s < e && smooth[s] <= edge {
            s += 1;
        }
        while e > s && smooth[e - 1] <= edge {
            e -= 1;
        }

        // Instantaneous frequency over the middle of the packet.
        let trim = ((e - s) as f64 * EDGE_TRIM) as usize;
        let (fa, fb) = (s + trim.max(1), e - trim);
        let freq: Vec<f64> = (fa..fb)
            .map(|k| {
                let (r1, i1) = (f64::from(y[k].0), f64::from(y[k].1));
                let (r0, i0) = (f64::from(y[k - 1].0), f64::from(y[k - 1].1));
                let step = (i1 * r0 - r1 * i0).atan2(r1 * r0 + i1 * i0);
                step * fs / (2.0 * PI)
            })
            .collect();
        if freq.is_empty() {
            continue;
        }
        let offset = freq.iter().sum::<f64>() / freq.len() as f64;
        let mut swing: Vec<f64> = freq.iter().map(|f| (f - offset).abs()).collect();
        swing.sort_by(f64::total_cmp);

        bursts.push(Burst {
            start_s: s as f64 / fs,
            len_s: (e - s) as f64 / fs,
            snr_db: 10.0 * (level / floor).log10(),
            offset_hz: offset,
            deviation_hz: swing[swing.len() / 2],
        });
    }

    // A full-scale complex sine has power 127.5^2 per sample.
    let floor_dbfs = 10.0 * (floor / (127.5 * 127.5)).log10();
    Ok(Analysis {
        bursts,
        floor_dbfs,
        clipped,
        duration_s: (iq.len() / 2) as f64 / rate_hz,
    })
}

fn load_config(toml: Option<&str>) -> Config {
    match toml.and_then(|t| fs::read_to_string(t).ok()) {
        Some(text) => Config::parse(&text).0,
        None => Config::default(),
    }
}

/// `bursts <capture> <rate_hz> [<toml>]`: find and measure the packets in a
/// capture tuned by `carrier-tune`, and compare them with what the config
/// commands.
pub fn run(args: &[String]) -> Result<(), String> {
    let (Some(path), Some(rate)) = (args.first(), args.get(1)) else {
        return Err("bursts needs <capture> <rate_hz> [<toml>]".into());
    };
    let rate_hz: f64 = rate.parse().map_err(|_| format!("bad sample rate {rate}"))?;
    let cfg = load_config(args.get(2).map(String::as_str));
    let iq = fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let a = analyze(&iq, rate_hz, f64::from(TUNE_OFFSET_HZ))?;

    let air = Rate::from_altos(cfg.cc1200_rate).unwrap_or(Rate::Baud38400);
    let want_len_s = f64::from(packet_airtime_us(air, u32::from(PACKET_LEN))) / 1e6;
    let want_dev = configured_deviation_hz(air);
    println!(
        "capture      {:.1} s at {:.3} Msps, noise floor {:.1} dBFS, clipped {:.3} %",
        a.duration_s,
        rate_hz / 1e6,
        a.floor_dbfs,
        a.clipped * 100.0
    );
    println!(
        "commanded    {:.3} MHz, {} baud, {}-symbol packets of {:.2} ms, +/-{:.2} kHz deviation",
        f64::from(cfg.cc1200_freq_khz) / 1000.0,
        air.symbols_per_s(),
        packet_symbols(u32::from(PACKET_LEN)),
        want_len_s * 1e3,
        want_dev / 1e3
    );
    println!("packets      {}", a.bursts.len());
    if !a.bursts.is_empty() {
        println!("   start s   length ms   snr dB   offset Hz   deviation kHz");
    }
    for b in &a.bursts {
        println!(
            "{:>10.3} {:>11.2} {:>8.1} {:>+11.0} {:>15.2}",
            b.start_s,
            b.len_s * 1e3,
            b.snr_db,
            b.offset_hz,
            b.deviation_hz / 1e3
        );
    }
    let gaps: Vec<String> = a
        .bursts
        .windows(2)
        .map(|w| format!("{:.2}", w[1].start_s - w[0].start_s))
        .collect();
    if !gaps.is_empty() {
        println!("intervals s  {}", gaps.join(" "));
    }

    if a.clipped > 0.001 {
        eprintln!("warning: the receiver is clipping; add attenuation or lower the gain and capture again");
    }
    if a.bursts.is_empty() {
        eprintln!(
            "warning: no packets; is a callsign set (the CC1200 stays silent without one), the board awake and the cable connected?"
        );
    }
    for b in &a.bursts {
        if (b.len_s - want_len_s).abs() > 0.1 * want_len_s {
            eprintln!(
                "warning: the packet at {:.3} s lasts {:.2} ms, not {:.2}: another rate, or not this board",
                b.start_s,
                b.len_s * 1e3,
                want_len_s * 1e3
            );
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    const RATE: f64 = 1_024_000.0;

    /// A noisy `rtl_sdr`-style capture of `secs` seconds with 2-FSK packets
    /// of `len_s` at `starts`: carrier at `mix + offset` Hz, `baud` symbols
    /// a second of random bits, +/-`dev` Hz, peak amplitude `amp` ADC steps.
    fn capture(secs: f64, starts: &[f64], len_s: f64, offset: f64, dev: f64, amp: f64) -> Vec<u8> {
        let mut seed = 0x2545_f491u32;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            seed
        };
        let baud = 38_400.0;
        let samples = (secs * RATE) as usize;
        let mut iq = Vec::with_capacity(2 * samples);
        let mut phase = 0.0f64;
        let mut bit = false;
        let mut symbol = usize::MAX;
        for n in 0..samples {
            let t = n as f64 / RATE;
            let on = starts.iter().any(|&s| t >= s && t < s + len_s);
            let (mut i, mut q) = (0.0, 0.0);
            if on {
                let k = (t * baud) as usize;
                if k != symbol {
                    symbol = k;
                    bit = rnd() & 1 == 1;
                }
                let f = f64::from(TUNE_OFFSET_HZ) + offset + if bit { dev } else { -dev };
                phase += 2.0 * PI * f / RATE;
                (i, q) = (amp * phase.cos(), amp * phase.sin());
            }
            for v in [i, q] {
                let noise = f64::from(rnd()) / f64::from(u32::MAX) - 0.5;
                iq.push((127.5 + v + 2.0 * noise).round().clamp(0.0, 255.0) as u8);
            }
        }
        iq
    }

    #[test]
    fn finds_and_measures_two_packets() {
        let len = 16.25e-3;
        let iq = capture(0.6, &[0.1, 0.4], len, -3_000.0, 20_500.0, 30.0);
        let a = analyze(&iq, RATE, f64::from(TUNE_OFFSET_HZ)).unwrap();
        assert_eq!(a.bursts.len(), 2, "{a:?}");
        for (b, start) in a.bursts.iter().zip([0.1, 0.4]) {
            assert!((b.start_s - start).abs() < 0.2e-3, "{b:?}");
            assert!((b.len_s - len).abs() < 0.3e-3, "{b:?}");
            assert!((b.offset_hz + 3_000.0).abs() < 500.0, "{b:?}");
            assert!((b.deviation_hz - 20_500.0).abs() < 1_500.0, "{b:?}");
            assert!(b.snr_db > 20.0, "{b:?}");
        }
        assert_eq!(a.clipped, 0.0);
    }

    #[test]
    fn noise_alone_has_no_packets() {
        let a = analyze(&capture(0.3, &[], 0.0, 0.0, 0.0, 0.0), RATE, f64::from(TUNE_OFFSET_HZ)).unwrap();
        assert!(a.bursts.is_empty(), "{a:?}");
    }

    #[test]
    fn rejects_a_short_capture() {
        assert!(analyze(&[127; 200], RATE, f64::from(TUNE_OFFSET_HZ)).is_err());
    }

    #[test]
    fn deviations_follow_the_driver() {
        assert!((configured_deviation_hz(Rate::Baud38400) - 20_520.0).abs() < 5.0);
        assert!((configured_deviation_hz(Rate::Baud9600) - 5_130.0).abs() < 5.0);
        assert!((configured_deviation_hz(Rate::Baud2400) - 1_507.0).abs() < 5.0);
    }
}
