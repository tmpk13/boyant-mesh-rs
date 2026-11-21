//! Whole logs through the whole read path: bytes into the splitter, lines
//! into the NMEA parser, sentences into the fix accumulator.
//!
//! The logs in `tests/data/gnss/`:
//!
//! - `l76k_nmea.log` and `l76k_dual.log`: excerpts of gpsd's recordings of
//!   a Quectel L76K (an AT6558R) in Seattle, NMEA only at 5 Hz, and NMEA
//!   with CASIC binary NAV frames interleaved at 1 Hz. Real receiver
//!   output, BSD-2-clause, header kept.
//! - `flight_35km.nmea`: a synthesized flight from Boulder to 35 km and
//!   down, in the balloon's output set (GGA, three GSA, GSV every fifth
//!   epoch, RMC, the antenna TXT), north and west.
//! - `south_east.nmea`: synthesized NMEA 4.0 style output (GPGSA and BDGSA,
//!   no signal or system IDs, four decimals of minutes), south and east,
//!   with the equator, the prime meridian, the antimeridian and a pole.
//! - `cold_start.nmea`: a synthesized power-up: the product notices, every
//!   field empty, the time without a fix, the first fix.
//!
//! Each has a `.expect` file with every epoch's fix and satellites, made by
//! an independent reader (`tests/data/gnss/generate.py`: Python, exact
//! rational arithmetic), which also writes the synthesized logs; the test
//! renders each epoch in the same format and compares line by line.

mod gnss_logs {
    use boyant_proto::gnss::casic::Frame;
    use boyant_proto::gnss::epoch::{Epoch, FixAccumulator};
    use boyant_proto::gnss::nmea::{self, Antenna, Sentence};
    use boyant_proto::gnss::stream::{Item, Splitter};
    use boyant_proto::gnss::{DOP_UNKNOWN, UtcTime};
    use std::collections::BTreeMap;
    use std::fmt::Write as _;
    use std::path::PathBuf;

    fn data(name: &str) -> Vec<u8> {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("tests/data/gnss")
            .join(name);
        std::fs::read(&path).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
    }

    /// The log without its leading `#` comment lines.
    fn body(bytes: &[u8]) -> &[u8] {
        let mut at = 0;
        while bytes[at..].starts_with(b"#") {
            at += bytes[at..].iter().position(|&b| b == b'\n').unwrap() + 1;
        }
        &bytes[at..]
    }

    #[derive(Default)]
    struct Run {
        epochs: Vec<Epoch>,
        sentences: Vec<String>,
        frames: BTreeMap<(u8, u8), usize>,
        parse_errors: Vec<(String, nmea::Error)>,
        antenna: Vec<Antenna>,
        banners: usize,
        fixes: FixAccumulator,
    }

    impl Run {
        fn line(&mut self, line: &str) {
            self.sentences.push(line.to_string());
            match nmea::parse(line) {
                Ok(sentence) => {
                    if let Sentence::Txt(txt) = &sentence {
                        if txt.is_boot_banner() {
                            self.banners += 1;
                        }
                        if let Some(a) = txt.antenna() {
                            self.antenna.push(a);
                        }
                    }
                    if let Some(epoch) = self.fixes.push(&sentence) {
                        self.epochs.push(epoch);
                    }
                }
                Err(e) => self.parse_errors.push((line.to_string(), e)),
            }
        }

        fn frame(&mut self, frame: &Frame) {
            *self.frames.entry((frame.class, frame.id)).or_default() += 1;
        }
    }

    /// Feeds `bytes` in chunks of `chunk` bytes, as a DMA ring would.
    fn run(bytes: &[u8], chunk: usize) -> (Run, Splitter) {
        let mut splitter = Splitter::new();
        let mut run = Run::default();
        for piece in bytes.chunks(chunk) {
            splitter.feed(piece, |item| match item {
                Item::Nmea(line) => run.line(line),
                Item::Casic(frame) => run.frame(&frame),
            });
        }
        (run, splitter)
    }

    fn render(e: &Epoch) -> String {
        let f = &e.fix;
        let mut s = String::new();
        match f.time {
            Some(t) => write!(
                s,
                "time={:02}:{:02}:{:02}.{:03}",
                t.hour, t.minute, t.second, t.millis
            ),
            None => write!(s, "time=-"),
        }
        .unwrap();
        match (f.time, f.date_valid) {
            (Some(t), true) => write!(s, " date={:04}-{:02}-{:02}", t.year, t.month, t.day),
            _ => write!(s, " date=-"),
        }
        .unwrap();
        let dop = |v: u16| {
            if v == DOP_UNKNOWN {
                "-".to_string()
            } else {
                v.to_string()
            }
        };
        write!(
            s,
            " valid={} three_d={} used={} lat={} lon={} alt={} speed={} course={} pdop={} hdop={} vdop={} in_view={}",
            u8::from(f.valid),
            u8::from(f.three_d),
            f.sats_used,
            f.lat_e7,
            f.lon_e7,
            f.alt_cm,
            f.ground_speed_cms,
            f.course_cdeg,
            dop(f.pdop_c),
            dop(f.hdop_c),
            dop(f.vdop_c),
            e.in_view,
        )
        .unwrap();
        match e.geoid_sep_cm {
            Some(g) => write!(s, " geoid={g}"),
            None => write!(s, " geoid=-"),
        }
        .unwrap();
        match &e.satellites {
            None => write!(s, " sats=-").unwrap(),
            Some(sats) => {
                let list: Vec<String> = sats
                    .as_slice()
                    .iter()
                    .map(|x| format!("{}:{}", x.svid, x.cn0))
                    .collect();
                write!(s, " sats={}", list.join(",")).unwrap();
            }
        }
        s
    }

    /// Compares a run with its `.expect` file.
    fn check(run: &Run, splitter: &Splitter, expect: &str) {
        let text = String::from_utf8(data(expect)).unwrap();
        let mut epochs = Vec::new();
        let mut end = None;
        let mut frames = None;
        for line in text.lines() {
            if line.starts_with('#') {
                continue;
            } else if let Some(rest) = line.strip_prefix("end ") {
                end = Some(rest.to_string());
            } else if let Some(rest) = line.strip_prefix("frames ") {
                frames = Some(rest.to_string());
            } else {
                epochs.push(line.to_string());
            }
        }
        assert!(
            run.parse_errors.is_empty(),
            "{expect}: {:?}",
            run.parse_errors
        );
        for (i, (want, got)) in epochs.iter().zip(&run.epochs).enumerate() {
            assert_eq!(&render(got), want, "{expect}: epoch {i}");
        }
        assert_eq!(run.epochs.len(), epochs.len(), "{expect}: epoch count");
        let stats = run.fixes.stats();
        let got_end = format!(
            "lines={} epochs={} dropped={}",
            splitter.stats().lines,
            stats.epochs,
            stats.dropped
        );
        assert_eq!(Some(got_end), end, "{expect}: totals");
        if let Some(want) = frames {
            let got: Vec<String> = run
                .frames
                .iter()
                .map(|((c, i), n)| format!("{c:02x}{i:02x}={n}"))
                .collect();
            assert_eq!(got.join(" "), want, "{expect}: frames");
        } else {
            assert!(run.frames.is_empty());
        }
        let s = splitter.stats();
        assert_eq!(
            (s.bad_checksum, s.truncated, s.overruns, s.garbage),
            (0, 0, 0, 0),
            "{expect}: {s:?}"
        );
        assert_eq!(
            (s.frame_bad_checksum, s.frames_skipped),
            (0, 0),
            "{expect}: {s:?}"
        );
    }

    #[test]
    fn recorded_l76k_nmea_matches_its_expectations() {
        let log = data("l76k_nmea.log");
        let (run, splitter) = run(body(&log), 64);
        check(&run, &splitter, "l76k_nmea.expect");
        // The recording starts inside an epoch: its GSV and RMC have no
        // GGA, and that RMC is the one dropped epoch.
        assert_eq!(run.fixes.stats().dropped, 1);
        assert_eq!(run.fixes.antenna(), Some(Antenna::Ok));
        let first = run.epochs[0].fix;
        // $GNGGA,055234.200,4739.71890,N,12219.58362,W,1,14,0.9,76.5,M,-21.6,M,,*4A
        assert_eq!(
            (first.lat_e7, first.lon_e7, first.alt_cm),
            (476_619_817, -1_223_263_937, 7650)
        );
        assert!(first.valid && first.three_d);
        let t = first.time.unwrap();
        assert_eq!(
            t,
            UtcTime {
                year: 2026,
                month: 8,
                day: 5,
                hour: 5,
                minute: 52,
                second: 34,
                millis: 200
            }
        );
        assert_eq!(t.unix_seconds(), Some(1_785_909_154));
    }

    #[test]
    fn recorded_nmea_with_binary_frames_interleaved_splits_cleanly() {
        let log = data("l76k_dual.log");
        for chunk in [1, 7, 64, 4096] {
            let (run, splitter) = run(body(&log), chunk);
            check(&run, &splitter, "l76k_dual.expect");
        }
        // BeiDou-3 PRN 38, past the u-blox table, is in this sky.
        let (run, _) = run(body(&log), 64);
        let sats = run.epochs[0].satellites.unwrap();
        assert!(sats.as_slice().iter().any(|s| s.svid == 164), "{sats:?}");
    }

    #[test]
    fn a_flight_to_35_km_reads_exactly() {
        let log = data("flight_35km.nmea");
        let (run, splitter) = run(&log, 32);
        check(&run, &splitter, "flight_35km.expect");
        assert!(run.epochs.iter().all(|e| e.fix.valid && e.fix.three_d));
        let top = run.epochs.iter().map(|e| e.fix.alt_cm).max().unwrap();
        assert_eq!(top, 3_500_000);
        assert!(
            run.epochs
                .iter()
                .filter(|e| e.fix.alt_cm > 3_000_000)
                .count()
                >= 30
        );
        // North and west of the origin throughout.
        assert!(
            run.epochs
                .iter()
                .all(|e| e.fix.lat_e7 > 0 && e.fix.lon_e7 < 0)
        );
        // GSV every fifth epoch; the satellites persist in between.
        assert!(run.epochs[0].satellites.is_some() && run.epochs[1].satellites.is_none());
        assert_eq!(
            run.fixes.satellites(),
            &run.epochs.iter().rev().find_map(|e| e.satellites).unwrap()
        );
        let launch = run.epochs[0].fix.time.unwrap();
        assert_eq!(launch.unix_seconds(), Some(1_781_964_000)); // 2026-06-20 14:00:00
    }

    #[test]
    fn southern_and_eastern_hemispheres_in_nmea_4_0() {
        let log = data("south_east.nmea");
        let (run, splitter) = run(&log, 100);
        check(&run, &splitter, "south_east.expect");
        let fixes: Vec<_> = run.epochs.iter().map(|e| e.fix).collect();
        assert_eq!(
            (fixes[0].lat_e7, fixes[0].lon_e7),
            (-349_285_000, 1_386_007_000)
        );
        // Either side of the equator and the prime meridian, by 4e-5 degree.
        assert_eq!((fixes[3].lat_e7, fixes[3].lon_e7), (-400, 400));
        assert_eq!((fixes[4].lat_e7, fixes[4].lon_e7), (400, -400));
        assert_eq!((fixes[5].lat_e7, fixes[5].lon_e7), (0, 0));
        // Either side of the antimeridian, and on it.
        assert_eq!(fixes[6].lon_e7, 1_799_999_600);
        assert_eq!(fixes[7].lon_e7, -1_799_999_600);
        assert_eq!(fixes[8].lon_e7, 1_800_000_000);
        assert_eq!(fixes[9].lat_e7, -899_999_600);
        // Below sea level, and a 2D fix.
        assert_eq!(fixes[0].alt_cm, -1250);
        assert!(fixes[4].valid && !fixes[4].three_d);
        // NMEA 4.0 date and time: 2011-07-02 03:15:00.500
        assert_eq!(fixes[0].time.unwrap().unix_seconds(), Some(1_309_576_500));
    }

    #[test]
    fn a_cold_start_reads_as_no_fix_until_the_first_one() {
        let log = data("cold_start.nmea");
        let (run, splitter) = run(&log, 16);
        check(&run, &splitter, "cold_start.expect");
        assert_eq!(run.banners, 5);
        assert_eq!(run.antenna.first(), Some(&Antenna::Open));
        assert_eq!(run.fixes.antenna(), Some(Antenna::Open));
        assert!(run.antenna.contains(&Antenna::Ok));
        let fixes: Vec<_> = run.epochs.iter().map(|e| e.fix).collect();
        // Every field empty: no time, no fix, DOPs at the receiver's 25.5.
        assert!(
            fixes[..3]
                .iter()
                .all(|f| !f.valid && f.time.is_none() && f.hdop_c == 2550)
        );
        // The time comes before the fix.
        assert!(!fixes[3].valid && fixes[3].time.is_some() && fixes[3].date_valid);
        assert!(fixes[5].valid && fixes[5].three_d);
    }

    #[test]
    fn every_line_parses_in_every_log() {
        for name in [
            "l76k_nmea.log",
            "flight_35km.nmea",
            "south_east.nmea",
            "cold_start.nmea",
        ] {
            let log = data(name);
            let (run, _) = run(body(&log), 512);
            assert!(
                run.parse_errors.is_empty(),
                "{name}: {:?}",
                run.parse_errors
            );
            assert!(run.sentences.len() > 50, "{name}");
        }
    }
}
