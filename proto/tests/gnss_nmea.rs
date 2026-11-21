//! NMEA sentences one at a time: the examples printed in the CASIC
//! specification (whose checksums all verify, except one noted below), the
//! empty fields of a receiver without a fix, the NMEA 4.0 and 4.10
//! variants, and the coordinate conversion at its edges.

mod gnss_nmea {
    use boyant_proto::gnss::nmea::{
        self, Antenna, Date, Error, Gga, Gsa, Gsv, GsvSat, Rmc, Sentence, Talker, TimeOfDay, Txt,
        Zda, coordinate_e7, parse,
    };

    /// A line with its checksum computed, for sentences made up here.
    fn line(body: &str) -> String {
        format!("${body}*{:02X}", nmea::checksum(body.as_bytes()))
    }

    fn time(hour: u8, minute: u8, second: u8, millis: u16) -> Option<TimeOfDay> {
        Some(TimeOfDay {
            hour,
            minute,
            second,
            millis,
        })
    }

    fn gga(s: &str) -> Gga {
        match parse(s) {
            Ok(Sentence::Gga(g)) => g,
            other => panic!("{s}: {other:?}"),
        }
    }

    fn rmc(s: &str) -> Rmc {
        match parse(s) {
            Ok(Sentence::Rmc(r)) => r,
            other => panic!("{s}: {other:?}"),
        }
    }

    fn gsa(s: &str) -> Gsa {
        match parse(s) {
            Ok(Sentence::Gsa(g)) => g,
            other => panic!("{s}: {other:?}"),
        }
    }

    fn gsv(s: &str) -> Gsv {
        match parse(s) {
            Ok(Sentence::Gsv(g)) => g,
            other => panic!("{s}: {other:?}"),
        }
    }

    fn txt(s: &str) -> Txt<'_> {
        match parse(s) {
            Ok(Sentence::Txt(t)) => t,
            other => panic!("{s}: {other:?}"),
        }
    }

    #[test]
    fn the_specifications_gga_example() {
        // CASIC V4.2.0.3 section 1.5.1.
        let g = gga("$GPGGA,235316.000,2959.9925,S,12000.0090,E,1,06,1.21,62.77,M,0.00,M,,*7B");
        assert_eq!(
            g,
            Gga {
                talker: Talker::Gps,
                time: time(23, 53, 16, 0),
                lat_e7: Some(-299_998_750),
                lon_e7: Some(1_200_001_500),
                quality: 1,
                sats_used: Some(6),
                hdop_c: Some(121),
                alt_cm: Some(6277),
                geoid_sep_cm: Some(0),
            }
        );
    }

    #[test]
    fn the_v6_gga_example_with_five_decimals_and_hundredths() {
        // V6.3.2 section 2.5.1: two decimals of seconds, five of minutes.
        let g = gga("$GNGGA,025029.00,3011.16504,N,12009.38696,E,1,27,0.6,93.96,M,7.05,M,,*77");
        assert_eq!(g.talker, Talker::Gnss);
        assert_eq!(g.time, time(2, 50, 29, 0));
        assert_eq!(g.lat_e7, Some(301_860_840));
        assert_eq!(g.lon_e7, Some(1_201_564_493)); // 120.15644933...
        assert_eq!(
            (g.sats_used, g.hdop_c, g.alt_cm, g.geoid_sep_cm),
            (Some(27), Some(60), Some(9396), Some(705))
        );
    }

    #[test]
    fn a_receiver_without_a_fix_prints_empty_fields() {
        let g = gga("$GNGGA,,,,,,0,00,25.5,,,,,,*64");
        assert_eq!(
            g,
            Gga {
                talker: Talker::Gnss,
                time: None,
                lat_e7: None,
                lon_e7: None,
                quality: 0,
                sats_used: Some(0),
                hdop_c: Some(2550),
                alt_cm: None,
                geoid_sep_cm: None,
            }
        );
        let r = rmc("$GNRMC,,V,,,,,,,,,,N,V*37");
        assert_eq!(
            r,
            Rmc {
                talker: Talker::Gnss,
                time: None,
                status_valid: false,
                lat_e7: None,
                lon_e7: None,
                speed_cms: None,
                course_cdeg: None,
                date: None,
                mode: Some(b'N'),
                nav_status: Some(b'V'),
            }
        );
        let a = gsa(&line("GNGSA,A,1,,,,,,,,,,,,,25.5,25.5,25.5,1"));
        assert_eq!(
            (a.fix_type, a.sv_count, a.pdop_c, a.system_id),
            (1, 0, Some(2550), Some(1))
        );
        let v = gsv(&line("GPGSV,1,1,00,0"));
        assert_eq!(
            (v.total, v.number, v.in_view, v.sat_count, v.signal_id),
            (1, 1, 0, 0, Some(0))
        );
        let zda = line("GNZDA,,,,,00,00");
        let z = parse(&zda).unwrap();
        assert_eq!(
            z,
            Sentence::Zda(Zda {
                talker: Talker::Gnss,
                time: None,
                date: None
            })
        );
    }

    #[test]
    fn a_short_sentence_reads_like_one_with_empty_trailing_fields() {
        let g = gga(&line("GPGGA,123519,4807.038,N,01131.000,E,1"));
        assert_eq!((g.quality, g.sats_used, g.alt_cm), (1, None, None));
        assert_eq!(g.lat_e7, Some(481_173_000));
        assert_eq!(g.lon_e7, Some(115_166_667)); // 11 + 31/60
    }

    #[test]
    fn the_specifications_rmc_example_and_nmea_4_10s_extra_field() {
        // CASIC V4.2.0.3 section 1.5.5: NMEA 4.0, no navigation status.
        let r = rmc("$GPRMC,235316.000,A,2959.9925,S,12000.0090,E,0.009,75.020,020711,,,A*45");
        assert!(r.status_valid);
        assert_eq!(r.time, time(23, 53, 16, 0));
        assert_eq!(
            (r.lat_e7, r.lon_e7),
            (Some(-299_998_750), Some(1_200_001_500))
        );
        assert_eq!(r.speed_cms, Some(0)); // 0.009 kn is 0.46 cm/s
        assert_eq!(r.course_cdeg, Some(7502));
        assert_eq!(
            r.date,
            Some(Date {
                year: 2011,
                month: 7,
                day: 2
            })
        );
        assert_eq!((r.mode, r.nav_status), (Some(b'A'), None));
        // Recorded AT6558R output: NMEA 4.10 adds the navigation status.
        let r = rmc("$GNRMC,055234.200,A,4739.71890,N,12219.58362,W,0.00,286.35,050826,,,A,V*11");
        assert_eq!((r.mode, r.nav_status), (Some(b'A'), Some(b'V')));
        assert_eq!(
            r.date,
            Some(Date {
                year: 2026,
                month: 8,
                day: 5
            })
        );
        assert_eq!(r.time, time(5, 52, 34, 200));
    }

    #[test]
    fn rmc_speeds_become_cm_per_second() {
        let speed = |knots: &str| {
            rmc(&line(&format!(
                "GNRMC,120000.000,A,,,,,{knots},,010126,,,A"
            )))
            .speed_cms
        };
        assert_eq!(speed("0.00"), Some(0));
        assert_eq!(speed("1.000"), Some(51));
        assert_eq!(speed("97.19"), Some(5000)); // a jet stream: 49.999 m/s
        assert_eq!(speed("194.384"), Some(10000)); // 100.0000 m/s
        assert_eq!(speed(""), None);
    }

    #[test]
    fn the_specifications_gsa_example_and_the_4_10_system_id() {
        // CASIC V4.2.0.3 section 1.5.3, NMEA 4.0: one GSA per system.
        let a = gsa("$GPGSA,A,3,05,21,31,12,18,29,,,,,,,2.56,1.21,2.25*01");
        assert_eq!(a.selection, Some(b'A'));
        assert_eq!(a.fix_type, 3);
        assert_eq!(&a.svids[..usize::from(a.sv_count)], [5, 21, 31, 12, 18, 29]);
        assert_eq!(
            (a.pdop_c, a.hdop_c, a.vdop_c, a.system_id),
            (Some(256), Some(121), Some(225), None)
        );
        // Recorded: NMEA 4.10, GN with the system ID (2: GLONASS).
        let a = gsa("$GNGSA,A,3,73,84,83,,,,,,,,,,1.5,0.9,1.2,2*3F");
        assert_eq!(
            (a.talker, a.sv_count, a.system_id),
            (Talker::Gnss, 3, Some(2))
        );
        assert_eq!(&a.svids[..3], [73, 84, 83]);
    }

    #[test]
    fn the_specifications_gsv_sequence() {
        // CASIC V4.2.0.3 section 1.5.4: ten satellites in three sentences.
        let first = gsv("$GPGSV,3,1,10,25,68,053,47,21,59,306,49,29,56,161,49,31,36,265,49*79");
        assert_eq!(
            (first.total, first.number, first.in_view, first.sat_count),
            (3, 1, 10, 4)
        );
        assert_eq!(
            first.sats[0],
            GsvSat {
                svid: 25,
                elevation_deg: Some(68),
                azimuth_deg: Some(53),
                cn0: Some(47)
            }
        );
        let last = gsv("$GPGSV,3,3,10,14,00,000,03,16,00,000,27*7C");
        assert_eq!((last.number, last.sat_count, last.signal_id), (3, 2, None));
        assert_eq!(last.sats[1].cn0, Some(27));
    }

    #[test]
    fn gsv_takes_untracked_satellites_and_missing_angles() {
        // Recorded AT6558R output: satellite 08 with no elevation or
        // azimuth, satellite 24 not tracked, the signal ID last.
        let v = gsv("$GPGSV,3,1,12,01,17,083,03,02,20,056,27,07,18,123,25,08,,,15,0*58");
        assert_eq!(
            v.sats[3],
            GsvSat {
                svid: 8,
                elevation_deg: None,
                azimuth_deg: None,
                cn0: Some(15)
            }
        );
        assert_eq!(v.signal_id, Some(0));
        let v = gsv("$GPGSV,3,3,12,20,47,263,22,22,78,280,15,24,07,305,,30,57,127,31,0*61");
        assert_eq!(v.sats[2].cn0, None);
        let v = gsv("$GLGSV,3,3,10,71,23,216,,72,43,277,,0*7A");
        assert_eq!(
            (v.talker, v.sat_count, v.sats[1].svid),
            (Talker::Glonass, 2, 72)
        );
        // BeiDou under BD, and NMEA 4.11's GB.
        assert_eq!(
            gsv("$BDGSV,1,1,03,13,19,043,17,27,38,127,33,37,36,091,24,0*49").talker,
            Talker::Beidou
        );
        assert_eq!(
            gsv(&line("GBGSV,1,1,01,38,40,100,30,1")).talker,
            Talker::Beidou
        );
        // A negative elevation, and a hex signal ID (BeiDou B2I is B).
        let v = gsv(&line("GBGSV,1,1,01,59,-3,100,30,B"));
        assert_eq!(
            (v.sats[0].elevation_deg, v.signal_id),
            (Some(-3), Some(0xB))
        );
    }

    #[test]
    fn zda_carries_a_four_digit_year() {
        assert_eq!(
            parse("$GPZDA,235316.000,02,07,2011,00,00*51"),
            Ok(Sentence::Zda(Zda {
                talker: Talker::Gps,
                time: time(23, 53, 16, 0),
                date: Some(Date {
                    year: 2011,
                    month: 7,
                    day: 2
                }),
            }))
        );
    }

    #[test]
    fn txt_antenna_status_and_boot_notices() {
        assert_eq!(
            txt("$GPTXT,01,01,01,ANTENNA OPEN*25").antenna(),
            Some(Antenna::Open)
        );
        assert_eq!(
            txt("$GPTXT,01,01,01,ANTENNA OK*35").antenna(),
            Some(Antenna::Ok)
        );
        assert_eq!(
            txt("$GPTXT,01,01,01,ANTENNA SHORT*63").antenna(),
            Some(Antenna::Short)
        );
        // V4.2.0.3 section 1.5.9 prints `$GPTXT,01,01,01,01,ANTENNA OPEN*25`;
        // its checksum is that of the line without the extra field, so the
        // extra field is a misprint. Read either way:
        assert_eq!(
            parse("$GPTXT,01,01,01,01,ANTENNA OPEN*25"),
            Err(Error::Checksum)
        );
        assert_eq!(
            txt(&line("GPTXT,01,01,01,01,ANTENNA OPEN")).antenna(),
            Some(Antenna::Open)
        );
        // The product notices of CASIC V3.6 section 1.5.8, commas and all.
        for notice in [
            "$GPTXT,01,01,02,MA=CASIC*27",
            "$GPTXT,01,01,02,IC=ATGB03+ATGR201*71",
            "$GPTXT,01,01,02,SW=URANUS2,V2.2.1.0*1D",
            "$GPTXT,01,01,02,TB=2013-06-20,13:02:49*43",
            "$GPTXT,01,01,02,MO=GB*77",
            "$GPTXT,01,01,02,CI=00000000*7A",
        ] {
            let t = txt(notice);
            assert!(t.is_boot_banner(), "{notice}");
            assert_eq!(t.antenna(), None);
        }
        let t = txt("$GPTXT,01,01,02,SW=URANUS2,V2.2.1.0*1D");
        assert_eq!(
            (t.total, t.number, t.kind, t.text),
            (1, 1, 2, "SW=URANUS2,V2.2.1.0")
        );
        assert!(!txt("$GPTXT,01,01,01,ANTENNA OK*35").is_boot_banner());
    }

    #[test]
    fn sentences_this_module_does_not_read_pass_as_other() {
        assert_eq!(
            parse("$GPGLL,2959.9925,S,12000.0090,E,235316.000,A,A*4E"),
            Ok(Sentence::Other("GPGLL"))
        );
        assert_eq!(
            parse("$GPVTG,75.20,T,,M,0.009,N,0.017,K,A*02"),
            Ok(Sentence::Other("GPVTG"))
        );
        assert_eq!(
            parse("$GNDHV,021150.000,0.03,0.006,-0.042,-0.026,0.06*65"),
            Ok(Sentence::Other("GNDHV"))
        );
        assert_eq!(parse("$PCAS10,0*1C"), Ok(Sentence::Other("PCAS10")));
    }

    #[test]
    fn framing_and_checksum_errors() {
        let good = "$GNGGA,,,,,,0,00,25.5,,,,,,*64";
        assert!(parse(good).is_ok());
        assert!(parse(&format!("{good}\r\n")).is_ok());
        assert_eq!(
            parse("$GNGGA,,,,,,0,00,25.5,,,,,,*65"),
            Err(Error::Checksum)
        );
        assert_eq!(parse("$GNGGA,,,,,,0,00,25.5,,,,,,*6"), Err(Error::Framing));
        assert_eq!(parse("$GNGGA,,,,,,0,00,25.5,,,,,,*6G"), Err(Error::Framing));
        assert_eq!(parse("$GNGGA,,,,,,0,00,25.5,,,,,,"), Err(Error::Framing));
        assert_eq!(parse("GNGGA,,,,,,0,00,25.5,,,,,,*64"), Err(Error::Framing));
        assert_eq!(
            parse("$GNGGA,,,,,,0,00,25.5,,,,,,*64 "),
            Err(Error::Framing)
        );
        assert_eq!(
            parse("$GNGGA,,,,,,0,00,25.5,,,,,,*64".to_lowercase().as_str()),
            Err(Error::Checksum)
        );
        // Lower-case hex digits are accepted.
        assert!(
            parse("$GPGGA,235316.000,2959.9925,S,12000.0090,E,1,06,1.21,62.77,M,0.00,M,,*7b")
                .is_ok()
        );
        assert_eq!(parse(&line("GN,1,2")), Err(Error::Address));
        assert_eq!(parse(&line("gngga,1,2")), Err(Error::Address));
        // Non-ASCII text is refused before anything is read.
        let accented = format!("$GPTXT,01,01,02,{}*00", char::from_u32(0xE9).unwrap());
        assert_eq!(parse(&accented), Err(Error::Framing));
    }

    #[test]
    fn a_malformed_field_is_named_by_its_number() {
        // Fields numbered from the address, as in CASIC's tables: GGA's
        // time is field 2, latitude 3, its hemisphere 4, altitude 10.
        assert_eq!(
            parse(&line("GNGGA,25xx16.000,,,,,0,00,,,,,,,")),
            Err(Error::Field(2))
        );
        assert_eq!(
            parse(&line("GNGGA,235316.000,9100.0000,N,,,0,00,,,,,,,")),
            Err(Error::Field(3))
        );
        assert_eq!(
            parse(&line("GNGGA,235316.000,4000.0000,X,,,0,00,,,,,,,")),
            Err(Error::Field(4))
        );
        assert_eq!(
            parse(&line("GNGGA,235316.000,,,,,1,05,1.0,12.3.4,M,,,,")),
            Err(Error::Field(10))
        );
        assert_eq!(
            parse(&line("GNRMC,235316.000,X,,,,,,,,,,N,V")),
            Err(Error::Field(3))
        );
        assert_eq!(
            parse(&line("GNRMC,235316.000,A,,,,,,,321311,,,A")),
            Err(Error::Field(10))
        );
        assert_eq!(
            parse(&line("GPGSV,1,1,04,12,90,360,4x")),
            Err(Error::Field(8))
        );
        assert_eq!(
            parse(&line("GPGSV,1,1,04,12,91,000,40")),
            Err(Error::Field(6))
        );
        // Two fields over: neither four per satellite nor a signal ID.
        assert_eq!(
            parse(&line("GPGSV,1,1,04,12,45,000,40,1,2")),
            Err(Error::Field(10))
        );
        // GSA needs its twelve satellite fields and three DOPs.
        assert_eq!(
            parse(&line("GPGSA,A,3,05,21,2.56,1.21,2.25")),
            Err(Error::Field(9))
        );
    }

    #[test]
    fn coordinates_are_exact_to_a_tenth_of_a_microdegree() {
        // The zeros, both signs.
        assert_eq!(coordinate_e7("0000.00000", "N"), Some(0));
        assert_eq!(coordinate_e7("0000.00000", "S"), Some(0));
        assert_eq!(coordinate_e7("00000.0000", "W"), Some(0));
        // 89.9999999 and 179.9999999: 59.999994 minutes.
        assert_eq!(coordinate_e7("8959.999994", "N"), Some(899_999_999));
        assert_eq!(coordinate_e7("8959.999994", "S"), Some(-899_999_999));
        assert_eq!(coordinate_e7("17959.999994", "E"), Some(1_799_999_999));
        assert_eq!(coordinate_e7("17959.999994", "W"), Some(-1_799_999_999));
        // The poles and the antimeridian themselves, and one step past.
        assert_eq!(coordinate_e7("9000.000000", "N"), Some(900_000_000));
        assert_eq!(coordinate_e7("18000.000000", "W"), Some(-1_800_000_000));
        assert_eq!(coordinate_e7("9000.000006", "N"), None);
        assert_eq!(coordinate_e7("18000.000006", "E"), None);
        // 59.9999999 minutes is 0.99999999833 degree: up to the next degree.
        assert_eq!(coordinate_e7("8959.9999999", "N"), Some(900_000_000));
        // Exactly half a step (3e-6 minute = 0.5e-7 degree) rounds away
        // from zero; just under it rounds toward.
        assert_eq!(coordinate_e7("0000.000003", "N"), Some(1));
        assert_eq!(coordinate_e7("0000.000003", "S"), Some(-1));
        assert_eq!(coordinate_e7("0000.0000029", "S"), Some(0));
        // Nine decimals of minutes, and digits past the ninth dropped.
        assert_eq!(coordinate_e7("4739.718901234", "N"), Some(476_619_817));
        assert_eq!(coordinate_e7("0000.0000029999999", "N"), Some(0));
        // Any number of decimals, or none.
        assert_eq!(coordinate_e7("4807", "N"), Some(481_166_667));
        assert_eq!(coordinate_e7("4807.", "N"), Some(481_166_667));
        assert_eq!(coordinate_e7("4807.0", "N"), Some(481_166_667));
        assert_eq!(coordinate_e7("4807.038", "N"), Some(481_173_000));
        assert_eq!(coordinate_e7("4807.0380", "N"), Some(481_173_000));
        assert_eq!(coordinate_e7("4807.03800", "N"), Some(481_173_000));
        // Leading zeros dropped by the receiver still read right.
        assert_eq!(coordinate_e7("807.038", "N"), Some(81_173_000));
        // Malformed.
        assert_eq!(coordinate_e7("4860.0000", "N"), None); // 60 minutes
        assert_eq!(coordinate_e7("-4807.038", "N"), None);
        assert_eq!(coordinate_e7("48O7.038", "N"), None);
        assert_eq!(coordinate_e7("12345.678", "N"), None); // five digits of latitude
        assert_eq!(coordinate_e7("4807.038", "X"), None);
        assert_eq!(coordinate_e7("", "N"), None);
    }

    #[test]
    fn every_minute_value_rounds_like_exact_arithmetic() {
        // m thousandths of a minute are m / 60000 degree, so m * 10000 / 60
        // in 1e-7 degree: compare the conversion with that rational,
        // rounded half up, across a whole degree of latitude and of
        // longitude.
        for m in (0..60_000u64).step_by(7) {
            let field = format!("45{:02}.{:03}", m / 1000, m % 1000);
            let exact = (2 * m * 10_000 + 60) / 120 + 450_000_000;
            assert_eq!(coordinate_e7(&field, "N"), Some(exact as i32), "{field}");
            let field = format!("179{:02}.{:03}", m / 1000, m % 1000);
            let exact = (2 * m * 10_000 + 60) / 120 + 1_790_000_000;
            assert_eq!(coordinate_e7(&field, "W"), Some(-(exact as i32)), "{field}");
        }
    }

    #[test]
    fn high_altitudes_fit() {
        let g = gga(&line(
            "GNGGA,180000.000,4000.0,N,10500.0,W,1,12,0.8,34999.9,M,-17.2,M,,",
        ));
        assert_eq!(g.alt_cm, Some(3_499_990));
        let g = gga(&line(
            "GNGGA,180000.000,4000.0,N,10500.0,W,1,12,0.8,45000.12,M,-17.2,M,,",
        ));
        assert_eq!(g.alt_cm, Some(4_500_012));
        let g = gga(&line(
            "GNGGA,180000.000,4000.0,N,10500.0,W,1,12,0.8,-415.5,M,-17.2,M,,",
        ));
        assert_eq!(g.alt_cm, Some(-41_550));
    }

    #[test]
    fn dates_and_times_are_checked() {
        let date = |d: &str| rmc(&line(&format!("GNRMC,120000.000,A,,,,,,,{d},,,A"))).date;
        assert_eq!(
            date("291299"),
            Some(Date {
                year: 1999,
                month: 12,
                day: 29
            })
        );
        assert_eq!(
            date("010180"),
            Some(Date {
                year: 1980,
                month: 1,
                day: 1
            })
        );
        assert_eq!(
            date("311279"),
            Some(Date {
                year: 2079,
                month: 12,
                day: 31
            })
        );
        assert_eq!(
            parse(&line("GNRMC,120000.000,A,,,,,,,001326,,,A")),
            Err(Error::Field(10))
        );
        assert_eq!(
            parse(&line("GNRMC,120000.000,A,,,,,,,01012,,,A")),
            Err(Error::Field(10))
        );
        assert_eq!(
            rmc(&line("GNRMC,235960.000,A,,,,,,,311216,,,A")).time,
            time(23, 59, 60, 0)
        );
        assert_eq!(
            parse(&line("GNRMC,236000.000,A,,,,,,,311216,,,A")),
            Err(Error::Field(2))
        );
    }
}
