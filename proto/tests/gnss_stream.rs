//! The splitter against damaged and mixed streams: corrupted, truncated
//! and overlong lines, garbage between items, binary frames next to text,
//! frames with a bad checksum, frames too large to keep, and a sync pair
//! that is not a frame. After each, the next good item must come through.

mod gnss_stream {
    use boyant_proto::gnss::casic;
    use boyant_proto::gnss::stream::{Item, LINE_CAPACITY, Splitter, Stats};

    const GGA: &str = "$GNGGA,055234.200,4739.71890,N,12219.58362,W,1,14,0.9,76.5,M,-21.6,M,,*4A";
    const RMC: &str = "$GNRMC,055234.200,A,4739.71890,N,12219.58362,W,0.00,286.35,050826,,,A,V*11";
    const TXT: &str = "$GPTXT,01,01,01,ANTENNA OK*35";
    /// ACK-ACK for CFG-PRT (Quectel L76K GNSS Protocol Specification V1.1,
    /// section 3.2.2.1).
    const ACK: [u8; 14] = [
        0xBA, 0xCE, 0x04, 0x00, 0x05, 0x01, 0x06, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x05, 0x01,
    ];

    /// What came out: lines as text, frames as their bytes' class and id.
    #[derive(Debug, PartialEq)]
    enum Out {
        Line(String),
        Frame(u8, u8, Vec<u8>),
    }

    fn split(bytes: &[u8]) -> (Vec<Out>, Stats) {
        let mut s = Splitter::new();
        let mut out = Vec::new();
        s.feed(bytes, |item| match item {
            Item::Nmea(line) => out.push(Out::Line(line.to_string())),
            Item::Casic(f) => out.push(Out::Frame(f.class, f.id, f.payload.to_vec())),
        });
        (out, s.stats())
    }

    fn line(s: &str) -> Out {
        Out::Line(s.to_string())
    }

    fn ack() -> Out {
        Out::Frame(0x05, 0x01, vec![0x06, 0x00, 0x00, 0x00])
    }

    fn stream(parts: &[&[u8]]) -> Vec<u8> {
        parts.concat()
    }

    fn crlf(s: &str) -> Vec<u8> {
        format!("{s}\r\n").into_bytes()
    }

    #[test]
    fn clean_lines_and_frames_come_out_in_order() {
        let bytes = stream(&[&crlf(GGA), &ACK, &crlf(RMC), &crlf(TXT)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(GGA), ack(), line(RMC), line(TXT)]);
        assert_eq!(
            stats,
            Stats {
                lines: 3,
                frames: 1,
                ..Stats::default()
            }
        );
    }

    #[test]
    fn any_chunking_gives_the_same_items() {
        let bytes = stream(&[
            &crlf(GGA),
            &ACK,
            &crlf(RMC),
            &ACK,
            &ACK,
            GGA.as_bytes(),
            &ACK,
            &crlf(TXT),
        ]);
        let (whole, _) = split(&bytes);
        for size in 1..=bytes.len() {
            let mut s = Splitter::new();
            let mut out = Vec::new();
            for chunk in bytes.chunks(size) {
                s.feed(chunk, |item| match item {
                    Item::Nmea(l) => out.push(Out::Line(l.to_string())),
                    Item::Casic(f) => out.push(Out::Frame(f.class, f.id, f.payload.to_vec())),
                });
            }
            assert_eq!(out, whole, "chunks of {size}");
        }
        assert_eq!(whole.len(), 8);
    }

    #[test]
    fn a_corrupted_line_is_counted_and_skipped() {
        let corrupted = GGA.replace("4739.71890", "4739.71899");
        let bytes = stream(&[&crlf(&corrupted), &crlf(RMC)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(RMC)]);
        assert_eq!((stats.bad_checksum, stats.lines), (1, 1));
    }

    #[test]
    fn a_line_without_a_checksum_is_counted_as_bad() {
        let bytes = stream(&[b"$GNGGA,,,,,,0,00,25.5,,,,,,\r\n", &crlf(TXT)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(TXT)]);
        assert_eq!(stats.bad_checksum, 1);
    }

    #[test]
    fn a_truncated_line_gives_way_to_the_next() {
        // The GGA stops mid-field and the RMC starts at once.
        let bytes = stream(&[&GGA.as_bytes()[..30], &crlf(RMC)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(RMC)]);
        assert_eq!((stats.truncated, stats.lines), (1, 1));
        // Cut short by a binary frame.
        let bytes = stream(&[&GGA.as_bytes()[..30], &ACK, &crlf(TXT)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [ack(), line(TXT)]);
        assert_eq!((stats.truncated, stats.frames), (1, 1));
    }

    #[test]
    fn a_whole_line_without_its_crlf_still_counts() {
        // The CR LF lost, the checksum complete: hand it out.
        let bytes = stream(&[GGA.as_bytes(), RMC.as_bytes(), &ACK, TXT.as_bytes(), &ACK]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(GGA), line(RMC), ack(), line(TXT), ack()]);
        assert_eq!((stats.truncated, stats.lines, stats.frames), (0, 3, 2));
    }

    #[test]
    fn garbage_between_items_is_skipped_and_counted() {
        let bytes = stream(&[
            b"\x00\x13\xff junk",
            &crlf(GGA),
            b"\x7f\x80\x81",
            &ACK,
            b"zz",
            &crlf(TXT),
        ]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(GGA), ack(), line(TXT)]);
        assert_eq!(stats.garbage, 8 + 3 + 2);
    }

    #[test]
    fn a_control_byte_inside_a_line_drops_it() {
        let mut bad = crlf(GGA);
        bad[20] = 0x07;
        let bytes = stream(&[&bad, &crlf(TXT)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(TXT)]);
        assert_eq!(stats.truncated, 1);
    }

    #[test]
    fn long_lines_are_kept_up_to_the_capacity() {
        // Past NMEA's 82 characters but inside the buffer.
        let body = format!("GPTXT,01,01,02,{}", "X".repeat(LINE_CAPACITY - 4 - 15));
        let text = format!(
            "${body}*{:02X}",
            boyant_proto::gnss::nmea::checksum(body.as_bytes())
        );
        assert_eq!(text.len(), LINE_CAPACITY);
        let (out, stats) = split(&crlf(&text));
        assert_eq!(out, [line(&text)]);
        assert_eq!(stats.overruns, 0);
        // One more character overruns; the next line survives.
        let body = format!("{body}X");
        let text = format!(
            "${body}*{:02X}",
            boyant_proto::gnss::nmea::checksum(body.as_bytes())
        );
        let bytes = stream(&[&crlf(&text), &crlf(TXT)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(TXT)]);
        assert_eq!((stats.overruns, stats.lines), (1, 1));
        // An endless line, then a frame: the frame survives.
        let bytes = stream(&[b"$", &[b'A'; 1000], &ACK, &crlf(TXT)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [ack(), line(TXT)]);
        assert_eq!(stats.overruns, 1);
    }

    #[test]
    fn a_frame_with_a_bad_checksum_is_counted_and_skipped() {
        let mut bad = ACK;
        bad[12] ^= 0x10;
        let bytes = stream(&[&bad, &crlf(GGA)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(GGA)]);
        assert_eq!((stats.frame_bad_checksum, stats.frames), (1, 0));
    }

    #[test]
    fn a_frame_too_large_to_keep_is_skipped_whole() {
        // 300 bytes of NAV payload, with text and sync bytes inside it that
        // must not be mistaken for items.
        let mut payload = Vec::new();
        while payload.len() < 300 {
            payload.extend_from_slice(b"$GPTXT,01*00\r\n\xba\xce");
        }
        payload.truncate(300);
        let sum = casic::checksum(0x01, 0x20, &payload);
        let mut frame = vec![0xBA, 0xCE, 44, 1, 0x01, 0x20];
        frame.extend_from_slice(&payload);
        frame.extend_from_slice(&sum.to_le_bytes());
        let bytes = stream(&[&frame, &crlf(GGA)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(GGA)]);
        assert_eq!(
            (stats.frames_skipped, stats.garbage, stats.lines),
            (1, 0, 1)
        );
    }

    #[test]
    fn a_sync_pair_with_an_impossible_length_is_not_a_frame() {
        // Length 3: not a multiple of 4. The six header bytes are garbage.
        let bytes = stream(&[&[0xBA, 0xCE, 0x03, 0x00, 0x05, 0x01], &crlf(GGA)]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(GGA)]);
        assert_eq!(stats.garbage, 6);
        // Past the protocol's 2 KB.
        let bytes = stream(&[&[0xBA, 0xCE, 0x04, 0x10, 0x05, 0x01], &crlf(GGA)]);
        let (out, _) = split(&bytes);
        assert_eq!(out, [line(GGA)]);
    }

    #[test]
    fn a_lone_first_sync_byte_does_not_eat_what_follows() {
        // Three stray 0xBA: one before the line, two before the frame's own.
        let bytes = stream(&[&[0xBA], &crlf(GGA), &[0xBA, 0xBA], &ACK]);
        let (out, stats) = split(&bytes);
        assert_eq!(out, [line(GGA), ack()]);
        assert_eq!(stats.garbage, 3);
    }

    #[test]
    fn reset_forgets_a_partial_item() {
        let mut s = Splitter::new();
        s.feed(&GGA.as_bytes()[..40], |_| panic!("nothing is whole yet"));
        s.reset();
        let mut got = Vec::new();
        s.feed(&crlf(TXT), |item| {
            if let Item::Nmea(l) = item {
                got.push(l.to_string());
            }
        });
        assert_eq!(got, [TXT]);
    }

    #[test]
    fn push_hands_out_each_item_once() {
        let mut s = Splitter::new();
        let bytes = stream(&[&crlf(TXT), &ACK]);
        let mut items = 0;
        for &b in &bytes {
            if s.push(b).is_some() {
                items += 1;
            }
        }
        assert_eq!(items, 2);
        assert_eq!(s.stats().lines + s.stats().frames, 2);
    }
}
