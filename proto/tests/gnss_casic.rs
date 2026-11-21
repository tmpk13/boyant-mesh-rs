//! CASIC frames byte for byte. The expected frames come from documents and
//! hardware where they exist: the Quectel L76K GNSS Protocol Specification
//! V1.1 section 3.2 (worked examples, an AT6558R module), Meshtastic PR
//! 3610's log of an ATGM336H acknowledging its commands, and the CASIC
//! specification's `$PCAS` examples. The rest were worked by hand from the
//! checksum rule, `(id << 24) + (class << 16) + length` plus the payload's
//! little-endian words, and checked with a separate Python implementation.

mod gnss_casic {
    use boyant_proto::gnss::casic::{
        self, Ack, CfgAction, Command, DynamicModel, Error, Frame, NavxConfig, NmeaMsg,
        OutputRates, PortConfig, Restart,
    };

    fn hex(s: &str) -> Vec<u8> {
        s.split_whitespace()
            .map(|b| u8::from_str_radix(b, 16).unwrap())
            .collect()
    }

    fn bytes(c: Command) -> Vec<u8> {
        c.as_bytes().to_vec()
    }

    fn frame(bytes: &[u8]) -> Frame<'_> {
        casic::decode(bytes).unwrap_or_else(|e| panic!("{bytes:02X?}: {e:?}"))
    }

    #[test]
    fn cfg_prt_matches_the_l76k_examples() {
        // L76K section 3.2.2.1: the query, and "the current UART port baud
        // rate to 9600 bps" with all four protocols and 8N1.
        assert_eq!(
            bytes(casic::cfg_prt_query()),
            hex("BA CE 00 00 06 00 00 00 06 00")
        );
        let set = PortConfig {
            port: PortConfig::THIS_PORT,
            protocols: PortConfig::BINARY_IN
                | PortConfig::TEXT_IN
                | PortConfig::BINARY_OUT
                | PortConfig::TEXT_OUT,
            mode: PortConfig::MODE_8N1,
            baud: 9600,
        };
        assert_eq!(
            bytes(casic::cfg_prt(&set)),
            hex("BA CE 08 00 06 00 FF 33 C0 08 80 25 00 00 87 59 C6 08")
        );
        // The two answers to the query printed there.
        let uart0 = hex("BA CE 08 00 06 00 00 FF C0 08 80 25 00 00 88 24 C7 08");
        let uart1 = hex("BA CE 08 00 06 00 01 07 C0 08 00 C2 01 00 09 C9 C7 08");
        assert_eq!(
            PortConfig::parse(&frame(&uart0)),
            Some(PortConfig {
                port: 0,
                protocols: 0xFF,
                mode: 0x08C0,
                baud: 9600
            })
        );
        assert_eq!(
            PortConfig::parse(&frame(&uart1)),
            Some(PortConfig {
                port: 1,
                protocols: 0x07,
                mode: 0x08C0,
                baud: 115_200
            })
        );
    }

    #[test]
    fn cfg_msg_matches_the_l76k_and_hardware() {
        // L76K section 3.2.2.2 and Meshtastic's log: GGA once per fix.
        assert_eq!(
            bytes(casic::cfg_msg(NmeaMsg::Gga, 1)),
            hex("BA CE 04 00 06 01 4E 00 01 00 52 00 07 01")
        );
        // Meshtastic's log: RMC once per fix, acknowledged by an ATGM336H.
        assert_eq!(
            bytes(casic::cfg_msg(NmeaMsg::Rmc, 1)),
            hex("BA CE 04 00 06 01 4E 04 01 00 52 04 07 01")
        );
        // By hand.
        assert_eq!(
            bytes(casic::cfg_msg(NmeaMsg::Gsv, 5)),
            hex("BA CE 04 00 06 01 4E 03 05 00 52 03 0B 01")
        );
        assert_eq!(
            bytes(casic::cfg_msg(NmeaMsg::Gll, 0)),
            hex("BA CE 04 00 06 01 4E 01 00 00 52 01 06 01")
        );
        assert_eq!(
            bytes(casic::cfg_msg(NmeaMsg::Zda, 0)),
            hex("BA CE 04 00 06 01 4E 08 00 00 52 08 06 01")
        );
        assert_eq!(
            bytes(casic::cfg_msg(NmeaMsg::Ant, 1)),
            hex("BA CE 04 00 06 01 4E 11 01 00 52 11 07 01")
        );
    }

    #[test]
    fn cfg_rate_matches_the_l76k_and_hardware() {
        // Meshtastic's log: 1000 ms, acknowledged.
        assert_eq!(
            bytes(casic::cfg_rate(1000)),
            hex("BA CE 04 00 06 04 E8 03 00 00 EC 03 06 04")
        );
        // L76K section 3.2.2.4: "The fix rate is 2 Hz", and the query.
        assert_eq!(
            bytes(casic::cfg_rate(500)),
            hex("BA CE 04 00 06 04 F4 01 00 00 F8 01 06 04")
        );
        assert_eq!(
            bytes(casic::cfg_rate_query()),
            hex("BA CE 00 00 06 04 00 00 06 04")
        );
        // By hand: 5 Hz, the AT6558R's fastest.
        assert_eq!(
            bytes(casic::cfg_rate(200)),
            hex("BA CE 04 00 06 04 C8 00 00 00 CC 00 06 04")
        );
    }

    #[test]
    fn cfg_navx_sets_and_queries_the_dynamic_model() {
        // By hand: mask bit 0 only, dyModel 5 (airborne, below 1 g), the
        // other 39 bytes zero; checksum 0x0706002C + 1 + 5.
        let mut want = hex("BA CE 2C 00 06 07 01 00 00 00 05");
        want.extend([0; 39]);
        want.extend(hex("32 00 06 07"));
        let set = casic::cfg_navx(&NavxConfig::dynamic_model_only(DynamicModel::Airborne1g));
        assert_eq!(bytes(set), want);
        assert_eq!(set.as_bytes().len(), 54);
        // Meshtastic's log: mask 0x103 (model, fix mode, systems), the
        // automotive model, automatic 2D/3D, GPS+BeiDou+GLONASS; an
        // ATGM336H acknowledged it.
        let meshtastic = NavxConfig {
            mask: NavxConfig::APPLY_DYNAMIC_MODEL
                | NavxConfig::APPLY_FIX_MODE
                | NavxConfig::APPLY_NAV_SYSTEM,
            dynamic_model: DynamicModel::Automotive.as_u8(),
            fix_mode: 3,
            nav_system: 7,
            ..NavxConfig::default()
        };
        let mut want = hex("BA CE 2C 00 06 07 03 01 00 00 03 03 00 00 00 00 00 00 00 07");
        want.extend([0; 30]);
        want.extend(hex("32 0B 06 07"));
        assert_eq!(bytes(casic::cfg_navx(&meshtastic)), want);
        assert_eq!(
            bytes(casic::cfg_navx_query()),
            hex("BA CE 00 00 06 07 00 00 06 07")
        );
    }

    #[test]
    fn a_navx_answer_reads_back_field_by_field() {
        // By hand: every documented mask bit, the airborne model, the floats
        // 0.0, 1.0, 25.0, 25.0, 100.0, 300.0 and 0.0.
        let answer = hex(
            "BA CE 2C 00 06 07 EF 3F 00 00 05 03 03 1E 0A 00 00 05 14 07 02 00 \
             00 00 00 00 00 00 80 3F 00 00 C8 41 00 00 C8 41 00 00 C8 42 00 00 96 43 00 00 00 00 \
             3E 4A 79 73",
        );
        let navx = NavxConfig::parse(&frame(&answer)).unwrap();
        assert_eq!(
            navx,
            NavxConfig {
                mask: 0x3FEF,
                dynamic_model: 5,
                fix_mode: 3,
                min_svs: 3,
                max_svs: 30,
                min_cn0: 10,
                reserved: 0,
                init_fix_3d: 0,
                min_elevation_deg: 5,
                dr_limit_s: 20,
                nav_system: 7,
                wn_rollover: 2,
                fixed_alt_bits: 0,
                fixed_alt_var_bits: 0x3F80_0000,
                pdop_max_bits: 0x41C8_0000,
                tdop_max_bits: 0x41C8_0000,
                pacc_max_bits: 0x42C8_0000,
                tacc_max_bits: 0x4396_0000,
                static_hold_bits: 0,
            }
        );
        assert_eq!(navx.model(), Some(DynamicModel::Airborne1g));
        assert_eq!(NavxConfig::from_payload(&navx.to_payload()), Some(navx));
        // The query itself (no payload) and other messages are not answers.
        assert_eq!(
            NavxConfig::parse(&frame(&hex("BA CE 00 00 06 07 00 00 06 07"))),
            None
        );
        assert_eq!(
            NavxConfig::parse(&frame(&hex("BA CE 04 00 06 04 F4 01 00 00 F8 01 06 04"))),
            None
        );
        // A negative minimum elevation survives the round trip.
        let low = NavxConfig {
            min_elevation_deg: -5,
            ..navx
        };
        assert_eq!(
            NavxConfig::from_payload(&low.to_payload())
                .unwrap()
                .min_elevation_deg,
            -5
        );
    }

    #[test]
    fn cfg_cfg_saves_everything() {
        // By hand: mask 0x003F, mode 1 (save).
        assert_eq!(
            bytes(casic::cfg_cfg(casic::CFG_ALL, CfgAction::Save)),
            hex("BA CE 04 00 06 05 3F 00 01 00 43 00 07 05")
        );
    }

    #[test]
    fn acks_and_naks_name_the_message_answered() {
        // L76K section 3.2: ACK-ACK for CFG-PRT, CFG-MSG, CFG-RST, CFG-RATE.
        for (text, id) in [
            ("BA CE 04 00 05 01 06 00 00 00 0A 00 05 01", 0x00),
            ("BA CE 04 00 05 01 06 01 00 00 0A 01 05 01", 0x01),
            ("BA CE 04 00 05 01 06 02 00 00 0A 02 05 01", 0x02),
            ("BA CE 04 00 05 01 06 04 00 00 0A 04 05 01", 0x04),
        ] {
            let bytes = hex(text);
            assert_eq!(
                Ack::parse(&frame(&bytes)),
                Some(Ack {
                    class: 0x06,
                    id,
                    accepted: true
                })
            );
        }
        // By hand: ACK-NACK for CFG-NAVX.
        let nak = hex("BA CE 04 00 05 00 06 07 00 00 0A 07 05 00");
        assert_eq!(
            Ack::parse(&frame(&nak)),
            Some(Ack {
                class: 0x06,
                id: 0x07,
                accepted: false
            })
        );
        // Not ACKs.
        assert_eq!(
            Ack::parse(&frame(&hex("BA CE 00 00 06 07 00 00 06 07"))),
            None
        );
        assert_eq!(
            Ack::parse(&Frame {
                class: 0x05,
                id: 0x02,
                payload: &[6, 7, 0, 0]
            }),
            None
        );
        assert_eq!(
            Ack::parse(&Frame {
                class: 0x05,
                id: 0x01,
                payload: &[6]
            }),
            None
        );
    }

    #[test]
    fn decode_refuses_what_is_not_one_whole_frame() {
        let good = hex("BA CE 04 00 05 01 06 00 00 00 0A 00 05 01");
        assert!(casic::decode(&good).is_ok());
        let mut bad = good.clone();
        bad[13] ^= 1;
        assert_eq!(casic::decode(&bad), Err(Error::Checksum));
        let mut bad = good.clone();
        bad[7] ^= 0x80;
        assert_eq!(casic::decode(&bad), Err(Error::Checksum));
        assert_eq!(casic::decode(&good[1..]), Err(Error::Sync));
        assert_eq!(casic::decode(&good[..13]), Err(Error::Length));
        assert_eq!(casic::decode(&good[..5]), Err(Error::Length));
        assert_eq!(casic::decode(&[]), Err(Error::Sync));
        let mut long = good.clone();
        long.push(0);
        assert_eq!(casic::decode(&long), Err(Error::Length));
        // A length that is not a multiple of 4.
        assert_eq!(
            casic::decode(&hex("BA CE 03 00 05 01 06 00 00 00 0A 00 05")),
            Err(Error::Length)
        );
    }

    #[test]
    fn the_checksum_wraps() {
        let payload = [0xFF; 8];
        let sum = casic::checksum(0x06, 0x07, &payload);
        assert_eq!(
            sum,
            0x0706_0008u32
                .wrapping_add(0xFFFF_FFFF)
                .wrapping_add(0xFFFF_FFFF)
        );
    }

    #[test]
    fn pcas_commands_match_the_specifications_examples() {
        let text = |c: Command| String::from_utf8(c.as_bytes().to_vec()).unwrap();
        // CASIC V4.2.0.3 section 1.6.
        assert_eq!(text(casic::pcas00_save()), "$PCAS00*01\r\n");
        assert_eq!(text(casic::pcas01_baud(9600).unwrap()), "$PCAS01,1*1D\r\n");
        assert_eq!(
            text(casic::pcas01_baud(115_200).unwrap()),
            "$PCAS01,5*19\r\n"
        );
        assert_eq!(casic::pcas01_baud(256_000), None);
        assert_eq!(text(casic::pcas02_interval(1000)), "$PCAS02,1000*2E\r\n");
        // V3.6 section 1.6.4's example: everything but ZDA.
        let all_but_zda = OutputRates {
            gga: 1,
            gll: 1,
            gsa: 1,
            gsv: 1,
            rmc: 1,
            vtg: 1,
            zda: 0,
            ant: 1,
        };
        assert_eq!(
            text(casic::pcas03_outputs(&all_but_zda).unwrap()),
            "$PCAS03,1,1,1,1,1,1,0,1*03\r\n"
        );
        assert_eq!(
            casic::pcas03_outputs(&OutputRates {
                gsv: 10,
                ..all_but_zda
            }),
            None
        );
        assert_eq!(text(casic::pcas04_systems(3).unwrap()), "$PCAS04,3*1A\r\n");
        assert_eq!(text(casic::pcas04_systems(1).unwrap()), "$PCAS04,1*18\r\n");
        assert_eq!(text(casic::pcas04_systems(2).unwrap()), "$PCAS04,2*1B\r\n");
        assert_eq!(casic::pcas04_systems(0), None);
        assert_eq!(casic::pcas04_systems(8), None);
        assert_eq!(
            text(casic::pcas10_restart(Restart::Hot)),
            "$PCAS10,0*1C\r\n"
        );
        assert_eq!(
            text(casic::pcas10_restart(Restart::Warm)),
            "$PCAS10,1*1D\r\n"
        );
        assert_eq!(
            text(casic::pcas10_restart(Restart::Cold)),
            "$PCAS10,2*1E\r\n"
        );
        assert_eq!(
            text(casic::pcas10_restart(Restart::Factory)),
            "$PCAS10,3*1F\r\n"
        );
        // V6.3.2 section 2.7.10, and Tiny4FSK's airborne command.
        assert_eq!(
            text(casic::pcas11_dynamic_model(DynamicModel::Portable)),
            "$PCAS11,0*1D\r\n"
        );
        assert_eq!(
            text(casic::pcas11_dynamic_model(DynamicModel::Automotive)),
            "$PCAS11,3*1E\r\n"
        );
        assert_eq!(
            text(casic::pcas11_dynamic_model(DynamicModel::Airborne1g)),
            "$PCAS11,5*18\r\n"
        );
        // The balloon's output set in one command.
        assert_eq!(
            text(casic::pcas03_outputs(&OutputRates::BALLOON).unwrap()),
            "$PCAS03,1,0,1,5,1,0,0,1*07\r\n"
        );
    }

    #[test]
    fn dynamic_models_round_trip_their_numbers() {
        for v in 0..=7 {
            assert_eq!(DynamicModel::from_u8(v).map(DynamicModel::as_u8), Some(v));
        }
        assert_eq!(DynamicModel::from_u8(8), None);
        assert_eq!(DynamicModel::Airborne1g.as_u8(), 5);
    }
}
