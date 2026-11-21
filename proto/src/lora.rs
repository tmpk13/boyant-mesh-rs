//! LoRa PHY arithmetic: time on air, for the mesh's bounds and the energy
//! model.
//!
//! The formula is Semtech's (SX1261/2 data sheet section 6.1.4; AN1200.13):
//! a symbol is 2^SF / BW; the preamble is n + 4.25 symbols; the payload is
//! 8 symbols plus ceil((8 PL - 4 SF + 28 + 16 CRC - 20 IH) / (4 (SF - 2 DE)))
//! times (CR + 4), where IH is 1 for an implicit header and DE 1 with the
//! low-data-rate optimization, which the SX126x needs when a symbol is 16 ms
//! or longer.

/// A LoRa modulation and packet setting.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Phy {
    /// Spreading factor, 5 to 12.
    pub sf: u8,
    /// Bandwidth in kHz: 125, 250 or 500 here.
    pub bw_khz: u16,
    /// Coding rate denominator, 5 to 8 (4/5 to 4/8).
    pub cr: u8,
    /// Preamble symbols.
    pub preamble: u16,
    pub crc: bool,
    pub explicit_header: bool,
}

impl Phy {
    /// The symbol time in microseconds.
    pub const fn symbol_us(&self) -> u32 {
        (1u32 << self.sf) * 1000 / self.bw_khz as u32
    }

    /// Whether the low-data-rate optimization is on: symbols of 16 ms or
    /// more (SX1261/2 data sheet section 6.1.1.4).
    pub const fn ldro(&self) -> bool {
        self.symbol_us() >= 16_000
    }

    /// Time on air of a `len`-byte payload, microseconds.
    pub const fn airtime_us(&self, len: usize) -> u32 {
        let sf = self.sf as i64;
        let de = if self.ldro() { 1 } else { 0 };
        let ih = if self.explicit_header { 0 } else { 1 };
        let crc = if self.crc { 1 } else { 0 };
        let num = 8 * len as i64 - 4 * sf + 28 + 16 * crc - 20 * ih;
        let den = 4 * (sf - 2 * de);
        let blocks = if num > 0 { (num + den - 1) / den } else { 0 };
        let payload_syms = 8 + blocks * (self.cr as i64);
        let sym = self.symbol_us() as i64;
        // (preamble + 4.25) symbols, in quarter symbols to stay integral.
        let preamble_us = (4 * self.preamble as i64 + 17) * sym / 4;
        (preamble_us + payload_syms * sym) as u32
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn phy(sf: u8, bw_khz: u16) -> Phy {
        Phy {
            sf,
            bw_khz,
            cr: 5,
            preamble: 8,
            crc: true,
            explicit_header: true,
        }
    }

    #[test]
    fn airtimes_match_semtechs_calculator() {
        // Reference values from the formula as Semtech's LoRa calculator
        // gives them (CR 4/5, 8 symbol preamble, explicit header, CRC on).
        // SF7 125 kHz, 10 bytes: 41.216 ms.
        assert_eq!(phy(7, 125).airtime_us(10), 41_216);
        // SF12 125 kHz, 10 bytes, LDRO on: 991.232 ms.
        assert_eq!(phy(12, 125).airtime_us(10), 991_232);
        // SF9 500 kHz, 46 bytes, by hand: a symbol is 1.024 ms; the payload
        // is 8 + ceil((368 - 36 + 28 + 16) / 36) * 5 = 63 symbols and the
        // preamble 12.25, so 75.25 symbols are 77.056 ms.
        assert_eq!(phy(9, 500).airtime_us(46), 77_056);
    }

    #[test]
    fn ldro_turns_on_at_16_ms_symbols() {
        assert!(!phy(11, 250).ldro());
        assert!(phy(11, 125).ldro());
        assert!(phy(12, 125).ldro());
        assert!(!phy(12, 500).ldro());
    }
}
