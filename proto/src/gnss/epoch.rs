//! Sentences of one navigation epoch gathered into a [`Fix`].
//!
//! The receiver prints each epoch in a fixed order: GGA, GLL, GSA (one per
//! system), GSV (a sequence per system), RMC, VTG, ZDA, then the antenna
//! TXT. That is the order of `$PCAS03`'s fields (CASIC V4.2.0.3 section
//! 1.6.4), and recorded AT6558R output follows it. So by its RMC an epoch
//! has delivered everything a [`Fix`] holds: position, altitude and
//! satellite count from GGA, the 2D/3D mode and the DOPs from GSA, the
//! satellites from GSV, and speed, course and date from RMC.
//!
//! [`FixAccumulator`] therefore opens an epoch at GGA and closes it at RMC,
//! handing the fix over the moment it is complete. Closing at GGA instead
//! would mean closing epoch N when the GGA of epoch N+1 arrives, a whole
//! epoch late, since GGA starts an epoch rather than ending one.
//!
//! GGA and RMC carry the time of the epoch, and an epoch counts only if
//! both arrive with the same time: a lost GGA would leave no altitude, a
//! lost RMC no speed, course or date, and a [`Fix`] has no way to say a
//! field is missing. Such an epoch is dropped and counted in
//! [`Stats::dropped`]; at 1 Hz the next whole one is a second away. GSA and
//! GSV join the open epoch and are ignored when none is open. What comes
//! after RMC (VTG, ZDA, the antenna TXT) falls between epochs: the antenna
//! status is kept ([`FixAccumulator::antenna`]), the rest is not needed.

use super::nmea::{Antenna, Gga, Gsa, Gsv, Rmc, Sentence, Talker, TimeOfDay};
use super::{DOP_UNKNOWN, Fix, SatInfo, Satellites, UtcTime, svid};

/// What one completed epoch produced.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Epoch {
    pub fix: Fix,
    /// The strongest satellites, when the epoch carried GSV sentences (the
    /// receiver can be told to print them only every few epochs).
    pub satellites: Option<Satellites>,
    /// Satellites in view, summed over the systems' GSV sequences; 0 when
    /// the epoch had none.
    pub in_view: u8,
    /// GGA's geoid separation in cm: the WGS84 ellipsoid height is
    /// `fix.alt_cm + geoid_sep_cm`.
    pub geoid_sep_cm: Option<i32>,
}

/// Counts kept by a [`FixAccumulator`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Stats {
    /// Epochs completed.
    pub epochs: u32,
    /// Epochs given up: a GGA with no RMC of the same time, or an RMC with
    /// no GGA.
    pub dropped: u32,
}

/// Gathers the sentences of each epoch; see the module documentation.
#[derive(Clone, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct FixAccumulator {
    open: Option<Open>,
    latest_satellites: Satellites,
    antenna: Option<Antenna>,
    stats: Stats,
}

/// The epoch being gathered, opened by its GGA.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Open {
    gga: Gga,
    /// The highest GSA fix type seen; one GSA per system, which agree.
    gsa_fix_type: Option<u8>,
    /// The DOPs of the first GSA that had them.
    gsa_dops: Option<(Option<u16>, Option<u16>, Option<u16>)>,
    /// Satellites listed as used, over all GSA sentences.
    gsa_used: u8,
    strongest: Strongest,
    saw_gsv: bool,
    /// Satellites in view per talker, the largest count each printed.
    in_view: [(Option<Talker>, u8); 8],
}

impl FixAccumulator {
    pub const fn new() -> Self {
        FixAccumulator {
            open: None,
            latest_satellites: Satellites {
                count: 0,
                sats: [SatInfo { svid: 0, cn0: 0 }; 12],
            },
            antenna: None,
            stats: Stats {
                epochs: 0,
                dropped: 0,
            },
        }
    }

    /// Takes the next sentence; returns the epoch it completed, if any.
    pub fn push(&mut self, sentence: &Sentence) -> Option<Epoch> {
        match sentence {
            Sentence::Gga(gga) => {
                if self.open.is_some() {
                    self.stats.dropped = self.stats.dropped.saturating_add(1);
                }
                self.open = Some(Open::new(*gga));
                None
            }
            Sentence::Gsa(gsa) => {
                if let Some(open) = &mut self.open {
                    open.add_gsa(gsa);
                }
                None
            }
            Sentence::Gsv(gsv) => {
                if let Some(open) = &mut self.open {
                    open.add_gsv(gsv);
                }
                None
            }
            Sentence::Rmc(rmc) => self.close(rmc),
            Sentence::Txt(txt) => {
                if let Some(antenna) = txt.antenna() {
                    self.antenna = Some(antenna);
                }
                None
            }
            Sentence::Zda(_) | Sentence::Other(_) => None,
        }
    }

    /// The satellites of the last epoch that carried GSV; empty until one
    /// has.
    pub fn satellites(&self) -> &Satellites {
        &self.latest_satellites
    }

    /// The antenna status from the receiver's latest antenna TXT; `None`
    /// until one arrives (it is only printed when enabled).
    pub fn antenna(&self) -> Option<Antenna> {
        self.antenna
    }

    pub fn stats(&self) -> Stats {
        self.stats
    }

    fn close(&mut self, rmc: &Rmc) -> Option<Epoch> {
        let open = match self.open.take() {
            Some(open) if open.gga.time == rmc.time => open,
            _ => {
                // An RMC without the GGA of its epoch. Any epoch that was
                // open is given up with it: its RMC is the one that went
                // missing.
                self.stats.dropped = self.stats.dropped.saturating_add(1);
                return None;
            }
        };
        self.stats.epochs = self.stats.epochs.saturating_add(1);
        let epoch = open.finish(rmc);
        if let Some(satellites) = epoch.satellites {
            self.latest_satellites = satellites;
        }
        Some(epoch)
    }
}

impl Open {
    fn new(gga: Gga) -> Self {
        Open {
            gga,
            gsa_fix_type: None,
            gsa_dops: None,
            gsa_used: 0,
            strongest: Strongest::default(),
            saw_gsv: false,
            in_view: [(None, 0); 8],
        }
    }

    fn add_gsa(&mut self, gsa: &Gsa) {
        self.gsa_fix_type = Some(self.gsa_fix_type.unwrap_or(0).max(gsa.fix_type));
        let dops = (gsa.pdop_c, gsa.hdop_c, gsa.vdop_c);
        if self.gsa_dops.is_none() && dops != (None, None, None) {
            self.gsa_dops = Some(dops);
        }
        self.gsa_used = self.gsa_used.saturating_add(gsa.sv_count);
    }

    fn add_gsv(&mut self, gsv: &Gsv) {
        self.saw_gsv = true;
        // One sequence per talker; with NMEA 4.10 signal IDs a system may
        // print a sequence per signal, each counting the same satellites,
        // so the largest count stands for the talker.
        let slot = self
            .in_view
            .iter()
            .position(|(t, _)| *t == Some(gsv.talker))
            .or_else(|| self.in_view.iter().position(|(t, _)| t.is_none()));
        if let Some(i) = slot {
            let (_, count) = self.in_view[i];
            self.in_view[i] = (Some(gsv.talker), count.max(gsv.in_view));
        }
        let listed = (gsv.sat_count as usize).min(gsv.sats.len());
        for sat in &gsv.sats[..listed] {
            let (Some(cn0), Some(number)) = (sat.cn0, svid::altos_svid_for(gsv.talker, sat.svid))
            else {
                continue;
            };
            if cn0 > 0 {
                self.strongest.offer(SatInfo { svid: number, cn0 });
            }
        }
    }

    fn finish(self, rmc: &Rmc) -> Epoch {
        let gga = &self.gga;
        let real_fix = matches!(gga.quality, 1..=5);
        let rmc_valid = rmc.status_valid && !matches!(rmc.mode, Some(b'N' | b'E' | b'M' | b'S'));
        let gsa_ok = self.gsa_fix_type.is_none_or(|t| t >= 2);
        let lat = gga.lat_e7.or(rmc.lat_e7);
        let lon = gga.lon_e7.or(rmc.lon_e7);
        let valid = real_fix && rmc_valid && gsa_ok && lat.is_some() && lon.is_some();
        let three_d = valid && self.gsa_fix_type == Some(3) && gga.alt_cm.is_some();
        let (pdop, gsa_hdop, vdop) = self.gsa_dops.unwrap_or((None, None, None));
        let time = gga.time.map(|t| utc(t, rmc));
        let fix = Fix {
            valid,
            three_d,
            sats_used: gga.sats_used.unwrap_or(self.gsa_used),
            lat_e7: lat.unwrap_or(0),
            lon_e7: lon.unwrap_or(0),
            alt_cm: gga.alt_cm.unwrap_or(0),
            ground_speed_cms: rmc.speed_cms.unwrap_or(0),
            course_cdeg: rmc.course_cdeg.unwrap_or(0),
            pdop_c: pdop.unwrap_or(DOP_UNKNOWN),
            hdop_c: gsa_hdop.or(gga.hdop_c).unwrap_or(DOP_UNKNOWN),
            vdop_c: vdop.unwrap_or(DOP_UNKNOWN),
            time,
            date_valid: time.is_some() && rmc.date.is_some(),
        };
        let in_view = self
            .in_view
            .iter()
            .fold(0u8, |sum, (_, n)| sum.saturating_add(*n));
        Epoch {
            fix,
            satellites: self.saw_gsv.then(|| self.strongest.satellites()),
            in_view,
            geoid_sep_cm: gga.geoid_sep_cm,
        }
    }
}

fn utc(t: TimeOfDay, rmc: &Rmc) -> UtcTime {
    let (year, month, day) = match rmc.date {
        Some(d) => (d.year, d.month, d.day),
        None => (0, 0, 0),
    };
    UtcTime {
        year,
        month,
        day,
        hour: t.hour,
        minute: t.minute,
        second: t.second,
        millis: t.millis,
    }
}

/// The twelve strongest satellites offered so far, strongest first; ties
/// keep the order they were offered in.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
struct Strongest {
    sats: [SatInfo; 12],
    count: usize,
}

impl Strongest {
    fn offer(&mut self, sat: SatInfo) {
        // A satellite listed twice (once per signal) keeps its best C/N0.
        if let Some(i) = self.sats[..self.count]
            .iter()
            .position(|s| s.svid == sat.svid)
        {
            if sat.cn0 <= self.sats[i].cn0 {
                return;
            }
            self.sats.copy_within(i + 1..self.count, i);
            self.count -= 1;
        }
        let at = self.sats[..self.count]
            .iter()
            .position(|s| s.cn0 < sat.cn0)
            .unwrap_or(self.count);
        if at >= self.sats.len() {
            return;
        }
        let end = self.count.min(self.sats.len() - 1);
        self.sats.copy_within(at..end, at + 1);
        self.sats[at] = sat;
        self.count = (self.count + 1).min(self.sats.len());
    }

    fn satellites(&self) -> Satellites {
        let mut out = Satellites {
            count: self.count as u8,
            sats: self.sats,
        };
        for unused in &mut out.sats[self.count..] {
            *unused = SatInfo::default();
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sat(svid: u8, cn0: u8) -> SatInfo {
        SatInfo { svid, cn0 }
    }

    #[test]
    fn the_strongest_twelve_are_kept_in_order() {
        let mut s = Strongest::default();
        for i in 1..=20u8 {
            s.offer(sat(i, i));
        }
        let got = s.satellites();
        assert_eq!(got.count, 12);
        let cn0s: std::vec::Vec<u8> = got.as_slice().iter().map(|s| s.cn0).collect();
        assert_eq!(cn0s, (9..=20u8).rev().collect::<std::vec::Vec<_>>());
    }

    #[test]
    fn ties_keep_their_arrival_order() {
        let mut s = Strongest::default();
        s.offer(sat(1, 30));
        s.offer(sat(2, 40));
        s.offer(sat(3, 30));
        s.offer(sat(4, 40));
        let svids: std::vec::Vec<u8> = s.satellites().as_slice().iter().map(|s| s.svid).collect();
        assert_eq!(svids, [2, 4, 1, 3]);
    }

    #[test]
    fn a_satellite_seen_twice_keeps_its_best_signal() {
        let mut s = Strongest::default();
        s.offer(sat(7, 30));
        s.offer(sat(8, 35));
        s.offer(sat(7, 20));
        assert_eq!(s.satellites().as_slice(), [sat(8, 35), sat(7, 30)]);
        s.offer(sat(7, 40));
        assert_eq!(s.satellites().as_slice(), [sat(7, 40), sat(8, 35)]);
    }

    #[test]
    fn a_weak_satellite_does_not_displace_a_full_list() {
        let mut s = Strongest::default();
        for i in 1..=12u8 {
            s.offer(sat(i, 30));
        }
        s.offer(sat(99, 29));
        s.offer(sat(98, 30));
        assert!(s.satellites().as_slice().iter().all(|s| s.svid <= 12));
        s.offer(sat(97, 31));
        let got = s.satellites();
        assert_eq!(got.sats[0], sat(97, 31));
        assert_eq!(got.sats[11], sat(11, 30));
    }
}
