# Sensors, GNSS and the supply

## Battery voltage

The Wio-E5 brings out no VREF+, so the ADC's reference is most likely the
module supply, which is the cell. `BATT_VSENSE` is half the cell on PB13
(ADC1_IN0, DS13105), so its code would sit near half scale whatever the cell
voltage: a ratio, not a voltage. The voltage comes from VREFINT instead. ST
measures it on every part at VDDA = VREF+ = 3.0 V and stores the code at
0x1FFF_75AA, and it reads on ADC channel 13 (DS13105 section 3.16.2,
table 13): VDDA = 3.0 V x VREFINT_CAL / VREFINT_DATA. Phase 0 checks this by
reading `BATT_VSENSE` at 3.0 V and at 3.6 V from a bench supply. If the code
does not move, the reference is the cell, and the 100k/100k divider (about
16 uA) can be left off the next board.

## BME688 compensation

The sensors crate ports Bosch's BME68x Sensor API v4.4.8 integer path,
checked byte for byte against Bosch's C compiled on the host. Bosch's
int32 arithmetic overflows in two places: the pressure formula's
`(var1>>2)^2` below about -47 C, which the stratosphere reaches, and the
cubic `par_p10` term near sea level when `par_p10` is large (one test
calibration reads 96649 Pa where the float formula gives 98700 Pa). The
port does that arithmetic in i64: equal to Bosch's output wherever Bosch
stays in range, the float formulas elsewhere. With overflow checks on, the
int32 version would be a panic and a reset at -47 C.

## BMV080

The BMV080's driver is Bosch's binary SDK: a Cortex-M4 soft-float build
exists (`arm_cortex_m4/arm_none_eabi_gcc/release/lib_bmv080.a`), costing
57 kB of flash and 17 kB of RAM plus a 10 kB stack (its data sheet,
table 15) - about 42 % of the RAM. Its license is proprietary ("BST
Standard Software License"), which a GPL-2.0-or-later binary cannot carry
when distributed. The firmware probes the four addresses (0x54 to 0x57;
the data sheet documents no chip id, so an acknowledge is the probe) and
does not read it. The hardware repo's `notes/sensors.md` says the BMV080
is on SPI; the schematic has it on I2C.

## GNSS

The AT6558R speaks NMEA and CASIC binary at 9600 baud, the rate AT6558R
modules ship at (Quectel L76K, Ai-Thinker GP-02; its own data sheet,
section 5.3, gives only the 256000 maximum and auto-baud).

- **Epoch.** The receiver prints GGA, GLL, GSA, GSV, RMC, VTG, ZDA, then
  the antenna TXT, so an epoch closes at RMC; it counts only if its GGA and
  RMC carry the same time.
- **Configuration.** The binary route (CASIC protocol V4.2.0.3: CFG-MSG,
  CFG-RATE, CFG-NAVX) is acknowledged and can be read back; the `$PCAS`
  text commands are neither, and `$PCAS11` (dynamic model) appears only in
  protocol V6.3.2. The plan sets GGA, GSA, RMC and the antenna message
  every epoch and GSV every fifth (about 330 bytes a second against 960 at
  9600 baud), a 1 s rate, and CFG-NAVX dynamic model 5, "airborne below
  1 g", then reads the model back. Unverified: that this receiver honors
  model 5 and keeps a fix above 18 km (hardware has acknowledged CFG-NAVX
  only with model 3; phase 3 tests it with a GNSS simulator).
- **The checksum.** CASIC V3.6 section 2.2 prints the checksum with class
  and id swapped; V4.2.0.3 and V6.3.2, Quectel's worked frames and two
  real AT6558R captures all agree on `(id << 24) + (class << 16) + len`
  plus the payload's little-endian words.
- **Satellite numbers.** AltOS forwards whatever number its receiver driver
  had, so `proto::gnss` maps NMEA PRNs to u-blox's single-byte svId (u-blox
  M8 receiver description, appendix A), in which no two systems collide,
  extending BeiDou 38 to 63 to 164 to 189 (real captures show BeiDou 38;
  the table stops at 37).
- **Test data.** `proto/tests/data/gnss/` holds three synthesized logs and
  two excerpts of gpsd's AT6558R captures (BSD-2-clause, their header
  kept); `generate.py` recomputes every expected fix independently in
  exact fractions.

telemetry-in-midair-rs's `gps-proto` crate was the plan's first choice for
NMEA. It stores altitude as `i16` decimeters (3276.7 m at most), keeps no
date, and has no commits to pin, so `proto::gnss` replaces it.
