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

## I2C bus

Three `embassy-stm32` 0.6.0 behaviors shape the bus code
(`firmware/src/sensors.rs`):

- An async read from an address nobody acknowledges does not end with a
  NACK: the driver starts the transfer, then waits on the DMA alone, so it
  ends at the timeout. A write NACKs at once, so the boot's bus scan
  probes with a single 0x00 byte, which on these parts sets a register
  pointer or begins a command and changes nothing. The scan covers 0x01
  to 0x03 (the AS3935's three strap choices) and 0x08 to 0x77; 0x04 to
  0x07 are the high-speed master codes.
- An empty write inside `transaction` never reaches the bus and returns
  Ok, so it cannot probe an address.
- The wait for the START bit to clear runs inside a poll without
  yielding, bounded only by the driver's config timeout, a second by
  default. The firmware sets 50 ms, so a stuck bus holds the executor no
  longer than that; `BoundedI2c` bounds the whole transaction at 100 ms.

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
- **Bench, 2026-11-20.** The first board has no receiver fitted, and of
  the sensors only the AS3935; the probe powers it at 3.3 V. Its floating
  PA3 gave a stray byte every 10 s or so and no NMEA at any of seven
  rates, so the receive line now has a pull-up, PPS (PA10) and the
  AS3935's IRQ (PA0) pull-downs: each idles at its level when its part is
  absent, asleep or dead. The fitted AS3935 acknowledges nothing: no
  address from 0x01 to 0x03, through the I2C peripheral or bit-banged
  over SWD with the core halted, with SCL and SDA either way round (both
  lines verified to move). The PCB has its SCL and SDA right (`U502` pads
  11 and 13). Open, on the hardware side: its regulator is bypassed
  (`EN_VREG` grounded, `VREG` on `+BATT`), the arrangement the hardware
  repo's schematic review notes is meant for a regulated 2.5 V supply,
  and here it sees 3.3 V; or its assembly.
- **Test data.** `proto/tests/data/gnss/` holds three synthesized logs and
  two excerpts of gpsd's AT6558R captures (BSD-2-clause, their header
  kept); `generate.py` recomputes every expected fix independently in
  exact fractions.

telemetry-in-midair-rs's `gps-proto` crate was the plan's first choice for
NMEA. It stores altitude as `i16` decimeters (3276.7 m at most), keeps no
date, and has no commits to pin, so `proto::gnss` replaces it.
