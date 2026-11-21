# Notes

Non-obvious problems and decisions, with the reason. The plan is in
[PLAN.md](PLAN.md).

## Fetching AltOS

The CC1200 reference is AltOS, Altus Metrum's firmware, at tag 1.9.22
(commit `217e34113b48`). The gitweb snapshot link
(`https://git.gag.com/?p=fw/altos;a=snapshot;h=refs/tags/1.9.22;sf=tgz`)
does not work from a script: git.gag.com answers 302 to
`http://cursusmetrum.com:443/...`, plain HTTP on the TLS port, and that
server returns 400. The smart-HTTP clone URL redirects the same way. The
`git://` protocol works, so `mise run fetch-altos` shallow-clones the tag
into `ref/altos-1.9.22` and fails if the checkout's HEAD is not that commit,
since `git://` is unauthenticated. `ref/` is gitignored: the port cites AltOS
by file and line, and the 125 MB tree is fetched, not vendored.

## License

The repo is GPL-2.0-or-later, AltOS's own license (the header of
`src/drivers/ao_cc1200.c`), so that the CC1200 driver and the telemetry
packets can be ports of AltOS's C rather than rewrites from TI's CC120x
user's guide (SWRU346) and data sheet (SWRS123). A port is a derived work;
the alternative kept the repo MIT at the cost of a driver written from the
documents. Decided 2026-11-20: the license is fine. A ported file keeps
AltOS's copyright line (Keith Packard, 2012) and cites the AltOS file and
line each part comes from.

## Downlink format

The CC1200 speaks AltOS telemetry, so a TeleDongle or TeleBT with AltosUI
tracks the balloon with its maps and logs, at the cost of AltOS's fixed
32-byte layouts. The balloon is a TeleGPS to AltosUI: location (0x05),
satellite (0x06) and configuration (0x04) packets, plus companion packets
(0x07, twelve 16-bit channels) for the sensors and the board's health.
Decided 2026-11-20 over a format of our own, which would have needed our
own receiver and decoder.

## Mesh

The LoRa radio joins the embedded-nano-mesh network with
[nano-mesh-telemetry](https://github.com/coffee-and-telesense/nano-mesh-telemetry)
packets: the network the repo is named for. Decided 2026-11-20 over
telemetry-in-midair-rs's leaf/repeater frames and over no mesh. No radio
settings came with the decision, so the PHY is LoRa at 915 MHz with 500 kHz
channels, as in telemetry-in-midair-rs. That repo dropped embedded-nano-mesh
because it pads every payload to 32 bytes and its listen model assumes
sub-millisecond packets (its commit `8c286b8`); the protocol therefore sits
behind a transport trait, so those frames can replace it.

## Cutdown rules

The burn fires on an authenticated command, and on two autonomous rules
set per flight: a geofence and an altitude ceiling. Both are off unless the
flight's config sets them, and each needs several consecutive fixes past
its line, so one bad fix cannot end a good flight. Decided 2026-11-20 over
a command plus a flight-time limit, and over no cutdown.

## Embassy

Embassy (`embassy-stm32` 0.6.0, `embassy-executor` 0.10, `embassy-time`
0.5), not RTIC with `stm32wlxx-hal` as the earlier Wio-E5 firmware in
telemetry-in-midair-rs used. `stm32wlxx-hal` 0.6 implements embedded-hal
0.2 only and lacked the UART wake plumbing for Stop mode (that repo's
`notes/build.md` and `notes/sleep.md`), and the reference itself moved to
Embassy. `embassy-stm32` 0.6.0 has a low-power executor for the STM32WL
(`embassy_stm32::executor`, `low_power.rs`) that enters Stop2 when no
driver holds the clocks, with LPTIM1 as the time driver
(`time-driver-lptim1`): LPTIM1 is the only timer that runs in Stop2
(DS13105 section 3.23.3; LPTIM2 and LPTIM3 stop). Unverified on the board:
that the executor reaches Stop2 between wakes; the bench current at the
sleep floor says.

## Time base

`embassy-time` runs at 32 000 ticks per second (`tick-hz-32_000`).
Embassy's LPTIM1 time driver divides its clock by a power of two to the
tick rate and panics at boot otherwise (`time_driver/lptim.rs`): with
32 768 Hz ticks, a board whose LSE failed and fell back to the LSI
(32 kHz) would panic on every boot. At 32 000 Hz the LSI is exact and the
LSE runs embassy time 2.4 % fast: every wait and bound is 2.4 % short,
inside every margin here. The RTC calendar and the UART baud rates do not
depend on it.

## LSE start

`board::early` starts the LSE and gives it 3 s (DS13105 gives
tSU(LSE) as 2 s typical, no maximum), because Embassy's clock setup waits
for LSERDY without a bound: a dead crystal would hang every boot. A failed
start is a logged fault and the LSI takes over. The crumb is read before
Embassy runs, since Embassy resets the backup domain - erasing the TAMP
registers - whenever the RTC clock it is given differs from the one
running, which is exactly the boot after the LSE gave out.

## The explorer

`explore/` is telemetry-in-midair-rs's `midair-explore`, copied (MIT,
same author) rather than taken as a git dependency as the plan first
said: the commit the plan pinned (`f56aee3`) and the crate itself are not
on that repo's public remote, so a git dependency cannot resolve. Its
`Cargo.toml` names the source commit; switch back to a git dependency once
the reference is pushed.

## No FPU

The STM32WLE5's Cortex-M4 has no FPU (DS13105 lists none), so the target is
`thumbv7em-none-eabi`, soft float, as the earlier Wio-E5 crate used. Floating
point works but costs flash and time, so formats in `proto/` use fixed point.
Any binary library, the BMV080 SDK in particular, must come built for soft
float.

## EXTI line 10

`RADIO_IRQ` (CC1200 GPIO2) is on PB10 and `GNSS_PPS` on PA10. An EXTI line
serves one port at a time (`SYSCFG_EXTICRx` selects it, RM0461), so only one
of the two can be a pin interrupt. The CC1200 keeps EXTI10: an end-of-packet
edge must be able to wake the MCU from Stop2, which an EXTI line can and a
general-purpose timer cannot. PPS goes to TIM1_CH3 input capture (PA10 AF1,
DS13105 table 20), which timestamps the edge in hardware, better than an
interrupt's latency would. In Embassy the conflict is a compile error rather
than a runtime surprise: EXTI10 is one peripheral, and only one `ExtiInput`
can own it. On a next board revision, moving one of the two to a pin with a
free EXTI line would give PPS a wake source as well.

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

## Crumb

What each task was doing when the board reset goes in the TAMP backup
registers: 20 registers of 32 bits, kept through a system reset and a
Standby wake (RM0461 sections 31.2 and 31.3), lost when the supply
collapses, which is a cold boot anyway. SRAM is the wrong home: with the
`SRAM_RST` option bit at 0, a system reset erases SRAM1 and SRAM2 (RM0461,
FLASH_OPTR bit 25). The 80 bytes hold a magic word, a checksum, the flight
mode, the reset reason, each task's last phase and heartbeat age, the burn
attempt count and a boot counter.

## Watchdog

The IWDG counts the LSI through a prescaler of at most /256 into a 12-bit
reload: 30.8 to 35.5 s over the LSI's 29.5 to 34 kHz (DS13105 table 58),
so the monitor plans against 30.8 s. The option bytes start it in
hardware at reset (`IWDG_SW = 0`), with a timeout near half a second until
`board::early` stretches it. RM0461 describes no early-warning interrupt
for this IWDG, and LPTIM1, the only LPTIM that runs in Stop2, is Embassy's
time driver, so the warning stage is the RTC wakeup timer on the 1 Hz
ck_spre clock (EXTI direct line 20), re-armed with every feed and firing
at 27.8 s. It writes the crumb from the heartbeats and resets the board
itself. It cannot run while interrupts are masked; the IWDG reset still
comes, with the monitor's last snapshot in the crumb - which is why the
boot writes a snapshot before any task exists (the supervision model fails
without it). `IWDG_STOP` stays 1, so the IWDG counts through Stop2: the
monitor wakes every 8 s to feed it, and a wake that never comes still
resets the board.

## Flash ECC

The STM32WL programs flash in 64-bit double words, each with 8 ECC bits
(RM0461 section 3.3.3). Power lost mid-program can leave a double word whose
ECC no longer matches; reading it sets `ECCD` and raises an NMI (RM0461
section 3.8.6, FLASH_ECCR). The event log and config scanners therefore read
through an NMI handler that clears `ECCD` and records the address; a scan
checks that record after each read and treats a flagged record as torn.
Without it, one torn log record is a boot loop.

## No bootloader

The board has no USB, and SWD comes out on the `J202` pads (`+BATT`, GND,
SWDIO, SWCLK, NRST, `DBG_TX`). Updates go over SWD and v1 has no bootloader:
the 256 KB hold the application, the config pages, the keys and the log.
Updates over the air in flight are not a goal. If they become one, the
layout changes to two slots and a swap bootloader (`embassy-boot`, or the
one the earlier Wio-E5 firmware had in telemetry-in-midair-rs's history).

## First SWD flash

Seeed ships the Wio-E5 with its AT-command firmware under read protection
(RDP level 1); read the option bytes before the first flash. Going from
level 1 to level 0 mass-erases the flash, SRAM and backup registers (RM0461
section 3.5.1): the AT firmware and its LoRaWAN keys are gone for good. Ask
before doing it on a module whose firmware anyone wants to keep.
STM32CubeProgrammer does it from the option-byte page (RDP = 0xAA).

## CC1200 sleep

AltOS leaves the CC1200 in IDLE between packets; the power budget in the
hardware repo assumes SLEEP. The driver strobes `SPWD` after every
operation (it acts only from IDLE, SWRU346B section 9.2), wakes the chip by
holding chip select low (9.3) while clocking `SNOP` until CHIP_RDYn, bit 7
of the status byte, reads ready - at most 20 polls 100 us apart against a
0.24 ms crystal start (SWRS123D 4.13); the SO pin belongs to SPI1 and
cannot be watched as a GPIO. Every register AltOS writes is retained in
SLEEP (SWRU346B 3.2.1, table 5: normal 0x00-0x2E, extended 0x00-0x39);
the FIFOs are flushed (3.2.4). The driver reads every configured register
back after each wake anyway and resets the chip on a mismatch. XOSC1's bit
0 is a read-only crystal-stable flag, so the readback masks it (AltOS
writes 0x03).

## AltOS waits

Two waits in AltOS's CC1200 driver have no bound. `ao_radio_idle` strobes
`SIDLE` until the chip reports IDLE (`ao_cc1200.c:234-242`), and
`ao_radio_run` waits for the end-of-packet interrupt with a timeout of 0,
which sleeps until woken (`ao_cc1200.c:794`). A chip that stops answering
hangs the radio task in either. Here SIDLE is strobed at most 10 times, and
the end of a packet is awaited for 1.5 times its airtime plus 10 ms: 35,
108 and 400 ms at 38400, 9600 and 2400 baud, for 624 symbols (32 preamble,
16 sync, 576 of FEC-coded packet, `ao_fec_tx.c:66-81`). An expired bound
pulses `RADIO_RST` (PB15) for 1 ms (no documented minimum), reconfigures,
and returns an error the downlink counts. AltOS's driver has no reset line
and relies on the `SRES` strobe (`ao_cc1200.c:678`).

Three more departures from AltOS 1.9.22, each on purpose: its receive
timeout stretch once a sync word is seen is dead code (the abort flag
breaks the loop first, `ao_cc1200.c:765-767`, `:1031-1033`); the port does
what it intends, one stretch while a packet is in progress. It re-reads
`MARC_STATUS1` without a bound after an edge; the port reads it at most
four times. Its RDF setup writes 12 into the 3-bit `MDMCFG2` field; the
port sends the byte AltOS actually sends, 0x18. Location packets carry
the DOPs times 10, as AltOS's GPS drivers send them and altoslib divides
them, not times 5 as the comment in `ao_telemetry.h` says.

## Callsign

434 MHz is the amateur 70 cm band in the US: the downlink needs a licensed
operator's callsign, and amateur rules forbid obscuring the content. AltOS's
configuration packet (type 0x04) carries the callsign, which identifies the
station. The firmware refuses to transmit on the CC1200 while the `callsign`
config key is empty, and the cutdown command is signed with AES-CMAC, not
encrypted, so its content stays readable.

## Option bytes

`boyant_proto::optbytes` holds the expected FLASH_OPTR, 0x3BFF_F2AA: the
reset value with `nSWBOOT0 = 0` and `nBOOT0 = 1` (boot from flash whatever
the BOOT0 pin does) and `BOR_LEV = 1` (about 2.0 V falling, DS13105 table
33). BOR level 1 is the CC1200's minimum supply; a higher level would
reset the board on the sags of a burn or a cold transmit, and the GNSS,
which stops near 2.7 V, is optional. nRST_STOP stays 1: at 0 every Stop2
entry is a reset. `IWDG_SW` stays 1, a software-started watchdog: at 0 the
IWDG starts at every reset with a 512 ms timeout, and an SWD flash loader
runs from RAM for seconds without feeding it, so every reflash would be
cut short; the firmware starts the IWDG within microseconds of the reset
anyway. The boot compares the bits that matter and logs drift; it does
not write option bytes (a wrong RDP write can lock the part). `mise run
optbytes` prints the STM32CubeProgrammer and the OpenOCD commands. A
factory Wio-E5 reads 0x3FFF_F0BB: RDP level 1.

## Waits the firmware cannot bound

Every wait the firmware writes is bounded. A few inside `embassy-stm32`
are not: the LSI ready and DBP waits in the clock setup, the ADC's
end-of-conversion in `blocking_read`, and the DMA completion behind an
SPI or UART transfer. Each is a wait on the chip itself rather than on
an outside part, and each sits inside a task with a heartbeat, so a hang
there is a stall the monitor names, or a warning-stage reset if it holds
the executor.

## Mode machine

Each altitude source (GNSS, the BME688's pressure through the 1976
standard atmosphere) keeps its own track: a vertical speed is taken only
between two samples of one source, and a transition needs one source's run
of `confirm` agreeing samples. A GNSS dropping out above 18 km, or coming
back on the way down, does not break the pressure's run. A landing being
timed (still and below `landed_below_m`) speeds the schedule up; still at
float altitude does not, or a float would run the 30 s cadence for days.
The sleep after a wake is decided after that wake's samples, so a burst
seen at a ten-minute wake shortens that very sleep. All three were bugs
the flight replays found (`proto/tests/replay.rs`). Flight goes to landed
directly when still and low, which the first mode diagram lacked: a false
launch or a slow descent would otherwise never land. Stored mode listens
for commands on the CC1200 every `stored_listen_s` (600 s, about
0.3 mAh/day) without ever transmitting, since a stored board that hears
nothing can only be woken by a power cycle.

## Commands

Every uplink command is signed (AES-CMAC, a 64-bit tag, NIST SP 800-38B
section A.2's minimum) and carries a counter that must exceed the last one
accepted, kept in flash beside the key: the cutdown's rules are config
keys, so an unsigned "set the ceiling to 1 m" would be a cutdown by
another name. The counter is written to flash before a command is acted
on; a command whose counter cannot be stored is dropped. The CMAC runs on
RustCrypto's software AES, the code the host tests check against RFC 4493,
rather than the STM32WLE5's AES peripheral, whose key and word order only
the bench could confirm. `boyant sign` (`mise run sign`) builds the frames
on the ground. There is no acknowledgment packet: the configuration packet
carries the last accepted counter in its flight-log-size field, which a
TeleGPS does not use and AltosUI shows.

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
