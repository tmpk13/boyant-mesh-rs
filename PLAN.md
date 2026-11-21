# Plan

Firmware for the [cc1200-balloon-v1](https://github.com/tmpk13/cc1200-balloon)
board. One Seeed Wio-E5 module (STM32WLE5JC: Cortex-M4 at 48 MHz, no FPU,
256 KB flash, 64 KB RAM, an on-die SX126x LoRa radio) runs all of it: a TI
CC1200 434 MHz transceiver on SPI, an AT6558R GNSS receiver on a UART, four
air sensors on I2C (SCD40, AS3935, BME688, BMV080) and a burn-wire cutdown.
There is no regulator; everything runs straight off one cell. Components,
pins and the flash map: [ARCHITECTURE.md](ARCHITECTURE.md). Decisions and
traps: [NOTES.md](NOTES.md).

## Goals

1. **Downlink.** Position, altitude, sensor readings and the board's own
   health go out on the CC1200 for the whole flight and after landing, as
   AltOS packets, so an Altus Metrum ground station and AltosUI receive
   them ([notes/radio.md](notes/radio.md#downlink-format)).
2. **Mesh.** The LoRa radio makes the balloon a member, and a repeater, of
   the embedded-nano-mesh network ([notes/radio.md](notes/radio.md#mesh)).
3. **Cutdown.** The burn channel fires on an authenticated command, or on a
   geofence or altitude-ceiling rule the flight's config sets, and never
   otherwise ([notes/flight.md](notes/flight.md#cutdown-rules)).
4. **Reliability on par with
   [telemetry-in-midair-rs](https://github.com/tmpk13/telemetry-in-midair-rs)**:
   every decision is a value tested on the host, the state spaces around the
   radios, the cutdown and the flash are walked exhaustively, a stalled task
   resets the board after writing down which task and where, every reset
   says why, and no wait anywhere is unbounded.

Not in v1: firmware updates over the air (SWD only), APRS, Bosch's BSEC gas
classification.

## Modes

| Mode | Entered when | What runs |
|-|-|-|
| stored | commanded; the shipping state | radios silent, GNSS off; wakes only to feed the watchdog |
| ground | cold boot | GNSS on, downlink every few seconds, sensors every cycle: the pre-launch check, visible on the ground station |
| flight | climbing, by GNSS, or by pressure without a fix | the duty cycle: wake, fix, sensors on their cadence, downlink, mesh slot, sleep |
| descent | falling | flight with a faster downlink for tracking |
| landed | still and low for a set time | a slow beacon and AltOS's RDF tone for direction finding; sensors off |

A reset never demotes the mode: the crumb carries it across, so a board that
resets at altitude resumes flight, and only a cold boot starts in ground and
re-derives the mode from GNSS or pressure.

## Crates

| Crate | What | Target |
|-|-|-|
| `proto/` | `no_std` policy and formats (package `boyant-proto`; a crate named `core` would shadow Rust's own): modes, schedule, the radio token, cutdown policy, supervision bounds, config keys, telemetry packets, log and crumb records | any; tested on the host |
| `cc1200/` | `no_std` CC1200 driver over `embedded-hal-async` SPI: register map, strobes, FIFO, packet transmit and receive, sleep, calibration | any; tested on the host against a fake chip |
| `sensors/` | `no_std` SCD40, BME688 and AS3935 drivers and the BMV080 probe over `embedded-hal-async` I2C, and the bus policy | any; tested on the host against fake devices |
| `firmware/` | Embassy binary: tasks, the GNSS and LoRa glue, flash, watchdog, panic handler; `ground` and `cw-test` builds | `thumbv7em-none-eabi` |
| `tools/` | log and crumb decoder, config and key page images, command signer, size, energy budget, telemetry decoder | host |

The exhaustive explorer is `midair-explore` from telemetry-in-midair-rs, a
dependency-free host crate, copied into `explore/`: the commit the plan
first pinned is not on that repo's public remote
([notes/build.md](notes/build.md#the-explorer)). The sensor drivers got a crate of
their own so that they are tested on the host like the CC1200's.

## Reliability, carried over from telemetry-in-midair-rs

| There | Here |
|-|-|
| Policy lives in `proto/`; the firmware drives its values and the models are built from the same values, so an unhandled case fails to compile before it fails to explore | `proto/`, same rule |
| `explore/`: breadth-first walk, invariants, liveness, the shortest trace to a violation | the same crate; the models are listed per phase |
| `supervise.rs`: tasks beat with a phase; a monitor feeds the hardware watchdog only while every task is inside its bound | the same, on the IWDG |
| Two-stage watchdog: a warning interrupt writes the heartbeats down, then the reset | the IWDG has no warning stage; the RTC wakeup timer, on the LSI like the IWDG, plays it ([notes/reliability.md](notes/reliability.md#watchdog)) |
| Crumb in RTC RAM with a magic word and a checksum | crumb in the TAMP backup registers ([notes/reliability.md](notes/reliability.md#crumb)) |
| Own panic handler: crumb, print, reset | the same |
| Event log ring in a flash partition; an interrupted slot is skipped | the same, through the STM32's flash ECC ([notes/reliability.md](notes/reliability.md#flash-ecc)) |
| `Requests`: one slot per kind, the newer replaces the older, cannot overflow | the same, for mode, cutdown and config commands |
| `RADIO.example.toml` generated from the key table | `CONFIG.example.toml` generated from `proto/`'s key table |
| `board-log` reads what the board wrote about itself | `mise run log` reads the ring over SWD |
| `radio_sim.py`, the radio and system audits | flight replays through `proto/`, and the same two audits before the first flight |
| Two-slot OTA with rollback | not in v1 ([notes/build.md](notes/build.md#no-bootloader)) |

Beyond the reference:

- **Every wait has a bound.** AltOS has two that do not
  ([notes/radio.md](notes/radio.md#altos-waits)). An expired bound resets the
  peripheral, logs a fault and counts it in the health telemetry.
- **Every peripheral is optional at run time.** A sensor that does not
  answer, a GNSS without a fix, a CC1200 that fails its part-number check:
  each is logged and reported, and the rest keeps running. Only the clock,
  the watchdog and flash are required.
- **Configured state is checked, not assumed.** The CC1200's registers are
  read back after every configure and every wake, the GNSS configuration is
  sent again while its acknowledgment is missing, and the option bytes are
  compared with the expected set at boot.

## The CC1200, from AltOS

AltOS 1.9.22 drives the same chip with the same 40 MHz crystal and the same
TeleMini match this board copied, with its interrupt on GPIO2 as here.
`mise run fetch-altos` puts it in `ref/`. File references below are into its
`src/`.

| AltOS 1.9.22 | Here |
|-|-|
| Packet mode: 2-GFSK at 38.4 kBd, 20.5 kHz deviation, a 4-byte 0xAA preamble, 16-bit sync 0xD391, the chip's FEC and whitening, CRC-16, RSSI and LQI appended (`drivers/ao_cc1200.c:349-380`, `drivers/ao_cc1200_CC1200.h`) | the same values, built from typed fields and checked against AltOS's numbers in a test |
| End of packet on GPIO2 as `PKT_SYNC_RXTX`, falling edge (`ao_cc1200.c:643`, `:1495`) | the same, on EXTI10 ([notes/radio.md](notes/radio.md#exti-line-10)) |
| Frequency word proportional to frequency, from a calibration taken at 434.550 MHz; TeleMini v3 ships 5695717 (`kernel/ao_freq.c`, `telemini-v3.0/ao_pins.h:113`) | the same formula; each board's value measured from a CW carrier, AltOS's test mode (`ao_cc1200.c:541-558`) |
| Receive outcome from `MARC_STATUS1`; once sync is seen, the timeout stretches to the packet's airtime (`ao_cc1200.c:1030-1094`) | the same decode, as a table with a host test per status |
| Full power `PA_CFG1 = 0x3f`, 10 mW `0x32` (`ao_cc1200.c:724-735`) | the same, as a config key |
| Idles between packets; `SRES` is its only reset (`ao_cc1200.c:678`) | sleeps between packets ([notes/radio.md](notes/radio.md#cc1200-sleep)); `RADIO_RST` is the reset of last resort |
| RDF tone and APRS by AFSK synthesis (`ao_cc1200.c:410-533`, `:916-970`) | RDF in landed mode; APRS not in v1 |

The driver is a port of AltOS's, with the bounds above added, so the repo
is GPL-2.0-or-later ([notes/build.md](notes/build.md#license)); TI's CC120x user's
guide (SWRU346) and data sheet (SWRS123) cover what AltOS leaves out, such
as SLEEP.

## Phases

Each phase ends on its exit test, and the next starts after it.

**Status, 2026-11-20.** Every phase's software is written and tested on
the host: `mise run test` (391 tests, the state-space models of
supervision, the flash stores, modes and the token, the cutdown, the
CC1200 driver and the GNSS configurator, and the flight replays), and the
firmware builds for the board (`mise run size`: 173 KB of 216 KB). No
phase's exit test has run: each needs the board, a probe, and for phases
2 and 8 a ground station. The audits are in `docs/`
([RADIO-AUDIT.md](docs/RADIO-AUDIT.md), [SYSTEM-AUDIT.md](docs/SYSTEM-AUDIT.md));
the flight checklist is [docs/CHECKLIST.md](docs/CHECKLIST.md).

| # | Phase | Exit test |
|-|-|-|
| 0 | Workspace and first light | blink, defmt over RTT, a status line on `DBG_TX`, the reset cause and the option bytes printed at boot |
| 1 | Reliability core | `mise run test` green; on the bench a forced hang and a forced panic each reset the board, and `mise run log` names the task and the phase |
| 2 | CC1200 | 1000 packets board to board with no hang and every fault counted; AltosUI decodes them |
| 3 | GNSS | a fix, PPS time, the dynamic model the receiver reports back |
| 4 | Sensors | every sensor read; the bus survives SDA held low; an absent sensor costs only its reading |
| 5 | Modes, schedule, power | a 24 h soak on a bench supply ramped from 3.6 V to 2.7 V: the modes, the load shedding, no unexplained reset |
| 6 | Cutdown | an authenticated burn into a dummy load; replayed and unsigned commands refused |
| 7 | LoRa mesh | two boards exchange frames; the balloon repeats a ground node's frame |
| 8 | Ground side and tools | a bench flight shown end to end on the ground station |
| 9 | Audits and flight readiness | system and radio audits written, cold soak done, checklist signed off |

### 0. Workspace and first light

- Cargo workspace with the four crates; `rust-toolchain.toml` pins a stable
  toolchain and `thumbv7em-none-eabi` ([notes/build.md](notes/build.md#no-fpu)); mise
  tasks `test`, `build`, `run` (probe-rs, chip `STM32WLE5JCIx`), `size`,
  `log`.
- The first SWD contact erases Seeed's factory firmware; ask first
  ([notes/build.md](notes/build.md#first-swd-flash)).
- Read the option bytes and set them on purpose: RDP, BOR level,
  `IWDG_SW`, `IWDG_STOP`, `IWDG_STDBY`, `SRAM_RST`, the BOOT0 source. The
  boot check reports any drift.
- Clocks: MSI at 48 MHz; HSI16 started explicitly before USART2 and LPUART1
  use it (the earlier Wio-E5 firmware hung on a UART kernel clock that was
  selected but never started). The LSI for the RTC and LPTIM1; the LSE
  stays off ([notes/reliability.md](notes/reliability.md#low-speed-clock)).
- PA15, the burn gate, is driven high (FET off) before anything else in
  `main`.
- Bench: the ADC reference check ([notes/sensors.md](notes/sensors.md#battery-voltage)).
- Flash and RAM use tracked from here on (`mise run size`).

### 1. Reliability core

- `proto::supervise`: tasks, phases, bounds. Heartbeats are two relaxed
  atomic stores; the monitor feeds the IWDG only while every task is in
  bound. The RTC warning stage, the crumb, the panic handler, the reset
  cause from `RCC_CSR`.
- Event log: fixed 64-byte records in a ring of pages, a sequence number and
  a CRC each, the head found by the highest sequence, torn records skipped.
  Events are queued where they happen and written by the monitor.
- Config store: two pages written alternately, each with a version, a
  sequence and a CRC-32; boot takes the newest valid copy, so a torn write
  leaves the older. The key table generates `CONFIG.example.toml`.
- Models: supervision (the crumb is written before anything that can
  block); the config store and the log ring with power lost at every write
  step, the ring across its wrap.

### 2. CC1200

- Typed register map, SPI primitives (normal and extended address space,
  burst, strobes, FIFO), the status byte, the part-number check (0x20 is a
  CC1200, 0x21 a CC1201, `drivers/ao_cc1200.h:594`), AltOS's packet
  configurations and its CW test mode, frequency from calibration, transmit
  and receive as in the table above, sleep and wake.
- Host tests against a fake chip: a register file and a scripted state
  sequence, covering every `MARC_STATUS1` outcome and both FIFO error
  states.
- Model: the driver against a chip that may answer any status byte,
  garbage included. Every operation ends with the chip in IDLE or SLEEP and
  the PA off within its bound; an unresponsive chip ends in a hardware reset
  and a logged fault, never a spin.
- Bench: the calibration value from a CW carrier on the spectrum analyzer;
  output power at `0x3f`; packets into a TeleDongle or TeleBT and AltosUI,
  and board to board.

### 3. GNSS

- USART2 with a DMA ring for receive. DS-AT6558-R section 5.3 gives no
  default rate (256000 bps maximum, auto-baud): find it on the bench.
- NMEA parsing tested on the host against recorded logs, high-altitude
  ones included; the reference's `gps-proto` crate if it fits.
- CASIC binary messages for the output set, the rate and an airborne
  dynamic model. The data sheet does not cover the protocol: get the CASIC
  protocol document and confirm the model exists before relying on it.
- `GNSS_ONOFF` sleep with a hot-start wake; PPS through TIM1_CH3 capture
  as the time base.
- Behavior above 18 km is open (hardware repo, TODO.md): test with a GNSS
  simulator on an SDR, cabled or in a shielded box, before flight.

### 4. Sensors

- I2C1 at 100 kHz behind a bus manager: a timeout per transaction, the
  nine-clock bus recovery, a fault counter per device.
- SCD40: periodic measurement, ambient pressure from the BME688 each cycle.
- BME688: forced mode; raw temperature, pressure, humidity and gas
  resistance.
- AS3935: RCO calibration; antenna tuning by counting the LCO on PA0 with
  TIM2 and choosing `TUN_CAP`; strikes on EXTI0, counts and distance in the
  telemetry.
- BMV080, a spike first: Bosch ships its driver as a binary SDK. Find a
  Cortex-M4 soft-float build, its flash and RAM cost, and the license. If
  it does not fit, the board flies without it. Probe all four addresses;
  the `JP1`/`JP2` legends are swapped (hardware repo, BOARD_REVIEW.md).

### 5. Modes, schedule and power

- The mode machine and the schedule in `proto/`; every cadence is a config
  key. Defaults follow the 10-minute scenario in the hardware repo's
  POWER_OPTIONS.md, with the BMV080 hourly, its biggest lever.
- The radio token: one transmitter at a time, granted after the fix.
- Stop2 between wakes on the RTC; the IWDG keeps counting and every wake
  feeds it.
- Battery from VREFINT; shedding order BMV080, SCD40, then a slower
  downlink; the BOR level chosen from the cell's discharge curve.
- An energy model in `proto/`: the schedule's mAh per day from the hardware
  repo's current figures, checked against the cell's capacity in a test.
- Flight replays: recorded and synthetic altitude profiles through the mode
  machine and the schedule, checking transitions, transmit counts and
  energy.
- Model: modes x radio token x a reset at every step. The mode survives the
  reset, and no two radios ever hold the token.

### 6. Cutdown

- The command: AES-CMAC from the STM32WLE5's AES block over the command and
  a monotonic counter kept in flash. The key goes in over SWD and is never
  sent. Arm, then fire within a window. Commands arrive in CC1200 receive
  windows after each downlink, and over the mesh once phase 7 is in.
- The burn: a bounded pulse; an attempt counter in the crumb and the log; a
  reset during a burn does not resume it. Autonomous rules: a geofence and
  an altitude ceiling, each off unless the flight's config sets it, each
  needing several consecutive fixes past its line.
- Model: arm, fire, timeout, reset, replay. The FET is on only inside an
  armed window after a valid fire, never longer than the bound, and never
  again after a reset unless the policy allows it.
- Bench: a dummy load sized to the wire, the current measured, and the rail
  sag logged. The MCU shares the cell, so a burn may reset it.

### 7. LoRa mesh

- The Wio-E5's radio: the RF switch on PA4 and PA5 inside the module, the
  high-power transmit path, the TCXO and SMPS settings, all as found in
  telemetry-in-midair-rs's Wio-E5 crate (its history at `04a7874^`,
  `wio/src/radio.rs`).
- embedded-nano-mesh with nano-mesh-telemetry packets behind a transport
  trait; the balloon repeats;
  duplicates suppressed; 915 MHz under FCC Part 15 with 500 kHz channels,
  as the reference does.

### 8. Ground side and tools

- AltosUI with a TeleDongle or TeleBT for the downlink; a second board in a
  ground role for the mesh, reporting on its `DBG_TX` pad.
- `tools/`: decode the log and the crumb from an SWD read; write a config;
  decode telemetry captured elsewhere.

### 9. Audits and flight readiness

- A system audit (the code read end to end) and a radio audit (simulated),
  as in the reference's `docs/`.
- A cold soak of board and cell at the flight's minimum temperature, a 72 h
  run in flight mode, and a low-pressure check of the SCD40 and BME688 if a
  chamber is available.
- Checklist: config frozen and read back, callsign set, key in, log and
  crumb cleared, a fresh cell.

## Risks

- **Supply.** The rail is the cell. A fresh LiSOCl2 cell sits above the
  3.6 V maximum of the Wio-E5 and the CC1200, and the GNSS stops near 2.7 V
  (hardware repo, TODO.md). Firmware can only watch it: BOR level, battery
  telemetry, shedding.
- **Burn brownout.** The cutdown draws from the cell that runs the MCU.
- **BMV080.** A binary SDK on a core with no FPU, in 256 KB of flash.
- **GNSS above 18 km** and its dynamic model, unverified.
- **CC1200 match.** TeleMini's values, not yet swept on this board; the
  downlink's range is unknown until they are.
- **70 cm licensing** ([notes/radio.md](notes/radio.md#callsign)).
- **Flash.** Embassy, four drivers, the log, the config and maybe the SDK in
  256 KB.
