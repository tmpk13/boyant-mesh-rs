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

Embassy (`embassy-stm32`, `embassy-executor`, `embassy-time`), not RTIC with
`stm32wlxx-hal` as the earlier Wio-E5 firmware in telemetry-in-midair-rs
used. `stm32wlxx-hal` 0.6 implements embedded-hal 0.2 only and lacked the
UART wake plumbing for Stop mode (that repo's `notes/build.md` and
`notes/sleep.md`), and the reference itself moved to Embassy. Unverified:
that the pinned `embassy-stm32` enters Stop2 on the STM32WL through its
low-power executor. If it does not, the scheduler enters Stop2 itself with
the RTC as the wake.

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
reload: about 32.8 s at 32 kHz. Size the bound against the LSI's fast end,
which shortens it (telemetry-in-midair-rs `notes/audits.md` has the figures).
RM0461 describes no early-warning interrupt for this IWDG, so the warning
stage that writes the crumb is an LPTIM1 interrupt at the highest priority,
re-armed with every feed and set to fire a few seconds before the IWDG
would. It cannot run while interrupts are masked; the IWDG reset still
comes, with the crumb as of the last good beat. `IWDG_STOP` (FLASH_OPTR bit
17) stays 1, so the IWDG keeps counting in Stop: every RTC wake feeds it,
and a wake that never comes still resets the board.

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
hardware repo assumes SLEEP. The driver therefore strobes `SPWD` after each
operation, wakes the chip by pulling CS low, and waits for CHIP_RDYn (bit 7
of the status byte, `ao_cc1200.h:655`) by clocking `SNOP` - not by watching
the SO pin, which belongs to SPI1 as an alternate function. What survives
SLEEP (registers, calibration, FIFO contents) is checked against SWRU346 in
phase 2; the driver reads its configuration back after every wake
regardless.

## AltOS waits

Two waits in AltOS's CC1200 driver have no bound. `ao_radio_idle` strobes
`SIDLE` until the chip reports IDLE (`ao_cc1200.c:234-242`), and
`ao_radio_run` waits for the end-of-packet interrupt with a timeout of 0,
which sleeps until woken (`ao_cc1200.c:794`). A chip that stops answering
hangs the radio task in either. Here both are bounded - a few strobes; the
packet's airtime plus a margin - and an expired bound pulses `RADIO_RST`
(PB15), reconfigures, logs the fault and counts it in the health telemetry.
AltOS's driver has no reset line to pull and relies on the `SRES` strobe
(`ao_cc1200.c:678`).

## Callsign

434 MHz is the amateur 70 cm band in the US: the downlink needs a licensed
operator's callsign, and amateur rules forbid obscuring the content. AltOS's
configuration packet (type 0x04) carries the callsign, which identifies the
station. The firmware refuses to transmit on the CC1200 while the `callsign`
config key is empty, and the cutdown command is signed with AES-CMAC, not
encrypted, so its content stays readable.
