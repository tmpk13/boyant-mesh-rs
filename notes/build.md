# Build, toolchain and references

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
(DS13105 section 3.23.3; LPTIM2 and LPTIM3 stop). In practice it reaches
Stop1, not Stop2: embassy-stm32 0.6.0 counts every enabled I2C, SPI and
ADC driver against Stop2 (`rcc/mod.rs`), and those are created at boot
and kept. Stop1 is about 4.5 uA against Stop2's 1 uA at 25 C (DS13105
tables 41 and 42), small against the 271 uA floor; dropping the drivers
between wakes would win it back. Unverified on the board: the sleep
current; the bench reads it.

## Patched embassy-stm32

`vendor/embassy-stm32` is embassy-stm32 0.6.0 (MIT or Apache-2.0, its
license texts beside it) with one file changed,
`src/time_driver/lptim.rs`, each change marked `boyant patch`; the
workspace takes it through `[patch.crates-io]`. On the bench the board hung
at boot, on every boot of some builds and on none of others: sampled over
SWD, the core sat inside the LPTIM1 interrupt at the driver's `while
!cmpok {}` with LPTIM1 counting on the LSI. 0.6.0 never clears CMPOK, so
that wait can pass on the previous write's flag and let a second CMP write
follow before the first completes, which RM0461 26.4.11 calls
unpredictable; the burst of timers as every task starts is where that
happens, so it depends on timing alone. The patch does what embassy's main
branch does (its `write_compare` and `on_interrupt`): clear CMPOK before
each write, clear in the interrupt only the flags it read (0.6.0 also wrote
the enable mask, which can drop an overflow and with it a counter cycle),
and arm, or fire late, an alarm anywhere in the current cycle (0.6.0 armed
only the first 0xc000 ticks, so an alarm in the last quarter came a cycle,
2 s, late). With it, a build that hung on 3 boots of 3 ran clean on every
boot tried. Drop the patch for the first embassy-stm32 release that has
`write_compare`. Still as upstream: the driver writes LPTIM_IER while the
timer runs, which RM0461 26.7.3 forbids; nothing on the bench traced back
to it.

## Time base

`embassy-time` runs at 32 000 ticks per second (`tick-hz-32_000`), and
LPTIM1 counts the LSI (32 kHz nominal) with a prescaler of 1. Embassy's
LPTIM1 time driver divides its clock by a power of two to the tick rate
and panics at boot otherwise (`time_driver/lptim.rs`), so 32 768 Hz ticks
would panic on the LSI. The LSI's 29.5 to 34 kHz (DS13105 table 58) makes
every wait and bound up to 8 % long or 6 % short, inside every margin
here; the IWDG and the warning stage count the same LSI, so their ratio
holds. The UART baud rates and the burn's length do not depend on it.
Why not the LSE: [reliability.md](reliability.md#low-speed-clock).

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

## Bench debugging

The bench probe is a Pico running debugprobe (CMSIS-DAP); its GP1 is the
reset output (`PROBE_PIN_RESET` in debugprobe's `board_pico_config.h`)
and is wired to the board's NRST. Plain SWD reaches the core only while
it is awake: in Stop the flash is powered down, and OpenOCD reports
"stalled AP operation" or a probe reads zeros. Connecting with NRST held
low always works, so the tasks that read or write the board connect
under reset (probe-rs `--connect-under-reset`, OpenOCD
`reset_config srst_only srst_nogate connect_assert_srst`). This reboots
the board. After a read probe-rs lets the core run again when it
detaches, but `probe-rs download` leaves it halted at a breakpoint in its
flash loader in RAM (near 0x20000000), so `config-write` and `key-write`
end with `probe-rs reset`. The
exceptions are `mise run attach` and `mise run uplink`, which must not
reset a running board.

After a connect fails on a stalled AP, the probe can be left with a
reply probe-rs did not read: every later probe-rs command fails with
"Command ID in response (0x5) does not match sent command ID
(SwjSequence - 0x12)", even with the reset. One OpenOCD session
(`init`, `shutdown`) clears it; so does replugging the probe.

`mise run bench` builds with `debug-sleep`, which keeps the debug clocks
on in sleep and holds a wake guard so the core never enters Stop,
flashes with OpenOCD and streams the log with
`probe-rs attach --no-catch-reset --no-catch-hardfault`. By default
probe-rs catches a reset: it halts the core at the reset vector and exits
with "Exception", and the halted core then waits for the IWDG. Sampling
the PC (OpenOCD `halt`, `reg pc`, `resume`, then `llvm-addr2line`) is how
the LPTIM1 hang was found.
