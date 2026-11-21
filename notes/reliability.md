# Supervision, flash and clocks

## Low-speed clock

Every low-speed clock is the LSI: the IWDG's, the RTC's (the warning
stage) and LPTIM1's (Embassy's time); the LSE stays off. The first design
ran LPTIM1 from the LSE under its clock security system (CSS) and fell
back to the LSI after a failure. On the bench (2026-11-20) the Wio-E5's
crystal took more than 4 s to start after a backup-domain reset, and the
CSS later reported it failed (LSECSSD). A stopped LPTIM1 clock does more
than stop the timers: Embassy's `set_alarm` waits for CMPOK, the
acknowledgement of a compare write, inside a critical section, and that
acknowledgement needs the timer's clock, so the core would spin with
interrupts masked, the warning stage silenced, until the IWDG reset the
board with a stale crumb. (The spin the bench sampled there turned out to
be Embassy's own CMPOK bug, on the LSI as well: [build.md](build.md#patched-embassy-stm32).)
A crystal that the cold stops in flight would do it. The LSI cannot stop
while the IWDG runs, and its 29.5 to 34 kHz (DS13105 table 58) is close
enough for every wait here ([build.md](build.md#time-base)).

Two traps of the LSE path, for anyone who brings it back: the CSS
survives a system reset, and turning the LSE off while the CSS is on
reads as a crystal failure; on the STM32WL that failure is also internal
tamper 3, enabled at reset, which erases the backup registers and the
crumb with them (RM0461 6.2.11 and 31.6.1). Only a backup-domain reset
clears LSECSSD.

## Crumb

What each task was doing when the board reset goes in the TAMP backup
registers: 20 registers of 32 bits, kept through a system reset and a
Standby wake (RM0461 sections 31.2 and 31.3), lost when the supply
collapses, which is a cold boot anyway. SRAM is the wrong home: with the
`SRAM_RST` option bit at 0, a system reset erases SRAM1 and SRAM2 (RM0461,
FLASH_OPTR bit 25). The 80 bytes hold a magic word, a checksum, the flight
mode, the reset reason, each task's last phase and heartbeat age, the burn
attempt count and a boot counter. No tamper event may erase them:
TAMP_CR1 resets to 0xFFFF0000, every internal tamper enabled, and an
internal tamper erases the backup registers by default (RM0461 31.6.1),
so `board::after_init` turns every tamper off once Embassy has the
clocks (its clock setup may reset the backup domain, and the TAMP with
it). Over SWD the backup registers read as zeros until the boot sets
RTCAPBEN.

## Watchdog

The IWDG counts the LSI through a prescaler of at most /256 into a 12-bit
reload: 30.8 to 35.5 s over the LSI's 29.5 to 34 kHz (DS13105 table 58),
so the monitor plans against 30.8 s. `board::early` starts it within
microseconds of the reset (`IWDG_SW` stays 1: Option bytes, below).
RM0461 describes no early-warning interrupt
for this IWDG, and LPTIM1, the only LPTIM that runs in Stop2, is Embassy's
time driver, so the warning stage is the RTC wakeup timer on the 1 Hz
ck_spre clock (EXTI direct line 20), re-armed with every feed and firing
27 ck_spre ticks later. The RTC runs on the LSI, the IWDG's own clock, so
the warning keeps its 16 % lead whatever the LSI's frequency. The re-arm waits up to 10 ms for WUTWF (about 4 ms
with the reset prescalers, RM0461 30.3.9) and reads the timer back; the
boot stops the previous boot's countdown, which runs through a reset. It writes the crumb from the heartbeats and resets the board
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
end-of-conversion in `blocking_read`, the DMA completion behind an SPI or
UART transfer, and the LPTIM1 time driver's wait for CMPOK, inside a
critical section, which a stopped LPTIM clock would make endless (the LSI
cannot stop: Low-speed clock, above) and which 0.6.0 as released could
make endless on its own (patched: [build.md](build.md#patched-embassy-stm32)). The I2C driver's own waits are
bounded by its config timeout ([sensors.md](sensors.md#i2c-bus)). Each is a wait on the chip itself rather than on
an outside part, and each sits inside a task with a heartbeat, so a hang
there is a stall the monitor names, or a warning-stage reset if it holds
the executor.
