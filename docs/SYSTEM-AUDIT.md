# System audit

*2026-11-20, at commit `d44955e` (the read started at `ab44387`; the
scheduler commits `89360f1` and `51eb302` landed during it and are
included). Scope: the firmware read end to end (`firmware/src`), the policy
it drives in `proto/`, and the paths into `cc1200/`, `sensors/`,
lora-phy 3.0.1 and embassy-stm32 0.6.0 that the firmware depends on,
checked against RM0461 rev 11 and DS13105 rev 4. Nothing has run on
hardware: every finding is from reading, and the ones that depend on chip
behavior the manuals leave open say so.*

Severity: **critical** can end a flight or burn wrongly, or defeats the
cutdown; **high** loses data or a subsystem in flight; **medium** and
**low** below that. Line numbers are at `d44955e`.

## Resolution

Fixed in `154ebf6` (policy, host-tested) and `ebaa0fc` (firmware), unless
noted; none of it has run on hardware yet.

| Finding | Status |
|-|-|
| C1 | Fixed: cutdown and config requests are ordered queues and a request that does not fit is refused before its counter is accepted; an armed cutdown wakes at the descent cadence; the CC1200 window stays open its whole length; `REQUEST` is cleared after each wake. |
| C2 | Fixed: the fence must be a box (`fence_antimeridian` for one across 180 degrees) and must have held the balloon once before it can fire; any edge change disarms it until a fix inside; problems are logged at boot and after a change. |
| H1 | Fixed: the BME688's readings are cleared before every attempt. |
| H2 | Fixed: EXTI_IMR2 bit 12 (line 44) set when the radio comes up. Bench: run the phase 7 exit test without `debug-sleep`. |
| H3 | Fixed: workers wait for jobs with an hourly re-beat. |
| H4 | Fixed: HardFault and DefaultHandler handlers; the gate off first in the warning stage; flip-link. |
| H5 | Fixed: WUTWF waited up to 10 ms, WUTR and WUCKSEL written with the timer stopped, WUTE in its own write, read back and counted; the boot stops the previous countdown. Bench: the re-arm on the board. |
| H6 | Fixed: every low-speed clock is the LSI and the LSE stays off, after the bench showed a failing crystal stopping LPTIM1 inside a masked wait ([notes/reliability.md](../notes/reliability.md#low-speed-clock)); the burn is timed in core cycles. |
| M1, M3 to M8 | Fixed. M8's continuous-mode policy is in notes/radio.md, "The token in continuous modes". |
| M2 | Fixed: ground goes to descent on a fall and to flight when high. |
| L1 | Documented, not fixed: Stop1, not Stop2, while the drivers are kept (notes/build.md, Embassy). |
| L2 to L11 | Fixed. |

## Critical

### C1. The commanded cutdown cannot be armed and fired in flight mode

Where: `proto/src/config.rs:334` (`arm_window_s` 120 s), `:250`
(`wake_flight_s` 600 s), `:245` (`listen_ms` 400 ms);
`proto/src/requests.rs:50`; `proto/src/cutdown.rs:184-190`;
`firmware/src/scheduler.rs:253`; `firmware/src/downlink.rs:246`.

What: the board takes commands once per wake: 0.4 s on the CC1200 after
the downlink, 3 s in the mesh slot (see also H2). A fire is honored only
inside the arm window, 120 s by default, while flight-mode wakes are 600 s
apart. An arm and a fire that land in the same wake do not help: the
cutdown request slot keeps only the newest kind, so the fire replaces the
arm and is refused as not armed, and the arm's counter is spent. The
CC1200 window also closes on the first packet of any kind, so another
AltOS station on 434.550 MHz takes the wake's only command slot.

Scenario: the operator arms at wake N; the window closes at N + 120 s; the
fire at wake N+1 is refused (`RefusedNotArmed`). Today the only way
through is an accident: `REQUEST` stays signaled after the wake that filed
the arm, so the select at `scheduler.rs:253` returns at once and the next
wake starts immediately (L5). A fire that hits that wake's 0.4 s or 3 s
window, 7 to 70 s later depending on the fix, is honored; nothing tells
the ground when those windows are, and clearing `REQUEST` (an obvious
tidy-up) closes the path completely. The checklist only arms on the
ground, where wakes are 5 s apart, so bench and pad checks pass.

Fix: an explicit command session: after an accepted arm, wake at a short
cadence (`wake_descent_s` or a new key) with both windows open until the
arm window closes or a fire arrives; take cutdown requests in arrival
order, so an arm and a fire in one wake both apply; test arm-and-fire in
flight mode on the bench with a ground sender that repeats the frame
until the counter shows in the configuration packet.

### C2. A swapped or half-updated geofence burns the wire

Where: `proto/src/cutdown.rs:68-76` (`Fence::contains`), `:101-106`;
`proto/src/config.rs:206-216` (range checks per key only), `:320-326`;
`proto/src/requests.rs:52`.

What: nothing checks the fence box as a whole. `lat_min > lat_max` puts
every position outside; `lon_min > lon_max` is read as a box across the
antimeridian, that is everywhere except the band between the two values.
Each edge is its own key, so moving the box in flight takes two to four
Set commands applied a wake apart, with the rule live in between, and
several Sets in one wake keep only the last (M7).

Scenario: a flight over California writes `fence_lon_min_e7 =
-1_210_000_000` and `fence_lon_max_e7 = -1_230_000_000`, west and east
swapped, an easy slip with negative numbers. The boot reports no problem.
After launch every valid 3D fix at 122 W is outside (it is neither >= -121
nor <= -123), counting from the wake that detects the launch, and the
third one burns, about 20 minutes after launch detection at the default
cadence. Swapped latitudes in the southern hemisphere, or an
operator moving the box east by setting the west edge first, do the same.

Fix: treat `lat_min > lat_max` as a config problem (fence off, reported at
boot and in the downlink); require an explicit antimeridian key for
`lon_min > lon_max`; refuse to start the fence rule unless the box
contains the ground-mode fixes taken before launch; make a box change
atomic (stage the edges, apply them with one commit key, or one command
carrying the whole box).

## High

### H1. A BME688 that stops answering declares Landed mid-flight

Where: `firmware/src/scheduler.rs:135`, `:160-168`;
`firmware/src/sensors.rs:286`, `:292`; `proto/src/mode.rs:309-313`.

What: `readings.pressure_pa` keeps its last good value when the BME688
fails or is skipped as absent, and the scheduler feeds it to the mode
machine every wake as a new sample stamped with the current time. Equal
samples give a vertical speed of zero: still. In flight or descent, still
for `landed_after_s` below `landed_below_m` enters Landed, and Landed has
no exit but a command to ground.

Scenario: the BME688 stops answering at -40 C and 4 km during the ascent.
The next flight wake, at least 600 s later, feeds the same 4 km: still
since the last good sample (`still_since_s` takes the previous sample's
time), for `landed_after_s`, below `landed_below_m`, so that very wake
enters Landed. From then on: no sensors, a beacon every 300 s, and the
ceiling and geofence rules are off, since they apply in flight only.

Fix: carry the wake (or a time) with each reading and feed the pressure
track only when this wake's sensor job produced a fresh value; clear
`pressure_pa` when the read fails or the device is skipped.

### H2. The LoRa radio's interrupt cannot wake the MCU from Stop

Where: `firmware/src/mesh.rs:125-131` (`await_irq`), `:227-236`,
`:245-264`.

What: the sub-GHz radio's IRQ is EXTI direct line 44 (RM0461 table 81). A
direct line wakes the CPU from Stop only while its bit in EXTI_IMR2 is set
(RM0461 14.5, table 83); EXTI_IMR2 resets to 0 (14.6.11) and nothing sets
IM44 (the watchdog sets IM20 for the RTC, Embassy IM29 for LPTIM1). While
lora-phy awaits the IRQ no driver holds a wake guard, so the executor
enters Stop1, and TxDone or RxDone is seen only at the next LPTIM1 alarm:
in a slot, the `with_timeout` deadline. `with_timeout` then polls the
radio future once (lora-phy starts an SPI read of the IRQ status and
returns pending) and the timer second, and the timer wins.

Scenario: every mesh transmit ends in `TransmitTimeout`; `slot()` returns
after its first frame and counts `Fault::Lora` every slot; a frame
received during the listen window is dropped at the deadline. The balloon
neither repeats frames nor takes mesh commands. A build with
`debug-sleep` keeps the clocks running in Stop (DBG_STOP, RM0461
DBGMCU_CR), so a bench run with a probe likely works. Unverified on
hardware.

Fix: set EXTI_IMR2 bit 12 (IM44) when the radio comes up, and run the
phase 7 exit test with a flight build (no `debug-sleep`).

### H3. A day of uptime is a stall

Where: `firmware/src/cutdown.rs:77-78`; `firmware/src/sensors.rs:259-260`;
`firmware/src/mesh.rs:323-324`; `firmware/src/downlink.rs:217-218`;
`proto/src/supervise.rs:300`, `:325-328`.

What: a task waiting for its next job declares `MAX_WAIT_MS`, 24 h, and
`due_after_wait` caps there, so a task that gets no job for 24 h and 5 s
is past its bound. The cutdown task gets a job only when a burn is
decided; the sensors task gets none in landed and stored modes; the mesh
task none while `mesh_address` is 0 (the default) or the mesh is off; the
downlink none in stored mode with `stored_listen_s = 0`.

Scenario: every flight, float or landed beacon phase past 24 h of uptime:
the monitor logs "stall: cutdown in wait" and resets the board, once a
day. The mode survives in the crumb; the health counters, the mode
machine's tracks (a landing being timed starts over), the cutdown rule
streaks and the GNSS configuration state do not, and the log fills with
stalls that look real.

Fix: wait for a job in a loop that re-beats, for example `beat_wait(task,
Wait, 3_600_000)` and `select(JOB.wait(), Timer::after_secs(3_600))`, back
to the top on the timer.

### H4. No HardFault handler: a fault during a burn keeps the FET on

Where: `firmware/src/panic.rs` (panic only); `firmware/src/flash.rs:35-45`
(NMI only); `firmware/src/watchdog.rs:101-118`.

What: cortex-m-rt's default HardFault and DefaultHandler loop forever, and
the RTC warning interrupt cannot preempt HardFault, so a fault leaves every
output as it was until the IWDG resets the board. The warning handler
also leaves the gate to the reset. The build has no flip-link, so a stack
overflow corrupts `.bss` silently instead of faulting.

Scenario: a HardFault (an ECC double error on a fetch, a bad flash access,
corrupted state) while PA15 is low: the burn wire is powered until the
IWDG, up to 35.5 s after the last feed against a 15 s maximum; the crumb
holds only the last snapshot and the boot logs a bare watchdog reset.

Fix: `#[exception]` HardFault and DefaultHandler that call
`cutdown::gate_off()` first, write the crumb with a fault reason and the
stacked PC, and reset; `gate_off()` first in `RTC_WKUP` too; link with
flip-link.

### H5. The warning stage's re-arm may not restart the RTC countdown

Where: `firmware/src/watchdog.rs:72-97` (`arm_warning`), comment at
`:80-82`.

What: with ck_spre selected (WUCKSEL[2] = 1), WUTWF comes up to 1 ck_apre
+ 1 RTCCLK after WUTE is cleared, about 3.9 ms with the reset prescaler
(RM0461 30.3.9). The poll is 10,000 reads of RTC_ICSR, each with the RTC's
two APB wait states: about 2 ms at 48 MHz (an estimate), not the "two
RTCCLK cycles" the comment assumes. When it runs out, WUTR is written
while the RM says it is not writable and WUTE is set again before the
timer acknowledged the stop; whether the countdown restarts then is not
specified. WUCKSEL is also written in the same write that sets WUTE,
while the RM allows writing it only with WUTE = 0 and WUTWF = 1.

Scenario: if an early re-arm does not restart the countdown, three in a
row (8 s apart) let it expire while the monitor is healthy: a Warning
reset naming a task that was fine. The RTC counts through a system reset,
so a warm boot can be reset by the previous boot's countdown before its
own first arm takes. If the combined write does not take after a cold
boot, WUCKSEL stays at RTCCLK/16 and the warning fires 27/2048 s after
arming, every boot. Unverified on hardware.

Fix: poll WUTWF with a bound of at least 10 ms (cycle-counted at
48 MHz); write WUTR and WUCKSEL while WUTE = 0 and WUTWF = 1, then set
WUTE in its own write; read WUTR and WUCKSEL back, and count a fault when
they differ or WUTWF never came.

### H6. A stopped LSE freezes both time bases and can loop the boot

Where: `firmware/src/board.rs:74-78`, `:108-122`; `firmware/src/main.rs:223`.

What: with the LSE running, LPTIM1 (all Embassy time) and the RTC (the
warning stage) run from it, and nothing watches it (no LSECSS, no check).
If the crystal stops in the cold, every `Timer` and `with_timeout` stops,
the warning never fires, and only the IWDG (LSI) resets the board, up to
35.5 s after the last feed. At the next boot `board::early` accepts the
LSE as soon as LSERDY reads 1, and the IWDG does not reset the backup
domain. RM0461 does not say LSERDY clears when a running crystal stops
(only LSECSS detects that, 6.2.11). If it stays set, `main` hangs at its
first timer (the LED blink, `main.rs:223`) before the monitor exists: an
IWDG reset every ~31 s and no downlink. Unverified: the LSERDY behavior.

Scenario: the crystal stops at -50 C during a burn: the gate stays on up
to 35.5 s, then the board boot-loops for the rest of the flight.

Fix: clock the RTC from the LSI so the warning stage does not share the
time driver's clock; at boot, measure the LSE against the MSI before
trusting LSERDY (TIM16 channel 1 can capture the LSE, RM0461 figure 25)
and fall back to the LSI; consider LSECSS and its interrupt (EXTI 19).

## Medium

### M1. The SCD40 phase bound is shorter than the SCD40's own worst case

Where: `proto/src/supervise.rs:214` (`Phase::Scd40`, 8 s);
`firmware/src/sensors.rs:296-298`; `sensors/src/scd40.rs:214-223`
(8.5 s, 9 s with a leftover stop, bus time aside).

Scenario: an SCD40 that never reports data ready runs the whole poll; a
monitor tick in the overdue window resets the board instead of counting
an SCD40 fault, and after the reset the bus health is new, so the next due
wake tries again.

Fix: a 12 s bound, or a beat between polls.

### M2. After a cold boot in flight, Ground mode is left only by climbing

Where: `proto/src/mode.rs:230-239`, `:302-315`; `firmware/src/main.rs:78-80`.

Scenario: a supply dip deep enough to clear the backup domain (a burn on a
cold cell) loses the crumb; the board boots in ground. Falling or landed,
it stays there: GNSS continuous, a full downlink every 5 s (about
670 mAh a day per the checklist), no landed beacon or RDF tone, cutdown
rules off.

Fix: let ground go to descent on a confirmed fall and to landed when still
after one, or put a cold boot whose first fixes are far above any pad
straight into flight.

### M3. A source that stops sampling keeps a transition pending for good

Where: `proto/src/mode.rs:218-225`; `proto/src/schedule.rs:174-179`.

Scenario: `pending()` reads each track's last streak with no age. If the
GNSS stops fixing after one falling sample in flight, `pending()` stays
true: the receiver runs continuously and the board wakes every 30 s until
some other change, tens of mA more.

Fix: ignore or clear a track's streak once its last sample is older than
about two wake periods.

### M4. The GNSS power cycle leaves the receiver on until the next wake

Where: `firmware/src/gnss.rs:276-282` (after `:262`).

Scenario: after a fix session the receiver is put to sleep, then, after
three silent sessions, ON_OFF goes low, 1 s, high, and stays high. A
receiver that runs but is not heard (a broken RX line, a wrong baud rate)
is on one flight wake in three: about 25 mA for 600 s every 30 minutes,
some 200 mAh a day.

Fix: after the cycle, restore the state the job ended in (low after a fix
job).

### M5. The AS3935 antenna tuning counts with a timer that stops in Stop1

Where: `firmware/src/sensors.rs:171-188`.

Scenario: TIM2 counts the LCO on ETR, but its kernel is PCLK1, which stops
in Stop modes; during `Timer::after_millis(gate_ms)` nothing holds a wake
guard unless a GNSS session happens to run, so counts come out low or
zero and `choose_tun_cap` picks a wrong capacitor or none. With
`debug-sleep` the clocks run in Stop and the bench sees correct counts.

Fix: hold `embassy_stm32::rcc::WakeGuard` (Stop1) across the gate, or
busy-wait it.

### M6. The sub-GHz SPI leaves NSS low when a transaction is cancelled

Where: `firmware/src/mesh.rs:70-90`.

Scenario: `transaction()` drives NSS low, awaits the DMA, then drives it
high; a `with_timeout` that drops it in between (the normal case under H2)
leaves NSS low, and the next command is clocked in as part of the aborted
one. The `lora.sleep(false)` after a slot is likely swallowed by the
interrupted status read, so the radio stays in standby (about 0.6 mA) or,
after a received frame, in continuous receive (about 5 mA) until the next
slot's init.

Fix: raise NSS in a drop guard; time out the IRQ wait, never an SPI
exchange.

### M7. Several Set commands in one wake keep only the last

Where: `proto/src/requests.rs:52`; `firmware/src/cutdown.rs:57-59`;
`firmware/src/downlink.rs:121`.

Scenario: the mesh slot can deliver several commands; each Set replaces
the previous one in its slot, while every counter is accepted and
persisted and the configuration packet shows the last counter, so the
ground believes every change landed. With C2, a fence moved by two Sets in
one slot ends up half moved.

Fix: a short ordered queue for Set (or refuse a second one without
accepting its counter), and report the last applied counter.

### M8. The token close outruns the scheduler's heartbeat and gives up open

Where: `firmware/src/scheduler.rs:71`, `:92-113`;
`proto/src/token.rs:37-45`, `:68-72`; `proto/src/schedule.rs:128`, `:151`,
`:174-179`.

Scenario: the close loop waits up to 5 s for a radio still holding the
token under the plan beat (2 s bound), so a mesh or downlink job that
overran its scheduler bound gets the scheduler declared stalled. If the
radio still holds the token after 5 s, the GNSS job starts anyway and the
later release returns the token to free, so a radio may transmit during
acquisition. Separately, in ground, descent and every pending airborne
wake the GNSS runs continuously and the token opens after a session of at
most 3 s, fix or not, so the radios transmit while the receiver
(re)acquires; ARCHITECTURE.md says the transmitters wait for the fix.

Fix: `beat_wait(Scheduler, Wait, 5_000)` before the loop; a closing state
so `release()` goes to closed; decide the continuous-mode policy and
document it.

## Low

- **L1. Stop2 is never reached.** I2C1, SPI1, SUBGHZSPI and ADC1 are
  created in `main` and never dropped; embassy-stm32 0.6.0 counts every
  enabled one against Stop2 on the STM32WL (`rcc/mod.rs:432`,
  `increment_minimum_stop_refcount`), so the executor uses Stop1: about
  4.5 uA against 1 uA at 25 C (DS13105 tables 41, 42). Small against the
  271 uA floor (`proto/src/energy.rs:20`), but NOTES.md and the energy
  model say Stop2.
- **L2. A mode change is persisted after the burn it triggers.**
  `scheduler.rs:145-171`: `modes.sample()` changes the mode, then
  `cut.fix()` and `run_decision()` (up to 20 s) run before `set_mode()`
  writes the crumb; a brownout in the burn resumes the old mode. Call
  `set_mode()` right after each sample.
- **L3. Bounds that match their timeouts exactly or fall short at slow
  LoRa settings.** `Phase::MeshSend` (5 s) is below `take_token` (2 s)
  plus `op_bound` (twice the airtime plus 0.5 s) at SF11-12 and 125 kHz;
  `Phase::MeshInit` (2 s) equals `lora.init()`'s 2 s timeout
  (`mesh.rs:331`); `NanoMesh::new(address, 250)` (`mesh.rs:328`) listens
  250 ms, under one frame's airtime there.
- **L4. An i32 subtraction can overflow.** `gnss.rs:180` computes
  `e.fix.alt_cm - alt` before clamping; `meters_to_cm` accepts up to
  21,474 km, so two valid 3D fixes far enough apart panic (overflow checks
  are on). Use i64.
- **L5. A command cuts the next sleep to zero.** `REQUEST` signaled during
  the wake is still set at `scheduler.rs:253`, so the wake after any
  accepted command starts at once (the comment says none is filed while
  asleep). C1 depends on it today.
- **L6. The monitor erases a commanded reset's reason.** `monitor.rs:92-94`
  turns `Commanded` back into `Snapshot` if its tick lands in the 100 ms
  before the reset (`scheduler.rs:343-346`).
- **L7. Flash details.** No D-cache reset after an erase (RM0461 3.3.3 on
  stale buffers; ST's HAL flushes); an ECCC flag left set stops FLASH_ECCR
  from recording a later double error (3.3.3) and is cleared only inside
  the NMI; PESD is not checked (3.3.6). The record CRCs are the backstop.
  `flash.rs:37-45`, `:85-103`, `:144-154`.
- **L8. A late result can still answer the next job.** Resetting a result
  before handing out a job (`scheduler.rs:100`, `:117`, `:200`, `:214`,
  `:268`) clears only results that already arrived; a worker still on a job
  the scheduler gave up on signals into the next wait (the GNSS one opens
  the token while the receiver acquires). A job number in the job and the
  result closes it.
- **L9. A stale fix goes down flagged valid.** `downlink.rs:71` sends the
  last epoch; `gnss.rs:188` replaces it only when an epoch arrives, so a
  silent receiver repeats the last valid position.
- **L10. Regulatory ranges.** `cc1200_freq_khz` accepts 410 to 480 MHz
  (`config.rs:237`) against the US 70 cm band of 420 to 450 MHz;
  `lora_freq_khz` accepts 902 and 928 MHz (`config.rs:295`), where a
  500 kHz channel is half out of band; the `cw-test` build transmits for
  nine minutes without the token while the scheduler runs mesh slots
  (`downlink.rs:173-191`).
- **L11. Stale documents.** ARCHITECTURE.md:76 and PLAN.md:70, :167 still
  describe an LPTIM1 warning stage (the code uses the RTC wakeup timer);
  `proto/src/cmac.rs:3` says the firmware uses the AES peripheral (it runs
  software AES).

## Checked and sound

- **Burn gate.** PA15 is driven high before anything else
  (`board::early`); Embassy's init only enables the GPIO clocks (the
  generated `init_gpio`), so the pin keeps its setting; after any reset
  PA15 is AF0 with its pull-up (RM0461 8.4.1, 8.4.4) besides the board's
  100k. `gate_on` is reached only from `cutdown_task` on a
  `Decision::Burn`, which only `Cutdown::start` makes; the duration is
  clamped twice; FLAG_BURNING goes into the crumb first; a reset during a
  burn is not resumed; the panic handler turns the gate off before
  anything else; the scheduler's timeout turns it off; no other code takes
  PA15, and every GPIOA mode change runs in thread mode.
- **Cutdown policy** (`proto/src/cutdown.rs`): arm, fire and disarm,
  the attempt limit across resets, the quiet time after a burn and after
  a reset with burns behind it, rules in flight mode only, streaks reset
  outside it.
- **Commands.** CMAC per RFC 4493 (subkeys, padding), a 64-bit tag
  compared in constant time, the tag checked before the counter, the
  counter strictly increasing, persisted before the command is acted on,
  the command dropped when the write fails, `last_counter` restored from
  flash at boot; a reset between acceptance and persistence loses the
  command but cannot replay an executed one; the CC1200 path requires a
  good CRC.
- **Shared state and locks.** No nested `shared::with`, no await inside a
  blocking mutex, the async mutexes (ADC, console, I2C bus) never held
  across a wait on another task, one waiter per signal, the crumb a `Cell`
  so a panic cannot hit a borrow. The battery read now beats the
  scheduler's own heartbeat (`89360f1`).
- **Supervision.** The heartbeat arithmetic (wrapping, signed
  differences); the IWDG setup against RM0461 (key sequence, /256, reload
  0xFFF, SR polled); the margins (warning at 27 to 28.7 s against an IWDG
  of at least 30.8 s, on the LSE or the LSI); EXTI line 20 for RTC_WKUP
  (table 81); a stale WUTF cleared before the NVIC enable; the crumb read
  before Embassy can reset the backup domain, and Embassy's LSE check
  leaving the backup domain alone on a warm reset; the option bytes
  against RM0461 3.8.7; RCC_CSR bits and their decode order against
  6.4.31.
- **Flash.** Erase and program against RM0461 3.3.6 (BSY and CFGBSY,
  errors cleared, PER/PNB/STRT, PG and two word writes, PG and PER cleared
  and the lock restored on every path); alignment checks; the two-copy
  stores (the newest copy is never the one erased, the CRC covers header
  and payload, padding to double words, read buffers in bounds); the log
  ring (torn slots skipped, the head by highest sequence, erase at page
  starts); the NMI handler clears ECCD.
- **Low power.** LPTIM1 as time driver (prescaler 1 on the LSE or the
  LSI, EXTI 29 unmasked by Embassy), RCC re-initialized after Stop, the
  stop refcounts balanced for the UART ring buffer and the DMA wake
  guards, the GNSS ring buffer dropped at the end of each session and
  never cancelled mid-session, EXTI0 and EXTI10 as wake sources.
- **Regulatory.** No CC1200 transmission without a callsign
  (`schedule.rs:92`, `:108-109`) or without the token; the RDF tone only
  after packets and with a callsign; the callsign in every downlink's
  configuration packet; stored mode receives only; LoRa transmits only
  inside `slot()` while holding the token.
- **Arithmetic and units.** The scheduler's bounds and sleeps (ms against
  s), the atmosphere table and the mode machine (i64), the cutdown
  (saturating), the NMEA number parser (digit limits), the power and
  schedule arithmetic.

## Not checked

- Anything on hardware: the open points are the RTC's behavior when WUTE
  is set again before WUTWF (H5), whether LSERDY clears when a running
  crystal stops (H6), the real WUTWF poll time, and the Stop-mode current.
- lora-phy and embedded-nano-mesh beyond the calls the firmware makes, in
  particular how embedded-nano-mesh handles a malformed frame with
  overflow checks on (a panic there would be a reset per bad frame).
- The CC1200 driver's sequencer and the sensor drivers beyond the timing
  the firmware relies on; their own host tests cover them.
- Embassy internals beyond the paths cited (ADC calibration, `reinit_saved`
  details), and the AT6558R's behavior above 18 km.
- The ground side of the CC1200 uplink: no tool in this repo transmits a
  signed frame on 434 MHz.
