# Done

- Q1 to Q4 answered and applied: GPL-2.0-or-later for the AltOS port, geofence and ceiling cutdown rules.
- Phase 0: workspace, pinned toolchain, mise tasks, firmware that builds for the STM32WLE5JC with the low-power executor.
- Phase 1: supervision, crumb, reset cause, log ring, two-copy stores, config key table, their state-space models; IWDG with an RTC warning stage, flash with ECC handling, monitor.
- Phase 2: CC1200 driver ported from AltOS with bounded waits and SLEEP, fake-chip tests and a model; AltOS TeleGPS packets; the downlink task.
- Phase 3: NMEA, the fix accumulator, CASIC and the configuration plan; the GNSS task.
- Phase 4: SCD40, BME688, AS3935 and BMV080 probe; the bus policy and recovery; the sensors task.
- Phase 5: mode machine, schedule, radio token, shedding, energy model, flight replays, the modes model.
- Phase 6: AES-CMAC, signed commands, cutdown policy with geofence and ceiling, the cutdown model and task.
- Phase 7: embedded-nano-mesh over LoRa behind a transport trait, the three-node repeat test, the mesh task.
- Phase 8: host tools for the log, the crumb, config and key images, size, budget and telemetry captures.
- Phase 9: radio audit, system audit, flight checklist (software side).
- Ground role for the mesh (`--features ground`) with an SWD uplink mailbox; `boyant sign` for commands.
- System audit (docs/SYSTEM-AUDIT.md): both critical, all six high and the medium and low findings fixed or documented.
- Bench preparation: the board read over the Picoprobe (RDP level 1, factory firmware intact); unlock, option-byte and fault-test tasks.
- First board bring-up: RDP lifted, option bytes set, firmware running on the LSI with its crumb kept, the boot hang traced to embassy-stm32 0.6.0's LPTIM driver and patched, bench tasks (`bench`, `attach`).
- RTL-SDR bench setup: rtl-sdr through pixi, sdr-access/sdr-check/sdr-cw tasks, `boyant carrier` measures the CW carrier and prints cc1200_cal
