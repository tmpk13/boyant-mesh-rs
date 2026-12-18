# boyant-mesh-rs

Rust firmware for the [cc1200-balloon-v1](https://github.com/tmpk13/cc1200-balloon)
high-altitude balloon board: a Seeed Wio-E5 (STM32WLE5) driving a CC1200
434 MHz AltOS telemetry downlink, an AT6558R GNSS receiver, four air
sensors and a burn-wire cutdown, and joining an embedded-nano-mesh LoRa
network. Built and tested on the host, and running on the first board on
the bench ([PLAN.md](PLAN.md) has the bench steps).

- `mise run test`: every host test, the state-space models and the flight replays
- `mise run lint`: clippy on the host crates and on the firmware for its target
- `mise run build`, `mise run size`: build the firmware and check it fits
- `mise run run`: flash it over SWD and stream its log (ask before the first flash of a factory module)
- `mise run bench`: the same over the Picoprobe with OpenOCD, on a build that never sleeps in Stop
- `mise run log`, `mise run crumb`: read what the board wrote about itself
- `mise run config-write`, `mise run key-write <file>`: write `config.toml` or the cutdown key to the board
- `mise run telem <file>`: decode a ground station's capture
- `mise run sdr-check`, `mise run sdr-cw`: check the RTL-SDR, then measure the `cw` build's carrier for `cc1200_cal` (once per machine: `mise run sdr-access`)
- `mise run sdr-downlink`: capture the board's telemetry packets with the RTL-SDR and measure each one

`mise tasks` lists the rest. Components: [ARCHITECTURE.md](ARCHITECTURE.md).
Decisions: [NOTES.md](NOTES.md). Before a flight: [docs/CHECKLIST.md](docs/CHECKLIST.md).
Open questions: [QUESTIONS.md](QUESTIONS.md). License: GPL-2.0-or-later,
for the AltOS port ([notes/build.md](notes/build.md#license)).
