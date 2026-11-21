# boyant-mesh-rs

Rust firmware for the [cc1200-balloon-v1](https://github.com/tmpk13/cc1200-balloon)
high-altitude balloon board: a Seeed Wio-E5 (STM32WLE5) driving a CC1200
434 MHz telemetry downlink, an AT6558R GNSS receiver, four air sensors and a
burn-wire cutdown, and joining a LoRa mesh. Nothing is built yet:
[PLAN.md](PLAN.md) is the plan.

- `mise run fetch-altos`: clone AltOS 1.9.22, the CC1200 reference, into `ref/` (gitignored)

`mise tasks` lists the rest. Components: [ARCHITECTURE.md](ARCHITECTURE.md).
Decisions: [NOTES.md](NOTES.md). License: GPL-2.0-or-later, for the AltOS
port ([NOTES.md](NOTES.md#license)).
