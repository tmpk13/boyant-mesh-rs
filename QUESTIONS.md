# Questions

Decisions only you can make. Each recommended option is already applied;
an answer only redirects work already done. Answer on the `Answer:` line
or in chat (`Q2 B`).

## Q1. Link Bosch's BMV080 SDK into the firmware?
Why it matters: the BMV080 is only readable through Bosch's binary SDK,
whose license is proprietary: a GPL-2.0-or-later binary that links it
cannot be given to anyone else. It also costs 57 kB of flash and 27 kB of
RAM with its stack, about 42 % of the RAM ([notes/sensors.md](notes/sensors.md#bmv080)).
- A. No (recommended): the firmware probes the BMV080 and reports it, and
  never reads it; the schedule's hourly BMV080 slot stays empty.
- B. Yes, behind a cargo feature that is off by default, for builds that
  are flown and never handed out.

Applied: A, in 9daa094 (the probe) and 7d72b36 (the schedule skips an
absent BMV080).
Answer:

## Q2. Fly the downlink at 38400 baud?
Why it matters: the radio audit puts AltOS's default of 38400 baud at
about 50 km with a 9 dBi Yagi and 10 dB of margin, and 2400 baud at about
200 km; a latex flight drifts 100 to 300 km
([docs/RADIO-AUDIT.md](docs/RADIO-AUDIT.md)). The ground station must be
set to the same rate.
- A. 38400 baud by default, as the downlink decision said, and slower per
  flight with `cc1200_rate` in config.toml (recommended).
- B. 2400 baud by default: four times the range, 1 s on air per wake
  instead of 65 ms, about 1.1 mAh a day more.

Applied: A (the `cc1200_rate` default is 0), in 9dbd711.
Answer:

## Q3. Send the balloon's position over the mesh?
Why it matters: nano-mesh-telemetry has no measurement kind for a
latitude, a longitude or an altitude, so today only the CC1200 carries
the track; mesh nodes see the balloon's sensors but not where it is.
- A. No: the track stays on the CC1200 (recommended until the library has
  the kinds).
- B. Ask nano-mesh-telemetry's maintainers to add latitude, longitude and
  altitude kinds, and send a position packet once they exist.
- C. Send a position payload of our own on the mesh, outside the team's
  telemetry types.

Applied: A, in 4bd7243.
Answer:

## Q4. Do the embedded-nano-mesh nodes use LoRa at 915 MHz, SF9, 500 kHz, CR 4/5, the private sync word?
Why it matters: the balloon only hears and repeats nodes that share every
one of these. The mesh decision came without the nodes' settings, so the
defaults are telemetry-in-midair-rs's.
- A. Yes, or close enough to set per flight with the `lora_*` keys
  (recommended: applied as the defaults).
- B. No: answer with the nodes' frequency, spreading factor, bandwidth,
  coding rate, sync word and power, and they become the defaults.

Applied: A, in 9dbd711 and 7d72b36 (`lora_public`).
Answer:
