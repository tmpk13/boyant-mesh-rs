# Questions

Decisions only you can make. Each recommended option is already applied in
[PLAN.md](PLAN.md); an answer only redirects the plan. Answer on the
`Answer:` line or in chat (`Q2 B`).

## Q1. Write the CC1200 driver from TI's documents, or port AltOS's GPL code?
Why it matters: AltOS is GPL-2.0-or-later and this repo is MIT. A port is a
derived work, and everything linked with it becomes GPL
([NOTES.md](NOTES.md#altos-license)).
- A. From TI's documents (recommended): SWRU346 and SWRS123 for the driver,
  AltOS for what to set and as test vectors. The repo stays MIT.
- B. Port AltOS and relicense this repo GPL-2.0-or-later: a known-good
  driver sooner, at the cost of the license.

Applied: A, in PLAN.md (phase 2).
Answer:

## Q2. Should the CC1200 downlink speak AltOS telemetry?
Why it matters: it picks the packet format and the ground station. AltOS
packets let a TeleDongle or TeleBT with AltosUI track the balloon with maps
and logs, but fix the packets at 32 bytes in AltOS's layouts.
- A. AltOS-compatible (recommended): TeleGPS location, satellite and
  configuration packets (types 0x05, 0x06, 0x04) for the track, companion
  packets (0x07, twelve 16-bit channels) for the sensors and health, at
  38.4 kBd with the CC1200's FEC.
- B. Our own format on the same PHY: free layout, but the ground side needs
  our own receiver and decoder.

Applied: A, in PLAN.md (goals, phase 2).
Answer:

## Q3. Which mesh does the LoRa radio join?
Why it matters: it decides the protocol, the airtime and who the balloon
talks to. nano-mesh-telemetry defines 32-byte packets for embedded-nano-mesh
nodes. telemetry-in-midair-rs dropped embedded-nano-mesh for leaf/repeater
frames because it padded every payload to 32 bytes and its listen model
assumed sub-millisecond packets (its commit 8c286b8).
- A. The embedded-nano-mesh network, with nano-mesh-telemetry packets
  (recommended): the repo's name and that library point at an existing
  network the balloon should be part of. Answer with its nodes' radio
  settings if they are not LoRa on 915 MHz.
- B. Leaf/repeater frames from telemetry-in-midair-rs: the shortest airtime,
  but only nodes running that protocol take part.
- C. No mesh in v1: the CC1200 downlink only.

Applied: A, in PLAN.md (phase 7), behind a transport trait so B can replace
it.
Answer:

## Q4. When may the firmware fire the cutdown on its own?
Why it matters: an autonomous rule can end a runaway flight, and it can also
end a good one. The burn channel is the board's most dangerous output
(hardware repo, BOARD_REVIEW.md section 2).
- A. Only on an authenticated command, plus a flight-time limit that is off
  unless a flight's config sets it (recommended).
- B. A command, plus geofence and altitude-ceiling rules set per flight.
- C. Never: no cutdown in the firmware.

Applied: A, in PLAN.md (phase 6).
Answer:
