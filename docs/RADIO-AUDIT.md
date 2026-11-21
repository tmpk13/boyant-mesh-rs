# Radio audit

*2026-11-20, at firmware `40338e4`. Simulated: arithmetic from data sheet
figures and the firmware's own timing; no radio has been on the bench.
Each assumption is marked; the phase 2 and phase 7 bench work replaces
them with measurements.*

## The two links

| | Downlink | Mesh |
|-|-|-|
| Radio | CC1200, AltOS packet mode | STM32WL SX126x, LoRa |
| Frequency | 434.550 MHz (amateur 70 cm) | 915 MHz (FCC Part 15) |
| Modulation | 2-GFSK, FEC, 38400 / 9600 / 2400 baud | SF9, 500 kHz, CR 4/5 (config keys) |
| Power | +14 dBm (`PA_CFG1 = 0x3f`) | +20 dBm (`lora_power_dbm`) |
| Packet | 32 bytes, 624 symbols with FEC | 43-byte embedded-nano-mesh frame |
| Time on air | 16.25 / 65 / 260 ms | 77 ms |
| Receiver | TeleDongle or TeleBT, AltosUI | another mesh node |

## Link budgets

Free-space path loss, `20 log10(d km) + 20 log10(f MHz) + 32.44`. From
30 km the radio horizon is about 710 km, so the range is set by power, not
by the horizon. Losses: 1 dB of cable and 3 dB of polarization mismatch
(a vertical whip on a swinging payload). Sensitivities are assumptions
from TI's and Semtech's typical figures, not measurements.

**Downlink.** Balloon 0 dBi, sensitivity -110 / -116 / -122 dBm at 38400 /
9600 / 2400 baud (assumed; each 4x slower rate gains about 6 dB).

| Rate | Ground antenna | Path loss allowed | 0 dB margin | 10 dB margin |
|-|-|-|-|-|
| 38400 | whip, 0 dBi | 120 dB | 55 km | 17 km |
| 38400 | Yagi, 9 dBi | 129 dB | 155 km | 49 km |
| 9600 | whip | 126 dB | 110 km | 35 km |
| 9600 | Yagi | 135 dB | 309 km | 98 km |
| 2400 | whip | 132 dB | 219 km | 69 km |
| 2400 | Yagi | 141 dB | 617 km | 195 km |

At AltOS's default of 38400 baud, which the downlink decision named, a
Yagi tracks the balloon to about 50 km with fading margin; a latex flight
drifts 100 to 300 km. `cc1200_rate` is a per-flight config key, and the
ground station must be set to the same rate. A rate of 2400 costs 1 s on
air per wake instead of 65 ms: 46 mC more per wake, about 1.1 mAh a day in
flight. See [QUESTIONS.md](../QUESTIONS.md).

**Mesh.** 2 dBi at each end, sensitivity -123 dBm at SF9 and 500 kHz
(assumed: the SX126x's -174 dBm/Hz floor, a 6 dB noise figure and the
-12.5 dB SNR SF9 demodulates at): 117 km with 10 dB of margin, 369 km at
0 dB. SF7 gives 66 km and SF12 293 km at 10 dB, at 3 and 18 times the time
on air. The other nodes' settings decide it: every node must share the
frequency, the spreading factor, the bandwidth, the coding rate and the
sync word (`lora_public`).

**A whip's null.** A vertical whip has no gain straight up or down. A
ground station under the balloon sees the bottom of the pattern, 10 dB or
more below the figures above; the link is weakest when the balloon is
closest.

## Time on air and the token

One flight-mode wake transmits, in order, never two at once (the radio
token; the state-space model in `proto/tests/statespace_modes.rs` checks
it):

| Step | Radio | Time on air |
|-|-|-|
| GNSS fix | none: the token is closed | up to `fix_timeout_s` |
| Four AltOS packets | CC1200 | 65 ms at 38400, 1.04 s at 2400 |
| Command window | CC1200 receives | `listen_ms`, 400 ms |
| Three mesh frames (two sensor, one statistics) | LoRa | 231 ms |
| Mesh listen, repeating what it hears | LoRa | `mesh_listen_ms`, 3 s |

Both transmitters sit centimeters from the GNSS antenna and its LNA, so
neither transmits while the receiver acquires. The bounds the firmware
waits for each step are the time on air plus margin: the CC1200 driver's
end-of-packet bound is 1.5 times the packet's time on air plus 10 ms, the
mesh's twice the frame's plus 500 ms.

## Duty cycle and identification

**70 cm.** The amateur rules want the station identified at least every
ten minutes while it transmits (47 CFR 97.119). Every downlink carries the
configuration packet with the callsign, and flight mode wakes every ten
minutes, so the identification rides along. The firmware does not
transmit on the CC1200 at all while `callsign` is empty. The CW
calibration build carries no callsign and stops after nine minutes.

**915 MHz.** Part 15 digital modulation (15.247) needs a 6 dB bandwidth of
at least 500 kHz, which LoRa at 500 kHz sits at the edge of; the sweep on
the bench should confirm the occupied bandwidth. At 3 frames a wake every
ten minutes the mesh's own duty is under 0.04 %; repeating adds a frame
per frame heard.

## What this audit could not settle

- The CC1200's sensitivity with the TeleMini match copied onto this board,
  and the match itself: the hardware repo's TODO has the sweep.
- The occupied bandwidth at 915 MHz and 500 kHz.
- Whether the AT6558R keeps a fix above 18 km (phase 3, a GNSS simulator).
- The mesh's real settings: the decision to join the embedded-nano-mesh
  network came without the other nodes' radio settings; the defaults are
  telemetry-in-midair-rs's.
