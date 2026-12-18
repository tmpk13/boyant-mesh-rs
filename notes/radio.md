# Downlink, commands and the mesh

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

## The token in continuous modes

In ground and descent mode, and on any wake that confirms a mode change,
the GNSS runs continuously: it is already tracking, and the token opens
after a session of at most 3 s whether or not that session produced a
fix. Holding the downlink until a fix would silence a board whose receiver
has lost the sky. A transmission that held the token before an
acquisition finishes first: the token is closing, and its release closes
it.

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

## CC1200 sleep

AltOS leaves the CC1200 in IDLE between packets; the power budget in the
hardware repo assumes SLEEP. The driver strobes `SPWD` after every
operation (it acts only from IDLE, SWRU346B section 9.2), wakes the chip by
holding chip select low (9.3) while clocking `SNOP` until CHIP_RDYn, bit 7
of the status byte, reads ready - at most 20 polls 100 us apart against a
0.24 ms crystal start (SWRS123D 4.13); the SO pin belongs to SPI1 and
cannot be watched as a GPIO. Every register AltOS writes is retained in
SLEEP (SWRU346B 3.2.1, table 5: normal 0x00-0x2E, extended 0x00-0x39);
the FIFOs are flushed (3.2.4). The driver reads every configured register
back after each wake anyway and resets the chip on a mismatch. XOSC1's bit
0 is a read-only crystal-stable flag, so the readback masks it (AltOS
writes 0x03).

## AltOS waits

Two waits in AltOS's CC1200 driver have no bound. `ao_radio_idle` strobes
`SIDLE` until the chip reports IDLE (`ao_cc1200.c:234-242`), and
`ao_radio_run` waits for the end-of-packet interrupt with a timeout of 0,
which sleeps until woken (`ao_cc1200.c:794`). A chip that stops answering
hangs the radio task in either. Here SIDLE is strobed at most 10 times, and
the end of a packet is awaited for 1.5 times its airtime plus 10 ms: 35,
108 and 400 ms at 38400, 9600 and 2400 baud, for 624 symbols (32 preamble,
16 sync, 576 of FEC-coded packet, `ao_fec_tx.c:66-81`). An expired bound
pulses `RADIO_RST` (PB15) for 1 ms (no documented minimum), reconfigures,
and returns an error the downlink counts. AltOS's driver has no reset line
and relies on the `SRES` strobe (`ao_cc1200.c:678`).

Three more departures from AltOS 1.9.22, each on purpose: its receive
timeout stretch once a sync word is seen is dead code (the abort flag
breaks the loop first, `ao_cc1200.c:765-767`, `:1031-1033`); the port does
what it intends, one stretch while a packet is in progress. It re-reads
`MARC_STATUS1` without a bound after an edge; the port reads it at most
four times. Its RDF setup writes 12 into the 3-bit `MDMCFG2` field; the
port sends the byte AltOS actually sends, 0x18. Location packets carry
the DOPs times 10, as AltOS's GPS drivers send them and altoslib divides
them, not times 5 as the comment in `ao_telemetry.h` says.

## Callsign

434 MHz is the amateur 70 cm band in the US: the downlink needs a licensed
operator's callsign, and amateur rules forbid obscuring the content. AltOS's
configuration packet (type 0x04) carries the callsign, which identifies the
station. The firmware refuses to transmit on the CC1200 while the `callsign`
config key is empty, and the cutdown command is signed with AES-CMAC, not
encrypted, so its content stays readable.

## Commands

Every uplink command is signed (AES-CMAC, a 64-bit tag, NIST SP 800-38B
section A.2's minimum) and carries a counter that must exceed the last one
accepted, kept in flash beside the key: the cutdown's rules are config
keys, so an unsigned "set the ceiling to 1 m" would be a cutdown by
another name. The counter is written to flash before a command is acted
on; a command whose counter cannot be stored is dropped. The CMAC runs on
RustCrypto's software AES, the code the host tests check against RFC 4493,
rather than the STM32WLE5's AES peripheral, whose key and word order only
the bench could confirm. `boyant sign` (`mise run sign`) builds the frames
on the ground. There is no acknowledgment packet: the configuration packet
carries the last accepted counter in its flight-log-size field, which a
TeleGPS does not use and AltosUI shows.

## Measuring the carrier with an RTL-SDR

`mise run sdr-cw` measures the `cw` build's carrier with an RTL-SDR Blog
V4 cabled to the board.

- **Attenuation: 50-60 dB of 50-ohm coaxial pads**, the larger one at the
  board. The CC1200 sends up to +14 dBm; the RTL-SDR survives about +10
  dBm, and its 8-bit ADC and mixer overload well before that: above about
  -30 dBm in, spurs and intermodulation appear even at the lowest gain. 50
  dB puts the carrier at -36 dBm, 60 dB at -46 dBm. The pads also give
  the CC1200 its 50-ohm load; never key it into nothing.
- **Bias tee off.** The V4 can put 4.5 V on its center pin; the tasks run
  `rtl_biast -b 0` first. Behind the pads only about 15 mV of it reaches
  the board, but a dongle cabled straight to the board would put all of
  it into the matching network. A meter across the SMA (center to shell,
  dongle plugged in) shows the state.
- **Gain low and fixed.** `rtl_sdr -g 0` means automatic gain, which
  hides overload; the task asks for 1 dB (the tuner's nearest step). The
  tool reports the fraction of samples at the ADC's rails: above 0.1 % the
  receiver is clipping.
- **Tuned 100 kHz below the carrier**, away from the RTL2832's DC spike.
- **The receiver's clock limits the answer.** The V4's TCXO is specified
  to 1 ppm, about 435 Hz at 434.550 MHz, about six steps of `cc1200_cal`
  (one step is about 76 Hz). If the dongle's error is known from a
  reference, pass it as `--ppm`.
- **The tools come from conda-forge through pixi** (`pixi.toml`), not
  apt: rtl-sdr 2.0.3 knows the V4 and detaches the kernel's DVB-T driver
  itself, so no module blacklist is needed. Opening the USB device without
  root needs the package's udev rules (`mise run sdr-access`, once per
  machine), which give it to the `plugdev` group.

## Measuring the packets with an RTL-SDR

`mise run sdr-downlink` captures the board's telemetry with the same
cabling and tuning as the carrier measurement, and `boyant bursts` finds
each packet and reports its start, length, level, carrier offset and
deviation. It checks the transmitter without decoding: a packet of the
right length (16.25 ms at 38400 baud) at the right interval, near the
commanded frequency and with about the configured deviation, means the
CC1200 is set up and keyed as intended. Decoding the bits would also need
AltOS's convolutional code and interleaver on the receive side.

- **Low power for bench work:** `cc1200_power = 3` is about -16 dBm, so
  -66 dBm behind 50 dB of pads. The task's default gain of 20 dB suits
  that; at full power (+14 dBm, -36 dBm at the dongle) use `--gain 1`,
  and watch the clipped figure either way.
- **No callsign, no packets.** The CC1200 stays silent until `callsign` is
  set, so an empty capture first means checking the config the board
  holds.
- **The deviation reads low.** The tool takes the median distance of the
  instantaneous frequency from the packet's mean. 2-GFSK rounds the
  shortest symbol runs off before the full swing, so expect a figure a
  little under the configured 20.5 kHz; a figure near half or double it
  means another rate or a wrong DEVIATION_M.
- **A downlink is four packets 18 ms apart** (16.3 ms each), one per
  AltOS telemetry type, so the intervals read 0.02 s three times and then
  the wake period (8.5 s in ground mode: 5 s asleep plus the GNSS session).
- **The per-packet offset scatters by about 1 kHz:** each packet's coded
  bits are not exactly balanced between the two tones.
- **The offset is the calibration's error plus the dongle's,** as for the
  CW carrier; the CW measurement is the precise one.

## The 2 m band (136.7 to 160 MHz)

The CC1200 can also tune 136.7 to 160 MHz (FS_CFG.FSD_BANDSELECT 1011, LO
divider 24, SWRU346B). The data sheet lists the band, as 137 to 158.3 MHz,
only under "possible support" (SWRS123D section 4.5): TI does not
characterize it. AltOS never uses it. The FREQ word sets the VCO, and the
carrier is the VCO over the LO divider, so the word for 144.390 MHz at
divider 24 is the word for 433.170 MHz at divider 8: the calibration
measured at 434.550 MHz carries over unchanged. On the bench board the
`cw-2m` build (`mise run cw-2m`) put its carrier at 144.389996 MHz, 4 Hz
off, with the 434.550 MHz calibration.

The board's matching network is built for 434 MHz and does not filter the
2 m harmonics: measured with the RTL-SDR at one gain, the second harmonic
(288.78 MHz) was about 11 dB and the third (433.17 MHz) about 14 dB below
the carrier (a few dB of uncertainty, since the tuner's gain varies with
frequency). The amateur rules (47 CFR 97.307(e)) want spurious emissions
at least 40 dB below the carrier for 2 m transmitters under 25 W. So 2 m
from this board needs a 2 m matching network and low-pass filter first;
until then it is for a shielded box only, which is why the config's
frequency range stays at 420 to 450 MHz and only the `cw-2m` build reaches
2 m.
