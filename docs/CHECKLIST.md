# Flight readiness

What a board needs before it flies, in order. Each step names the mise
task that does it or checks it. The bench steps of [PLAN.md](../PLAN.md)
(phases 0 to 9) come first; this list is for every flight after that.

## Once per board

1. **Read the option bytes before the first flash.** A factory Wio-E5 is
   at RDP level 1; going to level 0 erases Seeed's firmware and its
   LoRaWAN keys for good ([notes/build.md](../notes/build.md#first-swd-flash)).
2. **Set the option bytes** with the command `mise run optbytes` prints.
   The boot logs any drift from the expected set; `mise run log` shows it.
3. **Flash** with `mise run run` and watch the defmt log: the boot line
   names the reset cause, the crumb and the mode. `mise run run` connects
   under reset, so the probe needs NRST wired.
4. **Calibrate the CC1200**: `mise run cw` with a callsign in the config,
   then `mise run sdr-cw` with the RTL-SDR cabled through 50-60 dB of
   attenuation ([notes/radio.md](../notes/radio.md#measuring-the-carrier-with-an-rtl-sdr)).
   It prints the calibration as AltOS computes it
   (`cal * 434550 / measured_khz`); set `cc1200_cal`. The CW build stops
   after nine minutes.
5. **Write the cutdown key**: 32 hex digits in a file outside the repo,
   `mise run key-write <file>`. Keep the file with the ground station's
   signer; a recovered board gets a new key.

## Every flight

1. **Config.** Copy `CONFIG.example.toml` to `config.toml` and set at
   least `callsign`, `serial`, `flight`, `mesh_address`, and the cutdown
   rules this flight wants (`ceiling_m`, the `fence_*` keys, `burn_ms`).
   `mise run budget` prints the energy per mode with it. Write it with
   `mise run config-write`; the boot after logs the config's sequence
   number and any key it refused.
2. **Clear the history.** Read the log and the crumb first
   (`mise run log`, `mise run crumb`) and keep them with the flight's
   records; a fresh cell clears the crumb, and the log ring needs no
   clearing (its records carry boot numbers).
3. **A fresh cell**, its open-circuit voltage measured: above 3.6 V it is
   over the Wio-E5's and the CC1200's maximum (hardware repo, TODO.md).
4. **Ground check.** Power up; the board starts in ground mode: GNSS on, a
   downlink every five seconds. On the ground station: the TeleGPS shows
   up under its serial with the callsign, a fix, satellites, and the
   companion channels (`mise run telem` decodes a capture). The status
   line on `DBG_TX` prints one line per wake.
5. **Command link.** Sign a ping with `mise run sign <keyfile> <serial>
   <counter> ping`, send the mesh payload from a ground mesh node (a
   second board flashed with `mise run ground`, handed the payload with
   `mise run uplink <hex>`), and watch the configuration packet: AltosUI's
   flight log size field becomes the counter. Then arm and disarm the
   cutdown, never fire.
6. **Ground mode is expensive** (about 670 mAh a day): if launch is more
   than a few hours away, command the board to stored mode, and back to
   ground before launch.
7. **Antennas, burn wire, seal.** Burn wire connected through the gate, the
   dummy load removed.

## After the flight

`mise run log` and `mise run crumb` before anything else: the boot count,
any stall, panic or watchdog warning, the mode history, every cutdown
event and every fault counter's last value are in them.
