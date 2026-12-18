# Notes

One topic per file. Read this index, then only the files the task touches.

Non-obvious problems and decisions, with the reason. The plan is in
[PLAN.md](PLAN.md).

- `notes/build.md`: fetching AltOS, the license, Embassy and Stop modes, the time base, the patched embassy-stm32 (LPTIM time driver), the copied explorer, soft float, no bootloader, the first SWD flash, bench debugging with the Picoprobe and its NRST wire
- `notes/reliability.md`: why every low-speed clock is the LSI, the crumb and the tampers, the watchdog and its RTC warning stage, flash ECC, the option bytes, the HAL waits nothing can bound
- `notes/radio.md`: AltOS packets, the CC1200's SLEEP and bounded waits, the callsign, signed commands, the token, embedded-nano-mesh over LoRa, EXTI line 10, measuring the CW carrier and the packets with an RTL-SDR (attenuation, bias tee, gain, low power), the 2 m band and its harmonics
- `notes/flight.md`: the cutdown rules and the mode machine's decisions
- `notes/sensors.md`: the battery voltage, the I2C driver's NACK and timeout quirks, Bosch's compensation overflow, the BMV080 SDK, the AT6558R and CASIC
