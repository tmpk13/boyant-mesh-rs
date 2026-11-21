# Architecture

Built and tested on the host, and running on the first board on the bench
(the bench steps are in [PLAN.md](PLAN.md)). The board's nets, pins and power are in the
hardware repo's
[ARCHITECTURE.md](https://github.com/tmpk13/cc1200-balloon/blob/main/ARCHITECTURE.md);
this file covers what the firmware does with them.

## Crates

```mermaid
flowchart TD
    firmware["firmware/<br/>Embassy binary, STM32WLE5JC"] --> proto["proto/<br/>policy and formats, no_std"]
    firmware --> cc1200["cc1200/<br/>CC1200 driver, no_std"]
    firmware --> sensors["sensors/<br/>SCD40, BME688, AS3935, BMV080 probe"]
    firmware --> loraphy["lora-phy<br/>SX126x in the STM32WL"]
    firmware --> embassy["vendor/embassy-stm32<br/>0.6.0, LPTIM time driver patched"]
    cc1200 --> proto
    proto --> nmt["nano-mesh-telemetry<br/>embedded-nano-mesh"]
    tools["tools/<br/>host: log, crumb, config, key, telemetry"] --> proto
    proto -.->|dev-dependency| explore["explore/<br/>midair-explore, copied"]
    cc1200 -.->|dev-dependency| explore
    cc1200 -.->|ported from| altos["AltOS 1.9.22<br/>ref/, fetched"]
```

`proto/`, `cc1200/` and `sensors/` build for the host as well as the
target; every decision the firmware makes is a value there, so `cargo test`
and the exhaustive models cover it without hardware. The drivers are
tested against fake chips and buses.

## Tasks

```mermaid
flowchart LR
    subgraph tasks["Embassy tasks"]
        S["scheduler<br/>mode, schedule, cutdown rules"]
        D["downlink<br/>CC1200"]
        M["mesh<br/>SubGHz LoRa"]
        G["gnss"]
        X["sensors"]
        C["cutdown<br/>burn gate"]
    end
    ST["shared state<br/>config, fix, readings, health, token"]
    R["Requests<br/>one slot per kind"]
    W["monitor<br/>heartbeats, IWDG feed, log writer"]
    S -->|job, bounded wait| G
    S -->|job| X
    S -->|job| D
    S -->|job| M
    S -->|burn decision| C
    G -->|fix| ST
    X -->|readings| ST
    D -->|signed command| R
    M -->|signed command| R
    R --> S
    tasks -.->|beat with deadline| W
    W --> IWDG["IWDG"]
    W --> LOG["log ring in flash"]
    W --> CRUMB["crumb in TAMP"]
    RTC["RTC wakeup<br/>warning stage"] --> CRUMB
```

The scheduler runs each wake as jobs for the other tasks and waits for each
with a bound. The radio token, in the shared state, lets one radio transmit
at a time and none while the GNSS acquires. Commands are checked (CMAC,
counter) where they are received and land in `Requests`, one slot per kind,
so a burst cannot overflow it; the scheduler stores the counter before it
acts. Only the monitor writes the log; a task that logs an event queues
it. The config and key stores are written by the scheduler.

A stall, from the last good beat to the reset:

```mermaid
sequenceDiagram
    participant T as task
    participant W as monitor
    participant L as RTC warning stage
    participant I as IWDG
    T->>W: beat(phase)
    Note over T: stalls
    W->>W: task past its bound
    W->>W: crumb: task, phase, age
    W->>W: log record queued and written
    W--xI: stops feeding
    Note over L: fires only if the monitor stalled too
    L->>L: crumb from the heartbeats
    I->>I: reset
    Note over W: boot reads the crumb and the reset cause, logs both
```

## Pins

| Function | Pin | Peripheral | Note |
|-|-|-|-|
| CC1200 SPI | PB3 SCK, PB4 MISO, PB5 MOSI | SPI1 | at most 7.7 MHz, AltOS's limit for extended-register reads (`ao_cc1200.c:56`) |
| CC1200 chip select | PB14 | GPIO | |
| CC1200 reset | PB15 | GPIO | reset of last resort |
| CC1200 GPIO2 | PB10 | EXTI10, falling edge | end of packet; wakes from Stop2 |
| GNSS UART | PA2 TX, PA3 RX | USART2, receive by DMA ring | |
| GNSS PPS | PA10 | TIM1_CH3 input capture | EXTI10 belongs to PB10 ([notes/radio.md](notes/radio.md#exti-line-10)) |
| GNSS sleep | PC0 | GPIO | `ON_OFF` |
| Sensor bus | PB6 SCL, PB7 SDA | I2C1, 100 kHz | SCD40 0x62, AS3935 0x03, BME688 0x76, BMV080 0x54 to 0x57 |
| AS3935 interrupt | PA0 | EXTI0; TIM2 ETR for antenna tuning | wakes from Stop2 |
| BMV080 interrupt | PB9 | EXTI9 | open drain, active low |
| Burn gate | PA15 | GPIO, high is off | the 100k pull-up holds it off through reset |
| Battery | PB13 | ADC1_IN0, and VREFINT on channel 13 | [notes/sensors.md](notes/sensors.md#battery-voltage) |
| Status LED | PA9 | GPIO | |
| Console | PC1 | LPUART1 TX | `DBG_TX` pad on `J202` |
| Debug | PA13, PA14 | SWD, defmt over RTT | `J202` |
| LoRa RF switch | PA4, PA5, inside the module | GPIO | both low isolates the antenna |

## Timers

| Timer | Use |
|-|-|
| LPTIM1 | Embassy's time driver, on the LSI: the only timer that runs in Stop2 ([notes/build.md](notes/build.md#embassy)) |
| RTC wakeup | the watchdog's warning stage, on the LSI like the IWDG ([notes/reliability.md](notes/reliability.md#watchdog)) |
| TIM1 | PPS capture on CH3 |
| TIM2 | counts the AS3935's LCO on ETR (PA0, AF14) to tune its antenna |

DMA (through the DMAMUX): SPI1 on DMA1 channels 1 and 2, SUBGHZSPI on 3
and 4, I2C1 on 5 and 6, USART2 on channel 7 and DMA2 channel 1.

## Flash

256 KB in 128 pages of 2 KB. No bootloader ([notes/build.md](notes/build.md#no-bootloader)).

| Pages | Size | Use |
|-|-|-|
| 0 to 107 | 216 KB | application |
| 108, 109 | 4 KB | config, two copies written alternately |
| 110, 111 | 4 KB | cutdown key and command counter, two copies |
| 112 to 127 | 32 KB | event log ring, 512 records of 64 bytes |

## Modes

```mermaid
stateDiagram-v2
    direction LR
    state resume <<choice>>
    [*] --> ground: cold boot
    [*] --> resume: reset, valid crumb
    resume --> stored
    resume --> ground
    resume --> flight
    resume --> descent
    resume --> landed
    stored --> ground: command
    ground --> stored: command
    ground --> flight: climbing
    flight --> descent: falling
    descent --> flight: climbing
    descent --> landed: still and low
    flight --> landed: still and low
    landed --> ground: command
```

A reset returns to the mode the crumb holds, so a board that resets at
altitude keeps flying. What each mode runs is in [PLAN.md](PLAN.md#modes).

## One wake in flight

Indicative durations, from the hardware repo's notes and the data sheets;
phase 5 measures them. The SCD40 is read only on the cycles its cadence
calls for, and the BMV080 hourly.

```mermaid
gantt
    title One flight-mode wake, indicative
    dateFormat x
    axisFormat %S s
    tickInterval 1second
    section MCU
    wake on RTC, feed IWDG          :m1, 0, 50
    sleep in Stop2                  :m2, 5600, 6000
    section GNSS
    hot start to fix                :g1, 0, 1000
    ON_OFF low, backup              :g2, 1000, 6000
    section Sensors
    BME688 forced measurement       :s1, 50, 350
    SCD40 measurement, when due     :s2, 50, 5050
    section Radios
    CC1200 downlink, 4 packets      :crit, r1, 1000, 1070
    LoRa mesh slot                  :crit, r2, 1100, 1400
```

The transmitters wait for the fix: both antennas sit centimeters from the
GNSS LNA, so they stay quiet while it acquires.
