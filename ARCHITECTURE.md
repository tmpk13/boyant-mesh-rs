# Architecture

Planned, not built: this is the shape [PLAN.md](PLAN.md) builds toward. The
board's nets, pins and power are in the hardware repo's
[ARCHITECTURE.md](https://github.com/tmpk13/cc1200-balloon/blob/main/ARCHITECTURE.md);
this file covers what the firmware does with them.

## Crates

```mermaid
flowchart TD
    firmware["firmware/<br/>Embassy binary, STM32WLE5JC"] --> proto["proto/<br/>policy and formats, no_std"]
    firmware --> cc1200["cc1200/<br/>CC1200 driver, no_std"]
    firmware --> nmt["nano-mesh-telemetry<br/>mesh packets (Q3)"]
    tools["tools/<br/>host: log, crumb, config, telemetry"] --> proto
    proto -.->|dev-dependency| explore["midair-explore<br/>from telemetry-in-midair-rs, pinned"]
    cc1200 -.->|test vectors| altos["AltOS 1.9.22<br/>ref/, not linked"]
```

`proto/` and `cc1200/` build for the host as well as the target; every
decision the firmware makes is a value there, so `cargo test` and the
exhaustive models cover it without hardware.

## Tasks

```mermaid
flowchart LR
    subgraph tasks["Embassy tasks"]
        S["scheduler<br/>mode, schedule, radio token"]
        D["downlink<br/>CC1200"]
        M["mesh<br/>SubGHz LoRa"]
        G["gnss"]
        X["sensors"]
        C["cutdown"]
    end
    R["Requests<br/>one slot per kind"]
    W["monitor<br/>heartbeats, IWDG feed, log writer"]
    G -->|fix, time| S
    X -->|readings| S
    S -->|transmit grant| D
    S -->|transmit grant| M
    D -->|commands| R
    M -->|commands| R
    R --> S
    R --> C
    tasks -.->|beat with phase| W
    W --> IWDG["IWDG"]
    W --> LOG["log ring in flash"]
    W --> CRUMB["crumb in TAMP"]
```

The scheduler holds the only radio token, so the CC1200 and the LoRa radio
never transmit at once. Commands land in `Requests`, one slot per kind, so a
burst cannot overflow it. Only the monitor writes flash; a task that logs an
event queues it.

A stall, from the last good beat to the reset:

```mermaid
sequenceDiagram
    participant T as task
    participant W as monitor
    participant L as LPTIM1 warning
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
| GNSS PPS | PA10 | TIM1_CH3 input capture | EXTI10 belongs to PB10 ([NOTES.md](NOTES.md#exti-line-10)) |
| GNSS sleep | PC0 | GPIO | `ON_OFF` |
| Sensor bus | PB6 SCL, PB7 SDA | I2C1, 100 kHz | SCD40 0x62, AS3935 0x03, BME688 0x76, BMV080 0x54 to 0x57 |
| AS3935 interrupt | PA0 | EXTI0; TIM2 ETR for antenna tuning | wakes from Stop2 |
| BMV080 interrupt | PB9 | EXTI9 | open drain, active low |
| Burn gate | PA15 | GPIO, high is off | the 100k pull-up holds it off through reset |
| Battery | PB13 | ADC1_IN0, and VREFINT on channel 13 | [NOTES.md](NOTES.md#battery-voltage) |
| Status LED | PA9 | GPIO | |
| Console | PC1 | LPUART1 TX | `DBG_TX` pad on `J202` |
| Debug | PA13, PA14 | SWD, defmt over RTT | `J202` |
| LoRa RF switch | PA4, PA5, inside the module | GPIO | both low isolates the antenna |

## Timers

| Timer | Use |
|-|-|
| TIM1 | PPS capture on CH3 |
| TIM2 | counts the AS3935's LCO on ETR to tune its antenna |
| LPTIM1 | the watchdog's warning stage |
| RTC | wake from Stop2; the calendar, set from GNSS |
| TIM16 | Embassy's time driver while awake, unless its low-power mode takes the RTC |

## Flash

256 KB in 128 pages of 2 KB. No bootloader ([NOTES.md](NOTES.md#no-bootloader)).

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
