# Modes and the cutdown

## Cutdown rules

The burn fires on an authenticated command, and on two autonomous rules
set per flight: a geofence and an altitude ceiling. Both are off unless the
flight's config sets them, and each needs several consecutive fixes past
its line, so one bad fix cannot end a good flight. Decided 2026-11-20 over
a command plus a flight-time limit, and over no cutdown.

## Mode machine

Each altitude source (GNSS, the BME688's pressure through the 1976
standard atmosphere) keeps its own track: a vertical speed is taken only
between two samples of one source, and a transition needs one source's run
of `confirm` agreeing samples. A GNSS dropping out above 18 km, or coming
back on the way down, does not break the pressure's run. A landing being
timed (still and below `landed_below_m`) speeds the schedule up; still at
float altitude does not, or a float would run the 30 s cadence for days.
The sleep after a wake is decided after that wake's samples, so a burst
seen at a ten-minute wake shortens that very sleep. All three were bugs
the flight replays found (`proto/tests/replay.rs`). Flight goes to landed
directly when still and low, which the first mode diagram lacked: a false
launch or a slow descent would otherwise never land. Stored mode listens
for commands on the CC1200 every `stored_listen_s` (600 s, about
0.3 mAh/day) without ever transmitting, since a stored board that hears
nothing can only be woken by a power cycle.
