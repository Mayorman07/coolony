# Coolony

[![CI](https://github.com/Mayorman07/coolony/actions/workflows/ci.yml/badge.svg)](https://github.com/Mayorman07/coolony/actions/workflows/ci.yml)

ESP32 greenhouse cooling controller inspired by termite mounds. Free
passive airflow comes first; active cooling only kicks in when it has to.

> **v2**: the v1.0 controller rebuilt as an embedded firmware project:
> PlatformIO, FreeRTOS tasks, task watchdog, unit tests and CI. The
> control behaviour is the same as v1.0, except for a stricter
> [cooler plausibility check](#fault-handling-and-alarms) that no longer
> flags a healthy cooler running at partial power. Simulated in Wokwi,
> no physical hardware yet. v1.0 (a single Arduino sketch) is at tag
> [`v1.0.0`](https://github.com/Mayorman07/coolony/tree/v1.0.0).

## Contents

- [Try it](#try-it)
- [Why termites?](#why-termites)
- [Architecture](#architecture)
- [Wiring](#wiring)
- [How Coolony decides](#how-coolony-decides-state-machine)
- [Fault handling, alarms and the watchdog](#fault-handling-and-alarms)
- [Energy: Coolony vs a plain thermostat](#energy-coolony-vs-a-plain-thermostat)
- [Telemetry (MQTT)](#telemetry-mqtt)
- [Build, test and simulate](#build-test-and-simulate)
- [Testing](#testing)
- [Known limitations](#known-limitations)
- [Status and roadmap](#status-and-roadmap)

## Try it

- **v2 (this branch):** build with PlatformIO and run it in the
  [Wokwi for VS Code](https://docs.wokwi.com/vscode/getting-started)
  extension. See [Build, test and simulate](#build-test-and-simulate).
- **v1.0 in the browser:** the
  [online Wokwi project](https://wokwi.com/projects/483841029977513985)
  runs the v1.0 sketch.

Both use the same circuit. Pick a mode with the **slide switch** before
pressing Play (it is read once at boot, like a DIP switch, so restart
after flipping it):

- **Switch to the right: REPLAY.** Coolony replays a hot summer day and
  shows its energy result after about 5 minutes.
- **Switch to the left: LIVE.** Click the DHT22 sensors and drag their
  temperature sliders to drive Coolony yourself.

To watch Coolony live from another device, see [Telemetry (MQTT)](#telemetry-mqtt).

## Why termites?

Termite mounds can ventilate the nest without any power. Measuring
mounds of *Odontotermes obesus* in India,
[King, Ocko & Mahadevan (PNAS 2015)](https://doi.org/10.1073/pnas.1423242112)
found that the mound's structure turns the daily swing in outside
temperature into airflow: air moves through the mound and carries CO₂
out of the nest, driven by that temperature cycle alone. Architect Mick
Pearce drew on termite mounds for the
[Eastgate Centre](https://en.wikipedia.org/wiki/Eastgate_Centre,_Harare)
in Harare, Zimbabwe.

Coolony borrows the principle for a greenhouse: use a free temperature
difference before spending power.

- **Passive first:** compares indoor and outdoor temperature. If outside
  is cooler, it opens a low inlet vent and a high chimney vent, so hot
  air rises out and cool air is drawn in.
- **Active only when needed:** runs a PWM cooler only if airflow alone
  can't hold the temperature.
- **Fail-safe:** detects bad or missing sensor readings and drops into a
  safe state instead of driving actuators on bad data.

## Architecture

### Hardware

```text
Indoor DHT22  ──┐                    ┌──► Inlet vent servo
                ├──► ESP32 ──────────┼──► Chimney vent servo
Outdoor DHT22 ──┘      ▲             ├──► Active cooler (PWM, LED stand-in)
                       │             ├──► Buzzer (alarms)
Strategy switch ───────┘             ├──► OLED status display
                                     └──► MQTT telemetry (every 10 s)
```

### Firmware: a colony of tasks

The firmware is split into four FreeRTOS tasks named after termite
castes. **Workers sense, Colony decides, Soldier guards, and Alates (the
winged termites) fly out with the news.**

```text
            core 1 (control)                       core 0 (network + guard)
 ┌──────────────────────────────────┐    ┌───────────────────────────────────┐
 │  Workers  ── queue of ──►  Colony │    │  Soldier          Alates          │
 │  read both   SensorReading  decide│    │  beep pattern     Wi-Fi + MQTT    │
 │  DHT22s                     + act │    │  heartbeats       publish 10 s    │
 │                             OLED  │    │  stack report     reconnect with  │
 │                               │   │    │      ▲            backoff         │
 └───────────────────────────────┼───┘    └──────┼──────────────▲─────────────┘
                                 │   ColonyStatus snapshot      │
                                 └────────►  (mutex)  ──────────┘
```

All control decisions live in `lib/colony_logic`, a pure C++ library with
no Arduino or FreeRTOS code. The firmware calls it with real sensor
values; the unit tests call the same functions with chosen values.

| Task | Job | Core | Priority | Stack | Period |
|---|---|---|---|---|---|
| **Workers** | Reads outdoor, then (250 ms later) indoor DHT22; queues a `SensorReading` | 1 | 3 | 3072 B | 2 s (`vTaskDelayUntil`) |
| **Colony** | Replay or live input, one control cycle, cooler and vents, OLED, serial status line, publishes the status snapshot | 1 | 2 | 6144 B | each reading (blocks on the queue, 5 s timeout) |
| **Soldier** | Alarm beep pattern, heartbeat watch, stack and heap report | 0 | 4 | 3072 B | 10 ms (`vTaskDelayUntil`) |
| **Alates** | Wi-Fi, MQTT connect and reconnect, publishes JSON | 0 | 1 | 8192 B | 100 ms loop, publishes every 10 s |

Why these choices (each is also explained in
[`src/tasks/tasks.h`](src/tasks/tasks.h)):

- **Workers on core 1, highest priority there:** the DHT22 protocol is
  bit-banged with microsecond timing. Keeping it away from the Wi-Fi
  driver (core 0) and above Colony means nothing interrupts a read.
- **Soldier on core 0:** its 10 ms tick would otherwise preempt Workers
  in the middle of a DHT22 read. It sits above Alates so a slow broker
  never delays an alarm.
- **Alates on core 0, lowest priority:** a broker connect can block for
  the 3 s socket timeout. That now stalls only Alates, never cooling.
- **All priorities (1-4) are far below the Wi-Fi stack** (18-23), so
  network traffic is never starved.
- **Stack sizes are in bytes** (ESP-IDF counts bytes, vanilla FreeRTOS
  counts words). They are deliberately generous starting values: Soldier
  logs each task's high-water mark every 30 s so they can be tuned once
  measured in Wokwi.

### Shared data

- **Workers → Colony: a queue** (length 4) of `SensorReading` structs:
  both temperatures and humidities, a timestamp per sensor and a sequence
  number. Every reading must be used exactly once and in order (each is a
  replay step and an energy-meter slice), which is what a FIFO gives.
  Workers never blocks on a full queue: it drops the reading and logs it.
- **Colony → Soldier and Alates: a `ColonyStatus` snapshot** behind a
  FreeRTOS mutex. Readers want the *latest* value at their own pace
  (every 10 ms and every 10 s) without consuming it. The mutex is held
  only for a struct copy; JSON, network and buzzer work happen on a
  private copy, outside the lock. A mutex (not a binary semaphore) is
  used for its priority inheritance.
- **Serial output:** each line is assembled in RAM and written in one
  call, so lines from different tasks never mix.

### Boot sequence

1. Cooler off and vents closed, buzzer silent, **before anything else**.
2. Read the reset reason and update the reboot counter in NVS.
3. Read the mode switch, initialise sensors, OLED and MQTT client.
4. Create the queue and mutex, configure the watchdog, start the tasks.

Cooling starts straight away; Wi-Fi joins in the background (v1 waited
up to 10 s for Wi-Fi before its first control cycle).

## Wiring

Unchanged from v1 ([`diagram.json`](diagram.json)).

| Part          | ESP32 pin |
|---------------|-----------|
| Indoor DHT22  | GPIO 15   |
| Outdoor DHT22 | GPIO 4    |
| Cooler (LED stand-in, 220 Ω in series) | GPIO 27 (PWM 5 kHz, 8-bit, LEDC channel 0) |
| Inlet vent servo (V+ 5 V) | GPIO 13 (PWM 50 Hz, 14-bit, LEDC channel 2) |
| Chimney vent servo (V+ 5 V) | GPIO 26 (PWM 50 Hz, 14-bit, LEDC channel 3) |
| Buzzer | GPIO 25 (PWM 2 kHz, 8-bit, LEDC channel 4) |
| SSD1306 OLED 128×64 (I2C, address 0x3C) | SDA GPIO 21, SCL GPIO 22 |
| Mode slide switch (middle pin to GND) | GPIO 18 (internal pull-up: LOW = REPLAY, HIGH = LIVE) |

## How Coolony decides (state machine)

Every 2 s Coolony **senses** both temperatures, **decides** its state, then **acts**.

| State | When | Vents | Cooler |
|---|---|---|---|
| COMFORT | Indoor temperature is fine | closed | off |
| PASSIVE | Too warm, and outside is at least 1 °C cooler | open | off |
| ACTIVE | 29 °C or hotter, or outside is not cooler | open if outside is cooler, else closed | proportional: 0% at 26 °C to 100% at 32 °C |
| FAULT | Indoor sensor fails 3 readings in a row | open only if outdoor reading is valid and 10–30 °C | off |

**Hysteresis (1 °C) prevents chattering:** Coolony leaves COMFORT at 27 °C
but only returns at 26 °C, and enters ACTIVE at 29 °C but only hands back
to PASSIVE at 28 °C. A failed outdoor reading counts as "not cooler", so
the vents never open on untrusted data.

Every transition and hysteresis edge is covered by a unit test.

## Vents (servos)

The inlet and chimney always move together: airflow needs both a low
opening and a high one (the stack effect).

- **Closed = 0° (500 µs pulse), open = ~90° (1500 µs pulse).** These
  pulse widths were calibrated against the Wokwi servo, which spans
  roughly 500–2400 µs for 0–180°.
- **Vents close at boot**, so a reset never leaves them in an unknown
  position.
- **Dedicated LEDC channels:** on the ESP32, LEDC channels share timers
  in pairs (0+1, 2+3, ...), and a timer runs at one frequency. The cooler
  (5 kHz) gets channel 0 on its own; both servos (50 Hz) share channels
  2+3. Automatic channel assignment could have put a servo on the
  cooler's timer and silently changed its frequency.

Real servos can draw up to ~1 A when starting or stalled, so real hardware
needs a separate 5 V supply with its ground connected to the ESP32's
ground.

The cooler is simulated with an LED. Real hardware (a fan or Peltier)
would need a MOSFET driver, since an ESP32 pin can only supply ~20 mA.

## Status display

A 128×64 OLED shows what a greenhouse worker needs at a glance: the state
in large text, uptime and unexpected reboots (`Up 2h14m  Reboots: 0`),
indoor and outdoor temperature, vent position and cooler power as a
percentage. Each sensor line fails independently, so a dead outdoor
sensor shows `Out: ERR` without hiding the indoor reading.

## Fault handling and alarms

- **Glitch filter:** a single bad DHT22 reading is ignored. Coolony holds
  the last good value and only enters FAULT after 3 failed readings in a
  row (6 s). A saturating counter prevents wrap-around on long faults.
- **Graceful degradation:** in FAULT the cooler stays off (it can't be
  controlled blind), but the vents still open if the outdoor sensor is
  valid and outside is mild (10–30 °C). A sunny day can't bake a blind
  greenhouse, and a cold night can't chill it.
- **Instant recovery:** when the sensor comes back, Coolony re-decides its
  state in the same cycle instead of passing through COMFORT first.
- **Missing readings:** if Colony gets no reading from Workers for 5 s,
  LIVE mode treats it as a failed reading (so FAULT follows after 3),
  while REPLAY mode simply takes the next replay step, as v1 did.
- **Buzzer alarm** on FAULT, on indoor ≥ 32 °C (clears at 31 °C, so it
  doesn't chatter), or when the cooler seems broken (below).
- **Distinct beep patterns:** the alarm pulses instead of droning, and
  the rhythm says what's wrong, with the most urgent alarm winning:

  | Alarm | Priority | Pattern |
  |---|---|---|
  | FAULT (sensor dead) | high | fast: 200 ms on every 400 ms |
  | Too hot (≥ 32 °C) | medium | 150 ms beep every second |
  | Cooler check | low | 150 ms beep every 3 s |

  Soldier plays the pattern on its own 10 ms tick, independent of the
  2 s control cycle.
- **Cooler plausibility check:** if the cooler has been at full power for
  the whole last 30 s and indoor has not fallen at all (flat or rising),
  Coolony raises the alarm and shows `CHECK!` on the display (open door,
  broken fan, loose cable). A cooler holding the room steady at partial
  power, or one that has only just reached full power, is not flagged.
  (v1.0 flagged any running cooler whose room fell by less than 0.5 °C
  in 30 s.)
  The 30 s window is shortened for simulation; a real greenhouse would
  use around 30 minutes.

### Watchdog and health

- **Task watchdog (ESP-IDF TWDT), 8 s, reset on timeout.** Workers and
  Colony subscribe and feed it once per loop. If either hangs, the chip
  resets and boots into the safe state (cooler off, vents closed). The
  core's existing watch on the core 0 idle task is kept.
- **Soldier and Alates are not subscribed:** a hung Soldier loses the
  buzzer and a hung Alates loses telemetry, but neither stops cooling,
  so resetting the controller for them would do more harm than good.
- **Heartbeats:** Soldier warns in the log when the Workers or Colony
  heartbeat has not moved for 6 s, before the watchdog fires, so the log
  names the task that hung.
- **Stack and heap report** every 30 s, with a warning if any task has
  less than 512 bytes of stack left.
- **Reset reason and reboot counter:** the reason for the last reset
  (`esp_reset_reason()`) is logged and sent over MQTT. A counter in NVS
  (non-volatile storage) grows on every boot that was not a power-on
  (watchdog, panic, brownout, ...), so unexpected restarts stay visible.
- **Proving it works:** set `#define SIMULATE_HANG 1` in
  [`include/config.h`](include/config.h). After 10 cycles Colony blocks
  forever without feeding the watchdog. Expect a heartbeat warning, a
  reset about 8 s later and `Reboots: 1` on the OLED. CI fails if this
  hook is committed switched on.

## Energy: Coolony vs a plain thermostat

To test whether "passive first" really saves energy, Coolony runs a
**shadow thermostat** alongside itself: a conventional controller that
sees the same indoor temperature, switches a cooler fully on at 27 °C
and off at 26 °C, and has no vents. Each controller has its own energy
meter (energy = power × time).

**Weather replay:** Coolony replays a synthetic 24-hour hot summer day
(hourly indoor and outdoor temperatures, 6 readings per simulated hour).
At the end of the day both meters freeze, the result is shown on serial
and on the OLED, and Coolony holds the last hour's temperatures so live
sensor values can't drive the cooler behind the summary screen.

![Wokwi running the v2 firmware at the end of the replay day: DAY DONE on the OLED and the energy summary on serial](docs/images/v2-replay-day-done.png)

| Controller | Cooler energy over the day |
|---|---|
| Plain thermostat | 11.00 kWh |
| Coolony | 7.58 kWh |
| **Saving** | **31.1% (simulated)** |

v1.0 measured this in Wokwi (7576.47 vs 11000.00 Wh). The v2 firmware
reproduces the same result in Wokwi (7576.47 vs 11000.00 Wh, 31.1%
saved), as the screenshot above shows. In v2 a **golden
unit test** replays the same day through the extracted logic and must
reproduce those numbers, so a refactor cannot quietly change the result.

Where the saving comes from: in the morning and evening Coolony cools
with outside air alone (PASSIVE, 0 W) while the thermostat runs at full
power, and on the shoulders of the day Coolony runs the cooler
proportionally instead of fully on. At the hottest hours (≥ 32 °C) both
run at full power.

**Assumptions and limits (read before quoting the number):**

- **Simulated, not measured on hardware.** The weather is a synthetic
  profile, not recorded data.
- **Cooler rated at 1000 W**, with power proportional to PWM duty. Real
  fans and compressors are not perfectly linear.
- **Open loop:** both controllers see the same replayed temperatures,
  and neither one's cooling affects the next reading. The result
  compares the quality of their decisions, not real-world kWh.
- Servo power for the vents is not counted.

## Telemetry (MQTT)

Coolony joins Wi-Fi and publishes its status every 10 s to the public
broker `broker.hivemq.com` (port 1883), on the topic
`coolony/x7k2qp/status`. A message captured from v1.0:

```json
{"state":"ACTIVE","indoor":29.5,"outdoor":26,"duty":148,"vents":true,"alarm":false,"energyWh":96.73,"thermoWh":166.67}
```

v2 adds three fields to the same message:

| Field | Meaning |
|---|---|
| `uptimeS` | seconds since boot |
| `reboots` | unexpected reboots counted in NVS (see [Watchdog and health](#watchdog-and-health)) |
| `resetReason` | last reset reason, e.g. `POWERON`, `TASK_WDT`, `PANIC` |

**Watch it live:** open the
[HiveMQ web client](https://www.hivemq.com/demos/websocket-client/),
connect to `broker.hivemq.com`, and subscribe to `coolony/x7k2qp/#`
while the Wokwi simulation runs.

![Coolony v2 status messages in the HiveMQ web client, including uptime, reboots and reset reason](docs/images/v2-hivemq-telemetry.png)

- **Cooling never depends on the network.** All Wi-Fi and MQTT work runs
  in the Alates task; if there is no Wi-Fi at all, Coolony logs a
  warning after 10 s and keeps controlling the greenhouse.
- **Reconnect with backoff:** if the broker connection drops, Alates
  retries at once, then after 5 s, 10, 20, 40 and at most every 60 s, so
  it doesn't flood the broker. A connect attempt can still take up to 3 s
  (socket timeout), but it only delays telemetry.
- **JSON via ArduinoJson:** a failed sensor is sent as `null`, not as
  the invalid JSON value `nan`.
- **Keep-alive set to 60 s:** Wokwi runs at roughly a third of real
  time, so the default 15 s keep-alive expired on the broker's real
  clock before Coolony's first message. For the same reason, messages
  arrive about every 30 real seconds, which is 10 s of simulated time.

## Build, test and simulate

Requirements: [PlatformIO Core](https://docs.platformio.org/en/latest/core/installation/index.html)
(or the PlatformIO IDE extension) on **Python 3.13 or older**, and for
the unit tests a host C/C++ compiler (`gcc`/`g++` on PATH; on Windows,
for example, MSYS2's MinGW-w64). The pinned pioarduino platform installs
Python packages that have no Python 3.15 wheels yet.

```sh
pio run -e esp32dev      # build the firmware
pio test -e native       # run the unit tests on your computer
```

**Simulate in VS Code:** install the
[Wokwi for VS Code](https://docs.wokwi.com/vscode/getting-started)
extension, build once, then run **Wokwi: Start Simulator**.
[`wokwi.toml`](wokwi.toml) points the extension at the PlatformIO build
output and the existing `diagram.json`.

**Reproducible builds:** the platform (pioarduino `55.03.313`, Arduino-ESP32
core 3.3.13) and every library are pinned to exact versions in
[`platformio.ini`](platformio.ini). Coolony needs core 3.x for its LEDC
API, which the official PlatformIO ESP32 platform does not provide.

### Project layout

```text
platformio.ini            envs: esp32dev (firmware), native (unit tests)
wokwi.toml                Wokwi for VS Code: runs the PlatformIO build
diagram.json              Wokwi circuit (unchanged from v1)
include/config.h          every pin, threshold, timing and network constant
lib/colony_logic/         pure C++ control logic (no Arduino, no FreeRTOS)
src/main.cpp              boot: safe outputs, health, queue/mutex, tasks
src/shared.*              SensorReading queue and ColonyStatus snapshot
src/health.*              reset reason, NVS reboot counter, watchdog setup
src/serial_log.*          whole-line serial logging from several tasks
src/tasks/                workers, colony, soldier, alates
test/test_colony_logic/   Unity unit tests and the golden replay test
.github/workflows/ci.yml  build + tests on every push and pull request
```

## Testing

### Unit tests

`pio test -e native` runs 49 Unity tests against `lib/colony_logic` on
the host:

- every state transition, including each hysteresis edge
- FAULT after 3 bad readings and instant recovery into the right state
- glitch filter holding the last good value; saturating fail counter
- proportional duty (26 °C = 0, 32 °C = 255, clamped, truncated as in v1)
- vent rules, including the FAULT rule (outdoor valid and 10–30 °C)
- a NaN outdoor reading counts as "not cooler"
- heat alarm on at 32 °C, off at 31 °C
- cooler plausibility check: partial power never flagged; flagged only
  after a whole window at full power with indoor flat or rising;
  `millis()` wrap-around
- beep priority FAULT > heat > cooler check, and beep timing
- energy meters, shadow thermostat and replay clock
- **golden test:** the full replay day must give 7576.47 Wh vs
  11000.00 Wh, 31.1 % saved (the v1.0 result)

The logic uses `float` throughout, like the ESP32's single-precision
FPU, so the host tests and the firmware compute the same numbers.

### Continuous integration

GitHub Actions builds the firmware and runs the unit tests on every push
and pull request, and checks that the watchdog test hook is off.

### Manual checks in Wokwi

v1.0 passed these checks in Wokwi before release. The v2 firmware is
being checked in the Wokwi VS Code extension; so far checks 7 and 11
have passed, and check 8 has passed for publishing.

| # | Test | v1.0 | v2 |
|---|---|---|---|
| 1 | LIVE, indoor 24 °C: COMFORT, vents closed, cooler off | pass | not yet run |
| 2 | LIVE, indoor 28 °C, outdoor 20 °C: PASSIVE, vents open, cooler off | pass | not yet run |
| 3 | LIVE, indoor 33 °C, outdoor 35 °C: ACTIVE, cooler 100%, heat beep | pass | not yet run |
| 4 | Cooler on 30 s without cooling: `CHECK!` on the OLED (v2: only at full power, e.g. indoor ≥ 32 °C held steady) | pass | not yet run |
| 5 | Indoor sensor unplugged: 2 readings held, then FAULT, fast beep, recovery on reconnect | pass | not yet run |
| 6 | Wrong Wi-Fi name: warning, offline control continues | pass | not yet run |
| 7 | REPLAY full day: 7576.47 vs 11000.00 Wh, 31.1% saved (matches hand calculation), DAY DONE on the OLED | pass | pass |
| 8 | MQTT: JSON arrives in the HiveMQ web client, reconnects after drops | pass | publish pass, reconnect not yet tested |

Checks for features new in v2:

| # | Test | v2 |
|---|---|---|
| 9 | `SIMULATE_HANG 1`: heartbeat warning, watchdog reset, `Reboots: 1`, safe state after reset | not yet run |
| 10 | OLED shows `Up …  Reboots: 0` after a normal start | not yet run |
| 11 | MQTT JSON contains `uptimeS`, `reboots` and `resetReason` | pass |
| 12 | Soldier's stack report: every task keeps well over 512 bytes free | not yet run |
| 13 | Both DHT22 sensors read reliably with Wi-Fi on (250 ms spacing) | not yet run |

## Known limitations

- **Only partly verified in Wokwi (v2):** the replay day (check 7) and
  the new MQTT fields (check 11) pass, and MQTT publishing works (check 8),
  but reconnecting after a drop is not yet tested; checks 1-6, 9, 10, 12
  and 13 have not been run yet. Until they have,
  the stack sizes and the 250 ms DHT22 spacing are reasoned starting
  values, not measured ones.
- **Public broker:** no login and no encryption, so anyone can read or
  write the topic. Fine for demo data; a real deployment would use a
  private broker with TLS (port 8883) and credentials.
- **Up to 8 s before a hang is caught:** if Colony hangs, the cooler and
  vents keep their last setting until the watchdog resets the chip.
- **Reboot counter** counts every non-power-on reset since the flash was
  last erased; it is never cleared by the firmware.
- **Mode is chosen at boot:** flipping the switch while running has no
  effect until the next restart. This is deliberate (no mid-day mode
  change corrupting the energy meters).

Fixed since v1.0: an MQTT reconnect no longer pauses the control loop
(networking moved into its own task).

Changed since v1.0: with Wi-Fi on, v1's outdoor DHT22 failed whenever it
was read straight after the indoor one. v2 still reads outdoor first, now
250 ms apart, in a task on the core without Wi-Fi; check 13 above
confirms whether that is enough.

## Status and roadmap

**v1.0** (tag `v1.0.0`):

- [x] Day 1: dual temperature/humidity sensing with fault detection
- [x] Day 2: non-blocking timing + PWM cooler
- [x] Day 3: state machine (COMFORT / PASSIVE / ACTIVE / FAULT)
- [x] Day 4: inlet and chimney vents (servos)
- [x] Day 5: OLED display + fault handling
- [x] Day 6: energy meter vs plain thermostat (simulated 24 h weather replay)
- [x] Day 7: MQTT telemetry
- [x] Day 8: mode switch, final test pass, v1.0 release

**v2:**

- [x] PlatformIO project with pinned platform and libraries
- [x] Control logic extracted into a pure, unit-tested library
- [x] Unit tests, including a golden test of the v1.0 energy result
- [x] FreeRTOS caste tasks (Workers, Colony, Soldier, Alates)
- [x] Task watchdog, heartbeats, reset reason and reboot counter
- [x] GitHub Actions CI
- [ ] Manual Wokwi checks for v2 (see [Testing](#manual-checks-in-wokwi))

**Planned (v2.1):**

- [ ] Replay a real recorded greenhouse day (Wageningen Autonomous
  Greenhouse Challenge, 4TU.ResearchData) alongside the synthetic one

## License

MIT. See [LICENSE](LICENSE).
