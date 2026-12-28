# Coolony

ESP32 greenhouse cooling controller inspired by termite mounds. Free
passive airflow comes first; active cooling only kicks in when it has to.

> **v1.0** (Day 8 of 14). Simulated in Wokwi, no physical hardware yet.
> v2 (FreeRTOS tasks, watchdog, unit tests, CI) is in progress.

## Try it

[Open the simulation in Wokwi](https://wokwi.com/projects/483841029977513985)

Pick a mode with the **slide switch** before pressing Play (it is read
once at boot, like a DIP switch, so restart after flipping it):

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

## v1 architecture

```text
Indoor DHT22  ──┐                    ┌──► Inlet vent servo
                ├──► ESP32 ──────────┼──► Chimney vent servo
Outdoor DHT22 ──┘      ▲             ├──► Active cooler (PWM, LED stand-in)
                       │             ├──► Buzzer (alarm ≥ 32 °C)
Strategy switch ───────┘             ├──► OLED status display
                                     └──► MQTT telemetry (every 10 s)
```

## Wiring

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

All transitions, including the sensor-fault path, were tested manually in
the Wokwi simulation.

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
in large text, indoor and outdoor temperature, vent position and cooler
power as a percentage. Each sensor line fails independently, so a dead
outdoor sensor shows `Out: ERR` without hiding the indoor reading.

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
- **Buzzer alarm** on FAULT, on indoor ≥ 32 °C (clears at 31 °C, so it
  doesn't chatter), or when the cooler seems broken (below).
- **Distinct beep patterns:** the alarm pulses instead of droning, and
  the rhythm says what's wrong, with the most urgent alarm winning:

  | Alarm | Priority | Pattern |
  |---|---|---|
  | FAULT (sensor dead) | high | fast: 200 ms on every 400 ms |
  | Too hot (≥ 32 °C) | medium | 150 ms beep every second |
  | Cooler check | low | 150 ms beep every 3 s |

  The pattern runs outside the 2 s sensor cycle, driven by `millis()`,
  so it stays accurate without blocking the controller.
- **Cooler plausibility check:** if the cooler has been on for 30 s and
  indoor hasn't dropped by at least 0.5 °C, Coolony raises the alarm and
  shows `CHECK!` on the display (open door, broken fan, loose cable).
  The 30 s window is shortened for simulation; a real greenhouse would
  use around 30 minutes.

All fault paths were tested in Wokwi, including temporary fault injection
in code to simulate short and long sensor dropouts.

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

![Wokwi at the end of the replay day: DAY DONE on the OLED and the energy summary on serial](docs/images/replay-day-done.png)

| Controller | Cooler energy over the day |
|---|---|
| Plain thermostat | 11.00 kWh |
| Coolony | 7.58 kWh |
| **Saving** | **31.1% (simulated)** |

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

Planned for v2: replay a real recorded day from a research greenhouse
dataset instead of the synthetic profile.

## Telemetry (MQTT)

Coolony joins Wi-Fi and publishes its status every 10 s to the public
broker `broker.hivemq.com` (port 1883), on the topic
`coolony/x7k2qp/status`:

```json
{"state":"ACTIVE","indoor":29.5,"outdoor":26,"duty":148,"vents":true,"alarm":false,"energyWh":96.73,"thermoWh":166.67}
```

**Watch it live:** open the
[HiveMQ web client](https://www.hivemq.com/demos/websocket-client/),
connect to `broker.hivemq.com`, and subscribe to `coolony/x7k2qp/#`
while the Wokwi simulation runs.

![Coolony status messages arriving in the HiveMQ web client](docs/images/hivemq-telemetry.png)

- **Cooling never depends on the network.** Wi-Fi gets 10 s to connect
  at boot; after that Coolony runs offline and keeps controlling the
  greenhouse.
- **Auto-reconnect:** if the broker connection drops, Coolony retries
  once every 5 s, so it doesn't flood the broker.
- **JSON via ArduinoJson:** a failed sensor is sent as `null`, not as
  the invalid JSON value `nan`.
- **Keep-alive set to 60 s:** Wokwi runs at roughly a third of real
  time, so the default 15 s keep-alive expired on the broker's real
  clock before Coolony's first message. For the same reason, messages
  arrive about every 30 real seconds, which is 10 s of simulated time.

**Known limitations (v1):**

- **Public broker:** no login and no encryption, so anyone can read or
  write the topic. Fine for demo data; a real deployment would use a
  private broker with TLS (port 8883) and credentials.
- **Reconnect blocks briefly:** a reconnect attempt can pause the
  control loop for up to about 3 s (socket timeout). v2 moves networking into its own
  FreeRTOS task, so cooling never waits for the network.
- **DHT22 timing quirk:** with Wi-Fi on, the outdoor sensor failed every
  time it was read straight after the indoor one. Reading it first fixed
  this. The DHT22 protocol depends on microsecond timing, so v2 spaces
  out sensor reads.
- **Mode is chosen at boot:** flipping the switch while running has no
  effect until the next restart. This is deliberate (no mid-day mode
  change corrupting the energy meters).

## Testing (v1.0)

Every feature was tested by hand in Wokwi before release:

| # | Test | Result |
|---|---|---|
| 1 | LIVE, indoor 24 °C: COMFORT, vents closed, cooler off | pass |
| 2 | LIVE, indoor 28 °C, outdoor 20 °C: PASSIVE, vents open, cooler off | pass |
| 3 | LIVE, indoor 33 °C, outdoor 35 °C: ACTIVE, cooler 100%, heat beep | pass |
| 4 | Cooler on 30 s without cooling: `CHECK!` on the OLED | pass |
| 5 | Indoor sensor unplugged: 2 readings held, then FAULT, fast beep, recovery on reconnect | pass |
| 6 | Wrong Wi-Fi name: warning, offline control continues | pass |
| 7 | REPLAY full day: 7576.47 vs 11000.00 Wh, 31.1% saved (matches hand calculation) | pass |
| 8 | MQTT: JSON arrives in the HiveMQ web client, reconnects after drops | pass |

The final test pass caught one real bug: after the replay day ended,
control silently fell back to the live sensors, so the cooler and alarm
could run while the OLED showed the summary. Fixed by holding the last
replay hour.

## Status

- [x] Day 1: dual temperature/humidity sensing with fault detection
- [x] Day 2: non-blocking timing + PWM cooler
- [x] Day 3: state machine (COMFORT / PASSIVE / ACTIVE / FAULT)
- [x] Day 4: inlet and chimney vents (servos)
- [x] Day 5: OLED display + fault handling
- [x] Day 6: energy meter vs plain thermostat (simulated 24 h weather replay)
- [x] Day 7: MQTT telemetry
- [x] Day 8: mode switch, final test pass, v1.0 release

**Next (v2):** split the firmware into FreeRTOS tasks named after termite
castes (workers sense, colony decides, a soldier watchdog guards, alates
handle the network), PlatformIO, unit tests, GitHub Actions CI, and a real
recorded greenhouse day instead of the synthetic one.

## License

MIT. See [LICENSE](LICENSE).
