# Coolony

ESP32 greenhouse cooling controller inspired by termite mounds. Free
passive airflow comes first; active cooling only kicks in when it has to.

> Work in progress (Day 4 of 14). Simulated in Wokwi, no physical hardware yet.

## Try it

[Open the simulation in Wokwi](https://wokwi.com/projects/483841029977513985)

## Why termites?

Some African termites (*Macrotermes*) build mounds that ventilate
themselves without any power. Daily swings between hot days and cool
nights drive air through tunnels and porous walls, so the nest breathes
for free ([King et al., PNAS 2015](https://doi.org/10.1073/pnas.1423242112)).
Architect Mick Pearce borrowed the idea for the
[Eastgate Centre](https://en.wikipedia.org/wiki/Eastgate_Centre,_Harare)
in Harare, Zimbabwe, which reportedly uses under 10% of the energy of a
conventional building its size.

Coolony uses the same order of operations for a greenhouse:

- **Passive first:** compares indoor and outdoor temperature. If outside
  is cooler, it opens a low inlet vent and a high chimney vent, so hot
  air rises out and cool air is drawn in.
- **Active only when needed:** runs a PWM cooler only if airflow alone
  can't hold the temperature.
- **Fail-safe:** detects bad or missing sensor readings and drops into a
  safe state instead of driving actuators on bad data.

## Planned v1 architecture

```text
Indoor DHT22  ──┐                    ┌──► Inlet vent servo
                ├──► ESP32 ──────────┼──► Chimney vent servo
Outdoor DHT22 ──┘      ▲             ├──► Active cooler (PWM, LED stand-in)
                       │             ├──► Buzzer (alarm ≥ 32 °C)
Strategy switch ───────┘             ├──► OLED status display
                                     └──► MQTT telemetry (every 10 s)
```

## Wiring (built so far)

| Part          | ESP32 pin |
|---------------|-----------|
| Indoor DHT22  | GPIO 15   |
| Outdoor DHT22 | GPIO 4    |
| Cooler (LED stand-in, 220 Ω in series) | GPIO 27 (PWM 5 kHz, 8-bit, LEDC channel 0) |
| Inlet vent servo (V+ 5 V) | GPIO 13 (PWM 50 Hz, 14-bit, LEDC channel 2) |
| Chimney vent servo (V+ 5 V) | GPIO 26 (PWM 50 Hz, 14-bit, LEDC channel 3) |

## How Coolony decides (state machine)

Every 2 s Coolony **senses** both temperatures, **decides** its state, then **acts**.

| State | When | Vents | Cooler |
|---|---|---|---|
| COMFORT | Indoor temperature is fine | closed | off |
| PASSIVE | Too warm, and outside is at least 1 °C cooler | open | off |
| ACTIVE | 29 °C or hotter, or outside is not cooler | open if outside is cooler, else closed | proportional: 0% at 26 °C to 100% at 32 °C |
| FAULT | Indoor sensor reading fails | closed | off (placeholder, redesigned on Day 5) |

**Hysteresis (1 °C) prevents chattering:** Coolony leaves COMFORT at 27 °C
but only returns at 26 °C, and enters ACTIVE at 29 °C but only hands back
to PASSIVE at 28 °C. A failed outdoor reading counts as "not cooler", so
the vents never open on untrusted data.

All transitions, including the sensor-fault path, were tested manually in
the Wokwi simulation.

## Vents (servos)

The inlet and chimney always move together: airflow needs both a low
opening and a high one (the stack effect, as in a termite mound).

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

## Status

- [x] Day 1: dual temperature/humidity sensing with fault detection
- [x] Day 2: non-blocking timing + PWM cooler
- [x] Day 3: state machine (COMFORT / PASSIVE / ACTIVE / FAULT)
- [x] Day 4: inlet and chimney vents (servos)
- [ ] Day 5: OLED display + fault handling
- [ ] Day 6: energy meter vs plain thermostat (simulated 24 h weather replay)
- [ ] Day 7: MQTT telemetry
- [ ] Day 8: v1.0 release

## License

MIT. See [LICENSE](LICENSE).
