// Colony: the controller. Waits for each SensorReading from Workers,
// substitutes the replay day if REPLAY mode is on, runs one control cycle
// (all decisions in lib/colony_logic), drives the cooler and vents, logs a
// status line, updates the OLED and publishes a ColonyStatus snapshot.
// This task owns the cooler, the vent servos and the display.

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <esp_task_wdt.h>

#include "colony_logic.h"
#include "config.h"
#include "health.h"
#include "serial_log.h"
#include "shared.h"
#include "tasks/tasks.h"

static Adafruit_SSD1306 display(OLED_WIDTH_PX, OLED_HEIGHT_PX, &Wire, -1);

static const colony::ReplayDay replayDay = {REPLAY_INDOOR_C, REPLAY_OUTDOOR_C,
                                            REPLAY_HOURS, REPLAY_READINGS_PER_HOUR};

// Controller state. Only this task touches these after setup().
static bool s_replayMode = false;
static colony::Controller s_controller(LIVE_HOURS_PER_READING);  // rebuilt in colonySetup()
static colony::ReplayClock s_replayClock;
static bool s_summaryPrinted = false;

static void writeVents(bool open);
static void printReading(LineBuffer& line, const char* label, float temperature, float humidity);
static void printSummary(const colony::EnergyMeters& energy);
static void drawStatus(const colony::CycleResult& cycle);
static void drawSummary(const colony::EnergyMeters& energy);
static void drawHealthLine();
static void drawTemperatureLine(const char* label, uint8_t y, float tempC);

void colonySetupActuators() {
  bool coolerAttached = ledcAttachChannel(COOLER_PIN, COOLER_PWM_FREQ_HZ,
                                          COOLER_PWM_RESOLUTION_BITS, COOLER_LEDC_CHANNEL);
  if (!coolerAttached) {
    logLine("ERROR: Cooler PWM failure at GPIO %u", COOLER_PIN);
  }

  bool inletAttached = ledcAttachChannel(INLET_SERVO_PIN, SERVO_PWM_FREQ_HZ,
                                         SERVO_PWM_RESOLUTION_BITS, INLET_LEDC_CHANNEL);
  if (!inletAttached) {
    logLine("ERROR: Inlet vent PWM failure at GPIO %u", INLET_SERVO_PIN);
  }

  bool chimneyAttached = ledcAttachChannel(CHIMNEY_SERVO_PIN, SERVO_PWM_FREQ_HZ,
                                           SERVO_PWM_RESOLUTION_BITS, CHIMNEY_LEDC_CHANNEL);
  if (!chimneyAttached) {
    logLine("ERROR: Chimney vent PWM failure at GPIO %u", CHIMNEY_SERVO_PIN);
  }

  // Safe state, written explicitly before any task runs: a reset (including
  // a watchdog reset) never leaves the cooler on or the vents in an
  // unknown position.
  ledcWrite(COOLER_PIN, 0);
  writeVents(false);
}

void colonySetup(bool replayMode) {
  s_replayMode = replayMode;
  s_controller = colony::Controller(replayMode ? REPLAY_HOURS_PER_READING : LIVE_HOURS_PER_READING);

  bool displayReady = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);
  if (!displayReady) {
    logLine("ERROR: OLED not found at I2C address 0x%X", OLED_I2C_ADDRESS);
  } else {
    display.clearDisplay();
    display.setTextSize(2);               // 2x size letters
    display.setTextColor(SSD1306_WHITE);  // pixels on = white
    display.setCursor(0, 0);              // top-left corner (x, y)
    display.println("Coolony");
    display.display();
  }
}

void colonyTask(void* /*parameter*/) {
  esp_task_wdt_add(nullptr);  // a hung Colony task resets the chip (tasks.h)
  uint32_t cycle = 0;

  for (;;) {
    SensorReading reading;
    // Waits at most READING_TIMEOUT_MS (5 s), well inside WDT_TIMEOUT_MS (8 s),
    // so a missing reading never starves the watchdog by itself.
    bool received = xQueueReceive(g_readingQueue, &reading, pdMS_TO_TICKS(READING_TIMEOUT_MS)) == pdTRUE;

    // alive: feed the watchdog and bump the heartbeat Soldier watches
    esp_task_wdt_reset();
    g_colonyHeartbeat++;

    if (!received) {
      // No reading from Workers in time. Treat both sensors as failed: in
      // LIVE mode the glitch filter counts it as a bad indoor reading (FAULT
      // after 3). In REPLAY mode the replay values below replace these NaNs,
      // so the replay day still advances exactly as in v1.
      logLine("WARNING: no sensor reading for %lu ms", static_cast<unsigned long>(READING_TIMEOUT_MS));
      reading = {};
      reading.outdoorC = NAN;
      reading.outdoorRH = NAN;
      reading.indoorC = NAN;
      reading.indoorRH = NAN;
    }

    uint32_t nowMs = millis();
    float indoorC = reading.indoorC;
    float outdoorC = reading.outdoorC;

    // weather replay: overwrite the sensor temperatures with the replay day
    uint8_t replayHour = 0;
    if (s_replayMode) {
      replayHour = s_replayClock.next(replayDay, indoorC, outdoorC);
    }

    // decide (all logic in colony_logic); meters freeze once the day is over
    colony::CycleResult result = s_controller.step(indoorC, outdoorC, nowMs, !s_replayClock.finished);
    const colony::EnergyMeters& energy = s_controller.energy();

    // act
    ledcWrite(COOLER_PIN, result.duty);
    writeVents(result.ventsOpen);

    // share the result first, so Soldier's alarm reacts before the slow
    // serial and display work below
    ColonyStatus status;
    status.cycle = ++cycle;
    status.updatedMs = nowMs;
    status.state = result.state;
    status.indoorC = result.indoorC;
    status.outdoorC = result.outdoorC;
    status.duty = result.duty;
    status.ventsOpen = result.ventsOpen;
    status.heatAlarm = result.heatAlarm;
    status.coolerSuspect = result.coolerSuspect;
    status.alarm = result.alarm;
    status.energyWh = energy.coolonyWh;
    status.thermoWh = energy.thermostatWh;
    status.replayFinished = s_replayClock.finished;
    if (!statusWrite(status)) {
      logLine("WARNING: status mutex busy, snapshot not updated this cycle");
    }

    // end-of-day summary, printed once
    if (s_replayClock.finished && !s_summaryPrinted) {
      printSummary(energy);
      s_summaryPrinted = true;
    }

    // status line, same text as v1, sent to Serial in one piece
    LineBuffer line;
    if (s_replayMode) {
      line.print("hour: ");
      line.print(replayHour);
      line.print(" | ");
    }
    printReading(line, "indoor", result.indoorC, reading.indoorRH);
    line.print(" | ");
    printReading(line, "outdoor", result.outdoorC, reading.outdoorRH);
    line.print(" | duty: ");
    line.print(result.duty);
    line.print(" | vents: ");
    line.print(result.ventsOpen ? "OPEN" : "CLOSED");
    line.print(" | state: ");
    line.print(colony::stateName(result.state));
    line.print(" | alarm: ");
    line.print(result.alarm ? "ON" : "OFF");
    line.print(" | energy: ");
    line.print(energy.coolonyWh, 2);
    line.print(" Wh | thermo: ");
    line.print(energy.thermostatWh, 2);
    line.print(" Wh");
    line.print(g_mqttConnected ? " | mqtt: UP" : " | mqtt: DOWN");
    line.println();
    line.emit();

    if (s_replayClock.finished) {
      drawSummary(energy);
    } else {
      drawStatus(result);
    }

#if SIMULATE_HANG
    // Watchdog test hook (see config.h): block forever without feeding the
    // watchdog, like a task stuck on a lock that is never released.
    if (cycle == SIMULATE_HANG_AFTER_CYCLES) {
      logLine("SIMULATE_HANG: Colony hangs now, watchdog reset expected in %lu ms",
              static_cast<unsigned long>(WDT_TIMEOUT_MS));
      for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
      }
    }
#endif
  }
}

static void writeVents(bool open) {
  // inlet and chimney always move together (stack effect needs both)
  uint32_t duty = colony::pulseWidthToDuty(open ? VENT_OPEN_PULSE_US : VENT_CLOSED_PULSE_US);
  ledcWrite(INLET_SERVO_PIN, duty);
  ledcWrite(CHIMNEY_SERVO_PIN, duty);
}

static void printReading(LineBuffer& line, const char* label, float temperature, float humidity) {
  line.print(label);
  line.print(": ");
  if (isnan(temperature) || isnan(humidity)) {
    line.print("SENSOR FAULT");
  } else {
    line.print(temperature, 1);
    line.print(" C ");
    line.print(humidity, 0);
    line.print(" %");
  }
}

static void printSummary(const colony::EnergyMeters& energy) {
  LineBuffer line;
  line.println();
  line.println("--- replay finished ---");

  line.print("Coolony:    ");
  line.print(energy.coolonyWh, 2);
  line.println(" Wh");

  line.print("Thermostat: ");
  line.print(energy.thermostatWh, 2);
  line.println(" Wh");

  if (energy.hasComparison()) {
    line.print("Saved:      ");
    line.print(energy.percentSaved(), 1);
    line.println(" %");
  } else {
    line.println("Saved:      n/a");   // thermostat never ran: avoid dividing by zero
  }

  line.println();
  line.emit();
}

static void drawStatus(const colony::CycleResult& cycle) {
  display.clearDisplay();
  display.setTextSize(2);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(colony::stateName(cycle.state));
  drawHealthLine();
  drawTemperatureLine("In:  ", 24, cycle.indoorC);
  drawTemperatureLine("Out: ", 34, cycle.outdoorC);
  display.setCursor(0, 44);
  display.print("Vents: ");
  display.print(cycle.ventsOpen ? "OPEN" : "CLOSED");
  display.setCursor(0, 54);
  display.print("Cooler: ");
  uint8_t coolerPercent = (cycle.duty * 100) / 255;
  display.print(coolerPercent);
  display.print("%");
  if (cycle.coolerSuspect) {
    display.print(" CHECK!");
  }
  display.display();
}

static void drawSummary(const colony::EnergyMeters& energy) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(2);
  display.setCursor(0, 0);
  display.println("DAY DONE");

  display.setTextSize(1);
  display.setCursor(0, 24);
  display.print("Coolony: ");
  display.print(energy.coolonyWh / 1000.0, 2);
  display.println(" kWh");

  display.setCursor(0, 36);
  display.print("Thermo:  ");
  display.print(energy.thermostatWh / 1000.0, 2);
  display.println(" kWh");

  display.setCursor(0, 48);
  display.print("Saved:   ");
  if (energy.hasComparison()) {
    display.print(energy.percentSaved(), 1);
    display.println("%");
  } else {
    display.println("n/a");
  }

  display.display();
}

static void drawHealthLine() {
  // "Up 2h14m  Reboots: 0" in the 8-pixel gap between the large state text
  // (rows 0-15) and the "In:" line (row 24). 21 characters fill the 128 px
  // width at 6 px each; drop to one space if the text would be longer.
  char uptime[12];
  colony::formatUptime(uptimeSeconds(), uptime, sizeof(uptime));
  char text[32];
  unsigned long reboots = static_cast<unsigned long>(rebootCount());
  int length = snprintf(text, sizeof(text), "Up %s  Reboots: %lu", uptime, reboots);
  if (length > 21) {
    snprintf(text, sizeof(text), "Up %s Reboots: %lu", uptime, reboots);
  }
  display.setTextSize(1);
  display.setCursor(0, 16);
  display.print(text);
}

static void drawTemperatureLine(const char* label, uint8_t y, float tempC) {
  display.setTextSize(1);
  display.setCursor(0, y);
  display.print(label);

  if (isnan(tempC)) {
    display.print("ERR");
  } else {
    display.print(tempC, 1);
    display.print("C");
  }
}
