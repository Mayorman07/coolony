// Soldier: guards the colony. Plays the alarm beep pattern for the most
// urgent active alarm. This task owns the buzzer.

#include "colony_logic.h"
#include "config.h"
#include "serial_log.h"
#include "shared.h"
#include "tasks/tasks.h"

void soldierSetup() {
  bool buzzerAttached = ledcAttachChannel(BUZZER_PIN, BUZZER_FREQ_HZ,
                                          BUZZER_PWM_RESOLUTION_BITS, BUZZER_LEDC_CHANNEL);
  if (!buzzerAttached) {
    logLine("ERROR: Buzzer failure at GPIO %u", BUZZER_PIN);
  }
  ledcWrite(BUZZER_PIN, 0);
}

void soldierTask(void* /*parameter*/) {
  ColonyStatus status = {};  // silent until Colony's first snapshot
  status.state = colony::State::COMFORT;
  bool buzzerOn = false;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    // If the mutex is momentarily busy, keep the previous snapshot: the
    // pattern stays correct to within one 10 ms tick.
    statusRead(status);

    // the most urgent alarm wins: FAULT > heat > cooler check
    colony::BeepPattern pattern = colony::chooseBeep(status.state, status.heatAlarm,
                                                     status.coolerSuspect);
    bool on = colony::beepOn(pattern, millis());
    if (on != buzzerOn) {  // only touch the LEDC peripheral on a change
      ledcWrite(BUZZER_PIN, on ? BUZZER_ON_DUTY : 0);
      buzzerOn = on;
    }

    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SOLDIER_PERIOD_MS));
  }
}
