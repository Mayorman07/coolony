#include "shared.h"

#include "config.h"

QueueHandle_t g_readingQueue = nullptr;
std::atomic<bool> g_mqttConnected{false};
std::atomic<uint32_t> g_droppedReadings{0};
std::atomic<uint32_t> g_workersHeartbeat{0};
std::atomic<uint32_t> g_colonyHeartbeat{0};

// Why xSemaphoreCreateMutex() and not a binary semaphore: a FreeRTOS mutex
// has priority inheritance. If a low-priority task (Alates, priority 1)
// holds the lock when a high-priority task (Soldier, priority 4) wants it,
// the holder is temporarily raised to the waiter's priority, so no
// medium-priority task can preempt it and stretch the wait (priority
// inversion). A binary semaphore has no owner and gets no such boost.
static SemaphoreHandle_t s_statusMutex = nullptr;

// Guarded by s_statusMutex. Only ever copied in or out while holding it;
// no I/O, logging or blocking call happens inside the critical section.
static ColonyStatus s_status;

bool sharedInit() {
  s_status = {};
  s_status.state = colony::State::COMFORT;
  s_status.indoorC = NAN;
  s_status.outdoorC = NAN;

  g_readingQueue = xQueueCreate(READING_QUEUE_LENGTH, sizeof(SensorReading));
  s_statusMutex = xSemaphoreCreateMutex();
  return g_readingQueue != nullptr && s_statusMutex != nullptr;
}

bool statusWrite(const ColonyStatus& status) {
  if (xSemaphoreTake(s_statusMutex, pdMS_TO_TICKS(STATUS_MUTEX_TIMEOUT_MS)) != pdTRUE) {
    return false;
  }
  s_status = status;
  xSemaphoreGive(s_statusMutex);
  return true;
}

bool statusRead(ColonyStatus& out) {
  if (xSemaphoreTake(s_statusMutex, pdMS_TO_TICKS(STATUS_MUTEX_TIMEOUT_MS)) != pdTRUE) {
    return false;
  }
  out = s_status;
  xSemaphoreGive(s_statusMutex);
  return true;
}
