#ifndef SCHEDULEMANAGER_H_
#define SCHEDULEMANAGER_H_

#include <cJSON.h>
#include <atomic>
#include <functional>
#include <ctime>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_err.h"
#include "../data/dataTypes.h"
#include "../pump_controller/PumpController.h"
#include "../peripherals/SensorDataRepo.h"
#include "../peripherals/I2CManager.h"
#include "../storage/nvsManager.h"

#ifndef CONFIG_SCHEDULE_MAX_ENTRIES
#define CONFIG_SCHEDULE_MAX_ENTRIES 5
#endif

#ifndef CONFIG_SCHEDULE_CHECK_INTERVAL_SEC
#define CONFIG_SCHEDULE_CHECK_INTERVAL_SEC 30
#endif

// Scheduler task stack size (3072B: peak used=1584B, HWM margin ~1488B free)
#define SCHED_TASK_STACK_SIZE 3072

// Schedule Entry Flag Bit Definitions
#define SCHED_FLAG_ENABLED       (1 << 0)
#define SCHED_REPEAT_ONCE        0
#define SCHED_REPEAT_DAILY       1
#define SCHED_REPEAT_CUSTOM      2
#define SCHED_STOP_WATER_LEVEL   0
#define SCHED_STOP_DURATION      1
#define SCHED_FLAG_STOP_DURATION (1 << 3)
#define SCHED_FLAG_SKIP_NEXT     (1 << 4)

class ScheduleManager
{
public:
    static constexpr uint8_t MAX_SCHEDULES = CONFIG_SCHEDULE_MAX_ENTRIES;

    using EventPublisher = std::function<void(DeviceEventType eventType, DeviceEventVerbosity eventVerbosity, const cJSON *data)>;

    ScheduleManager(PumpController &pumpController,
                    SensorDataRepo &sensorRepo,
                    I2CManager &i2cManager,
                    NVSManager &nvsManager,
                    EventPublisher eventPublisher);
    ~ScheduleManager();

    /**
     * @brief Initialize schedule manager, load stored entries from NVS, start FreeRTOS task.
     */
    esp_err_t init();

    /**
     * @brief Update schedules from incoming cJSON payload (MQTT command 0xA8 / 167).
     * @param schedulesJson cJSON array or object containing "schedules" array.
     */
    void updateSchedules(const cJSON *schedulesJson);

    /**
     * @brief Add a single schedule entry (HTTP POST).
     */
    bool addSchedule(uint8_t id, const cJSON *scheduleJson);

    /**
     * @brief Edit an existing schedule entry (HTTP PUT).
     */
    bool editSchedule(uint8_t id, const cJSON *scheduleJson);

    /**
     * @brief Delete a schedule entry by id (HTTP DELETE).
     */
    bool deleteSchedule(uint8_t id);

    /**
     * @brief Get current active schedule count.
     */
    uint8_t getActiveScheduleCount() const;

    /**
     * @brief Construct JSON representation of all schedules (for MQTT request 0x4C / 76).
     * @return cJSON* Root JSON array object (caller must free with cJSON_Delete).
     */
    cJSON *getSchedulesJson() const;

    /**
     * @brief Get global schedule enabled master state.
     */
    bool isSchedulesEnabled() const { return masterEnabled; }

    /**
     * @brief Enable or disable scheduled runs globally (MQTT command 0xA9 / 169).
     */
    void setSchedulesEnabled(bool enabled);

    /**
     * @brief Scan and clear expired one-time schedules from NVS.
     */
    void checkExpiredOnceSchedules();

    /**
     * @brief Scan for missed scheduled runs when time sync recovers after clock invalidity.
     *        Only emits notification when masterEnabled == true and schedule is enabled.
     */
    void checkMissedSchedules(const struct tm &now);

private:
    static void schedulerTaskWrapper(void *param);
    void schedulerLoop();

    static void durationTimerCallback(TimerHandle_t xTimer);
    void handleDurationElapsed();

    bool shouldTrigger(const ScheduleEntry &entry, const struct tm &now, uint16_t currentDay);
    void executeSchedule(uint8_t scheduleIndex);
    void parseScheduleEntryJson(const cJSON *item, ScheduleEntry &entry);

    uint64_t getCurrentTimestampMillis() const;

    ScheduleEntry schedules[MAX_SCHEDULES];
    bool masterEnabled;
    PumpController &pumpController;
    SensorDataRepo &sensorRepo;
    I2CManager &i2cManager;
    NVSManager &nvsManager;
    EventPublisher eventPublisher;

    TaskHandle_t taskHandle;
    TimerHandle_t durationTimer;
    mutable SemaphoreHandle_t scheduleMutex;

    std::atomic<int> activeScheduleIndex;
    std::atomic<bool> durationElapsedPending;
    uint8_t targetWaterLevel;
    std::atomic<bool> isMonitoringActive;
    bool timeWasInvalid;
};

#endif // SCHEDULEMANAGER_H_
