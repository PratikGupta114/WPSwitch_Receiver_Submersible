#include "ScheduleManager.h"
#include <cstring>
#include <sys/time.h>

static const char *TAG = "ScheduleManager";

ScheduleManager::ScheduleManager(PumpController &pumpController,
                                 SensorDataRepo &sensorRepo,
                                 I2CManager &i2cManager,
                                 NVSManager &nvsManager,
                                 EventPublisher eventPublisher)
    : pumpController(pumpController),
      sensorRepo(sensorRepo),
      i2cManager(i2cManager),
      nvsManager(nvsManager),
      eventPublisher(eventPublisher),
      taskHandle(NULL),
      durationTimer(NULL),
      activeScheduleIndex(-1),
      targetWaterLevel(85),
      isMonitoringActive(false),
      timeWasInvalid(true)
{
    memset(schedules, 0, sizeof(schedules));
}

ScheduleManager::~ScheduleManager()
{
    if (durationTimer != NULL)
    {
        xTimerStop(durationTimer, 0);
        xTimerDelete(durationTimer, 0);
        durationTimer = NULL;
    }
    if (taskHandle != NULL)
    {
        vTaskDelete(taskHandle);
        taskHandle = NULL;
    }
}

esp_err_t ScheduleManager::init()
{
    nvsManager.getSchedulesEnabled(masterEnabled);
    ESP_LOGI(TAG, "Initializing ScheduleManager (max entries: %u, master: %s)",
             MAX_SCHEDULES, masterEnabled ? "ENABLED" : "DISABLED");

    // Load stored schedules from NVS (only active/enabled ones)
    for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
    {
        esp_err_t err = nvsManager.getScheduleEntry(i, schedules[i]);
        if (err != ESP_OK || !(schedules[i].flags & SCHED_FLAG_ENABLED))
        {
            if (err == ESP_OK)
            {
                ESP_LOGI(TAG, "Schedule %u in NVS is disabled/expired, erasing from NVS", i);
                nvsManager.eraseScheduleEntry(i);
            }
            else
            {
                ESP_LOGI(TAG, "No NVS entry for schedule %u", i);
            }
            memset(&schedules[i], 0, sizeof(ScheduleEntry));
            schedules[i].target_wl = 85;
            schedules[i].skip_above_wl = 85;
            schedules[i].duration_min = 30;
            schedules[i].days_of_week = 127;
        }
        else
        {
            ESP_LOGI(TAG, "Loaded schedule %u from NVS: enabled=YES, %02u:%02u, target_wl=%u%%, skip_above=%u%%",
                     i, schedules[i].hour, schedules[i].minute,
                     schedules[i].target_wl, schedules[i].skip_above_wl);
        }
    }

    if (masterEnabled)
    {
        checkExpiredOnceSchedules();
    }

    // Create FreeRTOS duration timer
    durationTimer = xTimerCreate("sched_dur_timer",
                                 pdMS_TO_TICKS(60000),
                                 pdFALSE,
                                 (void *)this,
                                 durationTimerCallback);
    if (durationTimer == NULL)
    {
        ESP_LOGE(TAG, "Failed to create schedule duration timer");
        return ESP_FAIL;
    }

    // Create FreeRTOS scheduler task (rebalanced: 4608 bytes stack)
    BaseType_t res = xTaskCreate(schedulerTaskWrapper,
                                 "sched_task",
                                 4608,
                                 (void *)this,
                                 5,
                                 &taskHandle);
    if (res != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create scheduler task");
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "ScheduleManager initialized successfully");
    return ESP_OK;
}

void ScheduleManager::schedulerTaskWrapper(void *param)
{
    static_cast<ScheduleManager *>(param)->schedulerLoop();
}

void ScheduleManager::schedulerLoop()
{
    const TickType_t delayTicks = pdMS_TO_TICKS(CONFIG_SCHEDULE_CHECK_INTERVAL_SEC * 1000);

    while (true)
    {
        vTaskDelay(delayTicks);

        struct tm now;
        if (!i2cManager.readTime(now))
        {
            time_t t = time(NULL);
            localtime_r(&t, &now);
        }

        // Validate time sanity (year >= 2024, tm_year >= 124)
        if (now.tm_year < 124)
        {
            timeWasInvalid = true;
            ESP_LOGD(TAG, "RTC time not synchronized (year < 2024), skipping schedule check");
            continue;
        }

        if (timeWasInvalid)
        {
            timeWasInvalid = false;
            ESP_LOGI(TAG, "Clock time synchronized (year %04d). Checking for missed schedules.", now.tm_year + 1900);
            checkMissedSchedules(now);
        }

        if (!masterEnabled)
        {
            checkExpiredOnceSchedules();
            ESP_LOGD(TAG, "Scheduled runs disabled globally, skipping schedule evaluation");
            continue;
        }

        time_t t_now = mktime(&now);
        uint16_t currentDay = (uint16_t)(t_now / 86400);
        uint8_t currentDayBit = (now.tm_wday == 0) ? 0x40 : (1 << (now.tm_wday - 1));

        // 1. Water level target monitoring for active scheduled run
        if (isMonitoringActive && activeScheduleIndex >= 0)
        {
            SensorData *sData = nullptr;
            if (sensorRepo.getSensorData(sData) == DATA_FETCH_SUCCESS && sData != nullptr)
            {
                if (sData->waterLevel >= targetWaterLevel)
                {
                    ESP_LOGI(TAG, "Scheduled run target water level reached: %u%% >= %u%%. Stopping pump.",
                             sData->waterLevel, targetWaterLevel);

                    pumpController.turnWaterPumpOff(getCurrentTimestampMillis(), PUMP_STOP_REASON_SCHEDULED_TARGET_REACHED);

                    cJSON *evtData = cJSON_CreateObject();
                    if (evtData != nullptr)
                    {
                        cJSON_AddNumberToObject(evtData, "scheduleId", activeScheduleIndex);
                        cJSON_AddStringToObject(evtData, "stopReason", "target_reached");
                        cJSON_AddNumberToObject(evtData, "waterLevel", sData->waterLevel);
                        if (eventPublisher)
                        {
                            eventPublisher(EVENT_TYPE_SCHEDULED_PUMP_COMPLETE, EVENT_LEVEL_INFO, evtData);
                        }
                        cJSON_Delete(evtData);
                    }

                    activeScheduleIndex = -1;
                    isMonitoringActive = false;
                }
                free(sData);
            }
        }

        // If pump is currently running or in lockout, do not trigger new schedules
        if (pumpController.isPumpOn() || pumpController.getLockoutStatus().isActive)
        {
            continue;
        }

        // 2. Evaluate all configured schedule entries
        for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
        {
            ScheduleEntry &entry = schedules[i];

            if (!(entry.flags & SCHED_FLAG_ENABLED))
            {
                continue;
            }

            if (entry.hour != now.tm_hour || entry.minute != now.tm_min)
            {
                continue;
            }

            uint8_t repeatMode = (entry.flags >> 1) & 0x03;
            if (repeatMode == SCHED_REPEAT_CUSTOM)
            {
                if (!(entry.days_of_week & currentDayBit))
                {
                    continue;
                }
            }

            if (entry.last_trigger_day == currentDay)
            {
                continue; // Already triggered today
            }

            // Schedule matches time criteria
            entry.last_trigger_day = currentDay;

            // Check skipNext flag
            if (entry.flags & SCHED_FLAG_SKIP_NEXT)
            {
                entry.flags &= ~SCHED_FLAG_SKIP_NEXT;
                nvsManager.saveScheduleEntry(i, entry);

                ESP_LOGI(TAG, "Schedule %u skipped due to skipNext flag", i);
                cJSON *evtData = cJSON_CreateObject();
                if (evtData != nullptr)
                {
                    cJSON_AddNumberToObject(evtData, "scheduleId", i);
                    cJSON_AddStringToObject(evtData, "skipReason", "user_skipped");
                    if (eventPublisher)
                    {
                        eventPublisher(EVENT_TYPE_SCHEDULED_SKIPPED, EVENT_LEVEL_INFO, evtData);
                    }
                    cJSON_Delete(evtData);
                }
                continue;
            }

            // Water Level Guard Check
            SensorData *sData = nullptr;
            uint8_t currentWL = 0;
            if (sensorRepo.getSensorData(sData) == DATA_FETCH_SUCCESS && sData != nullptr)
            {
                currentWL = sData->waterLevel;
                free(sData);
            }

            if (currentWL >= entry.skip_above_wl)
            {
                nvsManager.saveScheduleEntry(i, entry);

                ESP_LOGI(TAG, "Schedule %u skipped: water level %u%% >= skip threshold %u%%",
                         i, currentWL, entry.skip_above_wl);

                cJSON *evtData = cJSON_CreateObject();
                if (evtData != nullptr)
                {
                    cJSON_AddNumberToObject(evtData, "scheduleId", i);
                    cJSON_AddStringToObject(evtData, "skipReason", "water_level_high");
                    cJSON_AddNumberToObject(evtData, "waterLevel", currentWL);
                    cJSON_AddNumberToObject(evtData, "threshold", entry.skip_above_wl);
                    if (eventPublisher)
                    {
                        eventPublisher(EVENT_TYPE_SCHEDULED_SKIPPED, EVENT_LEVEL_INFO, evtData);
                    }
                    cJSON_Delete(evtData);
                }
                continue;
            }

            if (repeatMode == SCHED_REPEAT_ONCE)
            {
                entry.flags &= ~SCHED_FLAG_ENABLED;
            }

            nvsManager.saveScheduleEntry(i, entry);

            // Execute scheduled pump run
            executeSchedule(i);
            break; // Process one schedule start per tick
        }
    }
}

void ScheduleManager::executeSchedule(uint8_t scheduleIndex)
{
    if (scheduleIndex >= MAX_SCHEDULES) return;

    const ScheduleEntry &entry = schedules[scheduleIndex];
    activeScheduleIndex = scheduleIndex;
    uint8_t stopType = (entry.flags >> 3) & 0x01;

    ESP_LOGI(TAG, "Executing Schedule %u: stopType=%s, target_wl=%u%%, duration=%umin",
             scheduleIndex, stopType == SCHED_STOP_DURATION ? "duration" : "water_level",
             entry.target_wl, entry.duration_min);

    pumpController.turnWaterPumpOn(getCurrentTimestampMillis(), PUMP_START_REASON_SCHEDULED_RUN);

    // Clear and erase one-time schedules from memory and NVS upon execution
    uint8_t rMode = (entry.flags >> 1) & 0x03;
    if (rMode == SCHED_REPEAT_ONCE)
    {
        nvsManager.eraseScheduleEntry(scheduleIndex);
        memset(&schedules[scheduleIndex], 0, sizeof(ScheduleEntry));
        ESP_LOGI(TAG, "One-time schedule %u executed; cleared from memory and erased from NVS", scheduleIndex);
    }

    cJSON *evtData = cJSON_CreateObject();
    if (evtData != nullptr)
    {
        cJSON_AddNumberToObject(evtData, "scheduleId", scheduleIndex);
        cJSON_AddStringToObject(evtData, "stopCondition", stopType == SCHED_STOP_DURATION ? "duration" : "water_level");
        cJSON_AddNumberToObject(evtData, "targetWaterLevel", entry.target_wl);
        cJSON_AddNumberToObject(evtData, "durationMinutes", entry.duration_min);
        if (eventPublisher)
        {
            eventPublisher(EVENT_TYPE_SCHEDULED_PUMP_START, EVENT_LEVEL_INFO, evtData);
        }
        cJSON_Delete(evtData);
    }

    if (stopType == SCHED_STOP_DURATION)
    {
        isMonitoringActive = false;
        uint32_t durationMs = entry.duration_min * 60 * 1000;
        if (durationMs < 1000) durationMs = 60000;

        xTimerChangePeriod(durationTimer, pdMS_TO_TICKS(durationMs), 0);
        xTimerStart(durationTimer, 0);
    }
    else
    {
        targetWaterLevel = entry.target_wl;
        isMonitoringActive = true;
    }
}

void ScheduleManager::durationTimerCallback(TimerHandle_t xTimer)
{
    ScheduleManager *mgr = static_cast<ScheduleManager *>(pvTimerGetTimerID(xTimer));
    if (mgr != nullptr)
    {
        mgr->handleDurationElapsed();
    }
}

void ScheduleManager::handleDurationElapsed()
{
    if (activeScheduleIndex >= 0)
    {
        ESP_LOGI(TAG, "Scheduled run duration elapsed for schedule %d. Stopping pump.", activeScheduleIndex);

        pumpController.turnWaterPumpOff(getCurrentTimestampMillis(), PUMP_STOP_REASON_SCHEDULED_DURATION_ELAPSED);

        cJSON *evtData = cJSON_CreateObject();
        if (evtData != nullptr)
        {
            cJSON_AddNumberToObject(evtData, "scheduleId", activeScheduleIndex);
            cJSON_AddStringToObject(evtData, "stopReason", "duration_elapsed");
            if (eventPublisher)
            {
                eventPublisher(EVENT_TYPE_SCHEDULED_PUMP_COMPLETE, EVENT_LEVEL_INFO, evtData);
            }
            cJSON_Delete(evtData);
        }

        activeScheduleIndex = -1;
        isMonitoringActive = false;
    }
}

void ScheduleManager::updateSchedules(const cJSON *schedulesJson)
{
    if (schedulesJson == nullptr) return;

    const cJSON *arr = nullptr;
    if (cJSON_IsArray(schedulesJson))
    {
        arr = schedulesJson;
    }
    else if (cJSON_IsObject(schedulesJson))
    {
        // 1. Check for master schedulesEnabled toggle
        const cJSON *masterEnabledItem = cJSON_GetObjectItem(schedulesJson, "schedulesEnabled");
        if (masterEnabledItem == nullptr)
        {
            masterEnabledItem = cJSON_GetObjectItem(schedulesJson, "enabled");
        }
        if (masterEnabledItem != nullptr && cJSON_IsBool(masterEnabledItem))
        {
            bool enableState = cJSON_IsTrue(masterEnabledItem);
            setSchedulesEnabled(enableState);
            ESP_LOGI(TAG, "Updated master schedulesEnabled to %s via MQTT payload", enableState ? "true" : "false");
        }

        // 2. Extract schedules array if present
        arr = cJSON_GetObjectItem(schedulesJson, "schedules");
    }

    if (arr == nullptr || !cJSON_IsArray(arr))
    {
        ESP_LOGI(TAG, "No schedules array provided in payload, or payload updated master toggle only");
        return;
    }

    // First clear all current entries from memory and NVS
    for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
    {
        memset(&schedules[i], 0, sizeof(ScheduleEntry));
        nvsManager.eraseScheduleEntry(i);
    }

    int arrSize = cJSON_GetArraySize(arr);
    ESP_LOGI(TAG, "Updating %d schedule entries from JSON", arrSize);

    for (int i = 0; i < arrSize; i++)
    {
        const cJSON *item = cJSON_GetArrayItem(arr, i);
        if (item == nullptr || !cJSON_IsObject(item)) continue;

        cJSON *idItem = cJSON_GetObjectItem(item, "id");
        if (idItem == nullptr || !cJSON_IsNumber(idItem)) continue;

        int id = idItem->valueint;
        if (id < 0 || id >= MAX_SCHEDULES) continue;

        cJSON *enabledItem = cJSON_GetObjectItem(item, "enabled");
        if (enabledItem && !cJSON_IsTrue(enabledItem))
        {
            ESP_LOGI(TAG, "Schedule %d is disabled in payload, erasing from NVS", id);
            continue;
        }

        cJSON *hourItem = cJSON_GetObjectItem(item, "hour");
        cJSON *minItem = cJSON_GetObjectItem(item, "minute");
        cJSON *repItem = cJSON_GetObjectItem(item, "repeatMode");
        cJSON *daysItem = cJSON_GetObjectItem(item, "daysOfWeek");
        cJSON *stopItem = cJSON_GetObjectItem(item, "stopCondition");
        cJSON *targetWlItem = cJSON_GetObjectItem(item, "targetWaterLevel");
        cJSON *durItem = cJSON_GetObjectItem(item, "durationMinutes");
        cJSON *skipAboveItem = cJSON_GetObjectItem(item, "skipAboveWaterLevel");
        cJSON *skipNextItem = cJSON_GetObjectItem(item, "skipNext");

        uint8_t flags = SCHED_FLAG_ENABLED;

        uint8_t repeatMode = 1; // default daily
        if (repItem && repItem->valuestring)
        {
            if (strcmp(repItem->valuestring, "once") == 0) repeatMode = 0;
            else if (strcmp(repItem->valuestring, "daily") == 0) repeatMode = 1;
            else if (strcmp(repItem->valuestring, "custom_days") == 0) repeatMode = 2;
        }
        else if (repItem && cJSON_IsNumber(repItem))
        {
            repeatMode = repItem->valueint & 0x03;
        }
        flags |= (repeatMode << 1);

        uint8_t stopType = 0; // default water level
        if (stopItem && stopItem->valuestring)
        {
            if (strcmp(stopItem->valuestring, "duration") == 0) stopType = 1;
        }
        else if (stopItem && cJSON_IsNumber(stopItem))
        {
            stopType = stopItem->valueint & 0x01;
        }
        if (stopType == 1)
        {
            flags |= SCHED_FLAG_STOP_DURATION;
        }

        if (skipNextItem && cJSON_IsTrue(skipNextItem))
        {
            flags |= SCHED_FLAG_SKIP_NEXT;
        }

        ScheduleEntry &entry = schedules[id];
        entry.flags = flags;
        entry.hour = (hourItem && cJSON_IsNumber(hourItem)) ? hourItem->valueint : 0;
        entry.minute = (minItem && cJSON_IsNumber(minItem)) ? minItem->valueint : 0;
        entry.days_of_week = (daysItem && cJSON_IsNumber(daysItem)) ? daysItem->valueint : 127;
        entry.target_wl = (targetWlItem && cJSON_IsNumber(targetWlItem)) ? targetWlItem->valueint : 85;
        entry.duration_min = (durItem && cJSON_IsNumber(durItem)) ? durItem->valueint : 30;
        entry.skip_above_wl = (skipAboveItem && cJSON_IsNumber(skipAboveItem)) ? skipAboveItem->valueint : 85;
        entry.last_trigger_day = 0;

        nvsManager.saveScheduleEntry(id, entry);
        ESP_LOGI(TAG, "Saved schedule %d: enabled=1, time=%02u:%02u, repeatMode=%u, stopType=%u, targetWL=%u%%",
                 id, entry.hour, entry.minute, repeatMode, stopType, entry.target_wl);
    }
}

cJSON *ScheduleManager::getSchedulesJson() const
{
    cJSON *root = cJSON_CreateArray();
    if (root == nullptr) return nullptr;

    for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
    {
        const ScheduleEntry &entry = schedules[i];
        if (!(entry.flags & SCHED_FLAG_ENABLED))
        {
            continue; // Skip non-active/empty schedule entries
        }

        cJSON *obj = cJSON_CreateObject();
        if (obj == nullptr) continue;

        cJSON_AddNumberToObject(obj, "id", i);
        cJSON_AddBoolToObject(obj, "enabled", true);
        cJSON_AddNumberToObject(obj, "hour", entry.hour);
        cJSON_AddNumberToObject(obj, "minute", entry.minute);

        uint8_t rMode = (entry.flags >> 1) & 0x03;
        cJSON_AddStringToObject(obj, "repeatMode", (rMode == 0) ? "once" : (rMode == 1) ? "daily" : "custom_days");
        cJSON_AddNumberToObject(obj, "daysOfWeek", entry.days_of_week);

        uint8_t sType = (entry.flags >> 3) & 0x01;
        cJSON_AddStringToObject(obj, "stopCondition", (sType == 1) ? "duration" : "water_level");
        cJSON_AddNumberToObject(obj, "targetWaterLevel", entry.target_wl);
        cJSON_AddNumberToObject(obj, "durationMinutes", entry.duration_min);
        cJSON_AddNumberToObject(obj, "skipAboveWaterLevel", entry.skip_above_wl);
        cJSON_AddBoolToObject(obj, "skipNext", (entry.flags & SCHED_FLAG_SKIP_NEXT) != 0);

        cJSON_AddItemToArray(root, obj);
    }

    return root;
}

uint64_t ScheduleManager::getCurrentTimestampMillis() const
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (tv.tv_sec * 1000LL + (tv.tv_usec / 1000LL));
}

void ScheduleManager::setSchedulesEnabled(bool enabled)
{
    masterEnabled = enabled;
    nvsManager.setSchedulesEnabled(enabled);
    ESP_LOGI(TAG, "Global schedule master state set to: %s", enabled ? "ENABLED" : "DISABLED");
    if (enabled)
    {
        checkExpiredOnceSchedules();
    }
}

void ScheduleManager::checkExpiredOnceSchedules()
{
    struct tm now;
    if (!i2cManager.readTime(now))
    {
        time_t t = time(NULL);
        localtime_r(&t, &now);
    }
    if (now.tm_year < 124) return;

    time_t t_now = mktime(&now);
    uint16_t currentDay = (uint16_t)(t_now / 86400);

    for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
    {
        ScheduleEntry &entry = schedules[i];
        if (!(entry.flags & SCHED_FLAG_ENABLED)) continue;

        uint8_t rMode = (entry.flags >> 1) & 0x03;
        if (rMode != SCHED_REPEAT_ONCE) continue;

        bool isExpired = false;
        if (entry.last_trigger_day > 0 && currentDay > entry.last_trigger_day)
        {
            isExpired = true;
        }
        else if (currentDay >= entry.last_trigger_day)
        {
            int schedMinutes = entry.hour * 60 + entry.minute;
            int nowMinutes = now.tm_hour * 60 + now.tm_min;
            if (nowMinutes > schedMinutes + 2)
            {
                isExpired = true;
            }
        }

        if (isExpired)
        {
            ESP_LOGW(TAG, "One-time schedule %u expired while schedules were disabled (%02u:%02u). Erasing from NVS.",
                     i, entry.hour, entry.minute);
            nvsManager.eraseScheduleEntry(i);
            memset(&entry, 0, sizeof(ScheduleEntry));

            cJSON *evtData = cJSON_CreateObject();
            if (evtData != nullptr)
            {
                cJSON_AddNumberToObject(evtData, "scheduleId", i);
                cJSON_AddStringToObject(evtData, "reason", "expired_while_disabled");
                if (eventPublisher)
                {
                    eventPublisher(EVENT_TYPE_SCHEDULE_EXPIRED, EVENT_LEVEL_INFO, evtData);
                }
                cJSON_Delete(evtData);
            }
        }
    }
}

void ScheduleManager::checkMissedSchedules(const struct tm &now)
{
    if (!masterEnabled)
    {
        ESP_LOGD(TAG, "Master schedules disabled, skipping missed schedule detection");
        return;
    }
    if (now.tm_year < 124) return;

    struct tm nowCopy = now;
    time_t t_now = mktime(&nowCopy);
    uint16_t currentDay = (uint16_t)(t_now / 86400);
    uint8_t currentDayBit = (now.tm_wday == 0) ? 0x40 : (1 << (now.tm_wday - 1));
    int nowMinutes = now.tm_hour * 60 + now.tm_min;

    for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
    {
        ScheduleEntry &entry = schedules[i];
        if (!(entry.flags & SCHED_FLAG_ENABLED)) continue;

        uint8_t repeatMode = (entry.flags >> 1) & 0x03;
        if (repeatMode == SCHED_REPEAT_CUSTOM)
        {
            if (!(entry.days_of_week & currentDayBit)) continue;
        }

        if (entry.last_trigger_day == currentDay) continue;

        int schedMinutes = entry.hour * 60 + entry.minute;

        // If scheduled run time passed earlier today (with 5 minute grace margin)
        if (nowMinutes > schedMinutes + 5)
        {
            ESP_LOGW(TAG, "Schedule %u (%02u:%02u) MISSED due to clock sync delay! Current time: %02u:%02u",
                     i, entry.hour, entry.minute, now.tm_hour, now.tm_min);

            entry.last_trigger_day = currentDay;

            if (repeatMode == SCHED_REPEAT_ONCE)
            {
                nvsManager.eraseScheduleEntry(i);
                memset(&entry, 0, sizeof(ScheduleEntry));
                ESP_LOGI(TAG, "One-time schedule %u missed; erased from NVS", i);
            }
            else
            {
                nvsManager.saveScheduleEntry(i, entry);
            }

            cJSON *evtData = cJSON_CreateObject();
            if (evtData != nullptr)
            {
                cJSON_AddNumberToObject(evtData, "scheduleId", i);
                char timeBuf[8];
                snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u", entry.hour, entry.minute);
                cJSON_AddStringToObject(evtData, "scheduledTime", timeBuf);
                cJSON_AddStringToObject(evtData, "reason", "clock_sync_delay");
                if (eventPublisher)
                {
                    eventPublisher(EVENT_TYPE_SCHEDULED_MISSED, EVENT_LEVEL_ALERT, evtData);
                }
                cJSON_Delete(evtData);
            }
        }
    }
}
