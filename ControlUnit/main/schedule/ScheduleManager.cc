#include "ScheduleManager.h"
#include <cmath>
#include <cstring>
#include <sys/time.h>

static const char *TAG = "ScheduleManager";

static int clampJsonInt(const cJSON *item, int minVal, int maxVal, int defaultVal)
{
    if (item == nullptr || !cJSON_IsNumber(item)) return defaultVal;
    double val = item->valuedouble;
    if (!std::isfinite(val)) return defaultVal;
    if (val < (double)minVal) return minVal;
    if (val > (double)maxVal) return maxVal;
    return static_cast<int>(val);
}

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
      scheduleMutex(NULL),
      activeScheduleIndex(-1),
      durationElapsedPending(false),
      targetWaterLevel(85),
      isMonitoringActive(false),
      timeWasInvalid(true)
{
    memset(schedules, 0, sizeof(schedules));
    scheduleMutex = xSemaphoreCreateMutex();
}

ScheduleManager::~ScheduleManager()
{
    if (durationTimer != NULL)
    {
        xTimerStop(durationTimer, portMAX_DELAY);
        xTimerDelete(durationTimer, portMAX_DELAY);
        durationTimer = NULL;
    }
    if (taskHandle != NULL)
    {
        vTaskDelete(taskHandle);
        taskHandle = NULL;
    }
    if (scheduleMutex != NULL)
    {
        vSemaphoreDelete(scheduleMutex);
        scheduleMutex = NULL;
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

    // Create FreeRTOS scheduler task (optimized: 3072 bytes stack, peak used=1584B, HWM margin ~1488B free)
    BaseType_t res = xTaskCreate(schedulerTaskWrapper,
                                 "sched_task",
                                 SCHED_TASK_STACK_SIZE,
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
        ulTaskNotifyTake(pdTRUE, delayTicks);

        // Process deferred duration timer expiry outside the FreeRTOS timer daemon task
        if (durationElapsedPending.exchange(false))
        {
            handleDurationElapsed();
        }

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
        int currentActiveIdx = activeScheduleIndex.load();
        if (isMonitoringActive.load() && currentActiveIdx >= 0)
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
                        cJSON_AddNumberToObject(evtData, "scheduleId", currentActiveIdx);
                        cJSON_AddStringToObject(evtData, "stopReason", "target_reached");
                        cJSON_AddNumberToObject(evtData, "waterLevel", sData->waterLevel);
                        if (eventPublisher)
                        {
                            eventPublisher(EVENT_TYPE_SCHEDULED_PUMP_COMPLETE, EVENT_LEVEL_INFO, evtData);
                        }
                        cJSON_Delete(evtData);
                    }

                    activeScheduleIndex.store(-1);
                    isMonitoringActive.store(false);
                }
                free(sData);
            }
        }

        // If pump is currently running or in lockout, do not trigger new schedules
        if (pumpController.isPumpOn() || pumpController.getLockoutStatus().isActive)
        {
            continue;
        }

        // 2. Evaluate all configured schedule entries (hold scheduleMutex only for array/NVS access)
        for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
        {
            bool emitUserSkip = false;
            bool emitLevelSkip = false;
            bool shouldExecute = false;
            uint8_t skipCurrentWL = 0;
            uint8_t skipThreshold = 0;

            if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);
            ScheduleEntry &entry = schedules[i];

            if (!(entry.flags & SCHED_FLAG_ENABLED) ||
                entry.hour != now.tm_hour || entry.minute != now.tm_min)
            {
                if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
                continue;
            }

            uint8_t repeatMode = (entry.flags >> 1) & 0x03;
            if (repeatMode == SCHED_REPEAT_CUSTOM && !(entry.days_of_week & currentDayBit))
            {
                if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
                continue;
            }

            if (entry.last_trigger_day == currentDay)
            {
                if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
                continue; // Already triggered today
            }

            // Schedule matches time criteria
            entry.last_trigger_day = currentDay;

            // Check skipNext flag
            if (entry.flags & SCHED_FLAG_SKIP_NEXT)
            {
                entry.flags &= ~SCHED_FLAG_SKIP_NEXT;
                nvsManager.saveScheduleEntry(i, entry);
                emitUserSkip = true;
            }
            else
            {
                skipThreshold = entry.skip_above_wl;
                if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);

                // Water Level Guard Check (outside scheduleMutex)
                SensorData *sData = nullptr;
                if (sensorRepo.getSensorData(sData) == DATA_FETCH_SUCCESS && sData != nullptr)
                {
                    skipCurrentWL = sData->waterLevel;
                    free(sData);
                }

                if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);
                if (skipCurrentWL >= skipThreshold)
                {
                    nvsManager.saveScheduleEntry(i, schedules[i]);
                    emitLevelSkip = true;
                }
                else
                {
                    uint8_t updatedRepeat = (schedules[i].flags >> 1) & 0x03;
                    if (updatedRepeat == SCHED_REPEAT_ONCE)
                    {
                        schedules[i].flags &= ~SCHED_FLAG_ENABLED;
                    }
                    nvsManager.saveScheduleEntry(i, schedules[i]);
                    shouldExecute = true;
                }
            }

            if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);

            if (emitUserSkip)
            {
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

            if (emitLevelSkip)
            {
                ESP_LOGI(TAG, "Schedule %u skipped: water level %u%% >= skip threshold %u%%",
                         i, skipCurrentWL, skipThreshold);

                cJSON *evtData = cJSON_CreateObject();
                if (evtData != nullptr)
                {
                    cJSON_AddNumberToObject(evtData, "scheduleId", i);
                    cJSON_AddStringToObject(evtData, "skipReason", "water_level_high");
                    cJSON_AddNumberToObject(evtData, "waterLevel", skipCurrentWL);
                    cJSON_AddNumberToObject(evtData, "threshold", skipThreshold);
                    if (eventPublisher)
                    {
                        eventPublisher(EVENT_TYPE_SCHEDULED_SKIPPED, EVENT_LEVEL_INFO, evtData);
                    }
                    cJSON_Delete(evtData);
                }
                continue;
            }

            if (shouldExecute)
            {
                executeSchedule(i);
                break; // Process one schedule start per tick
            }
        }
    }
}

void ScheduleManager::executeSchedule(uint8_t scheduleIndex)
{
    if (scheduleIndex >= MAX_SCHEDULES) return;

    if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);
    const ScheduleEntry entry = schedules[scheduleIndex];
    uint8_t rMode = (entry.flags >> 1) & 0x03;
    if (rMode == SCHED_REPEAT_ONCE)
    {
        nvsManager.eraseScheduleEntry(scheduleIndex);
        memset(&schedules[scheduleIndex], 0, sizeof(ScheduleEntry));
        ESP_LOGI(TAG, "One-time schedule %u executed; cleared from memory and erased from NVS", scheduleIndex);
    }
    if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);

    activeScheduleIndex.store(scheduleIndex);
    uint8_t stopType = (entry.flags >> 3) & 0x01;

    ESP_LOGI(TAG, "Executing Schedule %u: stopType=%s, target_wl=%u%%, duration=%umin",
             scheduleIndex, stopType == SCHED_STOP_DURATION ? "duration" : "water_level",
             entry.target_wl, entry.duration_min);

    pumpController.turnWaterPumpOn(getCurrentTimestampMillis(), PUMP_START_REASON_SCHEDULED_RUN);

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
        isMonitoringActive.store(false);
        uint64_t durationMs64 = (uint64_t)entry.duration_min * 60ULL * 1000ULL;
        if (durationMs64 > 1440ULL * 60ULL * 1000ULL) durationMs64 = 1440ULL * 60ULL * 1000ULL;
        uint32_t durationMs = (uint32_t)durationMs64;
        if (durationMs < 1000) durationMs = 60000;

        xTimerChangePeriod(durationTimer, pdMS_TO_TICKS(durationMs), 0);
        xTimerStart(durationTimer, 0);
    }
    else
    {
        targetWaterLevel = entry.target_wl;
        isMonitoringActive.store(true);
    }
}

void ScheduleManager::durationTimerCallback(TimerHandle_t xTimer)
{
    ScheduleManager *mgr = static_cast<ScheduleManager *>(pvTimerGetTimerID(xTimer));
    if (mgr != nullptr)
    {
        mgr->durationElapsedPending.store(true);
        if (mgr->taskHandle != NULL)
        {
            xTaskNotifyGive(mgr->taskHandle);
        }
    }
}

void ScheduleManager::handleDurationElapsed()
{
    int idx = activeScheduleIndex.load();
    if (idx >= 0)
    {
        ESP_LOGI(TAG, "Scheduled run duration elapsed for schedule %d. Stopping pump.", idx);

        pumpController.turnWaterPumpOff(getCurrentTimestampMillis(), PUMP_STOP_REASON_SCHEDULED_DURATION_ELAPSED);

        cJSON *evtData = cJSON_CreateObject();
        if (evtData != nullptr)
        {
            cJSON_AddNumberToObject(evtData, "scheduleId", idx);
            cJSON_AddStringToObject(evtData, "stopReason", "duration_elapsed");
            if (eventPublisher)
            {
                eventPublisher(EVENT_TYPE_SCHEDULED_PUMP_COMPLETE, EVENT_LEVEL_INFO, evtData);
            }
            cJSON_Delete(evtData);
        }

        activeScheduleIndex.store(-1);
        isMonitoringActive.store(false);
    }
}

void ScheduleManager::parseScheduleEntryJson(const cJSON *item, ScheduleEntry &entry)
{
    if (item == nullptr || !cJSON_IsObject(item)) return;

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
    if (repItem && cJSON_IsString(repItem) && repItem->valuestring)
    {
        if (strcmp(repItem->valuestring, "once") == 0) repeatMode = 0;
        else if (strcmp(repItem->valuestring, "daily") == 0) repeatMode = 1;
        else if (strcmp(repItem->valuestring, "custom_days") == 0) repeatMode = 2;
    }
    else if (repItem && cJSON_IsNumber(repItem))
    {
        repeatMode = (uint8_t)clampJsonInt(repItem, 0, 2, 1);
    }
    flags |= (repeatMode << 1);

    uint8_t stopType = 0; // default water level
    if (stopItem && cJSON_IsString(stopItem) && stopItem->valuestring)
    {
        if (strcmp(stopItem->valuestring, "duration") == 0) stopType = 1;
    }
    else if (stopItem && cJSON_IsNumber(stopItem))
    {
        stopType = (uint8_t)clampJsonInt(stopItem, 0, 1, 0);
    }
    if (stopType == 1)
    {
        flags |= SCHED_FLAG_STOP_DURATION;
    }

    if (skipNextItem && cJSON_IsTrue(skipNextItem))
    {
        flags |= SCHED_FLAG_SKIP_NEXT;
    }

    entry.flags = flags;
    entry.hour = (uint8_t)clampJsonInt(hourItem, 0, 23, 0);
    entry.minute = (uint8_t)clampJsonInt(minItem, 0, 59, 0);
    entry.days_of_week = (uint8_t)clampJsonInt(daysItem, 0, 127, 127);
    entry.target_wl = (uint8_t)clampJsonInt(targetWlItem, 0, 100, 85);
    entry.duration_min = (uint16_t)clampJsonInt(durItem, 1, 1440, 30);
    entry.skip_above_wl = (uint8_t)clampJsonInt(skipAboveItem, 0, 100, 85);
    entry.last_trigger_day = 0;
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

    if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);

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

        parseScheduleEntryJson(item, schedules[id]);
        nvsManager.saveScheduleEntry(id, schedules[id]);
        ESP_LOGI(TAG, "Saved schedule %d: enabled=1, time=%02u:%02u, targetWL=%u%%",
                 id, schedules[id].hour, schedules[id].minute, schedules[id].target_wl);
    }

    if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
}

bool ScheduleManager::addSchedule(uint8_t id, const cJSON *scheduleJson)
{
    if (id >= MAX_SCHEDULES || scheduleJson == nullptr) return false;

    if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);

    if (schedules[id].flags & SCHED_FLAG_ENABLED)
    {
        if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
        ESP_LOGW(TAG, "Cannot add schedule %u: slot already occupied", id);
        return false;
    }

    parseScheduleEntryJson(scheduleJson, schedules[id]);
    nvsManager.saveScheduleEntry(id, schedules[id]);

    if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
    ESP_LOGI(TAG, "Added schedule %u", id);
    return true;
}

bool ScheduleManager::editSchedule(uint8_t id, const cJSON *scheduleJson)
{
    if (id >= MAX_SCHEDULES || scheduleJson == nullptr) return false;

    if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);

    if (!(schedules[id].flags & SCHED_FLAG_ENABLED))
    {
        if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
        ESP_LOGW(TAG, "Cannot edit schedule %u: slot is empty", id);
        return false;
    }

    parseScheduleEntryJson(scheduleJson, schedules[id]);
    nvsManager.saveScheduleEntry(id, schedules[id]);

    if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
    ESP_LOGI(TAG, "Edited schedule %u", id);
    return true;
}

bool ScheduleManager::deleteSchedule(uint8_t id)
{
    if (id >= MAX_SCHEDULES) return false;

    if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);

    if (!(schedules[id].flags & SCHED_FLAG_ENABLED))
    {
        if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
        ESP_LOGW(TAG, "Cannot delete schedule %u: slot is empty", id);
        return false;
    }

    nvsManager.eraseScheduleEntry(id);
    memset(&schedules[id], 0, sizeof(ScheduleEntry));

    if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
    ESP_LOGI(TAG, "Deleted schedule %u", id);
    return true;
}

uint8_t ScheduleManager::getActiveScheduleCount() const
{
    uint8_t count = 0;
    if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);
    for (uint8_t i = 0; i < MAX_SCHEDULES; i++)
    {
        if (schedules[i].flags & SCHED_FLAG_ENABLED) count++;
    }
    if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);
    return count;
}

cJSON *ScheduleManager::getSchedulesJson() const
{
    cJSON *root = cJSON_CreateArray();
    if (root == nullptr) return nullptr;

    if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);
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
    if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);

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
        bool emitExpired = false;
        uint8_t expiredHour = 0;
        uint8_t expiredMin = 0;

        if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);
        ScheduleEntry &entry = schedules[i];
        if ((entry.flags & SCHED_FLAG_ENABLED) && (((entry.flags >> 1) & 0x03) == SCHED_REPEAT_ONCE))
        {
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
                expiredHour = entry.hour;
                expiredMin = entry.minute;
                nvsManager.eraseScheduleEntry(i);
                memset(&entry, 0, sizeof(ScheduleEntry));
                emitExpired = true;
            }
        }
        if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);

        if (emitExpired)
        {
            ESP_LOGW(TAG, "One-time schedule %u expired while schedules were disabled (%02u:%02u). Erasing from NVS.",
                     i, expiredHour, expiredMin);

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
        bool emitMissed = false;
        bool erasedOnce = false;
        uint8_t missedHour = 0;
        uint8_t missedMin = 0;

        if (scheduleMutex != NULL) xSemaphoreTake(scheduleMutex, portMAX_DELAY);
        ScheduleEntry &entry = schedules[i];
        if (entry.flags & SCHED_FLAG_ENABLED)
        {
            uint8_t repeatMode = (entry.flags >> 1) & 0x03;
            bool dayMatch = (repeatMode != SCHED_REPEAT_CUSTOM) || ((entry.days_of_week & currentDayBit) != 0);
            if (dayMatch && entry.last_trigger_day != currentDay)
            {
                int schedMinutes = entry.hour * 60 + entry.minute;
                // If scheduled run time passed earlier today (with 5 minute grace margin)
                if (nowMinutes > schedMinutes + 5)
                {
                    missedHour = entry.hour;
                    missedMin = entry.minute;
                    entry.last_trigger_day = currentDay;
                    if (repeatMode == SCHED_REPEAT_ONCE)
                    {
                        nvsManager.eraseScheduleEntry(i);
                        memset(&entry, 0, sizeof(ScheduleEntry));
                        erasedOnce = true;
                    }
                    else
                    {
                        nvsManager.saveScheduleEntry(i, entry);
                    }
                    emitMissed = true;
                }
            }
        }
        if (scheduleMutex != NULL) xSemaphoreGive(scheduleMutex);

        if (emitMissed)
        {
            ESP_LOGW(TAG, "Schedule %u (%02u:%02u) MISSED due to clock sync delay! Current time: %02u:%02u",
                     i, missedHour, missedMin, now.tm_hour, now.tm_min);
            if (erasedOnce)
            {
                ESP_LOGI(TAG, "One-time schedule %u missed; erased from NVS", i);
            }

            char timeBuf[8];
            snprintf(timeBuf, sizeof(timeBuf), "%02u:%02u", missedHour, missedMin);

            cJSON *evtData = cJSON_CreateObject();
            if (evtData != nullptr)
            {
                cJSON_AddNumberToObject(evtData, "scheduleId", i);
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
