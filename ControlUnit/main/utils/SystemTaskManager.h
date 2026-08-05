#ifndef SYSTEM_TASK_MANAGER_H
#define SYSTEM_TASK_MANAGER_H

#include <stdint.h>
#include <stdbool.h>
#include <functional>
#include <queue>
#include <vector>
#include <cstddef>

#ifdef ESP_PLATFORM
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#else
#include <mutex>
#include <cstdio>
#ifndef ESP_LOGI
#define ESP_LOGI(tag, fmt, ...) printf("[INFO][%s] " fmt "\n", tag, ##__VA_ARGS__)
#endif
#ifndef ESP_LOGW
#define ESP_LOGW(tag, fmt, ...) printf("[WARN][%s] " fmt "\n", tag, ##__VA_ARGS__)
#endif
#ifndef ESP_LOGE
#define ESP_LOGE(tag, fmt, ...) printf("[ERROR][%s] " fmt "\n", tag, ##__VA_ARGS__)
#endif
#endif

enum SystemTaskPriority {
    PRIORITY_PUMP_RUN = 1,
    PRIORITY_WIFI_RECONNECT = 2,
    PRIORITY_SNTP_SYNC = 3,
    PRIORITY_WIFI_SCAN = 4,
    PRIORITY_OTA_UPDATE = 5
};

enum SystemTaskType {
    TASK_TYPE_NONE = 0,
    TASK_TYPE_PUMP_RUN,
    TASK_TYPE_WIFI_RECONNECT,
    TASK_TYPE_SNTP_SYNC,
    TASK_TYPE_WIFI_SCAN,
    TASK_TYPE_OTA_UPDATE
};

struct SystemTaskItem {
    SystemTaskType type;
    SystemTaskPriority priority;
    std::function<void()> workItem;
    uint32_t sequenceId;

    bool operator<(const SystemTaskItem& other) const {
        if (priority != other.priority) {
            return priority > other.priority; // Min-heap: lower numeric value = higher priority
        }
        return sequenceId > other.sequenceId; // FIFO for equal priority
    }
};

class SystemTaskManager {
private:
    std::priority_queue<SystemTaskItem> taskQueue;
    bool isPumpActive;
    uint8_t currentWaterLevel;
    uint8_t safetyThreshold;     // THRES (10%)
    uint8_t resumeThreshold;     // THRES + 10% (20%)
    SystemTaskType activeTask;
    bool isExecuting;
    uint32_t sequenceCounter;

#ifdef ESP_PLATFORM
    SemaphoreHandle_t mutex;
#else
    mutable std::mutex hostMutex;
#endif

    void lock() const;
    void unlock() const;
    bool isTaskQueuedOrRunningUnlocked(SystemTaskType type) const;

public:
    explicit SystemTaskManager(uint8_t thres = 10);
    ~SystemTaskManager();

    bool enqueueTask(SystemTaskType type, SystemTaskPriority priority, std::function<void()> workItem);
    bool isTaskQueuedOrRunning(SystemTaskType type) const;

    void setPumpState(bool running);
    void setWaterLevel(uint8_t level);

    void processNextTask();
    bool canExecuteTask(SystemTaskType type) const;

    SystemTaskType getActiveTask() const;
    size_t getQueueSize() const;
    uint8_t getSafetyThreshold() const { return safetyThreshold; }
    uint8_t getResumeThreshold() const { return resumeThreshold; }
};

#endif // SYSTEM_TASK_MANAGER_H
