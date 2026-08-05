#include "SystemTaskManager.h"

static const char *TAG = "SystemTaskManager";
static const size_t MAX_QUEUE_CAPACITY = 16;

SystemTaskManager::SystemTaskManager(uint8_t thres)
    : isPumpActive(false),
      currentWaterLevel(0),
      safetyThreshold(thres),
      resumeThreshold(thres + 10),
      activeTask(TASK_TYPE_NONE),
      isExecuting(false),
      sequenceCounter(0)
{
#ifdef ESP_PLATFORM
    mutex = xSemaphoreCreateMutex();
    if (mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create FreeRTOS mutex!");
    }
#endif
    ESP_LOGI(TAG, "SystemTaskManager initialized. Safety THRES=%u%%, Resume Threshold=%u%%",
             (unsigned int)safetyThreshold, (unsigned int)resumeThreshold);
}

SystemTaskManager::~SystemTaskManager()
{
#ifdef ESP_PLATFORM
    if (mutex != NULL) {
        vSemaphoreDelete(mutex);
        mutex = NULL;
    }
#endif
}

void SystemTaskManager::lock() const
{
#ifdef ESP_PLATFORM
    if (mutex != NULL) {
        xSemaphoreTake(mutex, portMAX_DELAY);
    }
#else
    hostMutex.lock();
#endif
}

void SystemTaskManager::unlock() const
{
#ifdef ESP_PLATFORM
    if (mutex != NULL) {
        xSemaphoreGive(mutex);
    }
#else
    hostMutex.unlock();
#endif
}

bool SystemTaskManager::isTaskQueuedOrRunningUnlocked(SystemTaskType type) const
{
    if (isExecuting && activeTask == type) {
        return true;
    }

    auto copyQueue = taskQueue;
    while (!copyQueue.empty()) {
        if (copyQueue.top().type == type) {
            return true;
        }
        copyQueue.pop();
    }
    return false;
}

bool SystemTaskManager::isTaskQueuedOrRunning(SystemTaskType type) const
{
    lock();
    bool result = isTaskQueuedOrRunningUnlocked(type);
    unlock();
    return result;
}

bool SystemTaskManager::enqueueTask(SystemTaskType type, SystemTaskPriority priority, std::function<void()> workItem)
{
    if (type == TASK_TYPE_NONE || !workItem) {
        ESP_LOGW(TAG, "Attempted to enqueue invalid task or null workItem");
        return false;
    }

    lock();

    if (isTaskQueuedOrRunningUnlocked(type)) {
        ESP_LOGW(TAG, "Task type %d is already queued or executing. Rejecting duplicate enqueue request.", (int)type);
        unlock();
        return false;
    }

    if (taskQueue.size() >= MAX_QUEUE_CAPACITY) {
        ESP_LOGE(TAG, "Queue capacity reached (%zu). Rejecting enqueue for task type %d", MAX_QUEUE_CAPACITY, (int)type);
        unlock();
        return false;
    }

    SystemTaskItem item;
    item.type = type;
    item.priority = priority;
    item.workItem = workItem;
    item.sequenceId = ++sequenceCounter;

    taskQueue.push(item);
    ESP_LOGI(TAG, "Enqueued task type %d with priority %d. Queue size: %zu", (int)type, (int)priority, taskQueue.size());

    unlock();

    processNextTask();
    return true;
}

void SystemTaskManager::setPumpState(bool running)
{
    lock();
    bool stateChanged = (isPumpActive != running);
    isPumpActive = running;
    ESP_LOGI(TAG, "Pump state updated: %s", running ? "ON" : "OFF");
    unlock();

    if (stateChanged && !running) {
        processNextTask();
    }
}

void SystemTaskManager::setWaterLevel(uint8_t level)
{
    lock();
    currentWaterLevel = level;
    bool readyToResume = (!isPumpActive && currentWaterLevel >= resumeThreshold);
    unlock();

    if (readyToResume) {
        processNextTask();
    }
}

bool SystemTaskManager::canExecuteTask(SystemTaskType type) const
{
    if (isPumpActive) {
        ESP_LOGW(TAG, "Cannot execute task type %d while water pump is active", (int)type);
        return false;
    }

    if (type == TASK_TYPE_OTA_UPDATE) {
        if (currentWaterLevel < resumeThreshold) {
            ESP_LOGW(TAG, "Cannot execute OTA update: water level (%u%%) is below resume threshold (%u%%)",
                     (unsigned int)currentWaterLevel, (unsigned int)resumeThreshold);
            return false;
        }
    }

    return true;
}

void SystemTaskManager::processNextTask()
{
    // Loop non-recursively to avoid stack frame accumulation and potential stack overflow
    while (true)
    {
        lock();

        if (isExecuting) {
            ESP_LOGI(TAG, "Task execution in progress (Task type %d). Non-preemptive waiting...", (int)activeTask);
            unlock();
            return;
        }

        if (taskQueue.empty()) {
            unlock();
            return;
        }

        SystemTaskItem nextItem = taskQueue.top();

        if (!canExecuteTask(nextItem.type)) {
            ESP_LOGI(TAG, "Top priority task (type %d, priority %d) conditions not met. Deferred.",
                     (int)nextItem.type, (int)nextItem.priority);
            unlock();
            return;
        }

        // Dequeue task for execution
        taskQueue.pop();
        isExecuting = true;
        activeTask = nextItem.type;
        ESP_LOGI(TAG, "Starting non-preemptive execution of task type %d (priority %d)", (int)nextItem.type, (int)nextItem.priority);

        unlock();

        // Execute work item outside mutex to prevent deadlocks
        if (nextItem.workItem) {
            nextItem.workItem();
        }

        lock();
        ESP_LOGI(TAG, "Finished non-preemptive execution of task type %d", (int)activeTask);
        isExecuting = false;
        activeTask = TASK_TYPE_NONE;
        unlock();
    }
}

SystemTaskType SystemTaskManager::getActiveTask() const
{
    lock();
    SystemTaskType task = activeTask;
    unlock();
    return task;
}

size_t SystemTaskManager::getQueueSize() const
{
    lock();
    size_t sz = taskQueue.size();
    unlock();
    return sz;
}
