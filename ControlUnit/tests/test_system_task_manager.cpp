#include <iostream>
#include <cassert>
#include <vector>
#include <string>
#include "../main/utils/SystemTaskManager.h"

// Define test helper
#define TEST_ASSERT(cond, msg) \
    if (!(cond)) { \
        std::cerr << "FAILED: " << msg << " (" << __FILE__ << ":" << __LINE__ << ")" << std::endl; \
        exit(1); \
    } else { \
        std::cout << "PASSED: " << msg << std::endl; \
    }

void test_priority_ordering() {
    std::cout << "\n--- Running test_priority_ordering ---" << std::endl;
    SystemTaskManager manager(10); // THRES = 10%
    std::vector<int> executionOrder;

    // Set pump inactive and water level >= 20% so all tasks are eligible
    manager.setPumpState(false);
    manager.setWaterLevel(25);

    // Pause execution processing initially by holding pump state active
    manager.setPumpState(true);

    manager.enqueueTask(TASK_TYPE_OTA_UPDATE, PRIORITY_OTA_UPDATE, [&]() {
        executionOrder.push_back(5);
    });
    manager.enqueueTask(TASK_TYPE_SNTP_SYNC, PRIORITY_SNTP_SYNC, [&]() {
        executionOrder.push_back(3);
    });
    manager.enqueueTask(TASK_TYPE_WIFI_RECONNECT, PRIORITY_WIFI_RECONNECT, [&]() {
        executionOrder.push_back(2);
    });
    manager.enqueueTask(TASK_TYPE_WIFI_SCAN, PRIORITY_WIFI_SCAN, [&]() {
        executionOrder.push_back(4);
    });

    TEST_ASSERT(manager.getQueueSize() == 4, "4 tasks queued successfully");

    // Unblock execution by turning pump OFF
    manager.setPumpState(false);

    TEST_ASSERT(executionOrder.size() == 4, "All 4 tasks executed");
    TEST_ASSERT(executionOrder[0] == 2, "Priority 2 (WiFi Reconnect) executed first");
    TEST_ASSERT(executionOrder[1] == 3, "Priority 3 (SNTP Sync) executed second");
    TEST_ASSERT(executionOrder[2] == 4, "Priority 4 (WiFi Scan) executed third");
    TEST_ASSERT(executionOrder[3] == 5, "Priority 5 (OTA Update) executed fourth");
}

void test_non_preemptive_execution() {
    std::cout << "\n--- Running test_non_preemptive_execution ---" << std::endl;
    SystemTaskManager manager(10);
    std::vector<std::string> log;

    manager.setPumpState(false);
    manager.setWaterLevel(25);

    // Enqueue lower priority task first
    manager.enqueueTask(TASK_TYPE_WIFI_SCAN, PRIORITY_WIFI_SCAN, [&]() {
        log.push_back("WIFI_SCAN_START");
        // Higher priority task arrives while lower priority is running
        manager.enqueueTask(TASK_TYPE_WIFI_RECONNECT, PRIORITY_WIFI_RECONNECT, [&]() {
            log.push_back("WIFI_RECONNECT");
        });
        log.push_back("WIFI_SCAN_END");
    });

    TEST_ASSERT(log.size() == 3, "All task events logged");
    TEST_ASSERT(log[0] == "WIFI_SCAN_START", "Running task started first");
    TEST_ASSERT(log[1] == "WIFI_SCAN_END", "Running task completed non-preemptively before higher priority task started");
    TEST_ASSERT(log[2] == "WIFI_RECONNECT", "Higher priority task executed after running task finished");
}

void test_ota_resumption_on_pump_off_and_water_level_rise() {
    std::cout << "\n--- Running test_ota_resumption_on_pump_off_and_water_level_rise ---" << std::endl;
    SystemTaskManager manager(10); // THRES = 10%, resume threshold = 20%
    bool otaExecuted = false;

    // Pump is ON and water level is low (12%)
    manager.setPumpState(true);
    manager.setWaterLevel(12);

    manager.enqueueTask(TASK_TYPE_OTA_UPDATE, PRIORITY_OTA_UPDATE, [&]() {
        otaExecuted = true;
    });

    TEST_ASSERT(!otaExecuted, "OTA update deferred while pump is ON");
    TEST_ASSERT(manager.getQueueSize() == 1, "OTA update remains queued");

    // Turn pump OFF, but water level is still 12% (< 20%)
    manager.setPumpState(false);
    TEST_ASSERT(!otaExecuted, "OTA update deferred while water level (12%) < resume threshold (20%)");
    TEST_ASSERT(manager.getQueueSize() == 1, "OTA update remains queued");

    // Water level rises to 20%
    manager.setWaterLevel(20);
    TEST_ASSERT(otaExecuted, "OTA update executed automatically when pump is OFF and water level >= 20%");
    TEST_ASSERT(manager.getQueueSize() == 0, "Queue empty after execution");
}

void test_duplicate_task_rejection() {
    std::cout << "\n--- Running test_duplicate_task_rejection ---" << std::endl;
    SystemTaskManager manager(10);

    manager.setPumpState(true); // Keep pump ON so tasks remain queued

    bool firstAdded = manager.enqueueTask(TASK_TYPE_OTA_UPDATE, PRIORITY_OTA_UPDATE, [](){});
    TEST_ASSERT(firstAdded, "First OTA task enqueued");

    bool secondAdded = manager.enqueueTask(TASK_TYPE_OTA_UPDATE, PRIORITY_OTA_UPDATE, [](){});
    TEST_ASSERT(!secondAdded, "Duplicate OTA task rejected");

    bool scanAdded = manager.enqueueTask(TASK_TYPE_WIFI_SCAN, PRIORITY_WIFI_SCAN, [](){});
    TEST_ASSERT(scanAdded, "WiFi scan task enqueued");

    bool duplicateScanAdded = manager.enqueueTask(TASK_TYPE_WIFI_SCAN, PRIORITY_WIFI_SCAN, [](){});
    TEST_ASSERT(!duplicateScanAdded, "Duplicate WiFi scan task rejected");
}

int main() {
    std::cout << "==========================================" << std::endl;
    std::cout << "  SystemTaskManager Host Unit Test Suite  " << std::endl;
    std::cout << "==========================================" << std::endl;

    test_priority_ordering();
    test_non_preemptive_execution();
    test_ota_resumption_on_pump_off_and_water_level_rise();
    test_duplicate_task_rejection();

    std::cout << "\n==========================================" << std::endl;
    std::cout << "  ALL SYSTEM TASK MANAGER TESTS PASSED!   " << std::endl;
    std::cout << "==========================================" << std::endl;

    return 0;
}
