# Scheduled Pump Run — Control Unit Firmware Implementation Plan

> **Project Target:** `WPSwitch_Receiver_Submersible/ControlUnit` (ESP32-based Control Unit)  
> **Role/Scope:** Embedded Firmware (ESP-IDF / FreeRTOS / NVS / RTC / MQTT)

---

## 1. Feature Overview & Architecture

The **Scheduled Pump Run** implementation for the Control Unit shares 100% feature parity and data structures with the Receiver project. Both use an identical `PumpController` interface, FreeRTOS environment, and DS1307 RTC setup.

### Key Architectural Principles
1. **Device-Autonomous Execution:** Schedules evaluate on-device against DS1307 RTC in **IST (UTC+5:30)**.
2. **Stall Detection Active:** Triggers `PumpController::turnWaterPumpOn(timestamp, SCHEDULED)`. Priming, monitoring, and lockout state machines remain active.
3. **Water Level Guard:** Skips run if current water level $\ge$ `skip_above_wl` (default = 85%).
4. **One-Time Skip (`skipNext`):** Honor `skipNext` flag sent via MQTT command, publish `EVENT_TYPE_SCHEDULED_SKIPPED` (0x97) upon skip.

---

## 2. NVS & Data Model Specifications

### Compact NVS Struct (`ScheduleEntry`) — 10 Bytes

```cpp
struct ScheduleEntry {
    uint8_t  flags;           // bit0=enabled, bit1-2=repeat_mode, bit3=stop_type, bit4=skip_next
    uint8_t  hour;            // 0-23 (IST)
    uint8_t  minute;          // 0-59 (IST)
    uint8_t  days_of_week;    // bitmask: Mon=0x01..Sun=0x40
    uint8_t  target_wl;       // stop pump at this % (50-99, default=maxWaterLevelToStop)
    uint8_t  duration_min;    // duration in minutes (1-120), 0xFF if unused
    uint16_t last_trigger_day;// days since epoch
    uint8_t  skip_above_wl;   // skip run if current level >= this % (default=maxWaterLevelToStop)
    uint8_t  reserved;        // reserved byte
};
```

---

## 3. Implementation Steps & File Modifications

### 3.1. [NEW] `main/schedule/ScheduleManager.h` & `ScheduleManager.cc`

Mirror implementation of `ScheduleManager` from `WPSwitch_Receiver_Rough`.

**Key Integration Notes for Control Unit:**
- Interoperates directly with Control Unit's `PumpController` and `SensorDataRepo`.
- Does NOT interact directly with `SwitchingUnitManager` (uses `PumpController` as abstraction).

### 3.2. [MODIFY] `main/data/dataTypes.h`

Add enums:
```cpp
PUMP_START_REASON_SCHEDULED = 4
PUMP_STOP_REASON_SCHEDULED_DURATION_ELAPSED = 5
PUMP_STOP_REASON_SCHEDULED_TARGET_REACHED = 6
EVENT_TYPE_SCHEDULED_PUMP_START = 0x95
EVENT_TYPE_SCHEDULED_PUMP_COMPLETE = 0x96
EVENT_TYPE_SCHEDULED_SKIPPED = 0x97
```

Command/Request IDs:
- `COMMAND_TYPE_UPDATE_SCHEDULES` = `0xA8` (167)
- `REQUEST_TYPE_SCHEDULES` = `0x4C` (76)

### 3.3. [MODIFY] `main/main.cc`

- Instantiate `ScheduleManager`.
- Initialize in `app_main()`.
- Add MQTT command handlers for `0xA8` and request handler for `0x4C`.

### 3.4. [MODIFY] `main/CMakeLists.txt` & `main/Kconfig`

- Add `schedule/ScheduleManager.cc` to sources.
- Add `SCHEDULE_MAX_ENTRIES` (default 5) and `SCHEDULE_CHECK_INTERVAL_SEC` (default 30) to Kconfig.

---

## 4. Build Verification

```bash
cd /home/pratik/WPSwitch_Receiver_Submersible/ControlUnit
idf.py build
```
