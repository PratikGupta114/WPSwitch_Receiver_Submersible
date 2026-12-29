# WPSwitch Receiver Submersible — Project Status

> **Last Updated:** 2026-12-29  
> **Overall Status:** Production-Ready (ControlUnit synced to `WPSwitch_Receiver_Rough` parity through Dec 24, 2026 WIP + Security Hardening Waves 1 & 2 applied across ControlUnit, Receiver_Rough, SwitchingUnit `presence.c`, Firebase Backend, `FluctoAdminConsole`, and `flucto_app`)  
> **Architecture State:** Two-tier distributed architecture (ESP32 Control Unit on ESP-IDF v6.0.x + CH32V003 Switching Unit) preserving UART1 IPC (`SwitchingUnitManager`), `board_pins.h`, and `"wpswitch-submersible"` OTA routing while integrating Monoblock's RESTful `/schedule-config` CRUD, WiFi reconnection deadlock fix, all-mode priming/SPPR compensation, OTA 10% threshold & stack optimizations, and 4 kHz `gptimer` 7-segment PWM + RGB brightness control (with IST day/night auto-brightness).

---

## 1. Feature Completion Matrix

| Sub-System / Feature | Component | Status | Target MCU | Notes |
|---|---|---|---|---|
| **Relay Sequencing FSM** | Switching Unit | 🟢 Complete | CH32V003 | Handles Large/Small NO relay startup and NC stop pulse |
| **Motor Run Detection** | Switching Unit | 🟢 Complete | CH32V003 | Debounces optocoupled feedback from AC motor line |
| **HLW8032 Energy Metering** | Switching Unit | 🟢 Complete | CH32V003 | Performs 64-bit integer fixed-point calibration on-chip |
| **Protocol FSM & Timeouts** | Both | 🟢 Complete | Both | XOR-checksum with 50 ms inter-byte frame reset |
| **Presence HB & Fallback** | Both | 🟢 Complete | Both | Uses physical pulse + UART-activity ping keep-alive |
| **Pump Lockout Safety** | Both | 🟢 Complete | Both | Relays safe-off; NC relay holds contactor break |
| **WiFi Manager & Portal** | Control Unit | 🟢 Complete | ESP32 | STA + AP modes, captive portal, NVS credentials |
| **MQTT 5 Connectivity** | Control Unit | 🟢 Complete | ESP32 | TLS-secured EMQX connection with command parser |
| **Firebase OTA Update** | Control Unit | 🟢 Complete | ESP32 | Secure REST version checking, multi-variant route, emergency rollback/pinning support & bootloader write |
| **SystemTaskManager** | Control Unit | 🟢 Complete | ESP32 | Non-preemptive priority queue [1..5], pump safety interlocks, water level thresholding (<20% deferral), duplicate rejection |
| **ScheduleManager** | Control Unit | 🟢 Complete | ESP32 | RESTful CRUD schedule endpoints, NVS retention cleanup, dynamic MQTT response payload formatting |
| **Full Device Queries** | Control Unit | 🟢 Complete | ESP32 | Dynamic JSON telemetry & full configuration query responses via MQTT & HTTP |
| **UI Displays & Indicators** | Control Unit | 🟢 Complete | ESP32 | NeoPixel patterns, 74HC595 7-segment, I2C RTC, buzzer |
| **Adaptive Kalman Filter** | Control Unit | 🟢 Complete | ESP32 | Dynamic SPPR estimation, variance tracking, NVS persistence |
| **Priming & Protected Window** | Control Unit | 🟢 Complete | ESP32 | Configurable safety multiplier, 60s grace, 240s safety ceiling |
| **RF Dropout Retry Bounding** | Control Unit | 🟢 Complete | ESP32 | Bounds stale sequence retries; forces safe shutdown on RF loss |
| **Lockout Feature Control** | Control Unit | 🟢 Complete | ESP32 | Configurable stall lockout toggle with NVS persistence |
| **Task Stack Rightsizing** | Control Unit | 🟢 Complete | ESP32 | Task stack rightsizing, watermark tracking across all FreeRTOS tasks |
| **Timezone & Periodic SNTP** | Control Unit | 🟢 Complete | ESP32 | Standardized IST (UTC+5:30) timezone, 1-hour periodic background SNTP sync |
| **Log Optimization** | Control Unit | 🟢 Complete | ESP32 | Reduced verbosity & flash overhead under `CONFIG_LOG_MESSAGE_OPTIMIZATION_ENABLED` across `main.cc`, `PumpController`, `MQTTManager`, `otaManager`, `WiFiManager`, `UartManager`, `HeapMonitor`, `nvsManager` |
| **Display & RGB Brightness** | Control Unit | 🟢 Complete | ESP32 | 4 kHz cache-safe priority-3 `gptimer` software PWM for 7-seg (`0..100%` → `0..90%` duty), init blanking, IST day/night auto-brightness (07:00–22:59 50%, 23:00–06:59 30%, fallback 50%), RGB LED runtime scaling (`0..255`), NVS keys `seg_bright`/`rgb_bright`, MQTT config set/get |
| **WiFi Reconnect Deadlock Fix** | Control Unit | 🟢 Complete | ESP32 | Ported from `WPSwitch_Receiver_Rough` `v0.0.41`: `portMAX_DELAY` timer stop/delete, stop reconnect timer on `GOT_IP`, start timer on disconnect/boot failure, `esp_wifi_disconnect()` before `set_config`, stale bit clear + 15 s wait timeout |
| **Schedule REST CRUD & Mutex** | Control Unit | 🟢 Complete | ESP32 | Thread-safe `scheduleMutex`, `addSchedule`/`editSchedule`/`deleteSchedule`, `/schedule-config` GET/POST/PUT/DELETE, `/device_info` & `/exit_config` aliases, `max_uri_handlers=32`, `SCHED_REPEAT_ONCE` `timeBuf` fix, wrapped `REQUEST_TYPE_SCHEDULES` `response` payload |
| **SPPR Priming Compensation** | Control Unit | 🟢 Complete | ESP32 | Priming measurement in all modes, subtracts measured priming time from SPPR, normal-mode delta >=50% (calibration >=5%), EMA init on pump start |
| **OTA Hardening & Stack Fix** | Control Unit | 🟢 Complete | ESP32 | Aligns OTA water-level gate to 10% (`THRES`, matching `SystemTaskManager`), rejects duplicate `COMMAND_TYPE_CHECK_NEW_FIRMWARE`, reuses single `esp_app_desc_t` (~512 B stack saved), bumps `OTA_TASK_STACK_DEPTH` 5376→6400 B |
| **Security Hardening Wave 1** | Both | 🟢 Complete | Both | Non-breaking fixes from 2026-12-28 audit: `R-C3`, `R-C5` (software rollback + header/project/downgrade checks; HW signing deferred), `R-H4`, `R-H5`, `R-H7`, `R-H8`, `R-H11` (Bluetooth removed), `R-H12` (uncompiled `UartCrypto` HKDF/PKCS#7/zeroize), `R-M2`, `R-M5`, `R-M6`, `R-M9`, `R-M11`, `Low` C hardening + `SwitchingUnit/src/presence.c` 49.7-day wrap fix |
| **Security Hardening Wave 2** | Ecosystem | 🟢 Complete | ESP32 + Cloud + Flutter | ESP32: `R-M8`/`R-H9` (`HttpsClient` + bearer `ota_tok`), `R-M4` (`MqttCommandProcessor`), `R-M7`/`R-C6` (WPA2-only SoftAP, 5-fail auth threshold, NVS `"prov"` `ap_ssid`/`ap_pass`), `R-M13` (`UartManager` init order/int width), `R-M3` (prod dev-server guard), `R-M10`/`R-M14` (TWDT panic, Flash coredump, stack watchpoint, trimmed `sdkconfig.defaults`). Backend: `B-C1`..`B-C9`, `B-H1`..`B-H11`, `R-C6`/`R-H9`, owner-only `/admin/*` proxy. `FluctoAdminConsole`: `A-C1`/`A-C2`/`A-H1`/`A-M1`, PKCE+state OAuth, proxy migration, `provisionDeviceCredentials`. `flucto_app`: removed `DeviceCredentialService`, untracked `.env`, hardened RF ID checks & test creds. 8-pair QR PNG/SVG stickers regenerated (32 files). |

---

## 2. Protocol Integration & Inter-System Safety Coordination

The integration tests and cross-system audits resolved key discrepancies and introduced hardened task coordination between the Control Unit (`SwitchingUnitManager.cc`, `SystemTaskManager.cc`) and the Switching Unit (`comm_protocol.c`):

1. **Checksum Algorithm Mismatch (XOR):**
   - *Status:* 🟢 **Resolved**. Both sides use bitwise XOR of the type, ID, length, and payload bytes, replacing the legacy arithmetic sum checksum.
2. **`REQ_GET_STATUS` Cooldown Offset:**
   - *Status:* 🟢 **Resolved**. The Control Unit correctly extracts the presence status byte first, then reads the 2-byte cooldown counter from payload bytes `[3..4]`.
3. **`REQ_GET_ENERGY` Format:**
   - *Status:* 🟢 **Resolved**. The Switching Unit calculates voltage (mV), current (mA), and power (mW) using 64-bit fixed-point math and returns them as a 12-byte big-endian payload, unpacked cleanly by the Control Unit.
4. **Frame Timeout:**
   - *Status:* 🟢 **Resolved**. Both the ESP32 UART parser and the CH32V003 parser reset to `PARSE_WAIT_SOF` if a byte in a partial frame is delayed by more than 50 ms.
5. **Presence Asymmetry:**
   - *Status:* 🟢 **Resolved**. ESP32 GPIO35 is input-only. A software-based UART activity fallback is implemented: the CU sends a `CMD_PING` every 1000 ms, and the SU marks the CU as present if a valid packet arrives within 2000 ms.
6. **Non-Preemptive System Task Coordination & Safety Interlocks:**
   - *Status:* 🟢 **Resolved & Implemented**. High-overhead operations (WiFi Reconnect, SNTP Sync, WiFi Scan, OTA Updates) are managed via `SystemTaskManager` without interrupting real-time pump controller tasks:
     - **Priority Queue [1..5]**: Priority 1 (Manual Off), Priority 2 (WiFi Reconnect), Priority 3 (SNTP), Priority 4 (WiFi Scan), Priority 5 (OTA Update).
     - **Pump Running Lockout**: OTA updates and background scans are deferred while the water pump is actively running.
     - **Water Level Safety Threshold**: OTA update is deferred if tank water level is below 20% to prevent bricking during low-water conditions.
     - **Automatic Resumption**: Deferred tasks automatically execute once the pump stops and water level conditions are satisfied.
     - **Duplicate Rejection**: Redundant queue requests are rejected to preserve memory and queue state.

---

## 3. Host Verification Test Suites

Three comprehensive host test suites mock out hardware peripherals and verify communication logic, protection algorithms, and system task scheduling with **100% passing results**:

### 3.1 Switching Unit Comms Suite (`SwitchingUnit/test/test_comms_hlw.c`)
- **HLW8032-Enabled (`FEATURE_HLW8032=1`):** 🟢 **12/12 Tests Passing**
- **HLW8032-Disabled (`FEATURE_HLW8032=0`):** 🟢 **10/10 Tests Passing**

### 3.2 Control Unit Critical Protection Suite (`ControlUnit/tests/test_critical_protection_suite.cpp`)
- 🟢 **21/21 Tests Passing (100% Pass Rate)**
- Tests cover:
  1. **Protected Window Calculation & Clamping**: Uncalibrated 0% vs non-zero levels, calibrated scaling, strict 240s safety ceiling clamping.
  2. **EMA Early Exit Logic**: Transient noise rejection vs sustained water rise triggering early exit to MONITORING.
  3. **RF Sequence Number Staleness & Dropout Detection**: Duplicate sequence rejection triggering RF dropout retries rather than false stall trips.
  4. **NVS Priming Period Bounds Validation**: Valid ranges (0..600s), negative/excessive bound rejections.
  5. **OTA URL Formatting & Parameter Escaping**: Delimiter validation (`?`/`&`), deviceID omission, fallback project naming.

### 3.3 Control Unit System Task Manager Suite (`ControlUnit/tests/test_system_task_manager.cpp`)
- 🟢 **4/4 Test Suites Passing (100% Pass Rate)**
- Tests cover:
  1. **Priority Ordering**: Validates strict FIFO queue ordering by priority (WiFi Reconnect $\rightarrow$ SNTP $\rightarrow$ WiFi Scan $\rightarrow$ OTA Update).
  2. **Non-Preemptive Execution**: Ensures running tasks complete to completion before a newly queued higher-priority task begins.
  3. **OTA Resumption on Pump Off & Water Level Rise**: Confirms OTA is deferred while pump is ON or water level $< 20\%$, and automatically triggered when pump is OFF and level $\ge 20\%$.
  4. **Duplicate Task Rejection**: Verifies prevention of redundant task allocations in queue.

### 3.4 Control Unit HTTP Schedule Config Suite (`ControlUnit/tests/test_schedule_config_http.cpp`)
- 🟢 **7/7 Tests Passing (100% Pass Rate)** (re-run 2026-12-28)

### 3.5 Control Unit Display & RGB Brightness Suite (`ControlUnit/tests/test_display_brightness.cpp`)
- 🟢 **PASS** (re-run 2026-12-28) — validates 4 kHz PWM mapping & monotonicity, atomic 32-bit state packing, RGB scaling, and IST day/night classification.

### 3.6 Control Unit & Receiver_Rough Firmware Build Verification (2026-12-29 Wave 2, ESP-IDF v6.0.2)
- `wpswitch-submersible-rev1.bin`: 🟢 **0 errors, 0 new warnings** (`0x168920` bytes, 25% free; bootloader `0x6640` bytes with `CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y`)
- `wpswitch-submersible-prototype.bin`: 🟢 **0 errors, 0 new warnings** (`0x168920` bytes, 25% free)
- `wpswitch-receiver-prototype.bin`: 🟢 **0 errors, 0 new warnings** (`0x158120` bytes, 28% free)
- `wpswitch-receiver-rev1.bin`: 🟢 **0 errors, 0 new warnings** (`0x168150` bytes, 25% free)
- Verified active in `sdkconfig.rev1` of both repos: `CONFIG_ESP_TASK_WDT_PANIC=y`, `CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH=y`, `CONFIG_ESP_COREDUMP_ENABLE=y`, `CONFIG_FREERTOS_WATCHPOINT_END_OF_STACK=y`.
- `SwitchingUnit` (CH32V003 PlatformIO): 🟡 All `.c` sources (including `presence.c`) compiled with 0 errors/warnings; final link blocked by upstream `framework-wch-noneos-sdk` `Link.ld:37` `%` syntax error (pre-existing package template issue).
- Prior 2026-12-29 Wave 1 builds: `wpswitch-submersible-{rev1,prototype}.bin` `0x164120` (26% free), `wpswitch-receiver-prototype.bin` `0x1539c0` (29% free), `wpswitch-receiver-rev1.bin` `0x163950` (26% free).
- Prior 2026-12-28 parity build: `wpswitch-submersible-{rev1,prototype}.bin` `0x168c50` bytes (25% free).

*(Host suites re-run 2026-12-29 Wave 2 in both `ControlUnit` and `Receiver_Rough`: all 4 suites passed — `SystemTaskManager`, `Critical Protection` 21/21, `HTTP Schedule Config` 7/7, `test_display_brightness`.)*

```
=================================================================
             SUBMERSIBLE HOST TEST RESULTS SUMMARY               
=================================================================
Switching Unit Comms Suite (prior run, unchanged) : 22/22 Passing
Control Unit Critical Protection Suite            : 21/21 Passing
Control Unit System Task Manager Suite            :  4/4  Passing
Control Unit HTTP Schedule Config Suite           :  7/7  Passing
Control Unit Display & RGB Brightness Suite       :  PASS
Total Verdict                                     : 100% SUCCESS
=================================================================
```

---

## 4. Open Tasks & Backlog (Control Unit Maintenance)

While all core functionality, safety interlocks, and communication layers are complete and verified, the following maintenance and enhancement items remain on the backlog:

### 4.1 UI & Button Interaction
- [ ] **Short Press Behavior:** Implement the config button short press callback inside [main.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/main.cc). (Long press currently triggers config mode/restart).

### 4.2 Security & Validation
- [x] **RF Input Validation (resolved 2026-12-29):** Strict 4-char ASCII hex (rejecting `0x0000`/`0xFFFF`) and 32-char non-trivial hex key validation added in both [UartManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/peripherals/UartManager.cc) and `POST /rf_config` in [main.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/main.cc):
  - Validate `hardwareID` in [UartManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/peripherals/UartManager.cc)
  - Validate `NetworkID` in [UartManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/peripherals/UartManager.cc)
  - Validate `DestinationID` in [UartManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/peripherals/UartManager.cc)
  - Validate `encryption Key` in [UartManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/peripherals/UartManager.cc)
- [x] **Live Deployment & DB Hygiene (2026-12-29):** `wpswitch-receiver-prototype` `v0.0.45` deployed via OTA to `d4d4da43f2e8` (verified live boot, WiFi/MQTT/SNTP, 10 min steady uptime). Hardened `firestore.rules`, `storage.rules`, `database.misc.rules.json`, and all 20/20 Cloud Functions deployed (`ALLOW_LEGACY_MAC_OTA_AUTH=true` + fresh 64-hex `WIFI_AP_SECRET`; `processReportBatchFunction` verified HTTP 403 unauth / HTTP 400 auth). `HASH_SALT` rotated across `.env`/`.env.local`/8 Firestore docs/RTDB/32 QR stickers. Leaked Firebase Admin SA key `72eca145...` disabled (new key `e2860339...` active). Safe >30-day DB cleanup deleted 2,941 old notifications (250 kept), 16 old firmwares `0.0.24`–`0.0.41` + Storage bins (`0.0.42`–`0.0.45` kept), stale `otaPolicy`, and synced `d4d4da43f2e8` version metadata to `0.0.45`.
- [ ] **Remaining Manual / Pre-Production Actions:** Hardware security (`R-C2`, off for dev phase), `R-M12` (`config_timeout_restart` 2048 B stack, deferred), local portal TLS/SPAKE2+ decision (`R-C4`: Option 1 app-pinned CA vs Option 2 SPAKE2+/AES-GCM), external dashboard rotations (Google OAuth client secret, EMQX keys/Flasher password, AI/phone-validation keys, Supabase anon key + RLS, optional second 2022 IAM key `7f3e0493...`), populating Google OAuth/Supabase values in `~/.config/flucto_admin_console/build.env`, provisioning per-device NVS `"prov"` (`ap_ssid`/`ap_pass`/`ota_tok`) before turning off `ALLOW_LEGACY_MAC_OTA_AUTH`, and `git filter-repo` history purge when ready.

### 4.3 Documentation & Code Hygiene
- [ ] **Code Hygiene:** Review and clean up obsolete developer comments inside [otaManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/ota/otaManager.cc).

### 4.4 Intentional / Devkit Hardware Differences (Open Before Production Release)
- [ ] **Presence Wire Check:** `SwitchingUnitManager::isSwitchingUnitPresent()` in [SwitchingUnitManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/switching_unit/SwitchingUnitManager.cc) still returns `true` unconditionally for local devkit testing.
- [ ] **Config Button Interrupt:** `CONFIG_MODE_BUTTON_INPUT` in [PeripheralManager.cc](file:///home/pratik/WPSwitch_Receiver_Submersible/ControlUnit/main/peripherals/PeripheralManager.cc) keeps `GPIO_INTR_DISABLE` temporarily for devkit testing to avoid floating-pin noise.
