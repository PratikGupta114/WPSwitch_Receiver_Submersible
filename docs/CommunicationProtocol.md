# Inter-Unit Communication Protocol & Standards

This document specifies the communication protocol, physical interfacing, framing, messaging, and error/disconnection behaviors between the **Control Unit (CU)** (ESP32) and the **Switching Unit (SU)** (CH32V003) in the WPSwitch Receiver Submersible system.

---

## 1. System Topology & Interfacing

The system utilizes a two-tier distributed controller architecture. The Control Unit serves as the high-level supervisor, cloud interface, and state decision maker. The Switching Unit acts as the deterministic, safety-critical actuator.

```mermaid
graph LR
    subgraph Control Unit (ESP32)
        CU_UART[UART1: IO26 TX / IO25 RX]
        CU_PRES[Presence Pin: IO35 Input]
    end

    subgraph Switching Unit (CH32V003)
        SU_UART[USART1: PD5 TX / PD6 RX]
        SU_PRES[Presence Pin: PC3 Open-Drain]
    end

    CU_UART <-->|115200 8N1 Serial Line| SU_UART
    SU_PRES --->|Heartbeat Pulses 2ms/100ms| CU_PRES
```

### 1.1 Physical Layer Parameters
* **Baud Rate:** 115200 bps
* **Data Bits:** 8
* **Parity:** None
* **Stop Bits:** 1
* **Flow Control:** None (No RTS/CTS)
* **Logic Level:** 3.3V TTL

### 1.2 Inter-Unit Wiring Map

| Control Unit (ESP32) | Switching Unit (CH32V003) | Signal Name | Description |
|---|---|---|---|
| **IO26** | **PD6** | `CU_TX_SU_RX` | Serial commands from CU to SU |
| **IO25** | **PD5** | `SU_TX_CU_RX` | Serial responses/events from SU to CU |
| **IO35** (Input-Only) | **PC3** (Open-Drain) | `PRESENCE` | Physical presence pulse line (10kΩ external pull-up) |
| **GND** | **VSS** (Pin 14) | `GND` | Common ground reference |

---

## 2. Frame Structure & Serialization

To minimize parsing overhead and ensure transmission integrity over noisy lines, all serial communication uses a compact binary packet frame with a Start-of-Frame (SOF) delimiter, payload length metadata, and a bitwise XOR checksum.

### 2.1 Packet Format

A complete frame consists of a minimum of 5 bytes and a maximum of 21 bytes:

```
┌──────┬──────┬─────┬─────┬─────────────────┬──────────┐
│ SOF  │ Type │ ID  │ Len │ Payload (Bytes) │ Checksum │
│ 0xAA │ 1 B  │ 1 B │ 1 B │   0..16 Bytes   │   1 B    │
└──────┴──────┴─────┴─────┴─────────────────┴──────────┘
```

1. **SOF (Start of Frame) — `0xAA` (1 byte):** Constant synchronization byte.
2. **Type (1 byte):** Indicates the transaction category:
   * `0x01` — **Command:** Action request sent by the CU.
   * `0x02` — **Response:** Direct reply sent by the SU to a Command or Request.
   * `0x03` — **Event:** Unsolicited message sent by the SU to report state transitions.
   * `0x04` — **Request:** Query sent by the CU seeking telemetry/metadata.
3. **ID (1 byte):** The action or parameter identifier (e.g. `CMD_PUMP_ON` = `0x01`).
4. **Len (1 byte):** The exact number of bytes in the payload ($0 \le \text{Len} \le 16$).
5. **Payload (0 to 16 bytes):** Message parameters.
6. **Checksum (1 byte):** Calculated as the bitwise XOR of the `Type`, `ID`, `Len`, and all `Payload` bytes.
   $$\text{Checksum} = \text{Type} \oplus \text{ID} \oplus \text{Len} \oplus \text{Payload}[0] \oplus \dots \oplus \text{Payload}[N-1]$$
   *(Note: The SOF byte is excluded from the checksum calculation.)*

### 2.2 Parser FSM and Timeouts

Both the ESP32 and CH32V003 implement a 6-state parser Finite State Machine (FSM):

```mermaid
stateDiagram-v2
    [*] --> PARSE_WAIT_SOF
    PARSE_WAIT_SOF --> PARSE_WAIT_TYPE : Read 0xAA
    PARSE_WAIT_TYPE --> PARSE_WAIT_ID : Save Type & Init Checksum
    PARSE_WAIT_ID --> PARSE_WAIT_LEN : Save ID & XOR Checksum
    PARSE_WAIT_LEN --> PARSE_RECV_PAYLOAD : Len > 0 & XOR Checksum
    PARSE_WAIT_LEN --> PARSE_WAIT_CHECKSUM : Len == 0
    PARSE_RECV_PAYLOAD --> PARSE_WAIT_CHECKSUM : Payload Complete
    PARSE_WAIT_CHECKSUM --> PARSE_WAIT_SOF : Checksum Match (Process Frame)
    PARSE_WAIT_CHECKSUM --> PARSE_WAIT_SOF : Checksum Mismatch (Discard)

    note right of PARSE_WAIT_TYPE
      Parser resets to PARSE_WAIT_SOF
      if inter-byte timeout > 50 ms
    end
```

* **Inter-Byte Timeout:** If the parser is in any state other than `PARSE_WAIT_SOF` and does not receive the next byte of the frame within **50 milliseconds**, it resets the parsing state to `PARSE_WAIT_SOF` and discards the partial frame. This prevents the parser from locking up due to line noise or transient microcontroller resets.

---

## 3. Message Catalog

### 3.1 Commands & Requests (Control Unit → Switching Unit)

| Name | ID | Type | Payload (CU → SU) | Description |
|---|---|---|---|---|
| `CMD_PUMP_ON` | `0x01` | Command | None | Requests the SU to start the pump relay sequence. |
| `CMD_PUMP_OFF` | `0x02` | Command | None | Requests the SU to stop the pump. |
| `REQ_GET_STATUS` | `0x03` | Request | None | Queries current relay, motor, and presence states. |
| `REQ_GET_ENERGY` | `0x04` | Request | None | Queries calibrated voltage, current, and active power. |
| `CMD_PING` | `0x05` | Command | None | Heartbeat ping to keep CU marked present on the SU. |
| `REQ_GET_VERSION` | `0x06` | Request | None | Queries SU firmware version. |
| `CMD_PUMP_LOCK` | `0x07` | Command | None | Safes the pump into locked state (opens contactor series NC break). |
| `CMD_PUMP_UNLOCK` | `0x08` | Command | None | Restores the pump to idle/unlocked state. |

### 3.2 Responses (Switching Unit → Control Unit)

Responses are returned synchronously to Commands and Requests. The first byte of the response payload is always a **Response Status Code**.

#### Response Status Codes
* `RESP_OK` (`0x00`) — Success.
* `RESP_ERR_COOLDOWN` (`0x01`) — Pump start rejected; cooldown timer is active.
* `RESP_ERR_ALREADY_ON` (`0x02`) — Pump is already running.
* `RESP_ERR_ALREADY_OFF` (`0x03`) — Pump/lock is already off/unlocked.
* `RESP_ERR_FAULT` (`0x04`) — General hardware or logic fault on SU.
* `RESP_ERR_UNKNOWN_CMD` (`0x05`) — Command ID not recognized.
* `RESP_ERR_NOT_AVAILABLE` (`0x06`) — Data is not ready (e.g. energy metering initializing).
* `RESP_ERR_LOCKED` (`0x07`) — Command rejected; pump state machine is currently locked.

#### Response Formats

* **Standard Status Response (for commands `CMD_PUMP_ON`, `CMD_PUMP_OFF`, `CMD_PING`, `CMD_PUMP_LOCK`, `CMD_PUMP_UNLOCK`):**
  * **Len:** 1 to 3 bytes
  * **Payload:** `[status_code]` or `[RESP_ERR_COOLDOWN, cd_hi, cd_lo]` (remaining cooldown seconds).
* **Status Query Response (for `REQ_GET_STATUS`):**
  * **Len:** 5 bytes
  * **Payload:** `[relay_state, motor_running, cu_present, cd_hi, cd_lo]`
    * `relay_state`: `0` = Idle, `1` = Starting, `2` = Running, `3` = Stopping, `4` = Cooldown, `5` = Locked.
    * `motor_running`: `0` = Off, `1` = Running (optocoupler feedback).
    * `cu_present`: `0` = CU Absent, `1` = CU Present.
    * `cd_hi` / `cd_lo`: Remaining cooldown seconds as a 16-bit unsigned integer (big-endian).
* **Energy Query Response (for `REQ_GET_ENERGY`):**
  * **Len:** 12 bytes (or 1 byte if not available)
  * **Payload:** `[v_mv(4BE), i_ma(4BE), p_mw(4BE)]`
    * 32-bit big-endian voltage in millivolts (mV).
    * 32-bit big-endian current in milliamperes (mA).
    * 32-bit big-endian active power in milliwatts (mW).
    * *If energy data is not yet calibrated/ready, returns a 1-byte response: `[RESP_ERR_NOT_AVAILABLE]`.*
* **Version Response (for `REQ_GET_VERSION`):**
  * **Len:** 3 bytes
  * **Payload:** `[major, minor, patch]` (e.g. `[0, 1, 0]` for v0.1.0).

### 3.3 Events (Unsolicited, Switching Unit → Control Unit)

Events are broadcast by the SU as state changes occur, allowing the CU's status indicators and state tracking to react immediately.

| Event Name | ID | Payload Format | Description |
|---|---|---|---|
| `EVT_PUMP_STARTED` | `0x01` | `[source]` | Pump motor started. `source`: `0` = command, `1` = manual switch, `2` = external/fault start. |
| `EVT_PUMP_STOPPED` | `0x02` | `[source]` | Pump motor stopped. `source`: `0` = command, `1` = manual red button, `2` = external fault stop. |
| `EVT_HIGH_ENERGY` | `0x03` | None | Over-power event detected by SU (not currently active). |
| `EVT_COOLDOWN_STARTED` | `0x04` | `[cd_hi, cd_lo]` | Cooldown timer initiated. Contains 16-bit remaining seconds (big-endian). |
| `EVT_COOLDOWN_ENDED` | `0x05` | None | Cooldown timer expired; pump is now allowed to restart. |
| `EVT_FAULT` | `0x06` | None | General error/fault detected by SU. |
| `EVT_PRESENCE_CHANGE` | `0x07` | `[1=CU present, 0=absent]` | Fires when CU connectivity changes. |

---

## 4. Presence & Heartbeat Signaling

To preserve safety and robustness, the CU and SU constantly monitor the presence of one another. The architecture incorporates a physical line signaling mechanism with an automatic software UART fallback.

### 4.1 Physical Heartbeat Wire
* **Hardware implementation:** An open-drain wire connecting Switching Unit pin **PC3** and Control Unit pin **IO35** with a 10 kΩ pull-up.
* **SU Pulse Generation:** The SU pulses PC3 LOW for **2 milliseconds** every **100 milliseconds** to report its presence.
* **CU Reception:** The CU configures IO35 as an input with falling-edge interrupts. When the interrupt fires, `presenceIsrHandler` saves `_lastPulseTimeUs` using `esp_timer_get_time()`.
* **Hardware Asymmetry Constraint:** The ESP32's IO35 is **input-only**; it lacks output drive capability. Therefore, the CU cannot pulse the wire back to the SU. The SU will never see physical pulses from the CU.

### 4.2 Software UART-Based Fallback
Due to the input-only constraint on ESP32 IO35, the SU uses a software-based presence fallback:

1. **CU Keep-Alive:** The CU runs a FreeRTOS keep-alive timer that sends a `CMD_PING` packet over UART every **1000 milliseconds** (using `sendFrame`, which is non-blocking to avoid blocking the FreeRTOS timer daemon task).
2. **SU Detection:** Every time the SU successfully parses a valid, checksum-verified UART packet (any packet, including `CMD_PING` or status queries) from the CU, it updates a `last_cu_uart_ms` timestamp.
3. **Combined Presence Assessment on SU:**
   The SU evaluates CU presence during its tick loop:
   $$\text{CU Present} = \left( (\text{millis}() - \text{last\_cu\_uart\_ms}) < 2000\text{ ms} \right) \lor \left( (\text{now} - \text{last\_cu\_seen\_ms}) < 500\text{ ms} \right)$$
   Since the physical pulse from the CU is always absent, the UART fallback window of **2000 milliseconds** serves as the operational detector.

---

## 5. Physical Disconnection Behavior

If the inter-unit serial connection or presence wire is physically broken, or if one of the microcontrollers crashes or hangs, the two units transition into separate safe operation states.

### 5.1 Switching Unit (CH32V003) Disconnection Behavior

If no valid UART packets are received from the CU for **2000 ms**, the SU declares the Control Unit absent (`cu_present = 0`).

```mermaid
flowchart TD
    Start([Superloop running]) --> CheckPresence[Evaluate presence_tick]
    CheckPresence --> IsCUPresent{CU Present?}
    
    IsCUPresent -->|Yes| NormalState[Maintain Normal Operation]
    IsCUPresent -->|No: Timeout > 2000ms| AbsentState[cu_present = 0, broadcast EVT_PRESENCE_CHANGE]
    
    AbsentState --> ActionSelection{What was the SU doing?}
    ActionSelection -->|Idle / Cooldown / Locked| MaintainState[Maintain state. Reject any commands.]
    ActionSelection -->|Running / Starting| KeepPumpRunning[Keep pump running. Do NOT turn off.]
    
    KeepPumpRunning --> LocalSafeguards[Run Local Protection Loop]
    LocalSafeguards --> MonitorOpto{Monitor Motor Detect PD4}
    
    MonitorOpto -->|Motor running normally| KeepPumpRunning
    MonitorOpto -->|Motor stops externally/overload| AutoStop[Force stop. Transition to COOLDOWN 170s. Broadcast EVT_PUMP_STOPPED with EVT_SRC_FAULT.]
```

1. **State Preservation (Anti-Shutdown design):**
   The SU **does not automatically stop the pump or lock the relays** upon losing connection with the CU. If the pump was running (`RUNNING`), it will continue to run. If it was idle (`IDLE` or `COOLDOWN`), it will remain idle.
   * **Design Rationale:** Shutting off the motor automatically due to a serial line disconnection during a critical run could cause immediate water system pressure drops or disrupt critical operations.
2. **Local Safety Interlocks Remain Active:**
   Even when disconnected, the SU's hardware-protection superloop runs with absolute determinism:
   * **Stall / External Stop Detection:** The SU continuously monitors the optoisolator feedback pin `PD4` (AC motor run detection). If the motor stops running (due to thermal overload trip, fuse break, or a user pressing the physical **Red stop button** on the starter box), the SU detects this within 30 ms (debounced), immediately de-energizes the NO relays, pulses the NC break relay for 500 ms, transitions to the **170-second Cooldown** state, and fires `EVT_PUMP_STOPPED` with `EVT_SRC_FAULT`.
   * **Cooldown Enforcement:** The SU strictly blocks any restart commands or attempts until the 170-second cooldown timer expires.
3. **Command Rejection:** The SU remains waiting for UART frames, but since the connection is broken, it will receive no frames. If frames do arrive corrupted, they are rejected by the checksum/SOF checks.

### 5.2 Control Unit (ESP32) Disconnection Behavior

If the serial connection to the SU is broken, the Control Unit's `SwitchingUnitManager` and `PumpController` experience the following:

1. **Transaction Timeouts:**
   Any blocking command or query (e.g. `sendPumpOn`, `sendPumpOff`, `lockPump`, `unlockPump`, `queryStatus`) blocks the caller task while waiting for a response on the binary semaphore `_transactionSemaphore`. After the timeout expires (500 ms for ping, 1000 ms for others), the method returns `ESP_ERR_TIMEOUT` (`0x107`).
2. **Alert Logging:**
   The `PumpController` and `SwitchingUnitManager` write failure logs to the console:
   * `Failed to turn on water pump: 0x107`
   * `sendPumpOff failed: 0x107`
   * `queryStatus: Transaction failed: 0x107`
3. **Loss of Automated Gating & Controls (Operational Risk):**
   The CU **does not transition to a local system-wide lock state**. Its internal software state machine remains active, but because all serial transactions timeout:
   * **No Automated Gating:** The CU cannot start the pump (when water levels are low) or stop the pump (when the reservoir is full).
   * **Failure to Stop:** If the pump was running when the serial connection broke, the CU will fail to actuate the relays to stop the pump. **The pump will continue running indefinitely** until the SU detects a local motor fault or the user manually presses the physical Red button on the starter box.
4. **Local Devkit Fallback Bypass:**
   In the current firmware implementation, `isSwitchingUnitPresent()` is hardcoded to return `true` to facilitate local devkit development without a physical presence connection. If it were modified to check the physical pulse window:
   ```cpp
   bool SwitchingUnitManager::isSwitchingUnitPresent() const {
       int64_t now = esp_timer_get_time();
       return (now - _lastPulseTimeUs) < 500000; // 500 ms window
   }
   ```
   A physical presence wire break would immediately cause `isSwitchingUnitPresent()` to return `false`, resulting in transactions being aborted immediately with `ESP_ERR_INVALID_STATE` (0x103) instead of waiting for a 1000 ms UART timeout.
