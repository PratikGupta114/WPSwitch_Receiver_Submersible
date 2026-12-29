#include "PeripheralManager.h"
#include "../switching_unit/SwitchingUnitManager.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "freertos/timers.h"
#include "driver/gptimer.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"
#include "esp_cpu.h"

#define TAG "PeripheralManager.cpp"

static QueueHandle_t gpioEventMessageQueue;
static SemaphoreHandle_t peripheralInitializationMutex;
static portMUX_TYPE s_displayStateMux = portMUX_INITIALIZER_UNLOCKED;
static DRAM_ATTR volatile uint32_t s_displayState =
    packDisplayState(0, 0, displayBrightnessToOnTicks(DISPLAY_DEFAULT_BRIGHTNESS_PERCENT));
static gptimer_handle_t s_displayPwmTimer = NULL;
static DRAM_ATTR uint64_t s_cycleStartAlarm = 0;
static DRAM_ATTR bool s_displayPhaseIsOff = false;
static DRAM_ATTR bool s_displayBlanked = false;

static inline void IRAM_ATTR displayPwmHalfClockDelay()
{
    // Exact 200 ns half-period (~2.5 MHz shift clock) for clean edges
    // across the cable and 3.3V -> 5V 74HC595A input threshold.
    const uint32_t start = esp_cpu_get_cycle_count();
    const uint32_t delayCycles = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ / 5U;
    while (static_cast<uint32_t>(esp_cpu_get_cycle_count() - start) < delayCycles)
    {
        __asm__ volatile("nop");
    }
}

static inline void IRAM_ATTR displayPwmShiftByte(uint8_t val)
{
    for (uint8_t i = 0; i < 8; ++i)
    {
        gpio_ll_set_level(&GPIO, DATA_PIN, (val >> i) & 0x01U);
        displayPwmHalfClockDelay();
        gpio_ll_set_level(&GPIO, CLOCK_PIN, 1);
        displayPwmHalfClockDelay();
        gpio_ll_set_level(&GPIO, CLOCK_PIN, 0);
    }
}

static inline void IRAM_ATTR displayPwmLatchOn(uint8_t leftByte, uint8_t rightByte)
{
    gpio_ll_set_level(&GPIO, LATCH_PIN, 0);
    // Shift right digit first (lands in U16), then left digit (lands in U15), LSBFIRST.
    displayPwmShiftByte(rightByte);
    displayPwmShiftByte(leftByte);
    gpio_ll_set_level(&GPIO, LATCH_PIN, 1);
    displayPwmHalfClockDelay();
    gpio_ll_set_level(&GPIO, LATCH_PIN, 0);
}

static inline void IRAM_ATTR displayPwmLatchOff()
{
    gpio_ll_set_level(&GPIO, LATCH_PIN, 0);
    gpio_ll_set_level(&GPIO, DATA_PIN, 0);
    for (uint8_t i = 0; i < 16; ++i)
    {
        displayPwmHalfClockDelay();
        gpio_ll_set_level(&GPIO, CLOCK_PIN, 1);
        displayPwmHalfClockDelay();
        gpio_ll_set_level(&GPIO, CLOCK_PIN, 0);
    }
    gpio_ll_set_level(&GPIO, LATCH_PIN, 1);
    displayPwmHalfClockDelay();
    gpio_ll_set_level(&GPIO, LATCH_PIN, 0);
}

static bool IRAM_ATTR onDisplayPwmAlarm(
    gptimer_handle_t timer,
    const gptimer_alarm_event_data_t *edata,
    void *user_ctx)
{
    (void)user_ctx;
    uint32_t st = s_displayState;
    uint8_t leftByte = unpackDisplayLeft(st);
    uint8_t rightByte = unpackDisplayRight(st);
    uint16_t onTicks = unpackDisplayOnTicks(st);
    uint64_t nowCount = edata->count_value;
    uint64_t nextAlarm = nowCount + DISPLAY_PWM_IDLE_POLL_TICKS;

    if (onTicks == 0U || (leftByte == 0U && rightByte == 0U))
    {
        if (!s_displayBlanked)
        {
            displayPwmLatchOff();
            s_displayBlanked = true;
        }
        s_displayPhaseIsOff = false;
        s_cycleStartAlarm = nextAlarm;
    }
    else if (!s_displayPhaseIsOff)
    {
        // Start of a new PWM cycle (resync cleanly if delayed by flash erase/write).
        uint64_t cycleBase = nowCount;
        if (s_cycleStartAlarm != 0U &&
            nowCount <= s_cycleStartAlarm + (DISPLAY_PWM_PERIOD_TICKS / 2U))
        {
            cycleBase = s_cycleStartAlarm;
        }
        if (onTicks > DISPLAY_PWM_MAX_DUTY_TICKS)
        {
            onTicks = static_cast<uint16_t>(DISPLAY_PWM_MAX_DUTY_TICKS);
        }

        displayPwmLatchOn(leftByte, rightByte);
        s_displayBlanked = false;

        if (onTicks <= DISPLAY_PWM_SHORT_PULSE_THRESHOLD_TICKS)
        {
            // Hold short ON pulses inside the ISR for accurate low-end dimming.
            uint32_t startCycles = esp_cpu_get_cycle_count();
            uint32_t targetCycles =
                static_cast<uint32_t>(onTicks) * (CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ / 4U);
            const uint32_t offShiftEstCycles = 5U * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
            uint32_t waitCycles =
                (targetCycles > offShiftEstCycles) ? (targetCycles - offShiftEstCycles) : 0U;
            while (static_cast<uint32_t>(esp_cpu_get_cycle_count() - startCycles) < waitCycles)
            {
                NOP();
            }
            displayPwmLatchOff();
            s_displayPhaseIsOff = false;
            s_cycleStartAlarm = cycleBase + DISPLAY_PWM_PERIOD_TICKS;
            nextAlarm = s_cycleStartAlarm;
            if (nextAlarm <= nowCount + 120U)
            {
                nextAlarm = nowCount + 120U;
                s_cycleStartAlarm = nextAlarm;
            }
        }
        else
        {
            s_cycleStartAlarm = cycleBase;
            s_displayPhaseIsOff = true;
            nextAlarm = cycleBase + onTicks;
            if (nextAlarm <= nowCount + 64U)
            {
                nextAlarm = nowCount + 64U;
            }
        }
    }
    else
    {
        // End of ON phase: turn segments off until the next fixed cycle boundary.
        displayPwmLatchOff();
        s_displayPhaseIsOff = false;
        s_cycleStartAlarm += DISPLAY_PWM_PERIOD_TICKS;
        nextAlarm = s_cycleStartAlarm;
        if (nextAlarm <= nowCount + 64U)
        {
            nextAlarm = nowCount + 64U;
            s_cycleStartAlarm = nextAlarm;
        }
    }

    gptimer_alarm_config_t alarmConfig = {};
    alarmConfig.alarm_count = nextAlarm;
    alarmConfig.reload_count = 0;
    alarmConfig.flags.auto_reload_on_alarm = false;
    gptimer_set_alarm_action(timer, &alarmConfig);
    return false;
}

static esp_err_t initDisplayPwmTimer()
{
    if (s_displayPwmTimer != NULL)
    {
        return ESP_OK;
    }

    gptimer_config_t timerConfig = {};
    timerConfig.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    timerConfig.direction = GPTIMER_COUNT_UP;
    timerConfig.resolution_hz = DISPLAY_PWM_TIMER_RES_HZ;
    // Highest safe C-callable priority on ESP32 so level-1 Core 1 ISRs
    // (tick, UART, RMT) cannot stretch low-brightness ON pulses.
    timerConfig.intr_priority = 3;

    esp_err_t err = gptimer_new_timer(&timerConfig, &s_displayPwmTimer);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to create display PWM gptimer: %s", esp_err_to_name(err));
        return err;
    }

    gptimer_event_callbacks_t cbs = {};
    cbs.on_alarm = onDisplayPwmAlarm;
    err = gptimer_register_event_callbacks(s_displayPwmTimer, &cbs, NULL);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to register display PWM callback: %s", esp_err_to_name(err));
        gptimer_del_timer(s_displayPwmTimer);
        s_displayPwmTimer = NULL;
        return err;
    }

    err = gptimer_enable(s_displayPwmTimer);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to enable display PWM gptimer: %s", esp_err_to_name(err));
        gptimer_del_timer(s_displayPwmTimer);
        s_displayPwmTimer = NULL;
        return err;
    }

    gptimer_alarm_config_t alarmConfig = {};
    alarmConfig.alarm_count = DISPLAY_PWM_PERIOD_TICKS;
    alarmConfig.reload_count = 0;
    alarmConfig.flags.auto_reload_on_alarm = false;
    s_cycleStartAlarm = DISPLAY_PWM_PERIOD_TICKS;
    err = gptimer_set_alarm_action(s_displayPwmTimer, &alarmConfig);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set initial display PWM alarm: %s", esp_err_to_name(err));
        gptimer_disable(s_displayPwmTimer);
        gptimer_del_timer(s_displayPwmTimer);
        s_displayPwmTimer = NULL;
        return err;
    }

    err = gptimer_start(s_displayPwmTimer);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start display PWM gptimer: %s", esp_err_to_name(err));
        gptimer_disable(s_displayPwmTimer);
        gptimer_del_timer(s_displayPwmTimer);
        s_displayPwmTimer = NULL;
        return err;
    }

    ESP_LOGI(TAG, "Display PWM started on core %d: freq=%lu Hz, max_duty=90%% (res=%lu Hz)",
             xPortGetCoreID(),
             (unsigned long)(DISPLAY_PWM_TIMER_RES_HZ / DISPLAY_PWM_PERIOD_TICKS),
             (unsigned long)DISPLAY_PWM_TIMER_RES_HZ);
    return ESP_OK;
}

uint8_t left[] = {
    // CDEGFBA
    0b01110111, // 0
    0b01000010, // 1
    0b00111011, // 2
    0b01101011, // 3
    0b01001110, // 4
    0b01101101, // 5
    0b01111101, // 6
    0b01000011, // 7
    0b01111111, // 8
    0b01101111, // 9
};

uint8_t right[] = {
    // AFBCGED
    0b01111011, // 0
    0b00011000, // 1
    0b01010111, // 2
    0b01011101, // 3
    0b00111100, // 4
    0b01101101, // 5
    0b01101111, // 6
    0b01011000, // 7
    0b01111111, // 8
    0b01111101, // 9
};

static void IRAM_ATTR motor_toggle_button_isr_handler(void *arg)
{
    if (gpioEventMessageQueue == NULL) return;
    gpio_num_t gpioNumber = MOTOR_TOGGLE_BUTTON_INPUT_PIN;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(gpioEventMessageQueue, &gpioNumber, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) portYIELD_FROM_ISR();
}

void config_button_timer_callback(TimerHandle_t xTimer)
{
    PeripheralManager *pm = (PeripheralManager *)pvTimerGetTimerID(xTimer);
    pm->configButtonLongPressTriggered = true;
    if (pm->onConfigButtonLongPressedListener != NULL)
    {
        pm->onConfigButtonLongPressedListener();
    }
}

static void IRAM_ATTR config_button_isr_handler(void *arg)
{
    if (gpioEventMessageQueue == NULL) return;
    gpio_num_t gpioNumber = CONFIG_MODE_BUTTON_INPUT;
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(gpioEventMessageQueue, &gpioNumber, &xHigherPriorityTaskWoken);
    if (xHigherPriorityTaskWoken == pdTRUE) portYIELD_FROM_ISR();
}

void delayMicroseconds(uint32_t us)
{
    uint64_t m = (uint64_t)esp_timer_get_time();
    if (us)
    {
        uint64_t e = (m + us);
        if (m > e)
        { // overflow
            while ((uint64_t)esp_timer_get_time() > e)
            {
                NOP();
            }
        }
        while ((uint64_t)esp_timer_get_time() < e)
        {
            NOP();
        }
    }
}

void shiftOut(gpio_num_t dataPin, gpio_num_t clockPin, uint8_t bitOrder, uint8_t val)
{
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        if (bitOrder == LSBFIRST)
        {
            // digitalWrite(dataPin, !!(val & (1 << i)));
            ESP_ERROR_CHECK(gpio_set_level(dataPin, !!(val & (1 << i))));
        }
        else
        {
            ESP_ERROR_CHECK(gpio_set_level(dataPin, !!(val & (1 << (7 - i)))));
        }

        ESP_ERROR_CHECK(gpio_set_level(clockPin, 0));
        ESP_ERROR_CHECK(gpio_set_level(clockPin, 1));
        
        // Yield every 4 iterations to prevent IDLE task starvation during high system load
        // This allows the FreeRTOS scheduler to run lower-priority tasks (including IDLE)
        // which must periodically reset the Task Watchdog Timer (TWDT)
        if (i % 4 == 3) {
            taskYIELD();
        }
    }
}

void gpioEventHandlerTask(void *args)
{
    ESP_LOGI(TAG, "Created gpioEventHandlerTask");
    PeripheralManager *peripheralManager = (PeripheralManager *)args;
    gpio_num_t gpioNumber;
    // Register and start the 4 kHz display PWM gptimer on APP_CPU_NUM (Core 1)
    // so it does not compete with WiFi/TLS interrupts on PRO_CPU_NUM (Core 0).
    initDisplayPwmTimer();
    xSemaphoreGive(peripheralInitializationMutex);

    for (;;)
    {
        if (xQueueReceive(gpioEventMessageQueue, &gpioNumber, portMAX_DELAY))
        {
            switch (gpioNumber)
            {
            case MOTOR_TOGGLE_BUTTON_INPUT_PIN:
            {
                ButtonState state = gpio_get_level((gpio_num_t)MOTOR_TOGGLE_BUTTON_INPUT_PIN) > 0 ? PRESSED : RELEASED;
                if (peripheralManager->motorToggleButtonState != state)
                {
                    peripheralManager->motorToggleButtonState = state;
                    // ESP_LOGI(TAG, "Motor Toggle Button state : %s", state == PRESSED ? "PRESSED" : "RELEASED");
                    if (state == PRESSED && peripheralManager->onMotorToggleButtonPressedListener != NULL)
                        peripheralManager->onMotorToggleButtonPressedListener();
                }
            }
            break;
            case CONFIG_MODE_BUTTON_INPUT:
            {
                ButtonState state = gpio_get_level((gpio_num_t)CONFIG_MODE_BUTTON_INPUT) > 0 ? PRESSED : RELEASED;
                if (peripheralManager->configButtonState != state)
                {
                    // On press start timer; on release stop timer and decide
                    if (state == PRESSED)
                    {
                        peripheralManager->configButtonLongPressTriggered = false;
                        if (peripheralManager->configButtonTimer == NULL)
                        {
                            peripheralManager->configButtonTimer = xTimerCreate("cfgBtnTimer", pdMS_TO_TICKS(CONFIG_BUTTON_LONG_PRESS_TIMEOUT_MS), pdFALSE, (void *)peripheralManager, config_button_timer_callback);
                        }
                        if (peripheralManager->configButtonTimer != NULL)
                        {
                            xTimerStop(peripheralManager->configButtonTimer, 0);
                            xTimerChangePeriod(peripheralManager->configButtonTimer, pdMS_TO_TICKS(CONFIG_BUTTON_LONG_PRESS_TIMEOUT_MS), 0);
                            xTimerStart(peripheralManager->configButtonTimer, 0);
                        }
                    }
                    else // RELEASED
                    {
                        if (peripheralManager->configButtonTimer != NULL)
                        {
                            xTimerStop(peripheralManager->configButtonTimer, 0);
                        }
                        if (peripheralManager->configButtonLongPressTriggered == false)
                        {
                            if (peripheralManager->onConfigButtonClickedListener != NULL)
                                peripheralManager->onConfigButtonClickedListener();
                        }
                    }
                    peripheralManager->configButtonState = state;
                }
            }
            break;
            default:
            {
            }
            break;
            }
        }
    }
}

void PeripheralManager::initPeripherals(SwitchingUnitManager* switchingUnitManager)
{
    this->_switchingUnitManager = switchingUnitManager;

    // Configure output pins BEFORE starting the Core 1 PWM timer ISR
    // Set safe levels for all output pins FIRST
    ESP_ERROR_CHECK(gpio_set_level(MOTOR_TOGGLE_BUTTON_LED_OUTPUT_PIN, 0)); // LED OFF
    ESP_ERROR_CHECK(gpio_set_level(LATCH_PIN, 0));                // Display latch LOW
    ESP_ERROR_CHECK(gpio_set_level(CLOCK_PIN, 0));                // Display clock LOW
    ESP_ERROR_CHECK(gpio_set_level(DATA_PIN, 0));                 // Display data LOW
    ESP_ERROR_CHECK(gpio_set_level(WIRELESS_PRG_MODE_PIN, 1));    // RF module normal mode
    
    // Now configure all output pins
    ESP_ERROR_CHECK(gpio_set_direction(MOTOR_TOGGLE_BUTTON_LED_OUTPUT_PIN, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(LATCH_PIN, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(CLOCK_PIN, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(DATA_PIN, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_direction(WIRELESS_PRG_MODE_PIN, GPIO_MODE_OUTPUT));

    // Immediately clear random power-up state latched in U15/U16 (74HC595A has ~OE tied LOW)
    displayPwmLatchOff();
    s_displayBlanked = true;
    
    // Disable pull-ups/pull-downs on output pins
    gpio_set_pull_mode(MOTOR_TOGGLE_BUTTON_LED_OUTPUT_PIN, GPIO_FLOATING);
    gpio_set_pull_mode(LATCH_PIN, GPIO_FLOATING);
    gpio_set_pull_mode(CLOCK_PIN, GPIO_FLOATING);
    gpio_set_pull_mode(DATA_PIN, GPIO_FLOATING);
    gpio_set_pull_mode(WIRELESS_PRG_MODE_PIN, GPIO_FLOATING);

    // Create task and message queue to listen to button interrupts
    // (also initializes the 4 kHz display PWM gptimer on APP_CPU_NUM)
    peripheralInitializationMutex = xSemaphoreCreateBinary();
    gpioEventMessageQueue = xQueueCreate(5, sizeof(gpio_num_t));
    xTaskCreatePinnedToCore(
        gpioEventHandlerTask,
        "gpioEventHandlerTask",
        PERIPHERAL_MANAGER_TASK_STACK_DEPTH,  // 3072 bytes (Peak used=1796B on button callbacks, HWM margin ~1276B free)
        this,
        10,
        NULL,
        APP_CPU_NUM);

    // Let's yield to the task created recently
    vTaskDelay(pdMS_TO_TICKS(5));

    // Toggle Button
    gpio_config_t toggleButtonGpioConfiguration = {
        .pin_bit_mask = ((1ULL << MOTOR_TOGGLE_BUTTON_INPUT_PIN)),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_ERROR_CHECK(gpio_config(&toggleButtonGpioConfiguration));

    // Config Mode Button (GPIO34 input only, no pull-ups/downs)
    // Disabled interrupt temporarily for devkit testing to avoid floating pin noise.
    gpio_config_t configButtonGpioConfiguration = {
        .pin_bit_mask = ((1ULL << CONFIG_MODE_BUTTON_INPUT)),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&configButtonGpioConfiguration));

    // Install GPIO ISR service (ignore if already installed)
    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        ESP_ERROR_CHECK(isr_err);
    }
    ESP_ERROR_CHECK(gpio_isr_handler_add(MOTOR_TOGGLE_BUTTON_INPUT_PIN, motor_toggle_button_isr_handler, NULL));
    ESP_ERROR_CHECK(gpio_isr_handler_add(CONFIG_MODE_BUTTON_INPUT, config_button_isr_handler, NULL));

    xSemaphoreTake(peripheralInitializationMutex, portMAX_DELAY);
    this->peripheralsConfigured = true;

    // Read the actual current motor state from hardware
    this->currentMotorState = this->getCurrentMotorState();
    ESP_LOGI(TAG, "Initial motor state read from switching unit: %s", (this->currentMotorState == ON ? "ON" : "OFF"));
    
    this->buzzer.noTone();
    this->currentBuzzerState = OFF;
    this->setMotorToggleButtonLedState(this->currentMotorState);
}

PeripheralState PeripheralManager::getCurrentMotorState()
{
    if (_switchingUnitManager) {
        this->currentMotorState = _switchingUnitManager->isMotorRunning() ? ON : OFF;
    } else {
        this->currentMotorState = OFF;
    }
    return this->currentMotorState;
}
PeripheralState PeripheralManager::getCurrentBuzzerState()
{
    return this->currentBuzzerState;
}
PeripheralState PeripheralManager::getCurrentMotorToggleButtonLedState()
{
    return this->currentMotorToggleButtonLedState;
}

void PeripheralManager::enableRFModuleProgramMode()
{
    if (!peripheralsConfigured)
    {
        ESP_LOGE(TAG, "Peripherals need to be initialized before enabling / disabling RF Program Mode");
        return;
    }
    ESP_ERROR_CHECK(gpio_set_level(WIRELESS_PRG_MODE_PIN, 0));
}
void PeripheralManager::disableRFModuleProgramMode()
{
    if (!peripheralsConfigured)
    {
        ESP_LOGE(TAG, "Peripherals need to be initialized before enabling / disabling RF Program Mode");
        return;
    }
    ESP_ERROR_CHECK(gpio_set_level(WIRELESS_PRG_MODE_PIN, 1));
    // vTaskDelay(pdMS_TO_TICKS(1));
    // ESP_ERROR_CHECK(gpio_set_level(WIRELESS_PRG_MODE_PIN, 0));
    // vTaskDelay(pdMS_TO_TICKS(1));
    // ESP_ERROR_CHECK(gpio_set_level(WIRELESS_PRG_MODE_PIN, 1));
}
void PeripheralManager::setMotorState(PeripheralState newMotorState)
{
    if (this->peripheralsConfigured == false)
    {
        ESP_LOGE(TAG, "Peripherals need to be configured first");
        return;
    }
    if (this->currentMotorState != newMotorState)
    {
        if (_switchingUnitManager) {
            esp_err_t err = (newMotorState == ON)
                ? _switchingUnitManager->sendPumpOn()
                : _switchingUnitManager->sendPumpOff();
            if (err == ESP_OK)
            {
                this->currentMotorState = newMotorState;
            }
            else
            {
                ESP_LOGE(TAG, "Failed to set motor state to %s (err=0x%x); retaining state %s",
                         (newMotorState == ON ? "ON" : "OFF"),
                         err,
                         (this->currentMotorState == ON ? "ON" : "OFF"));
            }
        }
        else
        {
            ESP_LOGE(TAG, "SwitchingUnitManager not initialized; cannot change motor state");
        }
    }
}
void PeripheralManager::setBuzzerState(PeripheralState newBuzzerState)
{
    if (this->peripheralsConfigured == false)
    {
        ESP_LOGE(TAG, "Peripherals need to be configured first");
        return;
    }
    if (this->currentBuzzerState != newBuzzerState)
    {
        if (newBuzzerState == ON)
        {
            this->buzzer.tone(NOTE_GS7);
        }
        else
        {
            this->buzzer.noTone();
        }
        this->currentBuzzerState = newBuzzerState;
    }
}
void PeripheralManager::setMotorToggleButtonLedState(PeripheralState newLedState)
{
    if (this->peripheralsConfigured == false)
    {
        ESP_LOGE(TAG, "Peripherals need to be configured first");
        return;
    }
    if (this->currentMotorToggleButtonLedState != newLedState)
    {
        ESP_ERROR_CHECK(gpio_set_level(MOTOR_TOGGLE_BUTTON_LED_OUTPUT_PIN, (newLedState == ON) ? 1 : 0));
        this->currentMotorToggleButtonLedState = newLedState;
    }
}
void PeripheralManager::setOnMotorToggleButtonPressedListener(function<void()> onMotorToggleButtonPressedListener)
{
    this->onMotorToggleButtonPressedListener = onMotorToggleButtonPressedListener;
}

void PeripheralManager::setOnConfigButtonClickedListener(function<void()> onConfigButtonClickedListener)
{
    this->onConfigButtonClickedListener = onConfigButtonClickedListener;
}

void PeripheralManager::setOnConfigButtonLongPressedListener(function<void()> onConfigButtonLongPressedListener)
{
    this->onConfigButtonLongPressedListener = onConfigButtonLongPressedListener;
}

void PeripheralManager::displayTwoDigitNumber(uint8_t number)
{
    if (number > 99)
    {
        ESP_LOGW("displayTwoDigitNumber()", "clamping value beyond 2-digit range: %d -> 99", number);
        number = 99;
    }

#if NUMERIC_DISPLAY_ENABLED == 1
    uint8_t quo = number / 10;
    uint8_t rem = number % 10;
    uint8_t leftDigitBinaryPattern = left[quo];
    uint8_t rightDigitBinaryPattern = right[rem];
#else
    uint8_t leftDigitBinaryPattern = 0;
    uint8_t rightDigitBinaryPattern = 0;
#endif

    portENTER_CRITICAL(&s_displayStateMux);
    this->displayLastLeftByte = leftDigitBinaryPattern;
    this->displayLastRightByte = rightDigitBinaryPattern;
    uint16_t onTicks = displayBrightnessToOnTicks(this->displayBrightnessPercent);
    s_displayState = packDisplayState(leftDigitBinaryPattern, rightDigitBinaryPattern, onTicks);
    portEXIT_CRITICAL(&s_displayStateMux);
}

void PeripheralManager::setDisplayBrightness(uint8_t brightnessPercent)
{
    if (brightnessPercent > 100)
    {
        brightnessPercent = 100;
    }

    uint16_t onTicks = displayBrightnessToOnTicks(brightnessPercent);
    portENTER_CRITICAL(&s_displayStateMux);
    this->displayBrightnessPercent = brightnessPercent;
    s_displayState = packDisplayState(this->displayLastLeftByte, this->displayLastRightByte, onTicks);
    portEXIT_CRITICAL(&s_displayStateMux);

    ESP_LOGI(TAG, "Display brightness set to %u%% (PWM duty: %.1f%%, %u/%lu ticks @ %lu Hz)",
             brightnessPercent,
             (onTicks * 100.0f) / DISPLAY_PWM_PERIOD_TICKS,
             onTicks,
             (unsigned long)DISPLAY_PWM_PERIOD_TICKS,
             (unsigned long)(DISPLAY_PWM_TIMER_RES_HZ / DISPLAY_PWM_PERIOD_TICKS));
}

uint8_t PeripheralManager::getDisplayBrightness() const
{
    return this->displayBrightnessPercent;
}

bool PeripheralManager::isConfigButtonPressed()
{
    return gpio_get_level(CONFIG_MODE_BUTTON_INPUT) > 0;
}