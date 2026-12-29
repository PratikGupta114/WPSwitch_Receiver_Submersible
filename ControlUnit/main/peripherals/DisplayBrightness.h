#ifndef DISPLAY_BRIGHTNESS_H_
#define DISPLAY_BRIGHTNESS_H_

#include <stdint.h>

// 7-segment software PWM timing parameters (gptimer at 4 MHz -> 0.25 us/tick)
// 1000 ticks/period = 4000 Hz (4 kHz) flicker-free PWM for smartphone cameras.
static constexpr uint32_t DISPLAY_PWM_TIMER_RES_HZ = 4000000U;
static constexpr uint32_t DISPLAY_PWM_PERIOD_TICKS = 1000U;
// Map user 100% brightness -> 90% PWM duty cycle (never drives 100% DC).
static constexpr uint32_t DISPLAY_PWM_MAX_DUTY_TICKS = 900U;
// For very short ON pulses (<= 20 us, ~1-8% brightness), hold inside the ON ISR
// to avoid back-to-back ISR latency stretching the pulse.
static constexpr uint32_t DISPLAY_PWM_SHORT_PULSE_THRESHOLD_TICKS = 80U;
// Idle poll interval (10 ms) when brightness == 0 or display pattern is blank.
static constexpr uint32_t DISPLAY_PWM_IDLE_POLL_TICKS = 40000U;

// Safe boot defaults when NVS keys are not yet persisted.
static constexpr uint8_t DISPLAY_DEFAULT_BRIGHTNESS_PERCENT = 50U; // 45% PWM duty (daytime & fallback)
static constexpr uint8_t DISPLAY_DAY_BRIGHTNESS_PERCENT = 50U;     // 07:00 - 22:59 IST
static constexpr uint8_t DISPLAY_NIGHT_BRIGHTNESS_PERCENT = 30U;   // 23:00 - 06:59 IST
static constexpr uint8_t DISPLAY_DAY_START_HOUR_IST = 7U;
static constexpr uint8_t DISPLAY_NIGHT_START_HOUR_IST = 23U;
static constexpr int DISPLAY_MIN_VALID_YEAR = 2024;
static constexpr uint8_t LED_DEFAULT_BRIGHTNESS_RAW = 26U;          // ~10% (26/255)

enum class DisplayBrightnessPeriod : uint8_t
{
    UNKNOWN = 0, // Time not synced and RTC unavailable -> fallback 50%
    DAY = 1,     // 07:00 <= hour < 23:00 IST -> 50%
    NIGHT = 2,   // 23:00 <= hour || hour < 07:00 IST -> 30%
};

static inline DisplayBrightnessPeriod classifyDisplayBrightnessPeriod(bool timeValid, int hourIst)
{
    if (!timeValid || hourIst < 0 || hourIst > 23)
    {
        return DisplayBrightnessPeriod::UNKNOWN;
    }
    if (hourIst >= static_cast<int>(DISPLAY_DAY_START_HOUR_IST) &&
        hourIst < static_cast<int>(DISPLAY_NIGHT_START_HOUR_IST))
    {
        return DisplayBrightnessPeriod::DAY;
    }
    return DisplayBrightnessPeriod::NIGHT;
}

static inline uint8_t scheduledBrightnessForPeriod(DisplayBrightnessPeriod period)
{
    return (period == DisplayBrightnessPeriod::NIGHT)
               ? DISPLAY_NIGHT_BRIGHTNESS_PERCENT
               : DISPLAY_DEFAULT_BRIGHTNESS_PERCENT;
}

static constexpr const char *NVS_KEY_DISPLAY_BRIGHTNESS = "seg_bright";
static constexpr const char *NVS_KEY_RGB_BRIGHTNESS = "rgb_bright";

// Maps user brightness 0..100 linearly to PWM ON ticks 0..900 (0%..90% duty).
static inline uint16_t displayBrightnessToOnTicks(uint8_t brightnessPercent)
{
    if (brightnessPercent > 100U)
    {
        brightnessPercent = 100U;
    }
    return static_cast<uint16_t>(
        (static_cast<uint32_t>(brightnessPercent) * DISPLAY_PWM_MAX_DUTY_TICKS + 50U) / 100U);
}

// Packs left/right 7-segment shift bytes and PWM ON ticks into one atomic 32-bit word.
static inline uint32_t packDisplayState(uint8_t leftByte, uint8_t rightByte, uint16_t onTicks)
{
    return (static_cast<uint32_t>(leftByte) << 24) |
           (static_cast<uint32_t>(rightByte) << 16) |
           static_cast<uint32_t>(onTicks & 0xFFFFU);
}

static inline uint8_t unpackDisplayLeft(uint32_t state)
{
    return static_cast<uint8_t>((state >> 24) & 0xFFU);
}

static inline uint8_t unpackDisplayRight(uint32_t state)
{
    return static_cast<uint8_t>((state >> 16) & 0xFFU);
}

static inline uint16_t unpackDisplayOnTicks(uint32_t state)
{
    return static_cast<uint16_t>(state & 0xFFFFU);
}

// Scales an 8-bit RGB channel by global brightness 0..255 (0 -> 0, 255 -> channel).
static inline uint8_t scaleRgbChannel(uint8_t channel, uint8_t brightness)
{
    return static_cast<uint8_t>(
        (static_cast<uint16_t>(channel) * static_cast<uint16_t>(brightness) + 127U) / 255U);
}

#endif // DISPLAY_BRIGHTNESS_H_
