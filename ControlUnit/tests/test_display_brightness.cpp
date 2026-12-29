#include <cassert>
#include <cstdint>
#include <iostream>
#include "peripherals/DisplayBrightness.h"

int main()
{
    // 1. Segment display PWM mapping: 0% -> 0% PWM, 100% -> 90% PWM (900/1000 ticks @ 4 kHz)
    static_assert(DISPLAY_PWM_TIMER_RES_HZ / DISPLAY_PWM_PERIOD_TICKS == 4000U,
                  "Display PWM frequency must be 4 kHz");
    assert(displayBrightnessToOnTicks(0) == 0);
    assert(displayBrightnessToOnTicks(100) == 900);
    assert(displayBrightnessToOnTicks(50) == 450);
    assert(displayBrightnessToOnTicks(30) == 270);
    assert(displayBrightnessToOnTicks(150) == 900); // clamped
    assert(displayBrightnessToOnTicks(255) == 900); // clamped

    // Strictly monotonic non-decreasing across 0..100
    uint16_t prev = 0;
    for (uint8_t pct = 0; pct <= 100; ++pct)
    {
        uint16_t ticks = displayBrightnessToOnTicks(pct);
        assert(ticks >= prev);
        assert(ticks <= DISPLAY_PWM_MAX_DUTY_TICKS);
        prev = ticks;
    }

    // 2. Atomic 32-bit state packing round-trip
    uint32_t packed = packDisplayState(0x7F, 0x3D, 270);
    assert(unpackDisplayLeft(packed) == 0x7F);
    assert(unpackDisplayRight(packed) == 0x3D);
    assert(unpackDisplayOnTicks(packed) == 270);

    uint32_t zeroPacked = packDisplayState(0x00, 0x00, 0);
    assert(unpackDisplayLeft(zeroPacked) == 0);
    assert(unpackDisplayRight(zeroPacked) == 0);
    assert(unpackDisplayOnTicks(zeroPacked) == 0);

    // 3. RGB LED brightness scaling: 0 -> 0%, 255 -> 100%
    assert(scaleRgbChannel(255, 0) == 0);
    assert(scaleRgbChannel(128, 0) == 0);
    assert(scaleRgbChannel(255, 255) == 255);
    assert(scaleRgbChannel(128, 255) == 128);
    assert(scaleRgbChannel(0, 255) == 0);
    assert(scaleRgbChannel(255, LED_DEFAULT_BRIGHTNESS_RAW) == 26);
    assert(scaleRgbChannel(255, 128) == 128);

    // 4. Time-based auto-brightness schedule (07:00-22:59 IST -> 50%, 23:00-06:59 -> 30%, fallback -> 50%)
    assert(classifyDisplayBrightnessPeriod(false, 2) == DisplayBrightnessPeriod::UNKNOWN);
    assert(classifyDisplayBrightnessPeriod(false, 12) == DisplayBrightnessPeriod::UNKNOWN);
    assert(scheduledBrightnessForPeriod(DisplayBrightnessPeriod::UNKNOWN) == 50);

    for (int h = 0; h < 24; ++h)
    {
        DisplayBrightnessPeriod p = classifyDisplayBrightnessPeriod(true, h);
        uint8_t b = scheduledBrightnessForPeriod(p);
        if (h >= 7 && h < 23)
        {
            assert(p == DisplayBrightnessPeriod::DAY);
            assert(b == 50);
        }
        else
        {
            assert(p == DisplayBrightnessPeriod::NIGHT);
            assert(b == 30);
        }
    }
    assert(classifyDisplayBrightnessPeriod(true, -1) == DisplayBrightnessPeriod::UNKNOWN);
    assert(classifyDisplayBrightnessPeriod(true, 24) == DisplayBrightnessPeriod::UNKNOWN);

    std::cout << "test_display_brightness PASSED\n";
    return 0;
}
