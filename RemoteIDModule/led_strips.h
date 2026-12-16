/*
  two WS2812 LED strips (left and right arm) showing flight
  controller state, with MAVLink LED_CONTROL and DroneCAN
  LightsCommand overrides. Only built for boards that define
  LED_STRIP1_PIN in board_config.h
 */
#pragma once

#include <stdint.h>
#include "board_config.h"

#ifdef LED_STRIP1_PIN

#ifndef LED_STRIP2_PIN
#error "LED_STRIP1_PIN needs LED_STRIP2_PIN as well"
#endif
#ifndef LED_STRIP1_COUNT
#define LED_STRIP1_COUNT 30
#endif
#ifndef LED_STRIP2_COUNT
#define LED_STRIP2_COUNT 30
#endif
#ifndef LED_MAX_BRIGHTNESS
#define LED_MAX_BRIGHTNESS 80
#endif

#include <Adafruit_NeoPixel.h>

class LedStrips {
public:
    // call from loop(), non-blocking
    void update(void);

private:
    // longest strip, sizes the per-pixel frame buffers
    static constexpr uint16_t MAX_PIXELS =
        LED_STRIP1_COUNT > LED_STRIP2_COUNT ? LED_STRIP1_COUNT : LED_STRIP2_COUNT;

    void init(void);
    // which priority level produced a strip's frame
    enum class Source : uint8_t { NONE, LED_CONTROL, CAN, AUTO };

    // automatic patterns, highest priority first
    enum class AutoPattern : uint8_t { NONE, NO_FC, RID_FAIL, CRITICAL, DISARMED, SCANNER };

    Source render(uint8_t idx, uint32_t now_ms, uint32_t *frame) const;
    static AutoPattern select_auto(uint32_t now_ms);
    void auto_frame(uint8_t idx, uint32_t t_ms, uint32_t *frame, uint16_t n) const;
    void scanner_frame(uint8_t idx, uint32_t t_ms, uint32_t *frame, uint16_t n) const;

    bool done_init;
    bool shown;                 // false until the first frame is sent
    uint32_t last_update_ms;    // frames are worked out at most every SHOW_INTERVAL_MS
    uint32_t last_frame[2][MAX_PIXELS];  // per-pixel 0xRRGGBB last sent to each strip
    Source last_source[2];      // source of last_frame, a change forces a show()
    AutoPattern auto_pattern;   // auto pattern in use, shared by both strips
    uint32_t auto_entry_ms;     // when auto_pattern was selected, its phase starts here
    AutoPattern pending_pattern; // candidate replacing auto_pattern
    uint32_t pending_since_ms;  // when pending_pattern was first selected

    Adafruit_NeoPixel strip[2] {
        {LED_STRIP1_COUNT, LED_STRIP1_PIN, NEO_GRB + NEO_KHZ800},
        {LED_STRIP2_COUNT, LED_STRIP2_PIN, NEO_GRB + NEO_KHZ800},
    };
};

extern LedStrips led_strips;

#endif // LED_STRIP1_PIN
