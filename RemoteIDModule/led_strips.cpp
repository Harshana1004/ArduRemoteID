/*
  two WS2812 LED strips (left and right arm) showing flight controller state

  priority per strip, highest first:
   1) MAVLink LED_CONTROL override, latched until released with pattern 0
   2) DroneCAN LightsCommand, latched while the FC is alive (FC_TIMEOUT_MS)
   3) automatic patterns from fc_state and the Remote ID arm check
 */
#include <Arduino.h>
#include "led_strips.h"

#ifdef LED_STRIP1_PIN

#include <math.h>
#include "mavlink.h"
#include "DroneCAN.h"
#include "led.h"

/*
  tuning: colours are 0xRRGGBB at full scale, LED_MAX_BRIGHTNESS is
  applied on top of these. Times are in milliseconds
 */
static const uint32_t COLOUR_RED    = 0xFF0000;
static const uint32_t COLOUR_GREEN  = 0x00FF00;
static const uint32_t COLOUR_AMBER  = 0xFF6000;
static const uint32_t COLOUR_WHITE  = 0xFFFFFF;
static const uint32_t COLOUR_OFF    = 0x000000;

static const uint32_t COLOUR_DISARMED[2] = { COLOUR_RED, COLOUR_GREEN };  // breathing
static const uint32_t COLOUR_ARMED[2]    = { COLOUR_RED, COLOUR_GREEN };  // solid

static const uint32_t SHOW_INTERVAL_MS        = 20;    // max 50Hz refresh
static const uint32_t FC_TIMEOUT_MS           = 3000;  // no FC data -> amber pulse

static const uint32_t NO_FC_PULSE_PERIOD_MS   = 2000;  // slow amber pulse
static const uint32_t ARM_FAIL_PERIOD_MS      = 1000;  // red double blink
static const uint32_t ARM_FAIL_BLINK_MS       = 100;   // each blink on and gap time
static const uint32_t CRITICAL_FLASH_MS       = 100;   // fast amber, on time = off time
static const uint32_t BREATHE_PERIOD_MS       = 3000;  // disarmed breathing
static const uint32_t STROBE_PERIOD_MS        = 1000;  // armed white strobe
static const uint32_t STROBE_ON_MS            = 50;

LedStrips led_strips;

/*
  scale a 0xRRGGBB colour by level 0..255
 */
static uint32_t scale_colour(uint32_t c, uint8_t level)
{
    const uint8_t r = ((c >> 16) & 0xFF) * level / 255;
    const uint8_t g = ((c >> 8) & 0xFF) * level / 255;
    const uint8_t b = (c & 0xFF) * level / 255;
    return Adafruit_NeoPixel::Color(r, g, b);
}

/*
  smooth sine pulse 0..255, gamma corrected so the fade looks even
 */
static uint8_t pulse_level(uint32_t now_ms, uint32_t period_ms)
{
    const float phase = float(now_ms % period_ms) / period_ms;
    const float s = 0.5f - 0.5f * cosf(2.0f * float(M_PI) * phase);
    return Adafruit_NeoPixel::gamma8(uint8_t(s * 255));
}

/*
  true if MAVLink HEARTBEAT or DroneCAN ArmingStatus arrived recently
 */
static bool fc_alive(uint32_t now_ms)
{
    return fc_state.last_heartbeat_ms != 0 &&
           now_ms - fc_state.last_heartbeat_ms <= FC_TIMEOUT_MS;
}

void LedStrips::init(void)
{
    if (done_init) {
        return;
    }
    done_init = true;
    for (auto &s : strip) {
        s.begin();
        // set once: Adafruit_NeoPixel then scales every setPixelColor()
        s.setBrightness(LED_MAX_BRIGHTNESS);
        s.clear();
    }
}

/*
  automatic pattern for one strip from flight controller and Remote ID state
 */
uint32_t LedStrips::auto_colour(uint8_t idx, uint32_t now_ms) const
{
    // no FC data (MAVLink HEARTBEAT or DroneCAN ArmingStatus)
    if (!fc_alive(now_ms)) {
        return scale_colour(COLOUR_AMBER, pulse_level(now_ms, NO_FC_PULSE_PERIOD_MS));
    }

    // Remote ID arm check failing: red double blink
    if (led.get_state() != Led::LedState::ARM_OK) {
        const uint32_t t = now_ms % ARM_FAIL_PERIOD_MS;
        const bool on = (t < ARM_FAIL_BLINK_MS) ||
                        (t >= 2*ARM_FAIL_BLINK_MS && t < 3*ARM_FAIL_BLINK_MS);
        return on ? COLOUR_RED : COLOUR_OFF;
    }

    // FC reports a critical state (MAVLink only, not sent over DroneCAN)
    if (fc_state.system_status == MAV_STATE_CRITICAL ||
        fc_state.system_status == MAV_STATE_EMERGENCY) {
        const bool on = ((now_ms / CRITICAL_FLASH_MS) % 2) == 0;
        return on ? COLOUR_AMBER : COLOUR_OFF;
    }

    if (!fc_state.armed) {
        return scale_colour(COLOUR_DISARMED[idx], pulse_level(now_ms, BREATHE_PERIOD_MS));
    }

    // armed: solid colour with a short white strobe once per period
    if (now_ms % STROBE_PERIOD_MS < STROBE_ON_MS) {
        return COLOUR_WHITE;
    }
    return COLOUR_ARMED[idx];
}

/*
  colour for one strip, applying the override priorities
 */
uint32_t LedStrips::strip_colour(uint8_t idx, uint32_t now_ms) const
{
    const auto &ovr = led_override[idx];
    if (ovr.active) {
        return Adafruit_NeoPixel::Color(ovr.r, ovr.g, ovr.b);
    }

    /*
      ArduPilot only sends LightsCommand when the colour changes, so the
      last colour is latched with no timeout. It is ignored once the FC
      itself goes quiet, so the no-FC-data pattern can show.
      can_lights stays zero (never received) when DroneCAN is not in use
     */
    const auto &cl = can_lights[idx];
    if (cl.last_ms != 0 && fc_alive(now_ms)) {
        return Adafruit_NeoPixel::Color(cl.r, cl.g, cl.b);
    }

    return auto_colour(idx, now_ms);
}

void LedStrips::update(void)
{
    init();

    const uint32_t now_ms = millis();
    if (shown && now_ms - last_update_ms < SHOW_INTERVAL_MS) {
        return;
    }
    last_update_ms = now_ms;

    /*
      every pattern lights a whole strip in one colour, so a frame is
      just one colour per strip. If per-pixel patterns are added this
      change check needs to compare the pixel buffer instead
     */
    for (uint8_t i=0; i<2; i++) {
        const uint32_t c = strip_colour(i, now_ms);
        if (!shown || c != last_colour[i]) {
            strip[i].fill(c);
            strip[i].show();
            last_colour[i] = c;
        }
    }
    shown = true;
}

#endif // LED_STRIP1_PIN
