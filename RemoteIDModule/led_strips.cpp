/*
  two WS2812 LED strips (left and right arm) showing flight controller state

  priority per strip, highest first:
   1) MAVLink LED_CONTROL override, latched until released with pattern 0
   2) DroneCAN LightsCommand, held for CAN_LIGHTS_TIMEOUT_MS after the last one
   3) automatic patterns from fc_state and the Remote ID arm check, each
      starting at the beginning of its cycle when it is selected
 */
#include <Arduino.h>
#include "led_strips.h"

#ifdef LED_STRIP1_PIN

#include <math.h>
#include <string.h>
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
static const uint32_t COLOUR_OFF    = 0x000000;

static const uint32_t COLOUR_DISARMED[2] = { COLOUR_RED, COLOUR_GREEN };  // breathing

static const uint32_t SHOW_INTERVAL_MS        = 20;    // max 50Hz refresh
static const uint32_t FC_TIMEOUT_MS           = 3000;  // no FC data -> amber pulse
static const uint32_t CAN_LIGHTS_TIMEOUT_MS   = 1000;  // no LightsCommand -> auto patterns
static const uint32_t PATTERN_SETTLE_MS       = 200;   // new auto pattern must hold this long

static const uint32_t NO_FC_PULSE_PERIOD_MS   = 2000;  // slow amber pulse
static const uint32_t ARM_FAIL_PERIOD_MS      = 2000;  // red double blink, then dark
static const uint32_t ARM_FAIL_BLINK_MS       = 120;   // each blink on and gap time
static const uint32_t CRITICAL_FLASH_MS       = 100;   // fast amber, on time = off time
static const uint32_t BREATHE_PERIOD_MS       = 3000;  // disarmed breathing

// armed + Remote ID OK: one bright pixel sweeping back and forth with a fading tail
static const uint32_t SCANNER_COLOUR          = COLOUR_GREEN;
static const uint8_t  SCANNER_TAIL_LEN        = 3;     // pixels behind the head
static const float    SCANNER_TAIL_MIN        = 0.10f; // level of the last tail pixel
static const uint32_t SCANNER_PERIOD_MS       = 1600;  // end to end and back
static const bool     SCANNER_MIRROR          = true;  // strip 2 sweeps the opposite way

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
static uint8_t pulse_level(uint32_t t_ms, uint32_t period_ms)
{
    const float phase = float(t_ms % period_ms) / period_ms;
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

/*
  true if a MAVLink HEARTBEAT arrived recently, so system_status is
  current. DroneCAN ArmingStatus keeps fc_alive() true but carries no
  system_status, so a stale CRITICAL must not be shown forever
 */
static bool mavlink_status_fresh(uint32_t now_ms)
{
    return fc_state.last_mavlink_heartbeat_ms != 0 &&
           now_ms - fc_state.last_mavlink_heartbeat_ms <= FC_TIMEOUT_MS;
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
  fill the first n pixels of a frame with one colour
 */
static void fill_frame(uint32_t *frame, uint16_t n, uint32_t c)
{
    for (uint16_t i=0; i<n; i++) {
        frame[i] = c;
    }
}

/*
  scanner: head at full level sweeping 0 -> n-1 -> 0 once per
  SCANNER_PERIOD_MS, with SCANNER_TAIL_LEN pixels fading behind it.
  t_ms is the time since the pattern was entered
 */
void LedStrips::scanner_frame(uint8_t idx, uint32_t t_ms, uint32_t *frame, uint16_t n) const
{
    fill_frame(frame, n, COLOUR_OFF);

    const uint32_t half = SCANNER_PERIOD_MS / 2;
    const uint32_t t = t_ms % SCANNER_PERIOD_MS;
    const bool forward = t < half;
    const uint32_t along = forward ? t : SCANNER_PERIOD_MS - t;   // 0..half
    // nearest pixel, scaled so every strip length takes the same time
    const int16_t head = int16_t((uint32_t(n - 1) * along + half/2) / half);
    const int16_t step = forward ? -1 : 1;  // the tail trails behind the head

    for (uint8_t k=0; k<=SCANNER_TAIL_LEN; k++) {
        const int16_t p = head + step * k;
        if (p < 0 || p >= int16_t(n)) {
            break;
        }
        // geometric fade: 100% at the head down to SCANNER_TAIL_MIN at the last tail pixel
        const uint8_t level = (k == 0) ? 255 :
            uint8_t(255 * powf(SCANNER_TAIL_MIN, float(k) / SCANNER_TAIL_LEN));
        const uint16_t pix = (SCANNER_MIRROR && idx == 1) ? uint16_t(n - 1 - p) : uint16_t(p);
        frame[pix] = scale_colour(SCANNER_COLOUR, level);
    }
}

/*
  pick the automatic pattern from flight controller and Remote ID state.
  The same for both strips, so they stay in sync
 */
LedStrips::AutoPattern LedStrips::select_auto(uint32_t now_ms)
{
    // no FC data (MAVLink HEARTBEAT or DroneCAN ArmingStatus)
    if (!fc_alive(now_ms)) {
        return AutoPattern::NO_FC;
    }

    // Remote ID arm check failing
    if (led.get_state() != Led::LedState::ARM_OK) {
        return AutoPattern::RID_FAIL;
    }

    // FC reports a critical state (MAVLink only, unknown once MAVLink goes quiet)
    if (mavlink_status_fresh(now_ms) &&
        (fc_state.system_status == MAV_STATE_CRITICAL ||
         fc_state.system_status == MAV_STATE_EMERGENCY)) {
        return AutoPattern::CRITICAL;
    }

    if (!fc_state.armed) {
        return AutoPattern::DISARMED;
    }

    // armed and Remote ID arm check OK, on the ground or in flight
    return AutoPattern::SCANNER;
}

/*
  frame for one strip showing the automatic pattern. t_ms is the time
  since the pattern was entered, so every pattern starts at the
  beginning of its cycle
 */
void LedStrips::auto_frame(uint8_t idx, uint32_t t_ms, uint32_t *frame, uint16_t n) const
{
    switch (auto_pattern) {
    case AutoPattern::NO_FC:
        // slow amber pulse
        fill_frame(frame, n, scale_colour(COLOUR_AMBER, pulse_level(t_ms, NO_FC_PULSE_PERIOD_MS)));
        break;

    case AutoPattern::RID_FAIL: {
        // two red blinks with a gap, then dark for the rest of the period
        const uint32_t t = t_ms % ARM_FAIL_PERIOD_MS;
        const bool on = (t < ARM_FAIL_BLINK_MS) ||
                        (t >= 2*ARM_FAIL_BLINK_MS && t < 3*ARM_FAIL_BLINK_MS);
        fill_frame(frame, n, on ? COLOUR_RED : COLOUR_OFF);
        break;
    }

    case AutoPattern::CRITICAL: {
        // fast amber flash, on time = off time
        const bool on = ((t_ms / CRITICAL_FLASH_MS) % 2) == 0;
        fill_frame(frame, n, on ? COLOUR_AMBER : COLOUR_OFF);
        break;
    }

    case AutoPattern::DISARMED:
        fill_frame(frame, n, scale_colour(COLOUR_DISARMED[idx], pulse_level(t_ms, BREATHE_PERIOD_MS)));
        break;

    case AutoPattern::SCANNER:
    default:
        scanner_frame(idx, t_ms, frame, n);
        break;
    }
}

/*
  per-pixel frame for one strip, applying the override priorities
 */
LedStrips::Source LedStrips::render(uint8_t idx, uint32_t now_ms, uint32_t *frame) const
{
    const uint16_t n = strip[idx].numPixels();

    const auto &ovr = led_override[idx];
    if (ovr.active) {
        fill_frame(frame, n, Adafruit_NeoPixel::Color(ovr.r, ovr.g, ovr.b));
        return Source::LED_CONTROL;
    }

    /*
      the FC repeats LightsCommand while NTF_LED_TYPES has the DroneCAN
      bit set, so the colour is only used while fresh. Once the FC stops
      sending (bit cleared, FC rebooted, CAN unplugged) the strip falls
      back to the automatic patterns. Unsigned subtraction keeps this
      right across millis() wraparound. can_lights stays invalid when
      DroneCAN is not in use
     */
    const auto &cl = can_lights[idx];
    if (cl.valid && (uint32_t)(now_ms - cl.last_ms) < CAN_LIGHTS_TIMEOUT_MS) {
        fill_frame(frame, n, Adafruit_NeoPixel::Color(cl.r, cl.g, cl.b));
        return Source::CAN;
    }

    auto_frame(idx, now_ms - auto_entry_ms, frame, n);
    return Source::AUTO;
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
      pick the auto pattern once for both strips. A different pattern
      only takes over, restarting its phase, once it has been selected
      continuously for PATTERN_SETTLE_MS, so a brief flicker in the
      inputs can't restart the cycle. The first pattern after boot is
      taken at once
     */
    const AutoPattern pat = select_auto(now_ms);
    if (auto_pattern == AutoPattern::NONE) {
        auto_pattern = pat;
        auto_entry_ms = now_ms;
        pending_pattern = pat;
    } else if (pat == auto_pattern) {
        pending_pattern = pat;     // back to the current pattern, drop any pending change
    } else if (pat != pending_pattern) {
        pending_pattern = pat;     // new candidate, start timing it
        pending_since_ms = now_ms;
    } else if (now_ms - pending_since_ms >= PATTERN_SETTLE_MS) {
        auto_pattern = pat;        // candidate held long enough
        auto_entry_ms = now_ms;
    }

    // work out each strip's whole frame, and only send it if any pixel changed
    for (uint8_t i=0; i<2; i++) {
        uint32_t frame[MAX_PIXELS];
        const uint16_t n = strip[i].numPixels();
        const size_t len = n * sizeof(frame[0]);
        const Source src = render(i, now_ms, frame);
        // always redraw when the source changes, e.g. a CAN colour timing out
        if (!shown || src != last_source[i] || memcmp(frame, last_frame[i], len) != 0) {
            for (uint16_t p=0; p<n; p++) {
                strip[i].setPixelColor(p, frame[p]);
            }
            strip[i].show();
            memcpy(last_frame[i], frame, len);
            last_source[i] = src;
        }
    }
    shown = true;
}

#endif // LED_STRIP1_PIN
