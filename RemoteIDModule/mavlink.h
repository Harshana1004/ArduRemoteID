/*
  mavlink class for handling OpenDroneID messages
 */
#pragma once
#include "transport.h"
#include "parameters.h"

/*
  abstraction for MAVLink on a serial port
 */
// Latest flight controller state from HEARTBEAT, shared by both MAVLink links
struct FCState {
    bool armed;
    uint32_t custom_mode;      // flight mode number (e.g. Copter: 0 STABILIZE, 5 LOITER, 6 RTL)
    uint8_t system_status;     // MAV_STATE_* (3 STANDBY, 4 ACTIVE, ...), MAVLink only
    uint32_t last_heartbeat_ms;           // MAVLink HEARTBEAT or DroneCAN ArmingStatus
    uint32_t last_mavlink_heartbeat_ms;   // MAVLink HEARTBEAT only, ages system_status
};
extern FCState fc_state;

// LED strip override from MAVLink LED_CONTROL (msg 186), index 0 = strip 1, 1 = strip 2.
// Latched until a LED_CONTROL with pattern 0 releases it.
struct LEDOverride {
    uint8_t pattern;
    uint8_t r, g, b;
    uint32_t last_ms;
    bool active;
};
extern LEDOverride led_override[2];


class MAVLinkSerial : public Transport {
public:
    using Transport::Transport;
    MAVLinkSerial(Stream &serial, mavlink_channel_t chan);
    void init(void) override;
    void update(void) override;

private:
    Stream &serial;
    mavlink_channel_t chan;
    uint32_t last_hb_ms;
    uint32_t last_hb_warn_ms;
    uint32_t param_request_last_ms;
    const Parameters::Param *param_next;

    void update_receive(void);
    void update_send(void);
    void process_packet(mavlink_status_t &status, mavlink_message_t &msg);
    void mav_printf(uint8_t severity, const char *fmt, ...);
    void handle_secure_command(const mavlink_secure_command_t &pkt);

    void arm_status_send(void);
};
