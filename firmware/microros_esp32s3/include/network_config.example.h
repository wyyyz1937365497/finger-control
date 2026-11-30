#pragma once
// Deployment example for include/network_config.local.h.
//
// Copy this file to network_config.local.h (same directory) and fill in the
// values. network_config.local.h is gitignored on purpose: credentials and
// deployment addresses must not enter Git. The empty values below are also
// the tracked fallback in config.h, so the project builds and links with no
// local header at all; the firmware then stays disarmed and never attempts a
// WiFi association or agent connection.
//
// Remote builds sync the working tree with rsync, so a local header present
// here is copied to the build host even though Git ignores it.

// WiFi network shared with the host that runs the micro-ROS agent.
#define FINGER_WIFI_SSID ""
#define FINGER_WIFI_PASSWORD ""

// micro-ROS agent host address as seen from the ESP32 (UDP port stays 8888).
#define FINGER_AGENT_IP ""

// 1..3 SNTP servers (DNS names or IP strings). Use "" for an unused slot;
// at least one reachable server is required to stamp IMU/motor state and arm.
#define FINGER_NTP_SERVERS {"", "", ""}
