// Copy this file to secrets.h (in the same folder) and fill in your own values.
// secrets.h holds everything that differs from one vessel to another, so the
// sketch itself is the same on every boat. It is listed in .gitignore, so it is
// never committed.

#pragma once

#define WIFI_SSID     "your-wifi-name"
#define WIFI_PASSWORD "your-wifi-password"

// MQTT login. Leave both as "" if the broker allows anonymous clients.
#define MQTT_USER     ""
#define MQTT_PASSWORD ""

// Signal K system id: the Signal K MQTT bridge's id, normally your MMSI (for
// example "123456789"). The bridge's plugin settings page shows the id it uses.
// Required: the sketch won't compile while this is empty.
#define SIGNALK_SYSTEM_ID ""

// MQTT broker (often the Signal K server). Optional: defaults to 192.168.0.1:1883.
// #define MQTT_BROKER   "192.168.0.1"
// #define MQTT_PORT     1883

// CAN bus speed, 250 or 500 kbit/s. Optional: defaults to 250 (see README, issue #5).
// #define CAN_BITRATE_KBPS 250
