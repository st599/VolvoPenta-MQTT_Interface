//
//   Volvo Penta CANbus to SignalK via MQTT Gateway
//
//   Filename        :   VP-CanBus-MQTT-Interface.ino
//   Description     :   Sends boat engine data to MQTT Gateway
//   Date            :   22/05/2026
//   Author          :   Simon Thompson
//   Copyright       :   Simon Thompson 2026
//                   :   Buhhe 2021
//   Hardware        :   Waveshare ESP32-S3-CAN-2CH (CAN_1 terminal = ESP32-S3 built-in TWAI controller)
//   Dependencies    :   Arduino IDE, ESP32 board support (esp32 by Espressif, 3.x or 4.x), PubSubClient library
//   License         :   GNU General Public License v3 or later (see LICENSE)
//   Repository      :   https://github.com/st599/VolvoPenta-MQTT_Interface 
//   Based on        :   This code is based on the work of Buhhe and has been modified to 
//                       read specific J1939 data from the Volvo Penta CANbus and send it to a SignalK server. 
//                       The original code can be found at https://github.com/buhhe/VolvoPenta-N2K_Interface.


/*
  This program is free software: you can redistribute it and/or modify
  it under the terms of the GNU General Public License as published by
  the Free Software Foundation, either version 3 of the License, or
  (at your option) any later version.
  This program is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
  GNU General Public License for more details.
  You should have received a copy of the GNU General Public License
  along with this program.  If not, see <https://www.gnu.org/licenses/>.
*/


//
//   SYSTEM IMPORTS
//
#include <Arduino.h>
#include "driver/twai.h"         // ESP32 built-in CAN controller (TWAI). Core 4.x warns that it is deprecated; it still works.
#include <WiFi.h>
#include <PubSubClient.h>
#include <esp_task_wdt.h>

//
//  AUTHOR IMPORTS
//
#if __has_include("secrets.h")
#include "secrets.h"              // Per-vessel settings and credentials, not committed
#else
#error "secrets.h not found: copy secrets.example.h to secrets.h and fill in your vessel's settings"
#endif

// Per-vessel settings from secrets.h. The system id is required; the rest have defaults.
#ifndef SIGNALK_SYSTEM_ID
#error "SIGNALK_SYSTEM_ID not set: add it to secrets.h (your MMSI, see secrets.example.h)"
#endif
#ifndef MQTT_BROKER
#define MQTT_BROKER "192.168.0.1"
#endif
#ifndef MQTT_PORT
#define MQTT_PORT 1883
#endif
#ifndef CAN_BITRATE_KBPS
#define CAN_BITRATE_KBPS 250              // 250 or 500
#endif

//
//  GLOBAL CONSTANTS
//
const char *ssid = WIFI_SSID;           // Set in secrets.h
const char *password = WIFI_PASSWORD;   // Set in secrets.h
const char *mqtt_user = MQTT_USER;      // Set in secrets.h; "" for an anonymous broker
const char *mqtt_pass = MQTT_PASSWORD;  // Set in secrets.h
const char *mqtt_broker = MQTT_BROKER;  // Set in secrets.h; default 192.168.0.1 (often the Signal K server)
const int mqtt_port = MQTT_PORT;        // Set in secrets.h; default 1883 (non-TLS)
WiFiClient espClient; // Create a WiFi client for MQTT communication
PubSubClient client(espClient); // Create an MQTT client using the WiFi client
char mqttClientId[32];          // Unique client ID, built from the MAC address in setup()
char mqttStatusTopic[96];       // Full status topic, built in setup()
const unsigned long mqttRetryIntervalMs = 5000;  // Minimum time between MQTT connection attempts
const unsigned long wifiRetryIntervalMs = 30000; // Restart the Wi-Fi connection if still down after this long
const uint32_t watchdogTimeoutMs = 10000;        // Reboot if loop() stops running for this long


// CAN bus: the CAN_1 terminal of the Waveshare ESP32-S3-CAN-2CH, which is wired
// (through a digital isolator and transceiver) to the ESP32-S3's TWAI controller.
// J1939 (Volvo Penta EVC) normally runs at 250 kbit/s. CAN_BITRATE_KBPS defaults to
// 250 above and can be set to 500 in secrets.h. See issue #5 and the README.
constexpr gpio_num_t CAN_TX_PIN = GPIO_NUM_15;  // Never driven: the controller runs listen-only
constexpr gpio_num_t CAN_RX_PIN = GPIO_NUM_16;
constexpr uint8_t canMaxFramesPerLoop = 32;     // Frames handled per loop() before servicing MQTT again

// Serial debug output: 1 prints decoded values (each at most once a second) and
// every MQTT publish; 0 prints only start-up, connection and error messages.
#define DEBUG 1

#if DEBUG
#define debugPrintf(...) Serial.printf(__VA_ARGS__)
// Print at most once every ms milliseconds from this call site.
#define debugPrintfEvery(ms, ...) do {                         \
    static uint32_t lastDebugMs = 0;                           \
    uint32_t debugNow = millis();                              \
    if (lastDebugMs == 0 || debugNow - lastDebugMs >= (ms)) {  \
      lastDebugMs = debugNow;                                  \
      Serial.printf(__VA_ARGS__);                              \
    }                                                          \
  } while (0)
#else
#define debugPrintf(...) do {} while (0)
#define debugPrintfEvery(ms, ...) do {} while (0)
#endif

// Topics follow the signalk-mqtt-bridge plugin (https://github.com/iuriaranda/signalk-mqtt-bridge):
//   W/signalk/<systemId>/vessels/self/<path>   with a plain number as the payload.
// "W/" means "write a delta to Signal K". The bridge ignores any message whose
// <systemId> doesn't match its own, so this must match exactly.
const char mqttPrefix[] = "W/signalk/";
// The bridge's system id: your MMSI if one is set in the Signal K server's vessel
// settings (MMSI takes priority), otherwise the last part of the server's UUID.
// The bridge's plugin settings page shows the id it is using. Set in secrets.h.
const char signalkSystemId[] = SIGNALK_SYSTEM_ID;
static_assert(sizeof(signalkSystemId) > 1, "SIGNALK_SYSTEM_ID is empty: set it to your MMSI in secrets.h");
const char runTimeTopic[] = "/vessels/self/propulsion/main/runTime"; // MQTT topic for engine hours
const char coolantTemperatureTopic[] = "/vessels/self/propulsion/main/coolantTemperature"; // MQTT topic for coolant temperature
const char alternatorVoltageTopic[] = "/vessels/self/propulsion/main/alternatorVoltage"; // MQTT topic for alternator voltage
const char statusTopic[] = "/gateway/status"; // Retained "online"/"offline"; "offline" is the MQTT Last Will
const char revolutionsTopic[] = "/vessels/self/propulsion/main/revolutions"; // MQTT topic for Revolutions (Hz)

constexpr double celsiusToKelvin = 273.15;   // Add to degC to get K
constexpr double hoursToSeconds  = 3600.0;   // Multiply hours by this to get seconds
constexpr double rpmToHz         = 1.0 / 60.0;  // Multiply RPM by this to get Hz

// Latest decoded engine values. Each CAN frame arrives in its own call to loop(),
// so this must live outside loop() to keep values between frames.
// last*Ms is the millis() time the value was last decoded (0 = never).
struct EngineState {
  float rpmHz;       uint32_t lastRpmMs;
  double runTimeS;   uint32_t lastHoursMs;
  float coolantK;    uint32_t lastCoolantMs;
  float alternatorV; uint32_t lastAltMs;
} engine;
const uint32_t valueMaxAgeMs = 3000;  // A value not decoded for this long is stale and is not published

// Rate limit for one published value.
struct PublishSlot {
  const char *leaf;          // Topic suffix after <mqttPrefix><signalkSystemId>
  uint32_t intervalMs;       // Minimum time between publishes
  uint8_t decimals;          // Decimal places in the payload
  bool retain;               // Retained? Only for values still meaningful with the engine off
  uint32_t lastPublishedMs;  // millis() of the last publish (0 = never)
};

PublishSlot rpmSlot     = { revolutionsTopic,        1000, 3, false, 0 };  // 3 decimals: 0.001 Hz = 0.06 rpm
PublishSlot coolantSlot = { coolantTemperatureTopic, 2000, 1, false, 0 };
PublishSlot voltSlot    = { alternatorVoltageTopic,  2000, 2, false, 0 };
PublishSlot hoursSlot   = { runTimeTopic,           60000, 0, true,  0 };

//
//   FUNCTION DEFINITIONS
//

// J1939-71 validity: raw values above these limits mean 'not available' (0xFF..)
// or 'error' (0xFE..) and must not be used as readings.
inline bool valid8 (uint8_t  v) { return v <= 0xFA; }
inline bool valid16(uint16_t v) { return v <= 0xFAFF; }
inline bool valid32(uint32_t v) { return v <= 0xFAFFFFFF; }

// Format a raw 0.05 V/bit J1939 voltage as "12.34", or "n/a" if not valid.
void formatVolts(char *buf, size_t size, uint16_t raw) {
  if (valid16(raw)) snprintf(buf, size, "%.2f", raw / 20.0);
  else              snprintf(buf, size, "n/a");
}

// Log Wi-Fi connects and drops. Runs in the Wi-Fi event task.
void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_GOT_IP:
      Serial.printf("WiFi connected, IP address %s\n", WiFi.localIP().toString().c_str());
      break;
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED:
      Serial.printf("WiFi disconnected, reason %d\n", info.wifi_sta_disconnected.reason);
      break;
    default:
      break;
  }
}

// Start connecting to Wi-Fi without waiting for it. The ESP32 reconnects by
// itself after a drop; wifiKeepAlive() is a backstop in case it gives up.
void setup_wifi() {
  Serial.printf("Connecting to WiFi %s\n", ssid);
  WiFi.onEvent(onWiFiEvent);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.begin(ssid, password);
}

// If Wi-Fi has been down for wifiRetryIntervalMs, start the connection again.
void wifiKeepAlive() {
  static unsigned long downSinceMs = 0;
  if (WiFi.status() == WL_CONNECTED) {
    downSinceMs = 0;
    return;
  }
  unsigned long now = millis();
  if (downSinceMs == 0) {
    downSinceMs = now;
  } else if (now - downSinceMs >= wifiRetryIntervalMs) {
    Serial.println("WiFi still down, restarting connection");
    WiFi.disconnect();
    WiFi.begin(ssid, password);
    downSinceMs = now;
  }
}

// Set the task watchdog to watchdogTimeoutMs and watch loop()'s task.
// The ESP32 core has already started the watchdog, so reconfigure it.
void setupWatchdog() {
  esp_task_wdt_config_t config = {
    .timeout_ms = watchdogTimeoutMs,
    .idle_core_mask = 1 << 0,     // Also watch core 0's idle task, as the core does by default
    .trigger_panic = true,        // Reboot when it fires
  };
  if (esp_task_wdt_reconfigure(&config) != ESP_OK)
    esp_task_wdt_init(&config);
  esp_task_wdt_add(NULL);         // Watch the task that runs loop()
}

// Connect to the MQTT broker if not already connected.
// Non-blocking between attempts: tries at most once every mqttRetryIntervalMs,
// so CAN reading carries on while the broker is unreachable.
// Returns true if connected.
bool mqttEnsureConnected() {
  static bool attempted = false;
  static unsigned long lastAttemptMs = 0;

  if (client.connected()) return true;
  if (WiFi.status() != WL_CONNECTED) return false;

  unsigned long now = millis();
  if (attempted && now - lastAttemptMs < mqttRetryIntervalMs) return false;
  attempted = true;
  lastAttemptMs = now;

  Serial.printf("Connecting to MQTT broker %s:%d as %s... ", mqtt_broker, mqtt_port, mqttClientId);
  // Last Will: if the gateway drops off without disconnecting, the broker sets status to "offline".
  const char *user = mqtt_user[0] ? mqtt_user : NULL;   // NULL = connect without a login
  const char *pass = mqtt_user[0] ? mqtt_pass : NULL;
  if (client.connect(mqttClientId, user, pass, mqttStatusTopic, 1, true, "offline")) {
    Serial.println("connected");
    client.publish(mqttStatusTopic, "online", true);
    return true;
  }
  Serial.printf("failed, state=%d\n", client.state());
  return false;
}

// Publish one value to <mqttPrefix><signalkSystemId><leaf>, logging any failure.
void publishValue(const char *leaf, double v, uint8_t decimals, bool retain) {
  char topic[160];
  char payload[24];
  snprintf(topic, sizeof(topic), "%s%s%s", mqttPrefix, signalkSystemId, leaf);
  snprintf(payload, sizeof(payload), "%.*f", decimals, v);
  if (client.publish(topic, payload, retain))
    debugPrintf("MQTT %s = %s\n", leaf, payload);
  else
    Serial.printf("MQTT publish failed: %s (state=%d)\n", topic, client.state());
}

// Publish v if it was decoded within valueMaxAgeMs and the slot's interval has passed.
void publishIfDue(PublishSlot &slot, double v, uint32_t lastDecodedMs, uint32_t now) {
  if (lastDecodedMs == 0 || now - lastDecodedMs >= valueMaxAgeMs) return;    // Never seen, or stale
  if (slot.lastPublishedMs != 0 && now - slot.lastPublishedMs < slot.intervalMs) return;
  slot.lastPublishedMs = now;
  publishValue(slot.leaf, v, slot.decimals, slot.retain);
}

// Publish every value that is fresh and due. Each value goes at its own rate.
void publishEngineValues() {
  if (!client.connected()) return;
  uint32_t now = millis();
  publishIfDue(rpmSlot,     engine.rpmHz,    engine.lastRpmMs,     now);
  publishIfDue(coolantSlot, engine.coolantK, engine.lastCoolantMs, now);
  publishIfDue(voltSlot,    engine.alternatorV, engine.lastAltMs,  now);
  publishIfDue(hoursSlot,   engine.runTimeS, engine.lastHoursMs,   now);

  // When engine speed stops arriving, publish 0 once so displays go back to idle.
  static bool rpmLive = false;
  bool rpmFresh = engine.lastRpmMs != 0 && now - engine.lastRpmMs < valueMaxAgeMs;
  if (rpmFresh) {
    rpmLive = true;
  } else if (rpmLive) {
    rpmLive = false;
    publishValue(rpmSlot.leaf, 0, rpmSlot.decimals, rpmSlot.retain);
  }
}

// Start the TWAI controller in listen-only mode: it never transmits or ACKs,
// so it can't disturb the engine bus. Restarts the board if the driver won't start.
void setupCan() {
  twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(CAN_TX_PIN, CAN_RX_PIN, TWAI_MODE_LISTEN_ONLY);
  g.rx_queue_len = 64;            // Room for bursts while loop() is busy with Wi-Fi or MQTT
  g.tx_queue_len = 0;             // Never transmits
#if CAN_BITRATE_KBPS == 250
  twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS();
#elif CAN_BITRATE_KBPS == 500
  twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS();
#else
#error "CAN_BITRATE_KBPS must be 250 or 500"
#endif
  twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

  Serial.printf("CAN config: %d kbit/s, listen-only, TX GPIO %d, RX GPIO %d\n",
                CAN_BITRATE_KBPS, (int)CAN_TX_PIN, (int)CAN_RX_PIN);
  if (twai_driver_install(&g, &t, &f) == ESP_OK && twai_start() == ESP_OK) {
    Serial.println("CAN (TWAI) started");
    return;
  }
  Serial.println("Error starting CAN (TWAI), restarting in 5 s...");
  delay(5000);
  ESP.restart();
}

// J1939 29-bit identifier -> PGN. PDU1 messages (PF < 240) carry a destination
// address in the PS byte, which is not part of the PGN.
uint32_t j1939Pgn(uint32_t id) {
  uint32_t pgn = (id >> 8) & 0x3FFFF;   // EDP, DP, PF, PS
  uint8_t pf = (pgn >> 8) & 0xFF;
  if (pf < 240) pgn &= 0x3FF00;
  return pgn;
}

// Decode one CAN frame into engine.
void handleFrame(const twai_message_t &m) {
  if (!m.extd || m.rtr) return;           // J1939 uses 29-bit data frames only
  if (m.data_length_code < 8) return;     // All the PGNs below are 8-byte frames
  const uint8_t *Data = m.data;
  uint32_t now = millis();

  switch (j1939Pgn(m.identifier))
  {
    case 61444: {
                uint16_t raw = Data[3] | Data[4] << 8;                      // SPN 190 Engine Speed, 0.125 rpm/bit
                if (!valid16(raw)) break;
                engine.rpmHz = raw / 8.0 * rpmToHz;                         // get revolutions, convert RPM to Hz
                engine.lastRpmMs = now;
                debugPrintfEvery(1000, "Revolutions (Hz): %.3f\n", engine.rpmHz);
                break;
                }
    case 65253: {
                // SPN 247 Total Engine Hours: 4 bytes, little-endian, 0.05 h/bit.
                uint32_t raw = (uint32_t)Data[0]       | (uint32_t)Data[1] << 8 |
                               (uint32_t)Data[2] << 16 | (uint32_t)Data[3] << 24;
                if (!valid32(raw)) break;
                double engineHours = raw * 0.05;                            // get engine hours
                engine.runTimeS = engineHours * hoursToSeconds;             // convert engine hours to seconds
                engine.lastHoursMs = now;
                debugPrintfEvery(1000, "Engine Hours: %.2f\n", engineHours);
                break;
                }
    case 65262: if (!valid8(Data[0])) break;                                // SPN 110 Coolant Temperature, 1 degC/bit, -40 offset
                engine.coolantK = Data[0] - 40 + celsiusToKelvin;           // get coolant temperature
                engine.lastCoolantMs = now;
                debugPrintfEvery(1000, "Coolant Temperature: %.2f\n", engine.coolantK);
                break;
    case 65271: {
                // VEP1 holds three voltages, each 2 bytes at 0.05 V/bit:
                //   bytes 3-4 SPN 167 charging system (alternator) potential  <- published
                //   bytes 5-6 SPN 168 battery potential / power input         (logged only)
                //   bytes 7-8 SPN 158 keyswitch battery potential             (logged only)
                // Not every MDI fills in all three; invalid ones are logged as n/a.
                uint16_t rawAlt = Data[2] | Data[3] << 8;
#if DEBUG
                uint16_t rawBat = Data[4] | Data[5] << 8;
                uint16_t rawKey = Data[6] | Data[7] << 8;
                char alt[8], bat[8], key[8];
                formatVolts(alt, sizeof(alt), rawAlt);
                formatVolts(bat, sizeof(bat), rawBat);
                formatVolts(key, sizeof(key), rawKey);
                debugPrintfEvery(1000, "Voltages: alternator %s  battery %s  keyswitch %s\n", alt, bat, key);
#endif
                if (!valid16(rawAlt)) break;
                engine.alternatorV = rawAlt / 20.0;                         // get alternator voltage
                engine.lastAltMs = now;
                break;
                }
  }
}

// Log CAN controller problems: frames lost because the receive queue was full,
// and bus errors (often a wrong bit rate or swapped CAN H/L). Checked every 10 s.
void canHealthCheck() {
  static uint32_t lastCheckMs = 0, lastMissed = 0, lastOverrun = 0, lastBusErr = 0;
  uint32_t now = millis();
  if (now - lastCheckMs < 10000) return;
  lastCheckMs = now;
  twai_status_info_t st;
  if (twai_get_status_info(&st) != ESP_OK) return;
  if (st.rx_missed_count != lastMissed || st.rx_overrun_count != lastOverrun)
    Serial.printf("CAN: %lu frames dropped (queue full), %lu overruns, since start-up\n",
                  (unsigned long)st.rx_missed_count, (unsigned long)st.rx_overrun_count);
  if (st.bus_error_count != lastBusErr)
    Serial.printf("CAN: %lu bus errors since start-up - check bit rate and CAN H/L wiring\n",
                  (unsigned long)st.bus_error_count);
  lastMissed = st.rx_missed_count;
  lastOverrun = st.rx_overrun_count;
  lastBusErr = st.bus_error_count;
}

void setup() {
  // Initialize serial communication, WiFi connection, and CAN bus
  Serial.begin(115200);
  delay(50);

  // Start connecting to WiFi (doesn't wait)
  setup_wifi();

  setupCan();                     // Start the CAN controller (listen-only)

  // Initialize MQTT client
  uint8_t mac[6];
  WiFi.macAddress(mac);
  snprintf(mqttClientId, sizeof(mqttClientId), "vp-gateway-%02x%02x%02x", mac[3], mac[4], mac[5]);
  snprintf(mqttStatusTopic, sizeof(mqttStatusTopic), "%s%s%s", mqttPrefix, signalkSystemId, statusTopic);
  client.setServer(mqtt_broker, mqtt_port);
  client.setSocketTimeout(2);     // Seconds to wait for the broker's reply, so a dead broker doesn't stall CAN reading for long

  setupWatchdog();
}


//
//   MAIN LOOP: read CAN messages and process them
//
void loop()
{
  esp_task_wdt_reset();           // Tell the watchdog loop() is still running
  wifiKeepAlive();                // Restart Wi-Fi if it has been down too long
  mqttEnsureConnected();          // (Re)connect to the broker if needed, without blocking
  client.loop();                  // Service the MQTT connection (keep-alives, incoming packets)

  // Drain the receive queue without waiting (at most canMaxFramesPerLoop frames per pass).
  twai_message_t m;
  for (uint8_t i = 0; i < canMaxFramesPerLoop && twai_receive(&m, 0) == ESP_OK; i++)
    handleFrame(m);
  canHealthCheck();

  publishEngineValues();          // Publish each fresh value at its own rate
}
