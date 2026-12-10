//
//   Volvo Penta CANbus to SignalK via MQTT Gateway
//
//   Filename        :   VP-CanBus-MQTT-Interface.ino
//   Description     :   Sends boat engine data to MQTT Gateway
//   Date            :   22/05/2026
//   Author          :   Simon Thompson
//   Copyright       :   Simon Thompson 2026
//                   :   Buhhe 2021
//   Dependencies    :   Arduino IDE, ESP32 board support, MCP_CAN library, SPI library, WiFi library, PubSubClient library
//   License         :   GNU Lesser General Public License v2.1 or later
//   Repository      :   https://github.com/st599/VolvoPenta-MQTT_Interface 
//   Based on        :   This code is based on the work of Buhhe and has been modified to 
//                       read specific J1939 data from the Volvo Penta CANbus and send it to a SignalK server. 
//                       The original code can be found at https://github.com/buhhe/VolvoPenta-N2K_Interface.


/*
  This code is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
  This code is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.
  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/


//
//   SYSTEM IMPORTS
//
#include <Arduino.h>
#include <mcp_can.h>
#include <SPI.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <esp_task_wdt.h>

//
//  AUTHOR IMPORTS
//
#if __has_include("secrets.h")
#include "secrets.h"              // Wi-Fi and MQTT credentials, not committed
#else
#error "secrets.h not found: copy secrets.example.h to secrets.h and fill in your Wi-Fi and MQTT details"
#endif

//
//  GLOBAL CONSTANTS
//
const char *ssid = WIFI_SSID;           // Set in secrets.h
const char *password = WIFI_PASSWORD;   // Set in secrets.h
const char *mqtt_user = MQTT_USER;      // Set in secrets.h; "" for an anonymous broker
const char *mqtt_pass = MQTT_PASSWORD;  // Set in secrets.h
const char *mqtt_broker = "192.168.0.1";  // MQTT broker address (e.g., IP address or hostname of the SignalK server)
const int mqtt_port = 1883; // MQTT broker port (default is 1883 for non-secure connections)
WiFiClient espClient; // Create a WiFi client for MQTT communication
PubSubClient client(espClient); // Create an MQTT client using the WiFi client
char mqttClientId[32];          // Unique client ID, built from the MAC address in setup()
char mqttStatusTopic[96];       // Full status topic, built in setup()
const unsigned long mqttRetryIntervalMs = 5000;  // Minimum time between MQTT connection attempts
const unsigned long wifiRetryIntervalMs = 30000; // Restart the Wi-Fi connection if still down after this long
const uint32_t watchdogTimeoutMs = 10000;        // Reboot if loop() stops running for this long


// CAN bus speed and MCP2515 crystal. Set MCP_CRYSTAL to the marking on the module's crystal.
// J1939 (Volvo Penta EVC) normally runs at 250 kbit/s. An 8 MHz module set to
// "16 MHz / 500k" actually runs at 250k, so these values may already give 250k on the bus.
// See issue #5 and the README before changing them.
#define CAN_BITRATE      CAN_500KBPS   // CAN_250KBPS or CAN_500KBPS
#define CAN_BITRATE_NAME "500 kbit/s"
#define MCP_CRYSTAL      MCP_16MHZ     // MCP_8MHZ or MCP_16MHZ
#define MCP_CRYSTAL_NAME "16 MHz"

constexpr uint8_t CAN0_INT = 17;  // MCP2515 INT pin
MCP_CAN CAN0(5);                  // MCP2515 CS pin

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
// The bridge's plugin settings page shows the id it is using.
const char signalkSystemId[] = "123456789";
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

void setup() {
  // Initialize serial communication, WiFi connection, and CAN bus
  Serial.begin(115200);
  delay(50);

  // Start connecting to WiFi (doesn't wait)
  setup_wifi();

  //  Initialize CAN bus
  Serial.printf("CAN config: %s, MCP2515 crystal %s\n", CAN_BITRATE_NAME, MCP_CRYSTAL_NAME);
  if(CAN0.begin(MCP_ANY, CAN_BITRATE, MCP_CRYSTAL) == CAN_OK) // Initialize MCP2515 with the masks and filters disabled.
    Serial.println("MCP2515 Initialized Successfully");
  else
  {
    Serial.println("Error Initializing MCP2515, restarting in 5 s...");
    delay(5000);
    ESP.restart();
  }

  CAN0.setMode(MCP_LISTENONLY);   // Set operation mode to listen only. We don't want to write anything to the VP CAN-Bus
  pinMode(CAN0_INT, INPUT);       // Configuring pin for INT input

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
  long unsigned int PGN;
  unsigned char len = 0;
  unsigned char Data[16];

  esp_task_wdt_reset();           // Tell the watchdog loop() is still running
  wifiKeepAlive();                // Restart Wi-Fi if it has been down too long
  mqttEnsureConnected();          // (Re)connect to the broker if needed, without blocking
  client.loop();                  // Service the MQTT connection (keep-alives, incoming packets)

  if(!digitalRead(CAN0_INT))                  // If CAN0_INT pin is low, read receive buffer
  {
    if (CAN0.readMsgBuf(&PGN, &len, Data) != CAN_OK)   // Read data: len = data length, buf = data byte(s)
      PGN = 0;                                // No frame after all: match no case below
    else
      PGN = (PGN>>8)&0xFFFF;                  // get the PGN
    uint32_t now = millis();

    switch(PGN)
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

  publishEngineValues();          // Publish each fresh value at its own rate
} 
