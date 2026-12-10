# Volvo Penta CAN bus → MQTT / Signal K gateway

An ESP32 sketch that listens to the J1939 data on a Volvo Penta engine
CAN bus (EVC / MDI) and publishes engine data over Wi-Fi to an MQTT broker,
so a Signal K server (or anything else that can read MQTT) can use it.

The interface runs in **listen-only** mode: it never transmits on the engine bus.

This project builds on Buhhe's
[VolvoPenta-N2K_Interface](https://github.com/buhhe/VolvoPenta-N2K_Interface),
which forwarded the same data to an NMEA 2000 network. This version swaps the
NMEA 2000 output for MQTT over Wi-Fi. Buhhe's original hardware notes are in
[20211215 J1939-N2K.pdf](20211215%20J1939-N2K.pdf).

> **Status: experimental.** See [AUDIT.md](AUDIT.md) and the
> [issue tracker](https://github.com/st599/VolvoPenta-MQTT_Interface/issues) for known
> defects. The sketch does not yet connect to the MQTT broker (#2).

> **Disclaimer:** these wiring details come from one boat. Check every pin
> on your own engine harness with a meter before you connect anything. You are
> responsible for any damage to your engine electronics or vessel systems.

---

## What it publishes

| Data | J1939 PGN (SPN) | Signal K path | Unit sent |
|---|---|---|---|
| Engine speed | 61444 EEC1 (SPN 190) | `propulsion.main.revolutions` | Hz |
| Engine hours | 65253 HOURS (SPN 247) | `propulsion.main.runTime` | s |
| Coolant temperature | 65262 ET1 (SPN 110) | `propulsion.main.coolantTemperature` | K |
| Alternator voltage | 65271 VEP1 (SPN 167) | `propulsion.main.alternatorVoltage` | V |

PGN 65271 also carries battery potential (SPN 168) and keyswitch battery potential
(SPN 158). These are printed on Serial with the alternator voltage but not published
yet: not every Volvo Penta MDI fills in all three, so check the Serial output first.

The values are in Signal K's SI units. Each value is published as a plain
number string to:

```
W/signalk/<systemId>/vessels/self/propulsion/main/<value>
```

for example `W/signalk/123456789/vessels/self/propulsion/main/coolantTemperature`.

| Value | Published every | Retained |
|---|---|---|
| `revolutions` | 1 s | No |
| `coolantTemperature` | 2 s | No |
| `alternatorVoltage` | 2 s | No |
| `runTime` | 60 s | Yes, so the hours are still there with the engine off |

A value is only published while its CAN message keeps arriving (within the last
3 s). When engine speed stops arriving, `revolutions` is published as `0` once so
displays go back to idle.

### Gateway status

`W/signalk/<systemId>/gateway/status` is retained and reads `online` while the gateway
is connected. It is set as the MQTT Last Will, so the broker changes it to
`offline` if the gateway loses power or drops off the network. The bridge ignores
this topic (it isn't a Signal K path), so it doesn't reach Signal K; watch it with
`mosquitto_sub` or a dashboard.

### Clearing old retained values

Earlier versions of the sketch retained every value, so a broker may still hold a
stale RPM, temperature or voltage. Clear them once by publishing an empty retained
message to each topic (replace the system id and broker address):

```sh
for v in revolutions coolantTemperature alternatorVoltage; do
  mosquitto_pub -h 192.168.0.1 -r -n -t "W/signalk/123456789/vessels/self/propulsion/main/$v"
done
```

### Signal K side: signalk-mqtt-bridge

The topics are written for the
[signalk-mqtt-bridge](https://github.com/iuriaranda/signalk-mqtt-bridge) Signal K
server plugin. It subscribes to `W/signalk/<systemId>/#` on the same broker and
turns each message into a Signal K delta: `vessels/self` becomes your own vessel,
the rest of the topic becomes the path, and the payload is read as a number.

`<systemId>` must match the bridge's own id exactly, or it ignores the messages:

- If an **MMSI** is set in the Signal K server's vessel settings, the id is the
  MMSI (for example `123456789`). The MMSI takes priority over the UUID.
- Otherwise it is the last part of the server's UUID, for example `4881db477e55`
  from `urn:mrn:signalk:uuid:2bb1928e-3118-415e-b242-4881db477e55`.

The bridge's plugin settings page shows the id it is using. You can also read it
from the broker, as the bridge publishes it when it connects:

```sh
mosquitto_sub -h 192.168.0.1 -v -t 'N/signalk/+/system/Serial'
```

Set `signalkSystemId` in the sketch to that value.

---

## Hardware

### Recommended: ESP32 with a built-in CAN controller

Every current ESP32 (ESP32, S2, S3, C3, C6) has a built-in CAN 2.0B controller,
which Espressif calls **TWAI**. With TWAI, the only extra part you need is a
3.3 V CAN transceiver. That means fewer parts, no 5 V logic on the ESP32's pins,
and no SPI wiring.

| Part | Suggested |
|---|---|
| Microcontroller | **ESP32-S3** dev board (e.g. ESP32-S3-DevKitC-1). A classic ESP32-WROOM-32 DevKit also works. |
| CAN transceiver | **SN65HVD230** (or SN65HVD231/232): 3.3 V, connects directly to the TWAI TX/RX pins |
| Power | Automotive-rated buck converter, 9–36 V in → 5 V out, with reverse-polarity and transient protection |
| All-in-one option | A board that combines an ESP32-S3, a CAN transceiver and a wide-input (about 7–36 V) supply, such as the Waveshare ESP32-S3-RS485-CAN. Check the input range in the datasheet before you buy. |

See [AUDIT.md § Platform recommendation](AUDIT.md#platform-recommendation) for the reasoning.

> **Why a transceiver when the gateway only listens?** The CAN controller (TWAI or
> MCP2515) works with logic-level TX/RX signals. The transceiver converts the
> differential CAN-H/CAN-L bus into the logic-level RX signal, so it's needed to
> *receive* as well as to send. Listen-only mode just stops the controller driving TX.
> Unlike Buhhe's N2K version, there is no second transceiver: the output goes over Wi-Fi.

### Current sketch: ESP32 + MCP2515 module

The sketch as written uses an external MCP2515 SPI CAN controller (the common
blue "MCP2515 + TJA1050" module):

| MCP2515 module | ESP32 GPIO |
|---|---|
| CS | 5 |
| INT | 17 |
| SCK | 18 |
| SI (MOSI) | 23 |
| SO (MISO) | 19 |
| VCC | see warning below |
| GND | GND |

> **Warning:** the TJA1050 on these modules needs 5 V. If the MCP2515 also runs at 5 V,
> its SO and INT outputs drive 5 V into the ESP32's 3.3 V-only inputs, which can
> damage the ESP32. Power the MCP2515 from 3.3 V and the TJA1050 from 5 V (this
> needs a board modification), or use the TWAI option above.

Also check the crystal on your module (the silver can marked `8.000` or `16.000`).
Many are **8 MHz**, but the sketch is set for 16 MHz. See [CAN bit rate and crystal](#can-bit-rate-and-crystal).

---

## Wiring to the engine

The engine data comes from the 6-pin **Deutsch DT** connector between the
engine harness and the tachometer/display. Make a Y-cable (one male and one
female DT06/DT04 6-pin plug) so the interface sits in parallel with the gauge.

### Deutsch 6-pin pinout (as found on the original boat)

| Pin | Function |
|---|---|
| 1 | not used |
| 2 | CAN Low |
| 3 | not used |
| 4 | GND (−) |
| 5 | CAN High |
| 6 | Supply (+) |

> **Measure pin 6 before you rely on it.** Buhhe's PDF labels it "+5 V" in one
> place and says it needs a 12 V → 5 V step-down in another. On a 12 V boat,
> expect up to about 14.4 V while charging, plus transients. Always feed the ESP32
> through a proper buck converter.

### Y-cable colour codes (as built on the original boat)

**Twin-wire side** (the end that carries both the harness and the gauge leg):

| Pin | Colour | Function |
|---|---|---|
| 1 | brown (single) | not used |
| 2 | blue (double) | CAN Low |
| 3 | white (single) | not used |
| 4 | black (double) | GND |
| 5 | yellow (double) | CAN High |
| 6 | red (double) | Supply + |

**Single-wire side** (to the interface):

| Pin | Colour | Function |
|---|---|---|
| 1 | blue | CAN Low |
| 2 | — | not connected |
| 3 | yellow | CAN High |
| 4 | black | GND |
| 5 | — | not connected |
| 6 | red | Supply + |

The engine bus is already terminated. **Do not add a 120 Ω terminator** on the
interface side; remove or disable the one fitted to your transceiver module.

---

## Software

### Libraries

| Library | Source |
|---|---|
| ESP32 Arduino core | Boards Manager → *esp32* by Espressif |
| MCP_CAN | [coryjfowler/MCP_CAN_lib](https://github.com/coryjfowler/MCP_CAN_lib) |
| PubSubClient | Library Manager → *PubSubClient* by Nick O'Leary |

`SPI` and `WiFi` are part of the ESP32 core.

### Configuration

Credentials go in `secrets.h`, which is git-ignored so it is never committed.
Copy the example and fill it in:

```sh
cp secrets.example.h secrets.h
```

| In `secrets.h` | Meaning |
|---|---|
| `WIFI_SSID`, `WIFI_PASSWORD` | Wi-Fi network |
| `MQTT_USER`, `MQTT_PASSWORD` | MQTT login. Leave both `""` if the broker allows anonymous clients. |

The sketch won't compile without `secrets.h`, and says so.

Everything else is a constant at the top of `VP-CanBus-MQTT-Interface.ino`:

| Constant | Meaning |
|---|---|
| `mqtt_broker`, `mqtt_port` | MQTT broker (often the Signal K server) |
| `signalkSystemId` | The bridge's system id, normally your MMSI. See [Signal K side](#signal-k-side-signalk-mqtt-bridge). |
| `CAN_BITRATE`, `MCP_CRYSTAL` | Bus speed and MCP2515 crystal. See below. |
| `DEBUG` | `1` (default) prints decoded values on Serial, each at most once a second, and every MQTT publish. `0` prints only start-up, connection and error messages. |

### CAN bit rate and crystal

J1939, which Volvo Penta EVC systems use, normally runs at **250 kbit/s**. The
sketch currently uses `CAN_500KBPS` with `MCP_16MHZ`, inherited from the upstream
project. On a module with an **8 MHz** crystal that setting actually runs at
250 kbit/s, which is probably why it works there.

| Crystal on your module | Set |
|---|---|
| 16 MHz | `CAN_BITRATE CAN_250KBPS`, `MCP_CRYSTAL MCP_16MHZ` |
| 8 MHz | `CAN_BITRATE CAN_250KBPS`, `MCP_CRYSTAL MCP_8MHZ` |

Update the `*_NAME` strings to match. Both settings are printed on Serial at
start-up. To confirm the real bus speed, measure one bit with a scope or CAN
analyser: **4 µs = 250 kbit/s**, 2 µs = 500 kbit/s. This is tracked in issue #5.

### Build and flash

1. Install the libraries above.
2. Select your board (e.g. *ESP32 Dev Module*) and port.
3. Upload, then open the Serial Monitor at **115200 baud**.
4. You should see Wi-Fi connect, then `MCP2515 Initialized Successfully`,
   then decoded values once the engine ignition is on.

### Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Error Initializing MCP2515, restarting in 5 s...` in a loop | SPI wiring, power, or wrong crystal setting. The board restarts every 5 s until the MCP2515 answers. |
| Initialises but prints nothing | Wrong bit rate (try 250 kbit/s), CAN H/L swapped, or ignition off |
| `WiFi disconnected, reason N` repeating | Wrong SSID or password, or out of range. The board keeps retrying, and restarts the connection every 30 s. |
| `Connecting to MQTT broker ... failed, state=-2` | Broker address or port wrong, or broker not running. Retries every 5 s. |
| Board reboots with a `task_wdt` message | `loop()` was stuck for more than 10 s. The watchdog restarted it. |

---

## Licence

The licence is **GPL v3** (see [LICENSE](LICENSE)).
The source file header currently says LGPL 2.1. See the audit; the two need to agree.

Original work © Buhhe 2021. MQTT version © Simon Thompson 2026.
