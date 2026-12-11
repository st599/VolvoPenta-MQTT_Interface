# Volvo Penta CAN bus → MQTT / Signal K gateway

An ESP32-S3 sketch that listens to the J1939 data on a Volvo Penta engine
CAN bus (EVC / MDI) and publishes engine data over Wi-Fi to an MQTT broker,
so a Signal K server (or anything else that can read MQTT) can use it.
It is built for the **Waveshare ESP32-S3-CAN-2CH** board.

The interface runs in **listen-only** mode: it never transmits on the engine bus.

This project builds on Buhhe's
[VolvoPenta-N2K_Interface](https://github.com/buhhe/VolvoPenta-N2K_Interface),
which forwarded the same data to an NMEA 2000 network. This version swaps the
NMEA 2000 output for MQTT over Wi-Fi. Buhhe's original hardware notes are in
[20211215 J1939-N2K.pdf](20211215%20J1939-N2K.pdf).

> **Status: experimental.** See [AUDIT.md](AUDIT.md) and the
> [issue tracker](https://github.com/st599/VolvoPenta-MQTT_Interface/issues) for open
> questions. It has not yet been tested on the boat with the Waveshare board.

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

Set `SIGNALK_SYSTEM_ID` in `secrets.h` to that value.

---

## Hardware

### Board: Waveshare ESP32-S3-CAN-2CH

The gateway runs on the
[Waveshare ESP32-S3-CAN-2CH](https://docs.waveshare.com/ESP32-S3-CAN-2CH)
(the **-U** version has an external antenna, which helps if the board sits in a
metal box or the engine space). Everything the gateway needs is on the board:

| On the board | What it does here |
|---|---|
| ESP32-S3R8, 16 MB flash, 8 MB PSRAM | Runs the sketch, Wi-Fi to the MQTT broker |
| **CAN_1** terminal: ESP32-S3 built-in CAN controller (TWAI) on GPIO15 (TX) / GPIO16 (RX), behind a digital isolator and transceiver | **Used.** Connects to the engine bus, listen-only. |
| **CAN_2** terminal: XL2515 SPI CAN controller (16 MHz crystal) on GPIO17/18/21/41/42 | Not used. Kept free for a second, separate bus (see issue #15). |
| 7–36 V DC screw terminal, TVS and surge protection | Powers the board from the boat's 12 V supply |
| Isolated supply for the CAN side (`SGND`) | Keeps the engine bus galvanically separate from the board's logic |
| USB Type-C (native USB) | Flashing and the Serial log |
| PCF85063 RTC, 20-pin header | Not used |

Because the CAN controller is inside the ESP32-S3 and the transceiver runs from
the isolated supply, there is no 5 V logic on the ESP32's pins, no SPI wiring and
no crystal setting to get right.

> **Why a transceiver when the gateway only listens?** The CAN controller works
> with logic-level TX/RX signals. The transceiver converts the differential
> CAN-H/CAN-L bus into the logic-level RX signal, so it's needed to *receive* as
> well as to send. Listen-only mode stops the controller driving TX or sending
> ACKs, so the gateway is invisible on the bus.

**Termination:** each CAN channel has a 120 Ω terminator (`R23` for CAN_1) that is
**off by default** and switched in with a jumper cap. The engine bus is already
terminated, so **leave the CAN_1 jumper off**.

### Other ESP32 boards

Any ESP32 with a 3.3 V CAN transceiver (e.g. SN65HVD230) on two free GPIOs will
work: change `CAN_TX_PIN` and `CAN_RX_PIN` in the sketch, and power it through an
automotive-rated 9–36 V → 5 V buck converter. The earlier MCP2515 version of the
sketch is in the git history before the TWAI change.

See [AUDIT.md § Platform recommendation](AUDIT.md#platform-recommendation) for the reasoning.

---

## Wiring to the engine

The engine data comes from the 6-pin **Deutsch DT** connector between the
engine harness and the tachometer/display (on an MDI engine). The gateway taps
into it in parallel with the gauge, so the gauge keeps working.

### Splitter

The simplest tap is a ready-made **6-pin Deutsch 3-way splitter**: one male
(DT04-6P) and two female (DT06-6S) connectors with every pin wired straight
through. Unplug the harness from the tachometer and put the splitter in between;
the spare female connector is the tap.

For the lead from the tap to the board you need a **DT04-6P male plug** (with
wedgelock and pins, or a ready-made pigtail) and about 1 m of twisted pair plus
two power wires.

Because the splitter wires every pin straight through, the pins at the tap are
the **engine harness pins** below: CAN is on **2 and 5**. (This differs from
the Yacht Devices gateway convention of CAN on 1 and 3, which the home-made
Y-cable further down converts to.)

Check with a meter before connecting: continuity on each pin through all three
connectors and no pin shorted to its neighbours.

### Tap to the Waveshare board

| Deutsch pin at the tap | Function | Waveshare terminal |
|---|---|---|
| 5 | CAN High | CAN_1 **H** |
| 2 | CAN Low | CAN_1 **L** |
| 6 | Supply (+) | Power **+** (7–36 V), through a 1 A inline fuse |
| 4 | GND (−) | Power **−** |
| 1, 3 | not used | — |

Keep the lead from the splitter to the board short (under 1 m), and twist the
CAN H/L pair.

### Deutsch 6-pin pinout (as found on the original boat)

| Pin | Function |
|---|---|
| 1 | not used |
| 2 | CAN Low |
| 3 | not used |
| 4 | GND (−) |
| 5 | CAN High |
| 6 | Supply (+) |

> **Measure pin 6 before you rely on it** (issue #9). Buhhe's PDF labels it "+5 V"
> in one place and says it needs a 12 V → 5 V step-down in another. The Waveshare
> board needs **at least 7 V**: battery voltage (12–14.4 V) is fine, but if pin 6
> turns out to be 5 V the board won't start. Then take the supply from a fused,
> ignition-switched 12 V feed instead and use only pins 2, 4 and 5 from the splitter.

### Alternative: home-made Y-cable (as built on the original boat)

The original boat used a home-made Y-cable instead of a splitter. Its interface
end follows the Yacht Devices gateway pinout, so it **moves the CAN pins**: CAN Low
from pin 2 to pin 1 and CAN High from pin 5 to pin 3. If you use one, wire the
board to pins **3 (H), 1 (L), 6 (+) and 4 (−)** of its single-wire end.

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
interface side: leave the CAN_1 termination jumper off.
To check, measure between pins 2 and 5 at the tap with the power off: about
60 Ω means both ends of the bus are terminated.

---

## Software

### Libraries

| Library | Source |
|---|---|
| ESP32 Arduino core | Boards Manager → *esp32* by Espressif, 3.x or 4.x |
| PubSubClient | Library Manager → *PubSubClient* by Nick O'Leary |

`WiFi` and the TWAI (CAN) driver are part of the ESP32 core; no CAN library is
needed. Core 4.x prints `warning: The legacy TWAI driver is deprecated` when it
compiles the sketch. That is expected: the legacy driver still works and is the one
that also builds on core 3.x.

### Configuration

Everything that differs from one vessel to another goes in `secrets.h`, so the
sketch is the same on every boat:

| File | What you set | Committed? |
|---|---|---|
| `secrets.h` | Wi-Fi, MQTT login, **Signal K system id (MMSI)**, MQTT broker address and port, CAN bit rate | No (git-ignored) |
| `VP-CanBus-MQTT-Interface.ino`, near the top | CAN pins, debug level | Yes |

#### `secrets.h`

`secrets.h` is git-ignored so it is never committed.
Copy the example and fill it in:

```sh
cp secrets.example.h secrets.h
```

| In `secrets.h` | Meaning |
|---|---|
| `WIFI_SSID`, `WIFI_PASSWORD` | Wi-Fi network |
| `MQTT_USER`, `MQTT_PASSWORD` | MQTT login. Leave both `""` if the broker allows anonymous clients. |
| `SIGNALK_SYSTEM_ID` | **Required.** The bridge's system id, normally your MMSI, e.g. `"123456789"`. See [Signal K side](#signal-k-side-signalk-mqtt-bridge). |
| `MQTT_BROKER`, `MQTT_PORT` | Optional. MQTT broker IP address or hostname (often the Signal K server), and port. Default `"192.168.0.1"` and `1883`. |
| `CAN_BITRATE_KBPS` | Optional. CAN bus speed, `250` (default) or `500`. See below. |

The sketch won't compile without `secrets.h`, or while `SIGNALK_SYSTEM_ID` is
missing or empty, and says which.

If you have a `secrets.h` from an earlier version, add `SIGNALK_SYSTEM_ID` to it, and
`MQTT_BROKER` / `MQTT_PORT` if your broker isn't `192.168.0.1:1883`.

#### Constants in the sketch

Everything else is a constant near the top of `VP-CanBus-MQTT-Interface.ino`, under
`GLOBAL CONSTANTS`:

| Constant | Meaning |
|---|---|
| `CAN_TX_PIN`, `CAN_RX_PIN` | CAN controller pins: GPIO15/16 for the Waveshare board's CAN_1 |
| `DEBUG` | `1` (default) prints decoded values on Serial, each at most once a second, and every MQTT publish. `0` prints only start-up, connection and error messages. |

### CAN bit rate

J1939, which Volvo Penta EVC systems use, normally runs at **250 kbit/s**, and
that is the default. To change it, add `#define CAN_BITRATE_KBPS 500` to `secrets.h`. The upstream MCP2515 sketch was set to
"500k", but on a module with an 8 MHz crystal that actually ran at 250 kbit/s.
The setting is printed on Serial at start-up.

If nothing decodes with the ignition on, and the log shows `CAN: ... bus errors`,
try `500`. To be certain, measure one bit with a scope or CAN analyser:
**4 µs = 250 kbit/s**, 2 µs = 500 kbit/s. This is tracked in issue #5.

### Build and flash

1. Install the ESP32 core and PubSubClient (above), and create `secrets.h`.
2. Board settings (Tools menu):

   | Setting | Value |
   |---|---|
   | Board | **ESP32S3 Dev Module** |
   | Flash Size | 16MB (128Mb) |
   | PSRAM | OPI PSRAM |
   | USB CDC On Boot | **Enabled** (so the Serial log appears on the USB-C port) |
   | Partition Scheme | 16M Flash (3MB APP/9.9MB FATFS), or any 16 MB scheme |

3. Connect the USB-C port and upload. If the port doesn't appear, hold **BOOT**,
   press **RESET**, release BOOT, then upload again (and press RESET afterwards).
4. Open the Serial Monitor at **115200 baud**. You should see Wi-Fi connect, then
   `CAN (TWAI) started`, then decoded values once the engine ignition is on.

From the command line:

```sh
arduino-cli compile --upload -p /dev/ttyACM0 \
  --fqbn "esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,CDCOnBoot=cdc,PartitionScheme=app3M_fat9M_16MB" .
```

Arduino requires the sketch folder to have the same name as the `.ino` file. A
`git clone` of this repository makes a folder called `VolvoPenta-MQTT_Interface`, and
then compiling fails with `main file missing from sketch`. Either clone into a folder
with the right name (`git clone <url> VP-CanBus-MQTT-Interface`), or copy
`VP-CanBus-MQTT-Interface.ino` and `secrets.h` into a folder called
`VP-CanBus-MQTT-Interface` and compile that.

### Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Error starting CAN (TWAI), restarting in 5 s...` in a loop | Wrong board selected, or `CAN_TX_PIN`/`CAN_RX_PIN` changed to pins that don't exist |
| `CAN (TWAI) started` but no decoded values | Ignition off, wires on CAN_2 instead of CAN_1, or CAN H/L swapped |
| `CAN: N bus errors since start-up` | Wrong bit rate (try the other of 250/500), CAN H/L swapped, or a noisy stub |
| `CAN: N frames dropped (queue full)` | `loop()` was held up, usually by a slow MQTT connect. Occasional drops are harmless. |
| Nothing at all on the Serial Monitor | USB CDC On Boot not enabled, or the wrong port |
| `WiFi disconnected, reason N` repeating | Wrong SSID or password, or out of range. The board keeps retrying, and restarts the connection every 30 s. |
| `Connecting to MQTT broker ... failed, state=-2` | Broker address or port wrong (`MQTT_BROKER`, `MQTT_PORT` in `secrets.h`), or broker not running. Retries every 5 s. |
| Board reboots with a `task_wdt` message | `loop()` was stuck for more than 10 s. The watchdog restarted it. |

---

## Licence

The licence is **GPL v3 or later** (see [LICENSE](LICENSE)), the same as Buhhe's
upstream project.

Original work © Buhhe 2021. MQTT version © Simon Thompson 2026.
