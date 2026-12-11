# Code audit: `VP-CanBus-MQTT-Interface.ino`

Audit date: 2026-12-10. Commit audited: `0d4b4ac`.

Severity: **Critical**: doesn't build, or no usable output. **High**: wrong
data or a hardware risk. **Medium**: robustness. **Low**: tidiness.

## Summary

Each finding is tracked as an issue in the
[issue tracker](https://github.com/st599/VolvoPenta-MQTT_Interface/issues),
grouped into stage milestones.

The sketch **did not compile** (fixed in #1). Even with the compile errors fixed, it would
**publish nothing**, because it never connects to the MQTT broker. If it did connect,
the values it published would be **uninitialised memory**, because the decoded
values live in non-static locals inside `loop()`. Fix these three issues first.

---

## Critical

### C1. Undefined identifiers: the sketch doesn't compile — ✅ fixed in #1 / PR #19
`loop()` uses `coolantTemperatureTopic` and `revolutionsTopic`, but the constants
are declared as `coolantTempTopic` and `rpmTopic`.
**Fix:** use one set of names.

### C2. The MQTT client never connects or services the connection
The sketch calls `client.setServer()` but never calls `client.connect()`, so every
`publish()` returns `false` without any error. `client.loop()` is never called
either, so keep-alives don't happen and the broker drops the session.
**Fix:** add a `reconnect()` that calls `client.connect(clientId)` when
`!client.connected()`, retries without blocking (for example every 5 s), and call
`client.loop()` on every pass through `loop()`.

### C3. Decoded values are lost between CAN frames
`EngineHours`, `CoolantTemperature`, `AlternatorVoltage`, `Revolutions_Hz` and
`EngineSeconds` are ordinary local variables in `loop()`. Each CAN frame is handled
in a separate call to `loop()`, so by the time `SendSTAT == 7`, only the value
decoded in *that* call is valid. The others are leftover stack contents. `SendSTAT`
is `static`, so the "all values available" check passes while the data is garbage.
**Fix:** make the values `static`, or move them to file scope or a struct.

### C4. The publish condition doesn't match what is published
- RPM (PGN 61444) never sets a `SendSTAT` bit. `0x07` means hours + temperature + voltage.
- Voltage is required to trigger a publish, but it is never published.
- RPM is published but not required, so it may be stale or zero (see C3).

**Fix:** give each value its own bit and publish each value as it arrives
(rate-limited), rather than all at once.

---

## High

### H1. Engine hours decode is wrong
SPN 247 (Total Engine Hours) is **4 bytes**, 0.05 h/bit. The code:
```c
EngineHours = (Data[0] + Data[1] * 256)/20;
```
- uses only 2 bytes, so the value wraps at 3,276.75 h;
- does integer division, so it truncates to whole hours.

**Fix:**
```c
uint32_t raw = Data[0] | (Data[1] << 8) | ((uint32_t)Data[2] << 16) | ((uint32_t)Data[3] << 24);
EngineHours = raw * 0.05;
```

### H2. The voltage is not the alternator voltage
PGN 65271 (VEP1) layout: bytes 3–4 = **alternator potential** (SPN 167), bytes
5–6 = electrical potential (SPN 168), bytes 7–8 = **battery potential, switched**
(SPN 158). `Data[6..7]` is SPN 158, which is the keyswitch battery voltage. The
serial print calls it "Battery", but the topic calls it `alternatorVoltage`.
**Fix:** decide which value you want. For the alternator, use `Data[3]<<8 | Data[2]`.
For battery voltage, publish SPN 158 to an electrical/battery path.

### H3. CAN bit rate and crystal setting
J1939 normally runs at **250 kbit/s**. The code sets `CAN_500KBPS` with `MCP_16MHZ`.
Many cheap MCP2515 modules have an **8 MHz** crystal, and a "16 MHz / 500k"
configuration on an 8 MHz crystal actually runs at 250k. That probably explains
why the upstream code worked on Buhhe's boat. On a 16 MHz module, the same settings
give 500k and the sketch receives nothing.
**Fix:** set `CAN_250KBPS` and the crystal that is actually on your board, and
document both.

### H4. 5 V logic into 3.3 V GPIO (hardware)
The common MCP2515/TJA1050 module runs at 5 V, so MISO and INT swing to 5 V. ESP32
GPIOs are not 5 V tolerant. See the platform recommendation below.

### H5. "Not available" and "error" values are not filtered
J1939 uses `0xFF` / `0xFFFF` / `0xFFFFFFFF` for "not available" and `0xFE..`
for "error". A missing coolant sensor will be published as 488 K (215 °C).
**Fix:** check for these values and skip publishing.

### H6. Retained messages show stale data
`publish(..., true)` retains values. When the engine or interface is switched
off, subscribers keep seeing the last RPM and temperature as if they were current.
**Fix:** don't retain live readings. Use an MQTT Last Will on a status topic.
If you want to retain anything, engine hours is the only sensible candidate.

---

## Medium

| # | Issue | Suggestion |
|---|---|---|
| M1 | `setup_wifi()` blocks forever and is never retried. Wi-Fi drops are common on boats. | Use `WiFi.setAutoReconnect(true)` and a non-blocking connect with a timeout. |
| M2 | `while (1);` on CAN init failure hangs until someone power-cycles the device. | Log, `delay(5000)`, `ESP.restart()`. |
| M3 | Only one frame is read per `loop()`, and the INT pin is polled. At bus rates (EEC1 every 10–50 ms) the MCP2515's two receive buffers can overflow. | Drain all buffers while INT is low, or use TWAI, which has a 32+ frame hardware/driver queue. |
| M4 | No source-address filtering. On twin-engine boats, both engines' frames end up in `propulsion.main`. | Extract SA (`id & 0xFF`) and map it to `port`/`starboard` instance names. |
| M5 | The PGN extraction `(id >> 8) & 0xFFFF` ignores PDU1/PDU2 and the data-page bit. It works for these four PGNs by luck. | Use a proper J1939 decode: if PF < 240, clear the PS byte; include DP. Also check the frame is extended (`id & 0x80000000`). |
| M6 | Serial `printf` runs for every EEC1 frame (up to 100/s). | Rate-limit debug output or put it behind a `DEBUG` flag. |
| M7 | Publishing rate is set by whenever PGN 65271 arrives. No interval, no change detection. | Publish each value at a fixed rate (e.g. 1 Hz; 0.1 Hz for hours). |
| M8 | Credentials are hard-coded in a public repo. `Preferences.h` is included but unused. | Move secrets to a git-ignored `secrets.h`, or store them in `Preferences` / a WiFiManager captive portal. |
| M9 | No MQTT auth or TLS. | At least username/password, since the broker is on a shared boat network. |

## Low

| # | Issue |
|---|---|
| L1 | `#define rpmToHz 1.0/60.0` has no parentheses. `x / rpmToHz` would be wrong. Use `constexpr double`. |
| L2 | `Description[]` is unused and still says "N2K interface". |
| L3 | The `Serial.read()` "dummy" is left over from the N2K version. It's harmless, but you can remove it. |
| L4 | `readMsgBuf()` return value is unchecked. |
| L5 | Building topics with `strcpy`/`strcat` into `char[256]` works, but a `snprintf` helper is safer and shorter. |
| L6 | `strcpy(str, "")` before `str` goes out of scope does nothing. |
| L7 | `String(double)` gives 2 decimal places. That's fine for most values, but RPM in Hz loses resolution (0.01 Hz = 0.6 rpm). |
| L8 | **Licence mismatch:** the header says LGPL 2.1+, but `LICENSE` is GPL v3. Check what Buhhe's upstream licence allows (its repo includes a GPL v3 file) and make the two agree. |
| L9 | The topic `W/signalk/<mmsi>/vessels/self/...` has both an MMSI and `self`. Check this against the bridge that consumes it, and make the prefix configurable. |

---

## Platform recommendation

> **Adopted (#10):** the sketch now uses TWAI on a Waveshare ESP32-S3-CAN-2CH
> (CAN_1 terminal, GPIO15/16). The notes below are the original reasoning.

**Use an ESP32-S3 (or classic ESP32) with its built-in TWAI CAN controller and an
SN65HVD230 3.3 V transceiver, powered by an automotive-rated 9–36 V → 5 V buck converter.**

Why this beats the current ESP32 + MCP2515 setup:

1. **No external CAN controller.** TWAI is CAN 2.0B with hardware acceptance
   filters and a listen-only mode (`TWAI_MODE_LISTEN_ONLY`). The SPI wiring,
   the crystal-frequency problem (H3) and the polling/overflow problem (M3) all go away.
2. **All logic at 3.3 V**, which removes the hardware risk in H4.
3. **ESP32-S3 specifically:** current silicon, plenty of RAM/flash for OTA updates,
   good Arduino-core support, and native USB for flashing on board. A classic
   ESP32-WROOM-32 works just as well if you already have one. The ESP32-C3 is a
   cheap single-core option that also has TWAI.
4. **A ready-made all-in-one board** with an ESP32-S3, a CAN transceiver and a
   wide-range (about 7–36 V) supply input, such as the Waveshare ESP32-S3-RS485-CAN,
   avoids hand wiring. Confirm the input range and transceiver in the current
   datasheet before you buy.

Marine installation notes:
- Fuse the supply feed close to its source (e.g. 1 A).
- Mount the board in an IP-rated enclosure away from the engine's heat. Conformal coating helps.
- Keep the stub from the Y-cable to the transceiver short (under 1 m), and
  **don't add a termination resistor**.

### Migration sketch (TWAI)

```cpp
#include "driver/twai.h"
twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_5, GPIO_NUM_4, TWAI_MODE_LISTEN_ONLY);
twai_timing_config_t  t = TWAI_TIMING_CONFIG_250KBITS();
twai_filter_config_t  f = TWAI_FILTER_CONFIG_ACCEPT_ALL();
twai_driver_install(&g, &t, &f);
twai_start();

twai_message_t m;
while (twai_receive(&m, 0) == ESP_OK) {
  if (!m.extd) continue;
  uint32_t pgn = (m.identifier >> 8) & 0x3FFFF;
  if (((pgn >> 8) & 0xFF) < 240) pgn &= 0x3FF00;   // PDU1: strip destination
  uint8_t sa = m.identifier & 0xFF;
  // switch (pgn) { ... decode m.data[] ... }
}
```

## Suggested fix order

1. C1, C2, C3, C4: get correct data publishing at all.
2. H1, H3, H5: correct decoding and bus settings.
3. Hardware decision (H4 → TWAI migration).
4. H2, H6, M1, M2: data semantics and unattended reliability.
5. The rest.
