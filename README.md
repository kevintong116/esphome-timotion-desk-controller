Fork of [esphome-idasen-desk-controller](https://github.com/j5lien/esphome-idasen-desk-controller) for the [TiMOTION TWD1 Series](https://www.timotion.com/en/products/accessories/twd1-series) Bluetooth desk controller module (Protocol 1 & Protocol 2, v2.0 / v2.1).  
Alternative to the TiMOTION Smart Move / [Stand Up Pls.](https://play.google.com/store/apps/details?id=com.timotion.standuppls) mobile apps.

<img src="./twd1.jpg" height="200" />

<img src="./TDH6PR.jpg" height="200" />

## Features

- Full **TiMOTION Protocol 1** and **Protocol 2 (v2.0 and v2.1)** support with automatic protocol detection (configurable via `protocol: auto | p1 | p2`, default `auto`) and 7-bit checksum verification on all RX/TX frames.
- **State-safe BLE commands**: on Protocol 2, dynamically mirrors the desk's current limit flags, auto-movement setting, and T-Touch collision sensitivity instead of overwriting them with hardcoded bytes.
- **Reliable movement & stop state machine**:
  - `100 ms` command keep-alive loop matching the official app.
  - Proper 3× stop sequence (Protocol 1 & Protocol 2) and Protocol 2.1 auto-movement interrupt (`bit 7`) handling.
  - Automatic stop when the physical handset is pressed (`isHandsetPressing`) and immediate stop on collision / overheat / imbalance faults (Protocol 2).
  - Automatic detection of physical height bounds (`DEV_SETTINGS`) and configured upper/lower limits (`DEV_STATUS2`) on Protocol 2, or configured `min_height` / `max_height` bounds on Protocol 1 (with observed-range expansion).
- **Native ESPHome entities** (no manual BLE byte-parsing lambdas required):
  - `cover`: Open, Close, Stop, and Set Position (`0–100%`).
  - `sensor`: `height`, `min_height`, `max_height`, `battery`*, `sensitivity`*, `memory_1`–`memory_4`*.
  - `binary_sensor`: `connected`, `moving`, `handset_pressing`*, `reached_upper_limit`*, `reached_lower_limit`*, `error`*.
  - `number`: `target_height` (`cm`, Protocol 1 & 2), `sensitivity`* (`0–9`, configurable T-Touch collision sensitivity).
  - `button`: `reset` (Diagnostic actuator reset, Protocol 1 & 2).
  - Lambda helpers: `move_to_height_cm(cm)`, `move_to_memory(1..4)`*, `move_to_upper_limit()`, `move_to_lower_limit()`, `stop()`, `set_sensitivity(0..9)`*, `set_auto_movement(bool)`*, `do_reset()`.
  - \* Protocol 2 only (not exposed by Protocol 1 desks).

## BLE Protocol 2 Specification

The TWD1 module exposes the Nordic UART Service (NUS):

- **Service UUID**: `6e400001-b5a3-f393-e0a9-e50e24dcca9e`
- **RX Characteristic (App → Desk, write)**: `6e400002-b5a3-f393-e0a9-e50e24dcca9e`
- **TX Characteristic (Desk → App, notify/read)**: `6e400003-b5a3-f393-e0a9-e50e24dcca9e`

All Protocol 2 frames end with a **7-bit checksum**: `sum(byte[2 .. len-2]) & 0x7F`.  
Two-byte heights (in mm) are encoded as 7-bit packed (`(hi << 7) | lo`) on **v2.0** desks and 16-bit big-endian (`(hi << 8) | lo`) on **v2.1** desks.

### RX Frames (Desk → App, header `0x9D`)

```text
DEV_SETTINGS (type 0x00, 11 bytes):
  [0]     0x9D  header
  [1]     0x00  packet type
  [2]     support flags (bits 0-3: default sensitivity, bit 4: limits, bit 5: T-Touch)
  [3]     bits 0-3: motor count; bits 4-7: 0 => Protocol v2.0, non-zero => Protocol v2.1
  [4..5]  product ID (/ 10)
  [6..7]  physical min table height (mm)
  [8..9]  physical max table height (mm)
  [10]    checksum

DEV_STATUS1 (type 0x01, 14 bytes):
  [0]     0x9D  header
  [1]     0x01  packet type
  [2]     SyncDeviceInfo byte 1 (bits 0-3: active move cmd, bit 4: upper limit set, bit 5: lower limit set, bit 6: auto-move enabled, bit 7: auto-move stop)
  [3]     SyncDeviceInfo byte 2 (bits 0-3: M1-M4, bit 4: mem mode, bit 5: reached upper limit, bit 6: reached lower limit)
  [4]     SyncDeviceInfo byte 3 (bits 0-3: sensitivity, bit 4: motor moving up, bit 5: motor moving down, bit 6: physical handset pressing)
  [5]     battery level (0-100%)
  [6..7]  current desk height (mm)
  [8]     error flags (bit 0: reset needed, bit 1: overheat, bit 2: imbalance, bit 3: collision, bit 4: T-Touch)
  [9..12] reserved
  [13]    checksum

DEV_STATUS2 (type 0x02, 19 bytes):
  [0]     0x9D  header
  [1]     0x02  packet type
  [2..5]  SyncDeviceInfo + battery level (same as DEV_STATUS1)
  [6..7]  configured lower limit (mm)
  [8..9]  configured upper limit (mm)
  [10..17] M1, M2, M3, M4 heights (mm, 2 bytes each)
  [18]    checksum
```

### TX Frames (App → Desk, 8 bytes)

- **Handshake start**: `DD 01 00 00 00 00 00 00`
- **Control / Request frame**:
  ```text
  [0]     0xDD  header
  [1]     0x00
  [2]     config flags mirrored from RX byte[2] (bits 4-6) | action bits:
            0x00 = stop/idle, 0x01 = up, 0x02 = down, 0x03 = reset,
            0x04 = move to upper limit, 0x08 = move to lower limit,
            0x80 = auto-movement stop (v2.1)
  [3]     memory slot mask (0x01=M1, 0x02=M2, 0x04=M3, 0x08=M4)
  [4..5]  target height (mm)
  [6]     sensitivity (0-9, bits 0-3) | request flags (0x10=STATUS1, 0x20=STATUS2, 0x40=SETTINGS)
  [7]     checksum = sum(byte[2..6]) & 0x7F
  ```

## BLE Protocol 1 Specification

Protocol 1 uses the same Nordic UART Service UUIDs as Protocol 2, with fixed 5-byte frames and a **7-bit checksum**: `sum(byte[0..3]) & 0x7F`.

- **RX Frame (Desk → App, 5 bytes)**: `[0x99, status, flags, height_cm, checksum]`
  - `status`: `0x40` = idle, `0x41` = moving down, `0x42` = moving up.
  - `flags`: validated to be `<= 1` (at most 1 bit anomaly across status/flags, matching `protocol1.Util.isCorrectData`).
  - `height_cm`: whole centimeters (`0xFF` is ignored).
- **TX Frames (App → Desk, 5 bytes, header `0xD9 0xFF`)**:
  - Stop / idle: `D9 FF 00 00 58`
  - Up: `D9 FF 01 00 59`
  - Down: `D9 FF 02 00 5A`
  - Reset: `D9 FF 03 00 5B`
  - Move to height: `[0xD9, 0xFF, 0x04, target_cm, checksum]`

Protocol 1 does **not** report physical/configured limits, memory presets, battery level, sensitivity, handset presses, auto-movement state, or error flags. Set `min_height` and `max_height` in your YAML configuration to match your desk (defaults: `66.0`–`130.0` cm).

You can explicitly select the protocol with the optional `protocol` config key (`auto` by default, or `p1` / `p2`).

## Dependencies

- An [ESP32 device](https://esphome.io/devices/esp32.html)
- [ESPHome](https://esphome.io/) (ESP-IDF framework recommended)
- Bluetooth module: [TiMOTION TWD1](https://www.timotion.com/en/products/accessories/twd1-series)
- Control Box: [TC15S](https://www.timotion.com/en/products/control-boxes/tc15s-series) (or other Protocol 2 control boxes)
- Handset: [TDH6PR](https://www.timotion.com/en/products/controls/tdh6pr-series)

## Installation & Configuration

Add this repository as an ESPHome external component:

```yaml
external_components:
  - source: github://kevintong116/esphome-timotion-desk-controller@main
  # Or use a local checkout:
  # - source:
  #     type: local
  #     path: components
```

See [esphome-timotion-desk-controller.yaml](./esphome-timotion-desk-controller.yaml) for a complete example including the cover, native sensors, binary sensors, and memory preset buttons.

## Dashboard Card

To control the desk from a Home Assistant dashboard, consider using [timotion-desk-card](https://github.com/kevintong116/timotion-desk-card) (installable via Home Assistant Marketplace / HACS as a custom Dashboard repository). It provides an animated height display, press-and-hold up/down controls, a stop button while moving, live min/max limits, and height presets.

Example card configuration matching [esphome-timotion-desk-controller.yaml](./esphome-timotion-desk-controller.yaml) (replace `workstation_` if you change `friendly_name`):

```yaml
type: custom:timotion-desk-card
name: Standing Desk
desk: cover.workstation_standing_desk
height_sensor: sensor.workstation_desk_height
height_number_entity: number.workstation_desk_target_height
min_height_sensor: sensor.workstation_desk_height_minimum
max_height_sensor: sensor.workstation_desk_height_maximum
connection_sensor: binary_sensor.workstation_desk_connection
moving_sensor: binary_sensor.workstation_desk_moving
presets:
  - label: Standing
    target: 108.5
  - label: Sitting
    target: 76.2
```

## TiMOTION Trademark Notice

The TiMOTION name and logo are trademarks of TiMOTION Technology Co. Ltd. All Rights Reserved. Not part of the licensing for this project.
