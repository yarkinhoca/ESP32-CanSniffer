# ESP32 CAN Sniffer — ELM327 OBD-II Adapter

Production firmware for an **ESP32-WROOM-32** that acts as a drop-in **ELM327 v1.5**
compatible OBD-II adapter. It bridges a vehicle's CAN bus to a host app over both
**WiFi TCP** and **BLE UART** simultaneously, and also serves a built-in web
diagnostic console.

## Features

- **ELM327 v1.5 protocol** — full AT command subset (`ATZ`, `ATE`, `ATH`, `ATSP`,
  `ATMA`, `ATSH`, `ATCRA`, etc.) plus OBD Modes 01/03/07/09 and UDS Mode 22.
- **ISO-TP (ISO 15765-2)** single- and multi-frame request/response reassembly
  with flow control.
- **Dual transport, concurrent:**
  - WiFi SoftAP `192.168.0.10`, TCP port `35000` (task pinned to core 0)
  - BLE Nordic UART Service (task pinned to core 1)
- **Built-in web console** at `http://192.168.0.10` — AT command tester, preset
  buttons, init-sequence runner, live CAN frame capture, and status.
- **Native CAN** via the ESP32 TWAI peripheral at 500 kbps (no MCP2515).
- **Non-blocking TWAI debug heartbeat** on the serial monitor (state + error
  counters every 1 s, `millis()`-timed).
- **Heartbeat LED** on GPIO2 (slow blink idle, fast double-blink when connected).

## Hardware

- ESP32-WROOM-32 dev board
- SN65HVD230 CAN transceiver
- OBD-II J1962 connector (12V → 3.3V step-down)

Wiring (defaults, configurable in [platformio.ini](platformio.ini)):

| Signal | ESP32 | Transceiver |
|---|---|---|
| CAN TX | GPIO5 | D / TXD |
| CAN RX | GPIO4 | R / RXD |

CAN-H → OBD pin 6, CAN-L → OBD pin 14. Do not add a second 120 Ω termination
when tapping an existing vehicle bus. Full wiring diagram is in the header of
[src/main.ino](src/main.ino).

## Build & Flash (PlatformIO)

```bash
pio run                # compile
pio run -t upload      # flash
pio device monitor     # serial monitor @ 115200
```

## Connecting

**WiFi:** join AP `ESP32-OBDII` (password `12345678`), point your OBD app to
`192.168.0.10:35000`, or open `http://192.168.0.10` in a browser.

**BLE:** scan for `ESP32-OBDII` (Nordic UART Service).

## Project layout

| File | Purpose |
|---|---|
| `src/main.ino` | Setup, tasks, wiring diagram, TWAI debug heartbeat |
| `src/can_bus.*` | TWAI driver wrapper + RX queue |
| `src/isotp.*` | ISO-TP transport |
| `src/elm327_parser.*` | ELM327 command interpreter |
| `src/wifi_server.*` | SoftAP/STA TCP bridge |
| `src/ble_server.*` | BLE NUS bridge |
| `src/web_console.*` | Built-in HTTP diagnostic console |
