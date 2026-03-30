# ESP32-S3 CRTP → SBUS Bridge

Receives flight commands from the **ESP-Drone iOS app** over WiFi/UDP and converts them to an **SBUS serial signal** for a Betaflight flight controller.

![My Drone](mydrone.jpeg)

---

## How It Works

```
iOS App (ESP-Drone)
       │
       │  WiFi (UDP port 2390)
       │  CRTP packets: Roll / Pitch / Yaw / Thrust
       ▼
  ESP32-S3
       │
       │  UART2 TX (GPIO 13) — 100000 baud, 8E2, Inverted
       │  SBUS @ 100 Hz
       ▼
  F4DC Betaflight FC
```

1. The ESP32-S3 boots as a **WiFi Access Point** (`kishon's-drone` / `00000000`).
2. The iOS app connects to that network and streams CRTP packets to `192.168.43.42:2390`.
3. The ESP32 decodes Roll, Pitch, Yaw, and Thrust from each packet.
4. Every 10 ms it packs those values into a **25-byte SBUS frame** and sends it to the flight controller via UART2.

---

## iOS App

Download the **ESP-Drone** app from the App Store:

[![Download on the App Store](https://developer.apple.com/assets/elements/badges/download-on-the-app-store.svg)](https://apps.apple.com/us/app/esp-drone/id1522247884)

**Connection settings in the app:**
- WiFi SSID: `kishon's-drone`
- Password: `00000000`
- Host IP: `192.168.43.42`
- Port: `2390`

---

## Wiring

| ESP32-S3 Pin | Flight Controller |
|---|---|
| GPIO 13 (UART2 TX) | SBUS pad |
| GND | GND |

> The SBUS signal is automatically **hardware-inverted** by the firmware — no external inverter circuit needed.

---

## SBUS Channel Mapping

| Channel | Function | Range |
|---|---|---|
| CH1 | Roll | −30° to +30° |
| CH2 | Pitch | −30° to +30° |
| CH3 | Throttle | 0 to 60000 |
| CH4 | Yaw | −200 to +200 °/s |
| CH5 | Arm switch | MIN = disarmed, MAX = armed |
| CH6–16 | Unused | Mid (992) |

---

## Failsafe

If no command packet is received for **500 ms**, the firmware automatically:
- Zeros throttle, roll, pitch, and yaw
- Disarms CH5

Normal control resumes the moment the next packet arrives.

---

## Build & Flash

Requires [ESP-IDF v5.0](https://docs.espressif.com/projects/esp-idf/en/v5.0/esp32s3/get-started/index.html).

```bash
# Build
idf.py build

# Flash and open monitor
idf.py -p /dev/ttyUSB0 flash monitor
```

---

## Configuration

All key parameters are defined at the top of [main/main.c](main/main.c):

| Define | Default | Description |
|---|---|---|
| `WIFI_SSID` | `ESP32-Drone` | AP network name |
| `WIFI_PASS` | `00000000` | AP password |
| `WIFI_AP_IP` | `192.168.43.42` | Static IP of the ESP32 |
| `UDP_PORT` | `2390` | CRTP UDP port |
| `SBUS_TX_PIN` | `GPIO 13` | SBUS output pin |
| `SBUS_BAUD` | `100000` | SBUS baud rate |
| `SBUS_INTERVAL_MS` | `10` | SBUS frame rate (100 Hz) |
| `FAILSAFE_MS` | `500` | Failsafe timeout |
