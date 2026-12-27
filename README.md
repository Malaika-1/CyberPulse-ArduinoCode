# CyberPulse ESP32 Firmware

Multi-protocol ESP32 firmware for **CyberPulse**, combining **RFID/NFC (PN532)**, **Infrared (IR)**, **Sub-GHz RF (CC1101 + RMT)**, **local OLED/button control**, **BLE Wi-Fi provisioning**, and **Firebase Realtime Database** sync.

---

## Features

- **RFID / NFC (PN532, 13.56 MHz):** Tag scanning, 4-byte UID-level emulation, and passive presence anomaly alerts.
- **Infrared (IRremoteESP8266):** Simple protocol capture/replay, AC state capture/replay, raw timing capture/replay, remote identification, and passive IR anomaly alerts.
- **Sub-GHz RF (CC1101 + ESP32 RMT):** Dual-band capture and replay (`315.00 MHz` / `433.92 MHz`), OOK decoding (`EV1527` / `PT2262`), raw waveform chunked upload/replay, and passive RF burst anomaly alerts.
- **BLE Wi-Fi Provisioning:** Advertises as `CyberPulse` so the Flutter app can send Wi-Fi credentials stored in ESP32 NVS (`cyberpulse` namespace).
- **Standalone Local UI (SH1106 OLED + 3 Buttons):** Capture, save (up to 10 NVS slots in `cp_local`), replay, and clear IR/RF/RFID signals offline.
- **Firebase RTDB Integration:** Single-active-user workspace routing via `/devices/<deviceId>/activeUid`.

---

## Hardware Pinout (ESP32)

| Module | Signal / Pin | ESP32 GPIO |
| :--- | :--- | :--- |
| **I2C Bus (PN532 + SH1106 OLED)** | SDA | `21` |
| | SCL | `22` |
| **Infrared (IR)** | IR Receiver | `14` |
| | IR Transmitter | `4` |
| **CC1101 (Sub-GHz RF)** | SCK | `18` |
| | MISO | `19` |
| | MOSI | `23` |
| | CS (SS) | `5` |
| | GDO0 (RMT RX/TX) | `27` |
| **Local UI Buttons** | UP | `32` |
| | DOWN | `33` |
| | SELECT | `25` |

---

## BLE Provisioning UUIDs

- **Device Name:** `CyberPulse`
- **Service UUID:** `12345678-1234-1234-1234-1234567890ab`
- **Credentials Characteristic (Write):** `12345678-1234-1234-1234-1234567890ac`
  - JSON payload: `{"ssid":"YOUR_WIFI","password":"YOUR_PASSWORD"}`
- **Status Characteristic (Read / Notify):** `12345678-1234-1234-1234-1234567890ad`

---

## Required Arduino Libraries

Install via Arduino Library Manager:
- `Firebase ESP Client` (Mobizt)
- `ArduinoJson`
- `PN532` & `PN532_I2C`
- `IRremoteESP8266`
- `ELECHOUSE_CC1101_SRC_DRV`
- `Adafruit GFX Library`
- `Adafruit SH110X`

Built-in ESP32 core libraries used: `WiFi`, `Wire`, `Preferences`, `BLEDevice`, `esp32-hal-rmt`.

---

## Getting Started

1. Open `irrfidrfall_user_isolated.ino` in the **Arduino IDE**.
2. Select your ESP32 board and COM port.
3. Update your Wi-Fi defaults (`DEFAULT_WIFI_SSID`, `DEFAULT_WIFI_PASSWORD`) and Firebase credentials (`API_KEY`, `DATABASE_URL`, `USER_EMAIL`, `USER_PASSWORD`) before flashing.
   - *Security note:* Avoid committing real Wi-Fi passwords or API keys to a public repository.
4. Flash the sketch and open **Serial Monitor** at `115200` baud.
5. Use the CyberPulse Flutter app to provision Wi-Fi over BLE or control modules remotely.

---

## Local OLED Controls

- **UP / DOWN (Short press):** Navigate menu items and saved slots.
- **SELECT (Short press):** Open submenu, start capture, replay selected signal, or confirm clear.
- **SELECT (Long press):** Cancel active capture or return to the main menu.

---

## Clearing Saved Wi-Fi Credentials (NVS)

To clear stored Wi-Fi credentials without touching saved local signal slots, remove the `ssid` and `password` keys from the `cyberpulse` NVS namespace using a helper sketch that calls `prefs.remove("ssid")` and `prefs.remove("password")`.