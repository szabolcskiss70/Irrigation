# Watring controller

Heltec ESP32 V2 Lora

## Build

Use the ESP-IDF 5.4 that ships with TuyaOpenSDK
(`TuyaOpenSDK/platform/ESP32/esp-idf`) with the Xtensa toolchain from
`C:\Espressif`, target `esp32`. The build directory is `build_tuya`
(`idf.py -B build_tuya build`; the VS Code extension is set to it). The older
`build/` and `release/` binaries used for OTA are not touched.

The prebuilt Tuya library matches this `sdkconfig`, so other ESP-IDF versions
(for example 6.1) are not supported. The SDK is expected next to the
`projects` folder; set `TUYAOPEN_SDK_PATH` if it is somewhere else.

## Tuya integration

- `components/tuya_link`: Tuya cloud client and the prebuilt ESP32
  `libtuyaopen.a` (Tuya BLE is disabled; Irrigation keeps BLE).
- `tuya/build_tuya_libs.ps1`: rebuilds that library. Run it after changing the
  TuyaOpenSDK or `sdkconfig` (after `idf.py -B build_tuya reconfigure`).
- `partitions.csv` has a new `tuya` partition at `0x7C0000`. **Flash once over
  USB**; OTA cannot change the partition table, and without it Tuya stays off.

### Setup

1. In the Tuya platform add a writable **String** DP to the product.
2. `idf.py -B build_tuya menuconfig` → *Irrigation Tuya*: set the product ID
   (PID) and the DP ID (default 101). Build and flash over USB.
3. On the serial console (115200) send `auth <uuid> <authkey>`, then reboot.
4. Pair in the Smart Life app using **AP mode** (not Bluetooth).

Without a PID or license the firmware behaves as before: Irrigation handles
Wi-Fi itself. Once Tuya is active it owns Wi-Fi, which clears the Wi-Fi
credentials saved by ESP-IDF. `PARAM/WIFI/SSID`/`PWD` then configure the Tuya
network manager, and Irrigation MQTT works as before.

### Commands

The String DP value is `TOPIC=DATA` (topic at most 31 bytes, data at most 127
bytes), for example `CHANNEL/1/REQUEST=ON 10m`. It is passed to
`Process_EVENT_DATA()` like a BLE or LoRa command.
 