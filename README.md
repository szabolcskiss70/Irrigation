# Watring controller

Heltec ESP32 V2 Lora

## Build

Select ESP-IDF 6.1 in the ESP-IDF extension and build the project. The
ESP-IDF Component Manager downloads the MQTT component on the first build.
Commit `main/idf_component.yml` and `dependencies.lock`; the downloaded
`managed_components/` directory is generated and excluded from Git.
 