#ifndef TUYA_LINK_H
#define TUYA_LINK_H

#include <stdbool.h>

typedef bool (*tuya_link_command_handler_t)(const char *command);

/* Installs the mbedTLS mutex functions. Must run before any TLS use. */
void tuya_link_tls_init(void);

/*
 * Returns true when a product ID, the "tuya" partition and a license are all
 * present, i.e. Tuya should own Wi-Fi.
 */
bool tuya_link_prepare(tuya_link_command_handler_t handler);

/* Starts the Tuya client; returns once the Wi-Fi driver and event loop exist. */
bool tuya_link_start(const char *firmware_version);

bool tuya_link_is_active(void);

/* Connects to the given access point and stores it in the Tuya KV. */
void tuya_link_set_wifi(const char *ssid, const char *password);

#endif
