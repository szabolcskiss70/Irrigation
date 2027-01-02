#include "tuya_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "mbedtls/threading.h"
#include "sdkconfig.h"

#include "cJSON.h"
#include "netconn_wifi.h"
#include "netmgr.h"
#include "tal_api.h"
#include "tal_cli.h"
#include "tkl_ota.h"
#include "tkl_output.h"
#include "tuya_authorize.h"
#include "tuya_iot.h"
#include "tuya_iot_dp.h"

static const char *LOG_TAG = "tuya_link";

/* Not const: keeps the Tuya code linked even while the PID is still empty. */
char tuya_link_product_id[] = CONFIG_IRRIGATION_TUYA_PRODUCT_ID;

static tuya_iot_client_t s_client;
static tuya_iot_license_t s_license;
static tuya_link_command_handler_t s_handler;
static QueueHandle_t s_commands;
static SemaphoreHandle_t s_ready;
static char s_version[16] = "1.0.0";
static volatile bool s_active;

static const TAL_OTA_CBS_T s_ota_cbs = {
    .start_notify = tkl_ota_start_notify,
    .data_process = tkl_ota_data_process,
    .end_notify = tkl_ota_end_notify,
};

/* Same primitives as Tuya's own TLS layer, which replaces these later. */
static void tls_mutex_init(mbedtls_threading_mutex_t *mutex)
{
    mutex->is_valid = tal_mutex_create_init((MUTEX_HANDLE *)&mutex->mutex) == OPRT_OK;
}

static void tls_mutex_free(mbedtls_threading_mutex_t *mutex)
{
    if (mutex->is_valid) {
        tal_mutex_release((MUTEX_HANDLE)mutex->mutex);
        mutex->is_valid = 0;
    }
}

static int tls_mutex_lock(mbedtls_threading_mutex_t *mutex)
{
    if (!mutex->is_valid) {
        return MBEDTLS_ERR_THREADING_BAD_INPUT_DATA;
    }
    return tal_mutex_lock((MUTEX_HANDLE)mutex->mutex) == OPRT_OK ? 0 : MBEDTLS_ERR_THREADING_MUTEX_ERROR;
}

static int tls_mutex_unlock(mbedtls_threading_mutex_t *mutex)
{
    if (!mutex->is_valid) {
        return MBEDTLS_ERR_THREADING_BAD_INPUT_DATA;
    }
    return tal_mutex_unlock((MUTEX_HANDLE)mutex->mutex) == OPRT_OK ? 0 : MBEDTLS_ERR_THREADING_MUTEX_ERROR;
}

void tuya_link_tls_init(void)
{
    mbedtls_threading_set_alt(tls_mutex_init, tls_mutex_free, tls_mutex_lock, tls_mutex_unlock);
}

bool tuya_link_prepare(tuya_link_command_handler_t handler)
{
    if (tuya_link_product_id[0] == '\0') {
        ESP_LOGW(LOG_TAG, "Tuya disabled: product ID is not configured");
        return false;
    }
    /* Devices updated by OTA keep their old partition table. */
    if (esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "tuya") == NULL) {
        ESP_LOGE(LOG_TAG, "Tuya disabled: flash the new partition table over USB");
        return false;
    }

    s_handler = handler;
    cJSON_InitHooks(&(cJSON_Hooks){.malloc_fn = tal_malloc, .free_fn = tal_free});
    tal_time_service_init();
    tal_log_init(TAL_LOG_LEVEL_NOTICE, 1024, (TAL_LOG_OUTPUT_CB)tkl_log_output);
    tal_kv_init(&(tal_kv_cfg_t){
        .seed = "vmlkasdh93dlvlcy",
        .key = "dflfuap134ddlduq",
    });
    tal_sw_timer_init();
    tal_workq_init();
    /* Serial commands, including "auth <uuid> <authkey>". */
    tal_cli_init();
    tuya_authorize_init();

    if (tuya_authorize_read(&s_license) != OPRT_OK) {
        ESP_LOGE(LOG_TAG, "Tuya disabled: no license. Send \"auth <uuid> <authkey>\" and reboot");
        return false;
    }
    return true;
}

static bool network_check(void)
{
    netmgr_status_e status = NETMGR_LINK_DOWN;
    netmgr_conn_get(NETCONN_AUTO, NETCONN_CMD_STATUS, &status);
    return status != NETMGR_LINK_DOWN;
}

static void queue_command(const char *command)
{
    char *copy = strdup(command);
    if (copy == NULL || xQueueSend(s_commands, &copy, 0) != pdTRUE) {
        ESP_LOGE(LOG_TAG, "Command dropped: queue full or out of memory");
        free(copy);
    }
}

static void event_handler(tuya_iot_client_t *client, tuya_event_msg_t *event)
{
    switch (event->id) {
    case TUYA_EVENT_DP_RECEIVE_OBJ: {
        dp_obj_recv_t *received = event->value.dpobj;
        for (uint32_t i = 0; i < received->dpscnt; i++) {
            dp_obj_t *dp = received->dps + i;
            if (dp->id == CONFIG_IRRIGATION_TUYA_COMMAND_DPID && dp->type == PROP_STR && dp->value.dp_str != NULL) {
                queue_command(dp->value.dp_str);
            }
        }
        tuya_iot_dp_obj_report(client, received->devid, received->dps, received->dpscnt, 0);
    } break;

    case TUYA_EVENT_DP_RECEIVE_RAW: {
        dp_raw_recv_t *raw = event->value.dpraw;
        tuya_iot_dp_raw_report(client, raw->devid, &raw->dp, 3);
    } break;

    case TUYA_EVENT_RESET_COMPLETE:
        tal_system_reset();
        break;

    default:
        break;
    }
}

/* Commands run here so that slow handlers do not stall the Tuya MQTT loop. */
static void command_task(void *arg)
{
    char *command;
    for (;;) {
        if (xQueueReceive(s_commands, &command, portMAX_DELAY) == pdTRUE) {
            if (!s_handler(command)) {
                ESP_LOGW(LOG_TAG, "Command was not accepted");
            }
            free(command);
        }
    }
}

static void tuya_task(void *arg)
{
    const tuya_iot_config_t config = {
        .software_ver = s_version,
        .productkey = tuya_link_product_id,
        .uuid = s_license.uuid,
        .authkey = s_license.authkey,
        .event_handler = event_handler,
        .network_check = network_check,
    };

    tal_ota_register_cbs(&s_ota_cbs);
    if (tuya_iot_init(&s_client, &config) != OPRT_OK || netmgr_init(NETCONN_WIFI) != OPRT_OK) {
        ESP_LOGE(LOG_TAG, "Tuya initialization failed");
        xSemaphoreGive(s_ready);
        vTaskDelete(NULL);
    }
    netmgr_conn_set(NETCONN_WIFI, NETCONN_CMD_NETCFG, &(netcfg_args_t){.type = NETCFG_TUYA_WIFI_AP});
    tuya_iot_start(&s_client);

    s_active = true;
    xSemaphoreGive(s_ready);
    for (;;) {
        tuya_iot_yield(&s_client);
    }
}

bool tuya_link_start(const char *firmware_version)
{
    int major, minor, patch;
    /* Tuya expects x.y.z; drop any further version parts. */
    if (sscanf(firmware_version, "%d.%d.%d", &major, &minor, &patch) == 3) {
        snprintf(s_version, sizeof(s_version), "%d.%d.%d", major, minor, patch);
    }

    s_commands = xQueueCreate(4, sizeof(char *));
    s_ready = xSemaphoreCreateBinary();
    if (s_commands == NULL || s_ready == NULL ||
        xTaskCreate(command_task, "tuya_cmd", 6144, NULL, 5, NULL) != pdPASS ||
        xTaskCreate(tuya_task, "tuya_iot", 8192, NULL, 4, NULL) != pdPASS) {
        ESP_LOGE(LOG_TAG, "Tuya tasks could not be created");
        return false;
    }
    xSemaphoreTake(s_ready, portMAX_DELAY);
    return s_active;
}

bool tuya_link_is_active(void)
{
    return s_active;
}

void tuya_link_set_wifi(const char *ssid, const char *password)
{
    if (netconn_wifi_station_set(ssid, password, true) != OPRT_OK) {
        ESP_LOGE(LOG_TAG, "Wi-Fi settings could not be applied");
    }
}
