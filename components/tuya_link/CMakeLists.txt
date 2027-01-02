if(NOT IDF_TARGET STREQUAL "esp32")
    message(FATAL_ERROR "tuya_link: the prebuilt TuyaOpen library supports only the esp32 target")
endif()

set(TUYA_SDK "$ENV{TUYAOPEN_SDK_PATH}")
if(NOT TUYA_SDK)
    get_filename_component(TUYA_SDK "${CMAKE_CURRENT_LIST_DIR}/../../../../TuyaOpenSDK" ABSOLUTE)
endif()
file(TO_CMAKE_PATH "${TUYA_SDK}" TUYA_SDK)
set(ADAPTER "${TUYA_SDK}/platform/ESP32/tuya_open_sdk/tuyaos_adapter")
set(PREBUILT "${CMAKE_CURRENT_LIST_DIR}/prebuilt/esp32")
include("${PREBUILT}/tuya_includes.cmake")

# Only the adapter parts this firmware needs; the SDK's own component would pull
# in audio, camera and display drivers.
file(GLOB adapter_sources
    "${ADAPTER}/src/system/*.c"
    "${ADAPTER}/include/init/src/*.c"
    "${ADAPTER}/include/utilities/src/*.c")
list(APPEND adapter_sources
    "${ADAPTER}/src/drivers/tkl_flash.c"
    "${ADAPTER}/src/drivers/tkl_network.c"
    "${ADAPTER}/src/drivers/tkl_ota.c"
    "${ADAPTER}/src/drivers/tkl_uart.c"
    "${ADAPTER}/src/drivers/tkl_wifi.c"
    "${ADAPTER}/tuyaopen/netif_esp.c"
    "${ADAPTER}/tuyaopen/tuyaopen_license.c")

set(private_includes
    "${PREBUILT}/include"
    "${ADAPTER}/tuyaopen/include/common"
    "${ADAPTER}/tuyaopen/include/system"
    "${ADAPTER}/tuyaopen")
foreach(dir ${TUYA_SDK_INCLUDE_DIRS})
    list(APPEND private_includes "${TUYA_SDK}/${dir}")
endforeach()
file(GLOB_RECURSE adapter_headers "${ADAPTER}/include/*.h")
foreach(header ${adapter_headers})
    get_filename_component(dir "${header}" DIRECTORY)
    list(APPEND private_includes "${dir}")
endforeach()
list(REMOVE_DUPLICATES private_includes)

idf_component_register(
    SRCS "tuya_link.c" ${adapter_sources}
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS ${private_includes}
    PRIV_REQUIRES app_update driver efuse esp_event esp_netif esp_partition esp_timer
                  esp_wifi fatfs lwip mbedtls nvs_flash sdmmc spi_flash vfs wear_levelling)

target_compile_definitions(${COMPONENT_LIB} PRIVATE TUYAOPEN_PLATFORM_ESP32=1 TUYAOPEN_HAS_TKL_FS=1)
target_compile_options(${COMPONENT_LIB} PRIVATE -include tal_compat.h -Wno-error)

add_prebuilt_library(tuyaopen "${PREBUILT}/libtuyaopen.a"
    PRIV_REQUIRES ${COMPONENT_NAME} lwip mbedtls)
target_link_libraries(${COMPONENT_LIB} PRIVATE tuyaopen)
