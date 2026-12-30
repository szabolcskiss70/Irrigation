idf_component_register(
        SRCS csrc/ACS71020.c
        INCLUDE_DIRS include
	PRIV_REQUIRES esp_driver_i2c
    )