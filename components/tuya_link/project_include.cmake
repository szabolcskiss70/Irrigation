# MBEDTLS_THREADING_ALT needs threading_alt.h in every component that includes
# mbedTLS headers, so it is added to the whole build.
idf_build_set_property(COMPILE_OPTIONS "-I$ENV{IDF_PATH}/components/mbedtls/port/mbedtls_rom" APPEND)
