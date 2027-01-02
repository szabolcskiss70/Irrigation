# TuyaOpen library-only project. Only the `tuyaopen` target is built; the
# application code lives in ../components/tuya_link and is built by ESP-IDF.
add_library(${EXAMPLE_LIB} STATIC ${CMAKE_CURRENT_LIST_DIR}/src/placeholder.c)
