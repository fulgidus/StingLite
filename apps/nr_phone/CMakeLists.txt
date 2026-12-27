# nr_phone: the 5G phone for the S3 (work in progress), on ESP-IDF v6.1.1. NR_PHONE_LAB=1 in the environment adds sdkconfig.lab
# (the radio may transmit: the cabled, shielded lab only); NR_PHONE_VOICE=1 with it: the speech coder and the test call (docs/getting-started.md).
# NR_PHONE_REAL=<header>, with NR_PHONE_LAB=1: the build for a real card (main/app_main.c, `try`). The header, outside the repository, holds
# #define S3_LTE_NAS_IMEISV "<14 digits of the IMEI, 2 of the software version>"; it goes in front of every C file. New build folder each time.
cmake_minimum_required(VERSION 3.22)
set(side modem)
if("$ENV{NR_PHONE_LAB}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
  if("$ENV{NR_PHONE_VOICE}" STREQUAL "1")
    list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.voice")
  endif()
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
if(NOT "$ENV{NR_PHONE_REAL}" STREQUAL "")
  if(NOT EXISTS "$ENV{NR_PHONE_REAL}" OR NOT "$ENV{NR_PHONE_LAB}" STREQUAL "1")
    message(FATAL_ERROR "NR_PHONE_REAL: no such header, or NR_PHONE_LAB=1 missing")
  endif()
  idf_build_set_property(COMPILE_OPTIONS "$<$<COMPILE_LANGUAGE:C>:SHELL:-include $ENV{NR_PHONE_REAL}>" APPEND)
  idf_build_set_property(COMPILE_DEFINITIONS "NR_PHONE_REAL=1" APPEND)
endif()
project(nr_phone)

include(${CMAKE_BINARY_DIR}/config/sdkconfig.cmake)
if(NOT CONFIG_NR_PHONE_ALLOW_TX)
  add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf>
            -P ${CMAKE_CURRENT_LIST_DIR}/../cell_scan/no_tx.cmake)
endif()
