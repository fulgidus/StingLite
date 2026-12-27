# cell_tower: the ESP32-S3 as a small LTE test cell (eNB), band 1, 10 MHz (main/app_main.c). CELL_TOWER_LAB=1 in the
# environment adds sdkconfig.lab (the radio may transmit: the cabled, shielded lab only).
cmake_minimum_required(VERSION 3.22)
set(side tower)
if("$ENV{CELL_TOWER_LAB}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
# The lab build can pass the phones' packets to a PC program and back (components/tower/core/tower_host.h).
if("$ENV{CELL_TOWER_LAB}" STREQUAL "1")
  idf_build_set_property(COMPILE_DEFINITIONS "TOWER_HOST=1" APPEND)
endif()
# Lab variants: TOWER_DEFS="M4_MSG3_THIRD=1;M4_SI_WINDOW=1" at configure time (the main image sets none).
foreach(def $ENV{TOWER_DEFS})
  idf_build_set_property(COMPILE_DEFINITIONS "${def}" APPEND)
endforeach()
project(cell_tower)
