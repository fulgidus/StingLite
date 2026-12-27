# nr_cell: the ESP32-S3 as a small 5G test cell (gNB), band n1, 10 MHz (main/app_main.c). NR_CELL_LAB=1 in the
# environment adds sdkconfig.lab (the radio may transmit: the cabled, shielded lab only).
cmake_minimum_required(VERSION 3.22)
set(side tower)
if("$ENV{NR_CELL_LAB}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
endif()
if("$ENV{NR_CELL_CALLS}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.calls")
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
# The lab build can pass the phones' packets to a PC program and back (components/tower/core/tower_host.h).
if("$ENV{NR_CELL_LAB}" STREQUAL "1")
  idf_build_set_property(COMPILE_DEFINITIONS "TOWER_HOST=1" APPEND)
  idf_build_set_property(COMPILE_OPTIONS "-US3_LTE_RLC_SDU_BYTES;-DS3_LTE_RLC_SDU_BYTES=876" APPEND)	# tower_attach.h asks for it
endif()
# The radio loop writes the log itself: a full port may hold it for 2 ms, not for 500.
idf_build_set_property(COMPILE_DEFINITIONS "SDR_CONSOLE_GONE_US=2000" APPEND)
project(nr_cell)
