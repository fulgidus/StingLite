# cell_scan: finds the LTE cells around the board. Receive only: no transmit code is linked (checked after the link,
# no_tx.cmake), it needs no SIM, no lab and nothing from private/.
cmake_minimum_required(VERSION 3.22)
set(side modem)
# Boards whose USB port is a USB-UART bridge (CH343, CP2102) on UART0, not the S3's native USB:
# idf.py -D CONSOLE_UART=1 set-target esp32s3 (set-target makes a new sdkconfig, so the setting takes)
if(CONSOLE_UART)
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.console_uart")
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
project(cell_scan)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME}.elf POST_BUILD
  COMMAND ${CMAKE_COMMAND} -DNM=${CMAKE_NM} -DELF=$<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf>
          -P ${CMAKE_CURRENT_LIST_DIR}/no_tx.cmake)
