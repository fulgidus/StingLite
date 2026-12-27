# lte_sockets: the sockets example. LTE brought up like the Wi-Fi station example, then getaddrinfo, one UDP
# exchange and one TCP exchange with plain BSD sockets (main/main.c). Guide: docs/sockets.md.
cmake_minimum_required(VERSION 3.22)
set(side modem)

# LTE_SOCKETS_LAB=1 in the environment adds
# sdkconfig.lab (the radio may transmit: the cabled, shielded lab only) and the lab cell (private/lab_cell).
# LTE_CELL_20MHZ=1: for 20 MHz cells; its lab cell is private/lab_cell/sdkconfig.cell20.
set(cell_file sdkconfig.cell)
if("$ENV{LTE_CELL_20MHZ}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../components/modem/lte_netif/sdkconfig.lte20")
  set(cell_file sdkconfig.cell20)
endif()
if("$ENV{LTE_SOCKETS_LAB}" STREQUAL "1")
  set(lab_cell "${CMAKE_CURRENT_LIST_DIR}/../../private/lab_cell/${cell_file}")
  if(NOT EXISTS "${lab_cell}")
    message(FATAL_ERROR "LTE_SOCKETS_LAB: no lab cell ${lab_cell} (docs/getting-started.md, \"Your cell\")")
  endif()
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab" "${lab_cell}")
endif()

include(${CMAKE_CURRENT_LIST_DIR}/../project.cmake)
project(lte_sockets)
