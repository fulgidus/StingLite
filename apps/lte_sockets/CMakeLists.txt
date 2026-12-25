# lte_sockets: the sockets example. LTE brought up like the Wi-Fi station example, then getaddrinfo, one UDP
# exchange and one TCP exchange with plain BSD sockets (main/main.c). Guide: docs/sockets.md.
cmake_minimum_required(VERSION 3.22)

# Everything is vendored: no component manager, no network at configure time.
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/common" "${CMAKE_CURRENT_LIST_DIR}/../../components/modem")

# The project settings the radio needs, then this app's own. LTE_SOCKETS_LAB=1 in the environment adds
# sdkconfig.lab (the radio may transmit: the cabled, shielded lab only) and the lab cell (private/lab_cell).
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../components/modem/lte_netif/sdkconfig.lte"
                       "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if("$ENV{LTE_SOCKETS_LAB}" STREQUAL "1")
  set(lab_cell "${CMAKE_CURRENT_LIST_DIR}/../../private/lab_cell/sdkconfig.cell")
  if(NOT EXISTS "${lab_cell}")
    message(FATAL_ERROR "LTE_SOCKETS_LAB: no lab cell ${lab_cell} (docs/getting-started.md, \"Your cell\")")
  endif()
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab" "${lab_cell}")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Lab only: LTE_SOCKETS_RAPID=n (0-63) sends preamble n instead of 10 (each new one is made once, see phy10).
if(DEFINED ENV{LTE_SOCKETS_LAB} AND DEFINED ENV{LTE_SOCKETS_RAPID})
  idf_build_set_property(COMPILE_DEFINITIONS "LTE_LAB_RAPID=$ENV{LTE_SOCKETS_RAPID}U" APPEND)
endif()
# Only main and what it REQUIRES (plus IDF's common components).
idf_build_set_property(MINIMAL_BUILD ON)
project(lte_sockets)
