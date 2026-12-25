# cell_tower: the ESP32-S3 as a small LTE test cell (eNB), band 1, 10 MHz (main/app_main.c). CELL_TOWER_LAB=1 in the
# environment adds sdkconfig.lab (the radio may transmit: the cabled, shielded lab only).
cmake_minimum_required(VERSION 3.22)

# Everything is vendored: no component manager, no network at configure time.
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(EXTRA_COMPONENT_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../components/common" "${CMAKE_CURRENT_LIST_DIR}/../../components/tower")
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/../../components/modem/lte_netif/sdkconfig.lte"
                       "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
if("$ENV{CELL_TOWER_LAB}" STREQUAL "1")
  list(APPEND SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.lab")
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Only main and what it REQUIRES (plus IDF's common components).
idf_build_set_property(MINIMAL_BUILD ON)
# No home paths in the image or its debug info.
get_filename_component(repo "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
foreach(map "$ENV{HOME}=~" "$ENV{IDF_PATH}=/IDF" "${repo}=.") # the last match wins
  if(NOT map MATCHES "^=")
    idf_build_set_property(COMPILE_OPTIONS "-ffile-prefix-map=${map}" APPEND)
  endif()
endforeach()
# Lab variants: TOWER_DEFS="M4_MSG3_THIRD=1;M4_SI_WINDOW=1" at configure time (the main image sets none).
foreach(def $ENV{TOWER_DEFS})
  idf_build_set_property(COMPILE_DEFINITIONS "${def}" APPEND)
endforeach()
project(cell_tower)
