# lte_sec_test: board check of lte_sec's use of the AES and SHA hardware: every function with key, input and result at all four alignments, on both
# cores at once, against the C code of the PC. No radio, no flash writes.
# Build: bash scripts/lab/build.sh <repo> ../components/common/lte_sec/test_app <build dir>
cmake_minimum_required(VERSION 3.22)
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(lte_sec_test)
