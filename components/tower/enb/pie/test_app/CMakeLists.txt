# enb_pie_test: board check of the tower's PIE kernels (components/tower/enb/pie): every output word against the C
# references, cycles per word, and both cores running the kernels at once. No radio, no flash writes.
# Build: bash scripts/lab/build.sh <repo> ../components/tower/enb/pie/test_app <build dir>
cmake_minimum_required(VERSION 3.22)
set(ENV{IDF_COMPONENT_MANAGER} 0)
set(SDKCONFIG_DEFAULTS "${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
idf_build_set_property(MINIMAL_BUILD ON)
project(enb_pie_test)
