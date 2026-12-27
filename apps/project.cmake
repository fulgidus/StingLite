# What the apps' CMakeLists.txt share. Set before: side (modem or tower) and, in SDKCONFIG_DEFAULTS, the settings on top of the radio's
# and the app's own sdkconfig.defaults.
# Everything is vendored: no component manager, no network at configure time.
set(ENV{IDF_COMPONENT_MANAGER} 0)
get_filename_component(repo "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(EXTRA_COMPONENT_DIRS "${repo}/components/common" "${repo}/components/${side}")
list(PREPEND SDKCONFIG_DEFAULTS "${repo}/components/modem/lte_netif/sdkconfig.lte" "${CMAKE_CURRENT_SOURCE_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# Only main and what it REQUIRES (plus IDF's common components).
idf_build_set_property(MINIMAL_BUILD ON)
# No home paths in the image or its debug info (the release workflow publishes it).
# Forward slashes: a Windows path such as C:\esp\... would read as escapes ("\e") inside a CMake string.
file(TO_CMAKE_PATH "$ENV{HOME}" home_dir)
file(TO_CMAKE_PATH "$ENV{IDF_PATH}" idf_dir)
foreach(map "${home_dir}=~" "${idf_dir}=/IDF" "${repo}=.") # the last match wins
  if(NOT map MATCHES "^=")
    idf_build_set_property(COMPILE_OPTIONS "-ffile-prefix-map=${map}" APPEND)
  endif()
endforeach()
