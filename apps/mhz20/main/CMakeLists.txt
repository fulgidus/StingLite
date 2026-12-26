set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# The boot and the lab console (app_main.c, on apps/lab_shell.c), the attach (attach20.c) and the cell's frequency
# (find20.c) and PCI by apps/cell_scan's scan and PSS/SSS search.
set(search ../../cell_scan/main/pss.c ../../cell_scan/main/sss.c)
idf_component_register(SRCS "app_main.c" "attach20.c" "find20.c" "../../cell_scan/main/scan.c" "../../cell_scan/main/known.c" "../../cell_scan/main/wall_clock.c" "../../cell_scan/main/busy_line.c" "../../cell_scan/main/scan_verdict.c"
                       "../../cell_scan/main/verdict_led.c" "../../lab_shell.c" ${search}
                       INCLUDE_DIRS "." "../.." "../../cell_scan/main"
                       REQUIRES esp_sdr sdr_os lte_ue lte_phy lte20 board_xtal esp_timer esp_driver_rmt)
target_include_directories(${COMPONENT_LIB} PRIVATE ${repo}/components/common/lte_phy ${repo}/components/modem/lte_ue ${repo}/components/modem/phy10)
set_source_files_properties(${search} PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")

# The build stamp (apps/build_stamp.cmake): <build dir>/build_stamp/build_stamp.h, given to app_main.c.
set(stamp_h ${CMAKE_BINARY_DIR}/build_stamp/build_stamp.h)
add_custom_target(lte_build_stamp
  COMMAND ${CMAKE_COMMAND} -DSRC_DIR=${repo} -DOUT=${stamp_h}
          -P ${repo}/apps/build_stamp.cmake
  BYPRODUCTS ${stamp_h}
  COMMENT "Refreshing the build stamp")
add_dependencies(${COMPONENT_LIB} lte_build_stamp)
set_source_files_properties(app_main.c PROPERTIES COMPILE_OPTIONS "-include;${stamp_h}"
                                                  OBJECT_DEPENDS ${stamp_h})
