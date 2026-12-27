# nr_ue: the 5G phone's radio side: slots on both cores, the random access.
idf_component_register(SRCS "nr_radio.c" "nr_camp.c" "nr_air.c" "nr_access.c" "nr_connect.c" "nr_dci.c" "nr_look.c" "../phy10/prach_gen.c" INCLUDE_DIRS "include" REQUIRES nr nr_l3 lte_phy esp_sdr sdr_os esp_partition esp_timer)
target_include_directories(${COMPONENT_LIB} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../common/lte_phy ${CMAKE_CURRENT_LIST_DIR}/../phy10)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2)
