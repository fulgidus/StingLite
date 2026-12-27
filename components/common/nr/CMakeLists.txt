# 5G NR receive: the channel codes and the downlink on CORESET 0. nr_front.c uses the 20 MHz receiver's vector kernels.
idf_component_register(SRCS "nr_code.c" "nr_front.c" "nr_dl.c" "nr_wide.c" "nr_ul.c" "nr_frame.c" "nr_pie.S" "../../modem/lte20/lte20_pie.S" INCLUDE_DIRS "include" REQUIRES lte_phy esp_sdr)
get_filename_component(repo "${CMAKE_CURRENT_LIST_DIR}/../../.." ABSOLUTE)
target_include_directories(${COMPONENT_LIB} PRIVATE ${repo}/components/common/lte_phy)
target_compile_options(${COMPONENT_LIB} PRIVATE -O2 -ffast-math)
