# phy10: the 10 MHz PHY backend (the cell's PCI, 16 MS/s receive, 50 PRB) of the session engine.
# Its code came out of lte_ue (access, setup, radio, SI) unchanged; same compile options as lte_ue so the moved
# functions build to the same code. lte_ue and phy10 require each other until the old loops go (B5).
idf_component_register(SRCS "phy10.c" "phy10_ul.c" "phy10_si.c" "phy10_rach.c" "phy10_prach.c" "prach_gen.c"
                       INCLUDE_DIRS "."
                       REQUIRES lte_phy esp_sdr sdr_os lte_ue esp_partition)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing)
target_compile_options(${COMPONENT_LIB} PRIVATE
  "$<$<COMPILE_LANGUAGE:C>:SHELL:-include ${CMAKE_CURRENT_LIST_DIR}/../../common/sdr_os/include/sdr_builtins.h>")
