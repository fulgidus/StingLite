set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)

# The console (app_main.c, on apps/lab_shell.c), the scan (scan.c) and the cell search (pss.c, sss.c, synth.c,
# sib1.c and, for 5G, nr.c: plain C, also built on the PC); nr_scan.c: the 5G scan.
idf_component_register(SRCS "app_main.c" "scan.c" "pss.c" "sss.c" "synth.c" "sib1.c" "nr.c" "nr_scan.c" "../../lab_shell.c"
                       INCLUDE_DIRS "." "../.."
                       REQUIRES nr esp_sdr sdr_os lte_phy lte20 board_xtal esp_timer)
# lte_phy_internal.h (the PHY worker's start) and srsRAN's headers (nr.c) are not in lte_phy's public include folder.
target_include_directories(${COMPONENT_LIB} PRIVATE ${repo}/components/common/lte_phy)
set_source_files_properties(pss.c sss.c synth.c nr.c PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")
set_source_files_properties(pss.c PROPERTIES COMPILE_DEFINITIONS CS_REF_LEN=NR_PSS_LEN)

set(stamped app_main.c)
include(${repo}/apps/build_stamp.cmake)
