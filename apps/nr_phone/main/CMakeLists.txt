set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)
# NR_BENCH (environment): a folder with bench.c, the lab's timing tests with their recorded slots (not in the repository).
set(bench)
if(NOT "$ENV{NR_BENCH}" STREQUAL "")
  set(bench "$ENV{NR_BENCH}/bench.c")
endif()
# The soft SIM (components/modem/lte_ue's, without the 4G phone around it).
set(uicc ${repo}/third_party/onomondo-uicc)
set(sim ${repo}/components/modem/lte_ue/s3_softsim.c ${uicc}/utils/ss_profile.c ${uicc}/src/softsim/milenage/milenage.c ${uicc}/src/softsim/milenage/milenage_usim.c)
# The SSB search is the scanner's.
set(search ../../cell_scan/main)
idf_component_register(SRCS "app_main.c" "../../lab_shell.c" ${search}/scan.c ${search}/sib1.c ${search}/pss.c ${search}/sss.c ${search}/nr.c ${search}/nr_scan.c ${search}/synth.c ${sim} ${bench}
                       INCLUDE_DIRS "." "../.." "${search}"
                       REQUIRES nr nr_l3 nr_ue amr lte20 lte_sec esp_sdr sdr_os lte_phy board_xtal esp_timer)
target_include_directories(${COMPONENT_LIB} PRIVATE ${repo}/components/common/lte_phy ${uicc}/include ${uicc}/src/softsim)
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_USE_SYSTEM_HEAP)
# nr_l3, linked after this, wants it.
if(CONFIG_NR_PHONE_ALLOW_TX)
  target_link_libraries(${COMPONENT_LIB} INTERFACE "-u s3_softsim_authenticate")
endif()
set_source_files_properties(${uicc}/utils/ss_profile.c PROPERTIES COMPILE_OPTIONS "-Wno-pointer-sign")
set_source_files_properties(${sim} PROPERTIES COMPILE_OPTIONS "-fno-strict-aliasing;-Wno-pointer-sign")
set_source_files_properties(${search}/pss.c ${search}/sss.c ${search}/synth.c ${search}/nr.c PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")
set_source_files_properties(${search}/pss.c PROPERTIES COMPILE_DEFINITIONS CS_REF_LEN=NR_PSS_LEN)
if(bench)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE NR_BENCH=1)
endif()

set(stamped app_main.c)
include(${repo}/apps/build_stamp.cmake)
