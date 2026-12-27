# lte_ue: the LTE UE stack (access, setup, session, NAS/RRC/PDCP/RLC, user plane) and the soft SIM
# (Milenage of third_party/onomondo-uicc). Public API: include/lte_ue.h. The 10 MHz radio parts are in phy10.
set(uicc ${CMAKE_CURRENT_LIST_DIR}/../../../third_party/onomondo-uicc)

# The 20 MHz phone (LTE_CELL_20MHZ) and its cell search: the scan of apps/cell_scan.
set(scan ${CMAKE_CURRENT_LIST_DIR}/../../../apps/cell_scan/main)
set(srcs_20)
if(CONFIG_LTE_CELL_20MHZ)
  set(srcs_20 "lte_ue_20.c" "lte_ue_20_find.c" "${scan}/scan.c" "${scan}/pss.c" "${scan}/sss.c")
endif()

idf_component_register(SRCS ${srcs_20} "lte_ue_api.c" "lte_ue_access.c" "lte_ue_setup.c" "lte_ue_session.c"
                            "s3_lte_attach.c" "s3_lte_dl.c" "s3_lte_nas.c" "s3_lte_up.c"
                            "s3_softsim.c" "s3_softsim_provision.c"
                            "${uicc}/utils/ss_profile.c"
                            "${uicc}/src/softsim/milenage/milenage.c"
                            "${uicc}/src/softsim/milenage/milenage_usim.c"
                       # ".": the apps' attach and the netif's bring-up use the private headers.
                       INCLUDE_DIRS "include" "."
                       PRIV_INCLUDE_DIRS "${uicc}/include" "${uicc}/src/softsim" "../../common/lte_phy" "${scan}"
                       REQUIRES lte_phy esp_sdr sdr_os phy10 lte_sec
                       PRIV_REQUIRES board_xtal lte20) # board_xtal: crystal setting 0 (auto), the scanner's stored value

if(CONFIG_LTE_CELL_20MHZ)
  set_source_files_properties("${scan}/pss.c" "${scan}/sss.c" PROPERTIES COMPILE_OPTIONS "-O2;-ffast-math")
endif()

# The ported code casts between pointer types.
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing)
# memcpy/memset inlined (ESP-IDF turns the built-ins off on Xtensa; sdr_builtins.h).
target_compile_options(${COMPONENT_LIB} PRIVATE
  "$<$<COMPILE_LANGUAGE:C>:SHELL:-include ${CMAKE_CURRENT_LIST_DIR}/../../common/sdr_os/include/sdr_builtins.h>")
# Onomondo's allocator: the C library heap (aes_encrypt_init).
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_USE_SYSTEM_HEAP)
# Onomondo's profile parser passes char hex text as uint8_t (upstream code, vendored unchanged).
set_property(SOURCE "${uicc}/utils/ss_profile.c" APPEND PROPERTY COMPILE_OPTIONS "-Wno-pointer-sign")
# A lab build takes the board's own IMEISV from private/s3_imei.h (#define S3_LTE_NAS_IMEISV "16 digits") when it is there.
set(imei "${CMAKE_CURRENT_LIST_DIR}/../../../private/s3_imei.h")
if(EXISTS "${imei}" AND "$ENV{LTE_SOCKETS_LAB}" STREQUAL "1")
  target_compile_options(${COMPONENT_LIB} PRIVATE "SHELL:-include ${imei}")
endif()
