# tower_core: the tower's network-side EPS mobility management (mini MME + HSS) -- the mirror of the
# UE's lte_ue NAS. Milenage comes from third_party/onomondo-uicc (as in lte_ue); the KDF and
# security context come from lte_sec. Public API: tower_core.h.
set(uicc ${CMAKE_CURRENT_LIST_DIR}/../../../third_party/onomondo-uicc)
# tower_attach reads the UE's uplink with the phone side's RLC receiver (s3_lte_dl.c, used as it is).
set(ue ${CMAKE_CURRENT_LIST_DIR}/../../modem/lte_ue)

# Internet through the PC (tower_host.h): in a build with TOWER_HOST, which the lab builds of the cells set.
idf_build_get_property(defs COMPILE_DEFINITIONS)
if("TOWER_HOST=1" IN_LIST defs)
  set(host "tower_host.c")
endif()

idf_component_register(SRCS "tower_core.c" "tower_dl.c" "tower_attach.c" "tower_conn.c" ${host}
                            "${ue}/s3_lte_dl.c"
                            "${uicc}/src/softsim/milenage/milenage.c"
                       INCLUDE_DIRS "." "${ue}"
                       PRIV_INCLUDE_DIRS "${uicc}/include" "${uicc}/src/softsim"
                       REQUIRES lte_sec)

# The ported Milenage/AES code casts between pointer types.
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing)
# Smaller uplink RLC receivers than the phone side's (tower_attach.h says why these sizes are enough). PUBLIC: struct
# tower_link has them, so whoever includes tower_attach.h has to agree.
target_compile_definitions(${COMPONENT_LIB} PUBLIC S3_LTE_RLC_SDU_BYTES=288 S3_LTE_RLC_HOLD_BYTES=192)
if(host)	# a whole packet of the host link's MTU, in pieces; sdr_os is in every build that has a console
  target_link_libraries(${COMPONENT_LIB} PRIVATE idf::sdr_os)
  idf_build_get_property(options COMPILE_OPTIONS)
  if(NOT options MATCHES "S3_LTE_RLC_SDU_BYTES")	# the 5G cell has its own size
    target_compile_options(${COMPONENT_LIB} PUBLIC -US3_LTE_RLC_SDU_BYTES -DS3_LTE_RLC_SDU_BYTES=1022)
  endif()
endif()
# Onomondo's allocator: the C library heap (aes_encrypt_init).
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_USE_SYSTEM_HEAP)
