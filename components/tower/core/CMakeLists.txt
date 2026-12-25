# tower_core: the tower's network-side EPS mobility management (mini MME + HSS) -- the mirror of the
# UE's lte_ue NAS. Milenage comes from third_party/onomondo-uicc (as in lte_ue); the KDF and
# security context come from lte_sec. Public API: tower_core.h.
set(uicc ${CMAKE_CURRENT_LIST_DIR}/../../../third_party/onomondo-uicc)
# tower_attach reads the UE's uplink with the phone side's RLC receiver (s3_lte_dl.c, used as it is).
set(ue ${CMAKE_CURRENT_LIST_DIR}/../../modem/lte_ue)

idf_component_register(SRCS "tower_core.c" "tower_dl.c" "tower_crypto.c" "tower_attach.c" "tower_conn.c"
                            "${ue}/s3_lte_dl.c"
                            "${uicc}/src/softsim/milenage/milenage.c"
                            "${uicc}/src/softsim/crypto/aes-internal.c"
                            "${uicc}/src/softsim/crypto/aes-internal-enc.c"
                       INCLUDE_DIRS "." "${ue}"
                       PRIV_INCLUDE_DIRS "${uicc}/include" "${uicc}/src/softsim"
                       REQUIRES lte_sec)

# The ported Milenage/AES code casts between pointer types.
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing)
# Smaller uplink RLC receivers than the phone side's (tower_attach.h says why these sizes are enough). PUBLIC: struct
# tower_link has them, so whoever includes tower_attach.h has to agree.
target_compile_definitions(${COMPONENT_LIB} PUBLIC S3_LTE_RLC_SDU_BYTES=288 S3_LTE_RLC_HOLD_BYTES=192)
# Onomondo's allocator: the C library heap (aes_encrypt_init).
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_USE_SYSTEM_HEAP)
