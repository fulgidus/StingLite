set(sec ${CMAKE_CURRENT_LIST_DIR}/../..)
set(uicc ${sec}/../../../third_party/onomondo-uicc)
set(ss ${uicc}/src/softsim)
idf_component_register(SRCS main.c chip.c soft.c ${ss}/crypto/aes-internal.c ${ss}/crypto/aes-internal-enc.c
                       PRIV_INCLUDE_DIRS ${sec} ${sec}/include ${ss} ${ss}/milenage ${ss}/crypto ${uicc}/include
                       PRIV_REQUIRES esp_security esp_rom)
target_compile_definitions(${COMPONENT_LIB} PRIVATE CONFIG_USE_SYSTEM_HEAP)
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing -Wno-pointer-sign)
