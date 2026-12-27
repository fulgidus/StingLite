# lte_sec: pure EPS security (TS 33.401) shared by the UE (components/modem) and the tower mini-core
# (components/tower): the KDF, K_ASME/K_eNB, 128-EIA2/EEA2, the NAS and AS security contexts and SRB PDCP.
# No heap, no logging, no key copies. Milenage itself is third_party/onomondo-uicc, linked by each side.
# It gives Milenage its AES block. AES and SHA-256 are the chip's hardware; on the PC C code (host/sec_soft.h).
idf_component_register(SRCS "s3_lte_sec.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES esp_security esp_rom)
