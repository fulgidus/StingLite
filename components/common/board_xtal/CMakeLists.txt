# board_xtal: the board's crystal correction (ppb) in NVS. apps/cell_scan measures and stores it; lte_netif
# reads it when its crystal setting is 0 (auto: LTE_BOARD_XTAL_PPB).
idf_component_register(SRCS "board_xtal.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES nvs_flash)
