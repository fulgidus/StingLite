# board_xtal: the board's crystal correction (ppb) in NVS. apps/cell_scan measures and stores it; lte_netif and mhz20
# read it when their crystal setting is 0 (auto: LTE_BOARD_XTAL_PPB, MHZ20_XTAL_PPB).
idf_component_register(SRCS "board_xtal.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES nvs_flash)
