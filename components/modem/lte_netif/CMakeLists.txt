# lte_netif: the LTE link as a standard esp_netif + lwIP interface (raw IPv4, point to point, no ARP), so BSD
# sockets, getaddrinfo, esp_http_client and MQTT run over LTE, used like Wi-Fi (include/lte_netif.h, docs/sockets.md).
# lte_netif.c: the interface and the library's own radio task (lte_netif_start). Radio side: lte_ue_hold
# (components/modem/lte_ue).
# Project settings the radio needs: sdkconfig.lte (add it to SDKCONFIG_DEFAULTS, as apps/lte_sockets does).
idf_component_register(SRCS "lte_netif.c"
                       INCLUDE_DIRS "include"
                       REQUIRES lte_ue esp_netif lwip esp_event
                       PRIV_REQUIRES esp_sdr sdr_os lte_phy)
# lte_phy_internal.h (the PHY worker's start) is not in lte_phy's public include folder.
target_include_directories(${COMPONENT_LIB} PRIVATE ${CMAKE_CURRENT_LIST_DIR}/../../common/lte_phy)
