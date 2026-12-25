# lte20: the 20 MHz cell (100 PRB; PCI, frequencies and SIB values read at run time). Receive side:
# lte20_front/pdcch/pdsch/rx; send side: lte20_ul.
set(tp ${CMAKE_CURRENT_LIST_DIR}/../../../third_party)
set(rx_srcs "lte20_front.c" "lte20_pdcch.c" "lte20_pdsch.c" "lte20_rx.c")
set(tx_srcs "lte20_ul.c")
set(requires esp_sdr sdr_os lte_phy)
# Receive-only builds for any cell (the scanner): no send side. The send side's lte_ue comes from the app (a
# component's REQUIRES cannot follow its Kconfig), its headers by path.
if(CONFIG_LTE_PHY_ANY_CELL)
  set(tx_srcs)
endif()
idf_component_register(SRCS ${rx_srcs} "lte20_pie.S" ${tx_srcs}
                       INCLUDE_DIRS "include"
                       PRIV_INCLUDE_DIRS "." "../../common/lte_phy" "../lte_ue" "../lte_ue/include" "../phy10" "../../common/lte_sec/include" "${tp}/srsran/include"
                       REQUIRES ${requires})
target_compile_options(${COMPONENT_LIB} PRIVATE -fno-strict-aliasing)
# The hot paths at -O2 (the image builds at -Os).
set_source_files_properties(${rx_srcs} PROPERTIES COMPILE_OPTIONS "-O2;-fcx-limited-range;-fno-math-errno" COMPILE_DEFINITIONS "_GNU_SOURCE")
