set(repo ${CMAKE_CURRENT_LIST_DIR}/../../..)
set(gnb ${repo}/components/tower/nr)
set(enb ${repo}/components/tower/enb)
# The 5G cell (components/tower/nr: no component of its own, its name is the shared layer's) with the 4G cell's preamble detector.
idf_component_register(SRCS "app_main.c" "${gnb}/nr_gnb.c" "${gnb}/nr_gnb_dl.c" "${gnb}/nr_gnb_ul.c" "${gnb}/nr_gnb_sib1.c" "${gnb}/nr_gnb_pie.S"
                            "${enb}/m4/enb_prach.c" "${enb}/pie/enb_pie.c" "${enb}/pie/enb_pie.S"
                       INCLUDE_DIRS "."
                       REQUIRES nr nr_l3 core lte_sec lte_phy esp_sdr sdr_os board_xtal nvs_flash esp_timer)
target_include_directories(${COMPONENT_LIB} PRIVATE ${gnb} ${enb}/m4 ${enb}/pie ${enb}/proto_stream ${enb} ${repo}/components/common/lte_phy)
set_source_files_properties(${gnb}/nr_gnb.c ${gnb}/nr_gnb_dl.c ${gnb}/nr_gnb_ul.c ${enb}/m4/enb_prach.c PROPERTIES COMPILE_OPTIONS "-O2")
