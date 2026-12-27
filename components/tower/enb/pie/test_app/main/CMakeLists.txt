# The kernels and their C references, compiled in directly (as components/tower/enb/CMakeLists.txt does for the
# srsRAN scrambler): the enb component itself would pull esp_sdr and the radio.
set(repo "${CMAKE_CURRENT_LIST_DIR}/../../../../../..")
set(enb "${repo}/components/tower/enb")
set(lte_phy "${repo}/components/common/lte_phy")
idf_component_register(SRCS "app_main.c" "${enb}/pie/enb_pie.c" "${enb}/pie/enb_pie.S" "${enb}/enb_pbch_live.c"
                            "${enb}/m4/enb_prach.c" "${enb}/enb_pbch.c" "${lte_phy}/sequence.c" "${lte_phy}/rm_turbo.c"
                            "${lte_phy}/fft_sc16.S" "${lte_phy}/dft_pruned.c" "${lte_phy}/pie_rotate.S"
                       INCLUDE_DIRS "."
                       PRIV_INCLUDE_DIRS "${enb}" "${enb}/m4" "${enb}/pie" "${lte_phy}"
                                         "${lte_phy}/include"
                       REQUIRES esp_timer)
set_source_files_properties("${lte_phy}/sequence.c" "${lte_phy}/rm_turbo.c" PROPERTIES COMPILE_OPTIONS "-Wno-format")
