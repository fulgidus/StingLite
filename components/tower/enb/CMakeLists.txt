# tower/enb: the LTE cell-tower (eNB) downlink. enb_frame.c builds the OFDM subframe windows (plain C, also
# built on the PC by host/run.sh); enb_pbch.c encodes the MIB, enb_grid.c lays CRS and
# PBCH into the resource grid, proto_stream/enb_stream.c streams the subframes out of the ESP-SDR DAC. The srsRAN scrambler
# (srsran_sequence_*) comes from lte_phy; its headers sit in lte_phy's private include dir, so the srsRAN
# include path is added here directly.
# The srsRAN scrambler is compiled in directly (one file); REQUIRES lte_phy would drag the whole UE decoder,
# which needs cell-config Kconfig the tower does not set.
# The DCI 1A / PDSCH / PHICH encoder (enb_sib1.c: SI messages, RAR, Msg4) also compiles in two more lte_phy files:
# srsRAN's turbo rate matcher (rm_turbo.c) and the run-time PDCCH REG map (cell_regs.c, with its header and
# dl_decode.h's prototype).
# The PUSCH receiver (m4/enb_pusch.c) adds the turbo helpers cbsegm.c, tc_interl_lte.c (QPP), zc_sequence.c (DMRS),
# lte_tables.c, vecstub.c; its SR detector the UE's PUCCH builder, pucch1a.c.
set(lte_phy "${CMAKE_CURRENT_LIST_DIR}/../../common/lte_phy")
set(lte_pusch_names cbsegm.c tc_interl_lte.c zc_sequence.c lte_tables.c vecstub.c pucch1a.c)
# The PRACH detector's FFT: esp-dsp's S3 sc16 kernel (as lte_phy's fft1024_fwd_sc16, with lte_phy's table).
set(dsp "${CMAKE_CURRENT_LIST_DIR}/../../../third_party/esp-dsp/modules")
set(fft "${dsp}/fft/fixed/dsps_fft2r_sc16_aes3.S")
list(TRANSFORM lte_pusch_names PREPEND "${lte_phy}/" OUTPUT_VARIABLE lte_pusch)
idf_component_register(SRCS "enb_frame.c" "enb_pbch.c" "enb_grid.c" "enb_sib1.c" "enb_sib2.c" "enb_beacon.c" "enb_pbch_live.c" "enb_fill.c" "enb_ctrl.c" "enb_ctrl_pie.S" "proto_stream/enb_stream.c" "pie/enb_pie.c" "pie/enb_pie.S" "m4/enb_m4.c" "m4/enb_prach.c" "m4/enb_rar.c" "m4/enb_pusch.c" "m4/enb_pusch_pie.S" "m4/enb_msg4.c"
                            "${lte_phy}/sequence.c" "${lte_phy}/rm_turbo.c" "${lte_phy}/cell_regs.c" "${fft}" ${lte_pusch}
                       INCLUDE_DIRS "." "proto_stream" "pie" "m4"
                       PRIV_INCLUDE_DIRS "${CMAKE_CURRENT_LIST_DIR}/../../../third_party/srsran/include"
                                         "${lte_phy}" "${lte_phy}/include"
                       REQUIRES esp_sdr sdr_os core lte_sec)
set_source_files_properties(enb_frame.c enb_ctrl.c m4/enb_prach.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties("${lte_phy}/sequence.c" "${lte_phy}/rm_turbo.c"
                            PROPERTIES COMPILE_OPTIONS "-Wno-format")
set_source_files_properties(${lte_pusch} PROPERTIES COMPILE_OPTIONS "-Wno-format;-O2")
set_source_files_properties(m4/enb_pusch.c PROPERTIES COMPILE_OPTIONS "-O2")
set_source_files_properties("${fft}" PROPERTIES COMPILE_DEFINITIONS "CONFIG_DSP_OPTIMIZED=1"
                            INCLUDE_DIRECTORIES "${dsp}/fft/include;${dsp}/common/include")
