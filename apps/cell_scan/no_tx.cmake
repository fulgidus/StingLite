# The receive-only check (after the link): none of the radio's transmit entry points (esp_sdr: DAC playback, TX gain)
# may be in the image. (force_txon_mode stays: Espressif's librftest object that holds force_rx_gain brings it,
# uncalled.)
execute_process(COMMAND ${NM} ${ELF} OUTPUT_VARIABLE syms RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "no_tx: nm failed on ${ELF}")
endif()
# By prefix, so GCC's clones (.constprop.0, .isra.0, .part.0) and names with digits count too (as scripts/lab/fly.sh).
string(REGEX MATCHALL " [TtWw] (esp_sdr_dac_|esp_sdr_tx_)[^\n]*" tx "${syms}")
if(tx)
  message(FATAL_ERROR "no_tx: transmit code linked into a receive-only image:${tx}")
endif()
