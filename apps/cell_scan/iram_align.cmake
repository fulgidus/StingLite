# After the link (Cardputer): stops a build whose analog register code is off the 16-byte boundary that the radio
# PLL's calibration needs there (main/iram_align.S). cmake -DNM=... -DELF=... -P iram_align.cmake
execute_process(COMMAND ${NM} ${ELF} OUTPUT_VARIABLE symbols RESULT_VARIABLE failed)
if(failed)
  message(FATAL_ERROR "iram_align: cannot read ${ELF}")
endif()
if(NOT symbols MATCHES "([0-9a-f]+) [tT] regi2c_ctrl_read_reg_mask\n")
  message(FATAL_ERROR "iram_align: no regi2c_ctrl_read_reg_mask in ${ELF}")
endif()
set(address ${CMAKE_MATCH_1})
if(NOT address MATCHES "0$")
  message(FATAL_ERROR "iram_align: regi2c_ctrl_read_reg_mask is at 0x${address}, not on a 16-byte boundary: "
                      "change the .fill in main/iram_align.S, or the radio's PLL calibration fails often")
endif()
