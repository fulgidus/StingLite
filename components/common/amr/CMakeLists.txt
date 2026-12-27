# amr: the speech coder AMR-NB (opencore-amr, Apache-2.0) and voice.h: a task that talks with it. Only where CONFIG_AMR_NB is on.
# The coder is not in the repository: fetch.cmake gets it, only with the option on.
# Encoder_Interface_Encode() writes over the 160 samples it is given. Both take memory when they are set up, none for a frame.
set(srcs)
if(CONFIG_AMR_NB AND NOT CMAKE_BUILD_EARLY_EXPANSION)
  include(${CMAKE_CURRENT_LIST_DIR}/fetch.cmake)	# sets amr, the coder's folder
  set(nb ${amr}/opencore/codecs_v2/audio/gsm_amr)
  file(GLOB srcs ${nb}/amr_nb/common/src/*.cpp ${nb}/amr_nb/enc/src/*.cpp ${nb}/amr_nb/dec/src/*.cpp ${amr}/amrnb/wrapper.cpp)
  # the sources that upstream's own build (amrnb/Makefile.am) does not name
  list(FILTER srcs EXCLUDE REGEX "/common/src/(bits2prm|copy|div_32|l_abs|r_fft|vad1|vad2)\\.cpp$|/enc/src/gsmamr_encoder_wrapper\\.cpp$|/dec/src/(decoder_gsm_amr|pvgsmamrdecoder)\\.cpp$")
  set(dirs ${amr}/amrnb ${amr}/oscl ${nb}/amr_nb/common/include ${nb}/amr_nb/dec/include ${nb}/amr_nb/dec/src ${nb}/amr_nb/enc/src ${nb}/common/dec/include)
  set(voice voice.c)
  set(hot LDFRAGMENTS hot.lf)
  # AMR_SPEECH=<file> at configure time: what the phone says instead of a made-up vowel: samples of 16 bits, 8 kHz, one channel
  if(NOT "$ENV{AMR_SPEECH}" STREQUAL "")
    configure_file("$ENV{AMR_SPEECH}" ${CMAKE_BINARY_DIR}/speech.raw COPYONLY)
    set(speech EMBED_FILES ${CMAKE_BINARY_DIR}/speech.raw)
  endif()
endif()
idf_component_register(SRCS ${srcs} ${voice} INCLUDE_DIRS include REQUIRES nr_l3 esp_timer ${hot} ${speech}
                       PRIV_INCLUDE_DIRS ${dirs})
if(speech)
  target_compile_definitions(${COMPONENT_LIB} PRIVATE VOICE_SPEECH=1)
endif()
if(srcs)
  # C in files named .cpp: upstream's own way (COMPILE_AS_C). No C++ runtime comes in.
  set_source_files_properties(${srcs} PROPERTIES LANGUAGE C COMPILE_OPTIONS "-xc;-std=gnu99;-O2;-fwrapv;-fno-strict-aliasing;-w")
endif()
