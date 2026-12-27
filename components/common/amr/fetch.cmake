# opencore-amr 0.1.6 (https://sourceforge.net/projects/opencore-amr), Apache-2.0 (its LICENSE, notices in opencore/NOTICE), unchanged.
# The archive stays in <repository>/.build (git-ignored), so it is downloaded once; its SHA-256 is checked at every configure.
# The sources go into the build folder.
set(name opencore-amr-0.1.6)
set(sum 483eb4061088e2b34b358e47540b5d495a96cd468e361050fae615b1809dc4a1)
set(url https://downloads.sourceforge.net/project/opencore-amr/opencore-amr/${name}.tar.gz)
get_filename_component(archive ${CMAKE_CURRENT_LIST_DIR}/../../../.build/${name}.tar.gz ABSOLUTE)
if(NOT EXISTS ${archive})
  message(STATUS "Speech coder (CONFIG_AMR_NB): fetching ${url}")
  file(DOWNLOAD ${url} ${archive}.part STATUS status TIMEOUT 120)
  list(GET status 0 code)
  if(NOT code EQUAL 0)
    message(FATAL_ERROR "CONFIG_AMR_NB needs the speech coder ${name}, and it could not be downloaded: ${status}. "
                        "Is there a network? Or put the file there yourself: ${url} as ${archive}. Or build without CONFIG_AMR_NB.")
  endif()
  file(RENAME ${archive}.part ${archive})
endif()
file(SHA256 ${archive} got)
if(NOT got STREQUAL sum)
  message(FATAL_ERROR "${archive} is not the expected file (SHA-256 ${got}, not ${sum}). Delete it and configure again.")
endif()
file(ARCHIVE_EXTRACT INPUT ${archive} DESTINATION ${CMAKE_BINARY_DIR}/amr)	# with the archive's times: nothing is built twice
set(amr ${CMAKE_BINARY_DIR}/amr/${name})
