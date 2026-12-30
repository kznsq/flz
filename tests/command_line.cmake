# Checks of the command-line tool: the coding it picks without options, the
# options that pick one, unpacking, what it prints, and the arguments it
# refuses. CTest runs this script with FLZ (the tool), DATA (tests/data), WORK
# (an empty directory of its own), VERSION (the project's) and README (the
# file) defined.

file(REMOVE_RECURSE "${WORK}")
file(MAKE_DIRECTORY "${WORK}")

# Runs the tool and checks its exit code.
function(run expected)
  execute_process(COMMAND "${FLZ}" ${ARGN} RESULT_VARIABLE result OUTPUT_QUIET ERROR_QUIET)
  if(NOT result EQUAL expected)
    message(FATAL_ERROR "flz ${ARGN}: exit code ${result}, expected ${expected}")
  endif()
endfunction()

# Checks the header byte of a .flz file (the first byte after the two sizes)
# under a mask.
function(check_coding file mask expected what)
  file(READ "${WORK}/${file}" hex OFFSET 8 LIMIT 1 HEX)
  math(EXPR masked "0x${hex} & ${mask}")
  if(NOT masked EQUAL expected)
    message(FATAL_ERROR "${file}: header byte 0x${hex}, expected ${what}")
  endif()
endfunction()

# Checks that a .flz file is coded by a coder that is slower to unpack than
# byte codes: context models or token cells (header flag 8), or the word code
# (one region, of kind 23).
function(check_slower file)
  file(READ "${WORK}/${file}" hex OFFSET 8 LIMIT 3 HEX)
  string(SUBSTRING "${hex}" 0 2 flags)
  math(EXPR slower "0x${flags} & 8")
  if(NOT slower EQUAL 8 AND NOT hex STREQUAL "110117")
    message(FATAL_ERROR "${file}: header bytes ${hex}, expected a slower coder")
  endif()
endfunction()

# Checks that a .flz file unpacks to its original.
function(check_unpacks file original)
  run(0 -f -d "${WORK}/${file}" "${WORK}/unpacked")
  execute_process(COMMAND "${CMAKE_COMMAND}" -E compare_files "${WORK}/unpacked" "${original}" RESULT_VARIABLE differ)
  if(differ)
    message(FATAL_ERROR "${file} does not unpack to ${original}")
  endif()
endfunction()

# Text long enough for words: eight copies of sample.txt, about 400 KB.
file(READ "${DATA}/sample.txt" sample)
set(text "")
foreach(copy RANGE 7)
  string(APPEND text "${sample}")
endforeach()
file(WRITE "${WORK}/text.txt" "${text}")
file(COPY "${DATA}/sample.bin" DESTINATION "${WORK}")

# Header flags: 8 and 16 together are words (token cells), 16 alone byte
# codes, neither the FLZ 1.0 format; flag 1 may join the first two.
run(0 "${WORK}/text.txt")
check_coding(text.txt.flz 254 24 "words")
check_unpacks(text.txt.flz "${WORK}/text.txt")

run(0 "${WORK}/sample.bin")
check_coding(sample.bin.flz 24 16 "byte codes")
check_unpacks(sample.bin.flz "${DATA}/sample.bin")

run(0 -y "${WORK}/text.txt" "${WORK}/text_y.flz")
check_coding(text_y.flz 24 16 "byte codes")
check_unpacks(text_y.flz "${WORK}/text.txt")

run(0 -1 "${WORK}/text.txt" "${WORK}/text_1.flz")
check_coding(text_1.flz 24 0 "the FLZ 1.0 format")
check_unpacks(text_1.flz "${WORK}/text.txt")

# As fast to unpack as xz: byte codes for text.
run(0 -s "${WORK}/text.txt" "${WORK}/text_s.flz")
check_coding(text_s.flz 24 16 "byte codes")
check_unpacks(text_s.flz "${WORK}/text.txt")

# More time than xz's: four times is not enough for any slower coder of
# text; a hundred thousand times is, for one that is not byte codes alone.
run(0 -s4 "${WORK}/text.txt" "${WORK}/text_s4.flz")
check_coding(text_s4.flz 24 16 "byte codes")
check_unpacks(text_s4.flz "${WORK}/text.txt")
run(0 -s2.5 "${WORK}/text.txt" "${WORK}/text_s25.flz")
check_unpacks(text_s25.flz "${WORK}/text.txt")
run(0 -s100000 "${WORK}/text.txt" "${WORK}/text_slow.flz")
check_slower(text_slow.flz)
check_unpacks(text_slow.flz "${WORK}/text.txt")
run(2 -s0 "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -s0.5 "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -s4x "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -s1.234 "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -s100001 "${WORK}/text.txt" "${WORK}/text_bad.flz")

# No limit on the time: a slower coder; with one MiB of memory, byte codes.
run(0 -smax "${WORK}/text.txt" "${WORK}/text_max.flz")
check_slower(text_max.flz)
check_unpacks(text_max.flz "${WORK}/text.txt")
run(0 -smax -M1 "${WORK}/text.txt" "${WORK}/text_max_m1.flz")
check_coding(text_max_m1.flz 24 16 "byte codes")
check_unpacks(text_max_m1.flz "${WORK}/text.txt")
run(2 -smaxx "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -smax2 "${WORK}/text.txt" "${WORK}/text_bad.flz")

# A memory limit for unpacking goes with -s: one MiB leaves byte codes.
run(0 -s100000 -M1 "${WORK}/text.txt" "${WORK}/text_m1.flz")
check_coding(text_m1.flz 24 16 "byte codes")
check_unpacks(text_m1.flz "${WORK}/text.txt")
run(0 -s16 -M64 "${WORK}/text.txt" "${WORK}/text_m64.flz")
check_unpacks(text_m64.flz "${WORK}/text.txt")
run(2 -M64 "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -y -M64 "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -s -M0 "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -s -M6x "${WORK}/text.txt" "${WORK}/text_bad.flz")
run(2 -s -M1048577 "${WORK}/text.txt" "${WORK}/text_bad.flz")

# Raw photographs as fast as their sizes allow; text as with -s.
run(0 -r "${WORK}/text.txt" "${WORK}/text_r.flz")
check_coding(text_r.flz 24 16 "byte codes")
check_unpacks(text_r.flz "${WORK}/text.txt")

# The last option that picks a coding counts.
run(0 -1 -z "${WORK}/text.txt" "${WORK}/text_z.flz")
check_coding(text_z.flz 254 24 "words")

# Directories pack into archives, but not in the FLZ 1.0 format.
file(MAKE_DIRECTORY "${WORK}/dir")
file(COPY "${DATA}/sample.txt" "${DATA}/sample.bin" DESTINATION "${WORK}/dir")
run(2 -1 "${WORK}/dir")
run(0 "${WORK}/dir")
run(0 -t "${WORK}/dir.flza")

# The bar and the line at the end are for terminals: nothing is printed where
# there is none, but with -v the line at the end of an archive (line ends
# compared as LF: on Windows the tool writes CR LF).
function(check_output pattern)
  execute_process(COMMAND "${FLZ}" ${ARGN} RESULT_VARIABLE result OUTPUT_VARIABLE printed ERROR_VARIABLE errors)
  string(REPLACE "\r\n" "\n" printed "${printed}")
  if(NOT result EQUAL 0 OR NOT errors STREQUAL "" OR NOT printed MATCHES "${pattern}")
    message(FATAL_ERROR "flz ${ARGN}: exit code ${result}, printed \"${printed}\" and \"${errors}\", expected ${pattern}")
  endif()
endfunction()
check_output("^$" -f "${WORK}/sample.bin")
check_output("^$" -f "${WORK}/dir")
check_output("^$" "${WORK}/dir.flza" "${WORK}/dir_quiet")
check_output("\nPacked 2 files: [0-9,]+ -> [0-9,]+ bytes \\([0-9.]+%\\) in [0-9.]+ s\n$" -v -f "${WORK}/dir")
check_output("\nUnpacked 2 files: [0-9,]+ -> [0-9,]+ bytes in [0-9.]+ s\n$" -v "${WORK}/dir.flza" "${WORK}/dir_told")

# The version is the project's, and the README shows the usage text as it is
# (line ends as above).
execute_process(COMMAND "${FLZ}" --version RESULT_VARIABLE result OUTPUT_VARIABLE version)
string(REPLACE "\r\n" "\n" version "${version}")
if(NOT result EQUAL 0 OR NOT version STREQUAL "FLZ ${VERSION}\n")
  message(FATAL_ERROR "flz --version: exit code ${result}, \"${version}\", expected FLZ ${VERSION}")
endif()
execute_process(COMMAND "${FLZ}" --help RESULT_VARIABLE result ERROR_VARIABLE help)
string(REPLACE "\r\n" "\n" help "${help}")
string(FIND "${help}" "Usage: " start)
if(NOT result EQUAL 0 OR start EQUAL -1)
  message(FATAL_ERROR "flz --help: exit code ${result}, or no usage text")
endif()
string(SUBSTRING "${help}" ${start} -1 help)
file(READ "${README}" readme)
string(REPLACE "\r\n" "\n" readme "${readme}")
string(FIND "${readme}" "${help}" found)
if(found EQUAL -1)
  message(FATAL_ERROR "README.md does not show the usage text of flz --help")
endif()

run(2 -q "${WORK}/sample.bin")
run(1 "${WORK}/sample.bin")
