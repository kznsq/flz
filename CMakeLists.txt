cmake_minimum_required(VERSION 3.20)

# An Intel CMake running under Rosetta on Apple silicon would otherwise build
# Intel binaries that also run translated.
if(APPLE AND NOT CMAKE_OSX_ARCHITECTURES)
  execute_process(COMMAND sysctl -in sysctl.proc_translated
                  OUTPUT_VARIABLE FLZ_TRANSLATED OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
  if(FLZ_TRANSLATED STREQUAL "1")
    set(CMAKE_OSX_ARCHITECTURES arm64 CACHE STRING "Target architectures" FORCE)
  endif()
endif()

project(flz VERSION 2.2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

find_package(Threads REQUIRED)

add_library(flz src/encoder.cpp src/decoder.cpp src/container.cpp)
target_include_directories(flz PUBLIC include)
target_link_libraries(flz PRIVATE Threads::Threads)
if(MSVC)
  target_compile_options(flz PRIVATE /W4)
else()
  target_compile_options(flz PRIVATE -Wall -Wextra -Wconversion -Wshadow)
endif()

add_executable(flz_cli tools/flz_cli.cpp tools/archive.cpp)
set_target_properties(flz_cli PROPERTIES OUTPUT_NAME flz)
target_link_libraries(flz_cli PRIVATE flz)
if(NOT MSVC)
  target_compile_options(flz_cli PRIVATE -Wall -Wextra -Wconversion -Wshadow)
endif()

include(CTest)
if(BUILD_TESTING)
  add_executable(flz_tests tests/flz_tests.cpp tools/archive.cpp)
  target_link_libraries(flz_tests PRIVATE flz)
  target_include_directories(flz_tests PRIVATE src tools)
  add_test(NAME flz_tests COMMAND flz_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data)
  # A busy or slow machine needs more than the 25 minutes CTest allows by default.
  set_tests_properties(flz_tests PROPERTIES TIMEOUT 7200)
  add_test(NAME flz_command_line
           COMMAND ${CMAKE_COMMAND} -DFLZ=$<TARGET_FILE:flz_cli> -DDATA=${CMAKE_CURRENT_SOURCE_DIR}/tests/data
                   -DWORK=${CMAKE_CURRENT_BINARY_DIR}/command_line_test -DVERSION=${PROJECT_VERSION}
                   -DREADME=${CMAKE_CURRENT_SOURCE_DIR}/README.md -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/command_line.cmake)
  # The codings that promise the same output on every machine compute in
  # whole numbers only: those of samples, of numbers, of words (and their
  # table), of programs
  # and of records, the picture coders that the sample coding hands pictures to,
  # and the estimates of unpacking times that some choices go by.
  add_test(NAME flz_integer_only
           COMMAND ${CMAKE_COMMAND}
                   -DFILES=${CMAKE_CURRENT_SOURCE_DIR}/src/sample_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/number_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/image_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/pixel_network.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/sensor_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/quick_picture.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/unpack_time.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/unpack_memory.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/word_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/decision_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/text_mixing.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/word_list.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/word_table.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/word_table_data.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/trained_picture.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/molecule_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/rule_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/soft_double.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/field_model.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/instruction_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/x86_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/relocation_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/record_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/palette_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/text_split.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/program_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/object_coding.hpp|${CMAKE_CURRENT_SOURCE_DIR}/src/program_files.hpp
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/integer_only.cmake)
endif()
