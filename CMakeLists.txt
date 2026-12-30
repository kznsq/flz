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

project(flz VERSION 2.3 LANGUAGES CXX)

# Models take more memory than 32 bits address, and the packed bytes are
# checked on 64-bit machines only.
if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
  message(FATAL_ERROR "FLZ builds for 64-bit targets only")
endif()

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

# The calls to the file system: files_posix.cpp on POSIX systems,
# files_windows.cpp on Windows; each compiles to nothing on the other.
set(FLZ_TOOL_SOURCES tools/archive.cpp tools/files_posix.cpp tools/files_windows.cpp)

add_executable(flz_cli tools/flz_cli.cpp ${FLZ_TOOL_SOURCES})
set_target_properties(flz_cli PROPERTIES OUTPUT_NAME flz)
target_link_libraries(flz_cli PRIVATE flz)
if(NOT MSVC)
  target_compile_options(flz_cli PRIVATE -Wall -Wextra -Wconversion -Wshadow)
endif()
# A Windows program that needs no DLLs of the compiler beside it.
if(MINGW)
  target_link_options(flz_cli PRIVATE -static)
endif()

include(CTest)
if(BUILD_TESTING)
  add_executable(flz_tests tests/flz_tests.cpp ${FLZ_TOOL_SOURCES})
  target_link_libraries(flz_tests PRIVATE flz)
  if(MINGW)
    target_link_options(flz_tests PRIVATE -static)
  endif()
  target_include_directories(flz_tests PRIVATE src tools)
  # Each group of tests that main names is a test of its own, so that several
  # run side by side with ctest -j.
  file(READ tests/flz_tests.cpp FLZ_TEST_SOURCE)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS tests/flz_tests.cpp)
  string(FIND "${FLZ_TEST_SOURCE}" "\nint main(" FLZ_TEST_MAIN)
  string(SUBSTRING "${FLZ_TEST_SOURCE}" ${FLZ_TEST_MAIN} -1 FLZ_TEST_SOURCE)
  string(REGEX MATCHALL "\n        {\"[^\"\n]+\", " FLZ_TEST_GROUPS "${FLZ_TEST_SOURCE}")
  if(NOT FLZ_TEST_GROUPS)
    message(FATAL_ERROR "tests/flz_tests.cpp names no groups of tests")
  endif()
  foreach(group IN LISTS FLZ_TEST_GROUPS)
    string(REGEX REPLACE "^[^\"]*\"([^\"]+)\".*$" "\\1" group "${group}")
    add_test(NAME ${group} COMMAND flz_tests ${CMAKE_CURRENT_SOURCE_DIR}/tests/data ${group})
    # A busy or slow machine needs more than the 25 minutes CTest allows by default.
    set_tests_properties(${group} PROPERTIES TIMEOUT 7200)
  endforeach()
  add_test(NAME flz_command_line
           COMMAND ${CMAKE_COMMAND} -DFLZ=$<TARGET_FILE:flz_cli> -DDATA=${CMAKE_CURRENT_SOURCE_DIR}/tests/data
                   -DWORK=${CMAKE_CURRENT_BINARY_DIR}/command_line_test -DVERSION=${PROJECT_VERSION}
                   -DREADME=${CMAKE_CURRENT_SOURCE_DIR}/README.md -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/command_line.cmake)
  # The same input packs to the same bytes on every machine: no source that can
  # decide them computes in floating point.
  add_test(NAME flz_integer_only
           COMMAND ${CMAKE_COMMAND} -DSOURCE=${CMAKE_CURRENT_SOURCE_DIR}
                   -P ${CMAKE_CURRENT_SOURCE_DIR}/tests/integer_only.cmake)
endif()
