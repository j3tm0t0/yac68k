cmake_minimum_required(VERSION 3.14...3.31)
project(yac68k VERSION 0.1.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(YAC68K_TOP_LEVEL ON)
else()
  set(YAC68K_TOP_LEVEL OFF)
endif()
option(YAC68K_BUILD_TESTS "Build the tests" ${YAC68K_TOP_LEVEL})
option(YAC68K_BUILD_EXAMPLES "Build the examples" ${YAC68K_TOP_LEVEL})

if(YAC68K_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

include(${CMAKE_CURRENT_SOURCE_DIR}/yac68k.cmake)
add_library(yac68k STATIC ${YAC68K_SOURCES})
add_library(yac68k::yac68k ALIAS yac68k)
target_include_directories(yac68k PUBLIC $<BUILD_INTERFACE:${YAC68K_INCLUDE_DIRS}>)
target_compile_features(yac68k PUBLIC cxx_std_11)
# Header that declares jmp_buf, setjmp and longjmp, for targets without a libc (README). PUBLIC, because jmp_buf is
# a member of m68k::Cpu and every file that includes yac68k/m68k.h must see the same definition.
set(YAC68K_SETJMP_HEADER "" CACHE STRING "Header for setjmp/longjmp, e.g. <my_setjmp.h> (empty: <setjmp.h>)")
if(YAC68K_SETJMP_HEADER)
  target_compile_definitions(yac68k PUBLIC "YAC68K_SETJMP_HEADER=${YAC68K_SETJMP_HEADER}")
endif()
# The core does not use exceptions or RTTI (it must build for bare-metal targets without them)
target_compile_options(yac68k PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)

if(YAC68K_BUILD_EXAMPLES)
  add_executable(yac68k_hello examples/hello.cpp)
  target_link_libraries(yac68k_hello PRIVATE yac68k::yac68k)
endif()

if(YAC68K_BUILD_TESTS)
  enable_testing()
  add_executable(yac68k_cpu_test tests/cpu_test.cpp)
  target_link_libraries(yac68k_cpu_test PRIVATE yac68k::yac68k)
  add_test(NAME cpu_test COMMAND yac68k_cpu_test)
  add_executable(yac68k_cpu_divbcd_test tests/cpu_divbcd_test.cpp)
  target_link_libraries(yac68k_cpu_divbcd_test PRIVATE yac68k::yac68k)
  add_test(NAME cpu_divbcd_test COMMAND yac68k_cpu_divbcd_test)

  # SingleStepTests/m68000 (README, Tests). The runner (POSIX <dirent.h>) is built where that header exists; the test
  # is added only when the data directory (tests/sst/fetch.sh) is given, so that ctest does not report it as skipped.
  include(CheckIncludeFileCXX)
  check_include_file_cxx(dirent.h YAC68K_HAVE_DIRENT_H)
  if(YAC68K_HAVE_DIRENT_H)
    add_executable(yac68k_sst_runner tests/sst/sst_runner.cpp)
    target_link_libraries(yac68k_sst_runner PRIVATE yac68k::yac68k)
  endif()
  set(YAC68K_SST_DIR "" CACHE PATH "SingleStepTests/m68000 checkout (tests/sst/fetch.sh); empty: no sst test")
  if(YAC68K_SST_DIR AND NOT YAC68K_HAVE_DIRENT_H)
    message(FATAL_ERROR "YAC68K_SST_DIR is set, but the SST runner needs <dirent.h>")
  endif()
  if(YAC68K_SST_DIR)
    add_test(NAME sst COMMAND yac68k_sst_runner --baseline ${CMAKE_CURRENT_SOURCE_DIR}/tests/sst/baseline.txt
                              ${YAC68K_SST_DIR}/v1)
  endif()

  if(YAC68K_BUILD_EXAMPLES)
    add_test(NAME hello COMMAND yac68k_hello)
  endif()
endif()
