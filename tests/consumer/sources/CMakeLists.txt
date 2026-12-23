# Builds the example with the source list in yac68k.cmake, compiled as part of the consumer's own target
# (the consumer's flags, no yac68k target). Used by CI.
cmake_minimum_required(VERSION 3.14...3.31)
project(yac68k_consumer_sources CXX)
include(../../../yac68k.cmake)
add_executable(consumer ../../../examples/hello.cpp ${YAC68K_SOURCES})
target_include_directories(consumer PRIVATE ${YAC68K_INCLUDE_DIRS})
set_property(TARGET consumer PROPERTY CXX_STANDARD 11)
if(TARGET yac68k)
  message(FATAL_ERROR "yac68k.cmake defined a target")
endif()
