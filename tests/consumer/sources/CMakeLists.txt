# Builds the example with the source list in yac68k.cmake, compiled as part of the consumer's own target
# (the consumer's flags, no yac68k target). Used by CI.
cmake_minimum_required(VERSION 3.14...3.31)
project(yac68k_consumer_sources CXX)
include(../../../yac68k.cmake)
add_executable(consumer ../../../examples/hello.cpp ${YAC68K_SOURCES})
target_include_directories(consumer PRIVATE ${YAC68K_INCLUDE_DIRS})
add_executable(consumer_fpu ../../../examples/mc68881.cpp ${YAC68K_SOURCES} ${YAC68K_MC68881_SOURCES})
target_include_directories(consumer_fpu PRIVATE ${YAC68K_INCLUDE_DIRS})
add_executable(consumer_fpu_040 ../fpu_040.cpp ${YAC68K_SOURCES} ${YAC68K_FPU_040_SOURCES})
target_include_directories(consumer_fpu_040 PRIVATE ${YAC68K_INCLUDE_DIRS})
# without the CPU
add_executable(consumer_state ../fpu_state.cpp ${YAC68K_MC68881_SOURCES})
target_include_directories(consumer_state PRIVATE ${YAC68K_INCLUDE_DIRS})
set_property(TARGET consumer consumer_fpu consumer_fpu_040 consumer_state PROPERTY CXX_STANDARD 11)
if(TARGET yac68k)
  message(FATAL_ERROR "yac68k.cmake defined a target")
endif()
