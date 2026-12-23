# Builds the example as an outside project that pulls in yac68k with add_subdirectory(),
# the way a project with yac68k as a git submodule would. Used by CI.
cmake_minimum_required(VERSION 3.14...3.31)
project(yac68k_consumer CXX)
enable_testing()
add_subdirectory(../.. yac68k)
add_executable(consumer ../../examples/hello.cpp)
target_link_libraries(consumer PRIVATE yac68k::yac68k)
add_executable(consumer_fpu ../../examples/mc68881.cpp)
target_link_libraries(consumer_fpu PRIVATE yac68k::yac68k yac68k::mc68881)
if(TARGET yac68k_cpu_test OR TARGET yac68k_hello)
  message(FATAL_ERROR "tests or examples were built for a subdirectory build")
endif()
