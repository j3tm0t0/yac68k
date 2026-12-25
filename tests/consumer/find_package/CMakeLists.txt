# Builds the example against an installed yac68k (cmake --install), found with find_package(). Used by CI:
#   cmake -S . -B build && cmake --build build && cmake --install build --prefix <prefix>
#   cmake -S tests/consumer/find_package -B build-fp -DCMAKE_PREFIX_PATH=<prefix>
cmake_minimum_required(VERSION 3.14...3.31)
project(yac68k_consumer_find_package CXX)
set(YAC68K_REQUIRED_VERSION 1.2 CACHE STRING "version given to find_package (run.sh checks that 2.0 and 0.1 are rejected)")
find_package(yac68k ${YAC68K_REQUIRED_VERSION} REQUIRED)
add_executable(consumer ../../../examples/hello.cpp)
target_link_libraries(consumer PRIVATE yac68k::yac68k)
add_executable(consumer_fpu ../../../examples/mc68881.cpp)
target_link_libraries(consumer_fpu PRIVATE yac68k::yac68k yac68k::mc68881)
add_executable(consumer_fpu_040 ../fpu_040.cpp)
target_link_libraries(consumer_fpu_040 PRIVATE yac68k::yac68k yac68k::fpu_040)
# without the CPU
add_executable(consumer_state ../fpu_state.cpp)
target_link_libraries(consumer_state PRIVATE yac68k::mc68881)
