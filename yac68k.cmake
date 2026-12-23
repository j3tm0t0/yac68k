# Source list for builds that do not use this project's CMakeLists.txt as a subdirectory.
#   include(path/to/yac68k/yac68k.cmake)
#   target_sources(your_target PRIVATE ${YAC68K_SOURCES})
#   target_include_directories(your_target PRIVATE ${YAC68K_INCLUDE_DIRS})
set(YAC68K_ROOT "${CMAKE_CURRENT_LIST_DIR}")
set(YAC68K_SOURCES
  "${YAC68K_ROOT}/src/m68k.cpp"
  "${YAC68K_ROOT}/src/m68k_state.cpp")
set(YAC68K_INCLUDE_DIRS "${YAC68K_ROOT}/include")
