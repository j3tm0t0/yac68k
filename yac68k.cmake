# Source list for builds that do not use this project's CMakeLists.txt as a subdirectory.
#   include(path/to/yac68k/yac68k.cmake)
#   target_sources(your_target PRIVATE ${YAC68K_SOURCES})
#   target_include_directories(your_target PRIVATE ${YAC68K_INCLUDE_DIRS})
set(YAC68K_ROOT "${CMAKE_CURRENT_LIST_DIR}")
set(YAC68K_SOURCES
  "${YAC68K_ROOT}/src/m68k.cpp"
  "${YAC68K_ROOT}/src/m68k_state.cpp")
# The MC68881 as a peripheral (yac68k/mc68881.h), only if you use it. It does not need YAC68K_SOURCES.
set(YAC68K_MC68881_SOURCES
  "${YAC68K_ROOT}/src/fpu_arith.cpp"
  "${YAC68K_ROOT}/src/fpu_registers.cpp"
  "${YAC68K_ROOT}/src/fpu_decimal.cpp"
  "${YAC68K_ROOT}/src/fpu_functions.cpp"
  "${YAC68K_ROOT}/src/fpu_clocks.cpp"
  "${YAC68K_ROOT}/src/fpu.cpp"
  "${YAC68K_ROOT}/src/mc68881.cpp")
# The FPU of the MC68040 (yac68k/m68040_fpu.h), only if you use Model::M68040. The first two files are in the list above
# too: with both lists, remove the duplicates (list(REMOVE_DUPLICATES)).
set(YAC68K_FPU_040_SOURCES
  "${YAC68K_ROOT}/src/fpu_arith.cpp"
  "${YAC68K_ROOT}/src/fpu_registers.cpp"
  "${YAC68K_ROOT}/src/fpu_040.cpp"
  "${YAC68K_ROOT}/src/fpu_040_frame.cpp"
  "${YAC68K_ROOT}/src/m68040_fpu.cpp")
# The same for the MC68060
set(YAC68K_FPU_060_SOURCES
  "${YAC68K_ROOT}/src/fpu_arith.cpp"
  "${YAC68K_ROOT}/src/fpu_registers.cpp"
  "${YAC68K_ROOT}/src/fpu_060.cpp"
  "${YAC68K_ROOT}/src/m68060_fpu.cpp")
set(YAC68K_INCLUDE_DIRS "${YAC68K_ROOT}/include")
