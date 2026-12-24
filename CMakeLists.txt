cmake_minimum_required(VERSION 3.14...3.31)
project(yac68k VERSION 1.0.0 LANGUAGES CXX)

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  set(YAC68K_TOP_LEVEL ON)
else()
  set(YAC68K_TOP_LEVEL OFF)
endif()
option(YAC68K_BUILD_TESTS "Build the tests" ${YAC68K_TOP_LEVEL})
option(YAC68K_BUILD_EXAMPLES "Build the examples" ${YAC68K_TOP_LEVEL})
option(YAC68K_INSTALL "Add the install rules (cmake --install) and the package config for find_package(yac68k)"
       ${YAC68K_TOP_LEVEL})

if(YAC68K_TOP_LEVEL AND NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

include(${CMAKE_CURRENT_SOURCE_DIR}/yac68k.cmake)
add_library(yac68k STATIC ${YAC68K_SOURCES})
add_library(yac68k::yac68k ALIAS yac68k)
target_include_directories(yac68k PUBLIC $<BUILD_INTERFACE:${YAC68K_INCLUDE_DIRS}>)
target_compile_features(yac68k PUBLIC cxx_std_11)
# Header that declares jmp_buf, setjmp and longjmp, for targets without a libc (docs/platforms.md). PUBLIC, because
# jmp_buf is a member of the CPU state (m68k::detail::CpuCore) and every file that includes yac68k/m68k.h must see
# the same definition.
set(YAC68K_SETJMP_HEADER "" CACHE STRING "Header for setjmp/longjmp, e.g. <my_setjmp.h> (empty: <setjmp.h>)")
if(YAC68K_SETJMP_HEADER)
  target_compile_definitions(yac68k PUBLIC "YAC68K_SETJMP_HEADER=${YAC68K_SETJMP_HEADER}")
endif()
# CPU models besides the MC68000 (README, "CPU model"). Off by default: they are not finished. Each model adds its
# code and a 128 KB opcode table (.bss); the 68020 and the 68EC020 share one. PUBLIC: code that links yac68k sees the
# same macro. A build from the plain source lists (yac68k.mk, yac68k.cmake) has the 68000 only, unless
# YAC68K_WITH_68010, YAC68K_WITH_68020 or YAC68K_WITH_68030 is defined.
option(YAC68K_WITH_68010 "Include the MC68010 (Cpu::setModel(m68k::Model::M68010))" OFF)
if(YAC68K_WITH_68010)
  target_compile_definitions(yac68k PUBLIC YAC68K_WITH_68010)
endif()
option(YAC68K_WITH_68020 "Include the MC68020 and MC68EC020 (Model::M68020, Model::M68EC020); not finished" OFF)
if(YAC68K_WITH_68020)
  target_compile_definitions(yac68k PUBLIC YAC68K_WITH_68020)
endif()
option(YAC68K_WITH_68030 "Include the MC68030 (Model::M68030); not finished" OFF)
if(YAC68K_WITH_68030)
  target_compile_definitions(yac68k PUBLIC YAC68K_WITH_68030)
endif()
# The core does not use exceptions or RTTI (it must build for bare-metal targets without them)
if(MSVC)
  # MSVC and clang-cl. /EHs-c- /GR-: no C++ exceptions or RTTI. C4324: Cpu is padded because jmp_buf is 16-byte
  # aligned on x64. C4611: setjmp and C++ object destruction (the core has no objects with destructors in the frames
  # between setjmp and longjmp; see the README for the Bus callbacks).
  target_compile_options(yac68k PRIVATE /W4 /EHs-c- /GR- /wd4324 /wd4611)
else()
  target_compile_options(yac68k PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)
endif()
# The MC68881 as a peripheral (yac68k/mc68881.h), a library of its own that does not need the CPU. Not part of a build
# that neither installs yac68k nor links it.
add_library(yac68k_mc68881 STATIC ${YAC68K_MC68881_SOURCES})
add_library(yac68k::mc68881 ALIAS yac68k_mc68881)
set_target_properties(yac68k_mc68881 PROPERTIES EXPORT_NAME mc68881)
if(NOT YAC68K_INSTALL)
  set_target_properties(yac68k_mc68881 PROPERTIES EXCLUDE_FROM_ALL ON)
endif()
target_include_directories(yac68k_mc68881 PUBLIC $<BUILD_INTERFACE:${YAC68K_INCLUDE_DIRS}>)
target_compile_features(yac68k_mc68881 PUBLIC cxx_std_11)
if(MSVC)
  target_compile_options(yac68k_mc68881 PRIVATE /W4 /EHs-c- /GR-)
else()
  target_compile_options(yac68k_mc68881 PRIVATE -Wall -Wextra -fno-exceptions -fno-rtti)
endif()
# Source-based coverage with Clang and a record of the executed opcodes (tests/coverage/run.sh)
option(YAC68K_COVERAGE "Instrument the core and the tests for coverage (Clang only)" OFF)
if(YAC68K_COVERAGE)
  # -fprofile-update=atomic: table_thread_test runs the core in several threads. Plain counter updates from them get
  # lost, and a count that llvm-cov derives by subtraction (the false or true side of a condition) can then come out
  # one too low or too high, so that a covered condition shows as never true or never false at random.
  target_compile_options(yac68k PUBLIC -fprofile-instr-generate -fcoverage-mapping -fprofile-update=atomic)
  # Instantiate every non-template member of the core, so that one that nothing calls shows as not covered
  target_compile_definitions(yac68k PRIVATE YAC68K_INSTANTIATE_ALL)
  target_link_options(yac68k PUBLIC -fprofile-instr-generate)
  target_compile_options(yac68k_mc68881 PUBLIC -fprofile-instr-generate -fcoverage-mapping -fprofile-update=atomic)
  target_link_options(yac68k_mc68881 PUBLIC -fprofile-instr-generate)
endif()

if(YAC68K_INSTALL)
  # cmake --install (CMake 3.15 or later) installs the library, the headers and a package config:
  #   find_package(yac68k 1.0 REQUIRED)
  #   target_link_libraries(your_target PRIVATE yac68k::yac68k)
  include(GNUInstallDirs)
  include(CMakePackageConfigHelpers)
  set(YAC68K_CMAKE_DIR "${CMAKE_INSTALL_LIBDIR}/cmake/yac68k")
  install(TARGETS yac68k yac68k_mc68881 EXPORT yac68kTargets
          ARCHIVE DESTINATION "${CMAKE_INSTALL_LIBDIR}"
          INCLUDES DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
  install(DIRECTORY "${YAC68K_INCLUDE_DIRS}/yac68k" DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}"
          FILES_MATCHING PATTERN "*.h")
  install(EXPORT yac68kTargets NAMESPACE yac68k:: DESTINATION "${YAC68K_CMAKE_DIR}")
  configure_package_config_file(cmake/yac68kConfig.cmake.in "${CMAKE_CURRENT_BINARY_DIR}/yac68kConfig.cmake"
                                INSTALL_DESTINATION "${YAC68K_CMAKE_DIR}")
  # While the version is 0.x, a new minor version may break the API (docs/compatibility.md), so only the same minor
  # version is compatible; from 1.0 on, the same major version.
  if(yac68k_VERSION_MAJOR EQUAL 0)
    set(YAC68K_COMPATIBILITY SameMinorVersion)
  else()
    set(YAC68K_COMPATIBILITY SameMajorVersion)
  endif()
  write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/yac68kConfigVersion.cmake"
                                   VERSION ${yac68k_VERSION} COMPATIBILITY ${YAC68K_COMPATIBILITY})
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/yac68kConfig.cmake" "${CMAKE_CURRENT_BINARY_DIR}/yac68kConfigVersion.cmake"
          DESTINATION "${YAC68K_CMAKE_DIR}")
endif()

if(YAC68K_BUILD_EXAMPLES)
  add_executable(yac68k_hello examples/hello.cpp)
  target_link_libraries(yac68k_hello PRIVATE yac68k::yac68k)
  add_executable(yac68k_board examples/board.cpp)
  target_link_libraries(yac68k_board PRIVATE yac68k::yac68k)
  add_executable(yac68k_mc68881_example examples/mc68881.cpp)
  target_link_libraries(yac68k_mc68881_example PRIVATE yac68k::yac68k yac68k::mc68881)
  add_executable(yac68k_fastpages_savestate examples/fastpages_savestate.cpp)
  target_link_libraries(yac68k_fastpages_savestate PRIVATE yac68k::yac68k)
  add_executable(yac68k_m68020_example examples/m68020.cpp)
  target_link_libraries(yac68k_m68020_example PRIVATE yac68k::yac68k)
  add_executable(yac68k_m68010_paging examples/m68010_paging.cpp)
  target_link_libraries(yac68k_m68010_paging PRIVATE yac68k::yac68k)
endif()

if(YAC68K_BUILD_TESTS)
  enable_testing()
  add_executable(yac68k_cpu_test tests/cpu_test.cpp)
  target_link_libraries(yac68k_cpu_test PRIVATE yac68k::yac68k)
  add_test(NAME cpu_test COMMAND yac68k_cpu_test)
  add_executable(yac68k_cpu_divbcd_test tests/cpu_divbcd_test.cpp)
  target_link_libraries(yac68k_cpu_divbcd_test PRIVATE yac68k::yac68k)
  add_test(NAME cpu_divbcd_test COMMAND yac68k_cpu_divbcd_test)
  add_executable(yac68k_opcode_test tests/opcode_test.cpp)
  target_link_libraries(yac68k_opcode_test PRIVATE yac68k::yac68k)
  target_include_directories(yac68k_opcode_test PRIVATE src) # the opcode table (src/m68k_core.h)
  add_test(NAME opcode_test COMMAND yac68k_opcode_test)
  # Several threads construct the first Cpu at the same time (its own executable: no Cpu may exist before)
  find_package(Threads REQUIRED)
  add_executable(yac68k_table_thread_test tests/table_thread_test.cpp)
  target_link_libraries(yac68k_table_thread_test PRIVATE yac68k::yac68k Threads::Threads)
  target_include_directories(yac68k_table_thread_test PRIVATE src) # the opcode table (src/m68k_core.h)
  add_test(NAME table_thread_test COMMAND yac68k_table_thread_test)
  add_executable(yac68k_instruction_test tests/instruction_test.cpp)
  target_link_libraries(yac68k_instruction_test PRIVATE yac68k::yac68k)
  add_test(NAME instruction_test COMMAND yac68k_instruction_test)
  add_executable(yac68k_cpu_api_test tests/cpu_api_test.cpp)
  target_link_libraries(yac68k_cpu_api_test PRIVATE yac68k::yac68k)
  add_test(NAME cpu_api_test COMMAND yac68k_cpu_api_test)
  # Whether the library has the 68010: the test checks that Cpu::modelAvailable() and setModel() agree with the build
  target_compile_definitions(yac68k_cpu_api_test PRIVATE YAC68K_TEST_HAS_68010=$<BOOL:${YAC68K_WITH_68010}>
                                                      YAC68K_TEST_HAS_68020=$<BOOL:${YAC68K_WITH_68020}>
                                                      YAC68K_TEST_HAS_68030=$<BOOL:${YAC68K_WITH_68030}>)
  if(YAC68K_WITH_68010)
    add_executable(yac68k_m68010_test tests/m68010_test.cpp)
    target_link_libraries(yac68k_m68010_test PRIVATE yac68k::yac68k)
    add_test(NAME m68010_test COMMAND yac68k_m68010_test)
    add_executable(yac68k_m68010_continuation_test tests/m68010_continuation_test.cpp)
    target_link_libraries(yac68k_m68010_continuation_test PRIVATE yac68k::yac68k)
    add_test(NAME m68010_continuation_test COMMAND yac68k_m68010_continuation_test)
    add_executable(yac68k_m68010_random_frame_test tests/m68010_random_frame_test.cpp)
    target_link_libraries(yac68k_m68010_random_frame_test PRIVATE yac68k::yac68k)
    add_test(NAME m68010_random_frame_test COMMAND yac68k_m68010_random_frame_test)
    # Tests of the 68010 written from the manuals alone (tests/m68010). Without arguments each leaves out the groups
    # listed in tests/m68010/pending.h, the features not written yet
    foreach(t exception_test fault_test loop_test timing_test timing_tables_test)
      add_executable(yac68k_m68010_${t} tests/m68010/${t}.cpp)
      target_link_libraries(yac68k_m68010_${t} PRIVATE yac68k::yac68k)
      add_test(NAME m68010_${t} COMMAND yac68k_m68010_${t})
    endforeach()
  endif()
  if(YAC68K_WITH_68030)
    # The MC68030 as a model: its opcode map against the 68020, MOVEC, CACR, reset, setModel(), the MMU registers
    add_executable(yac68k_m68030_model_test tests/m68030/model_test.cpp)
    target_link_libraries(yac68k_m68030_model_test PRIVATE yac68k::yac68k)
    add_test(NAME m68030_model_test COMMAND yac68k_m68030_model_test)
    # Rules of the saved state and the MMU registers that the other tests do not reach
    add_executable(yac68k_m68030_state_test tests/m68030/state_test.cpp)
    target_link_libraries(yac68k_m68030_state_test PRIVATE yac68k::yac68k)
    add_test(NAME m68030_state_test COMMAND yac68k_m68030_state_test)
  endif()
  if(YAC68K_WITH_68020)
    # The programming model of the MC68020: SR, the stack pointers, control registers, reset, saving the state
    add_executable(yac68k_m68020_registers_test tests/m68020/registers_test.cpp)
    target_link_libraries(yac68k_m68020_registers_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_registers_test COMMAND yac68k_m68020_registers_test)
  endif()
  if(YAC68K_WITH_68020)
    # The bus of the MC68020: bus cycles and Bus calls per operand size, address and port width (UM Table 5-6)
    add_executable(yac68k_m68020_bus_test tests/m68020/bus_test.cpp)
    target_link_libraries(yac68k_m68020_bus_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_bus_test COMMAND yac68k_m68020_bus_test)
    add_executable(yac68k_m68020_cache_test tests/m68020/cache_test.cpp)
    target_link_libraries(yac68k_m68020_cache_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_cache_test COMMAND yac68k_m68020_cache_test)
    # run() of a loop served by the cache must come back (a regression of #153): a hang fails here
    set_tests_properties(m68020_cache_test PROPERTIES TIMEOUT 60)
    # The addressing modes of the MC68020, compared with a model (tests/m68020/model.h)
    add_executable(yac68k_m68020_ea_test tests/m68020/ea_test.cpp)
    target_link_libraries(yac68k_m68020_ea_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_ea_test COMMAND yac68k_m68020_ea_test)
    # Its integer instructions, MOVES and BKPT
    add_executable(yac68k_m68020_instruction_test tests/m68020/instruction_test.cpp)
    target_link_libraries(yac68k_m68020_instruction_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_instruction_test COMMAND yac68k_m68020_instruction_test)
    # CPU space cycles get no wait states from the bus classes
    add_executable(yac68k_m68020_cpu_space_test tests/m68020/cpu_space_test.cpp)
    target_link_libraries(yac68k_m68020_cpu_space_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_cpu_space_test COMMAND yac68k_m68020_cpu_space_test)
    # Its bit field instructions
    add_executable(yac68k_m68020_bitfield_test tests/m68020/bitfield_test.cpp)
    target_link_libraries(yac68k_m68020_bitfield_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_bitfield_test COMMAND yac68k_m68020_bitfield_test)
    # CALLM and RTM
    add_executable(yac68k_m68020_module_test tests/m68020/module_test.cpp)
    target_link_libraries(yac68k_m68020_module_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_module_test COMMAND yac68k_m68020_module_test)
    # Its clocks, against the tables of the User's Manual
    add_executable(yac68k_m68020_timing_test tests/m68020/timing_test.cpp)
    target_link_libraries(yac68k_m68020_timing_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_timing_test COMMAND yac68k_m68020_timing_test)
    # Exception processing of the MC68020: frames $0 / $1 / $2, RTE, trace, master stack (M10.7)
    add_executable(yac68k_m68020_exception_test tests/m68020/exception_test.cpp)
    target_link_libraries(yac68k_m68020_exception_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_exception_test COMMAND yac68k_m68020_exception_test)
  endif()
  # The reference model of the MC68030's MMU against the manual. It has no code of the library
  add_executable(yac68k_m68030_mmu_model_test tests/m68030/mmu_model_test.cpp)
  target_compile_features(yac68k_m68030_mmu_model_test PRIVATE cxx_std_11)
  add_test(NAME m68030_mmu_model_test COMMAND yac68k_m68030_mmu_model_test)
  if(YAC68K_WITH_68020)
    # The extension block of the MC68020: bus classes, wait states, fast pages above 16 MB
    add_executable(yac68k_m68020_ext_test tests/m68020/ext_test.cpp)
    target_link_libraries(yac68k_m68020_ext_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_ext_test COMMAND yac68k_m68020_ext_test)
    add_executable(yac68k_m68020_ext_limits_test tests/m68020/ext_limits_test.cpp)
    target_link_libraries(yac68k_m68020_ext_limits_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_ext_limits_test COMMAND yac68k_m68020_ext_limits_test)
    # CAS, CAS2 and the bus lock of the MC68020 (M10.6)
    add_executable(yac68k_m68020_cas_test tests/m68020/cas_test.cpp)
    target_link_libraries(yac68k_m68020_cas_test PRIVATE yac68k::yac68k)
    add_test(NAME m68020_cas_test COMMAND yac68k_m68020_cas_test)
  endif()
  if(YAC68K_WITH_68030)
    # The MC68030's address translation: TTx, the table search and the ATC, against lists computed from UM30 section 9
    add_executable(yac68k_m68030_translation_test tests/m68030/translation_test.cpp)
    target_link_libraries(yac68k_m68030_translation_test PRIVATE yac68k::yac68k)
    add_test(NAME m68030_translation_test COMMAND yac68k_m68030_translation_test)
    add_executable(yac68k_m68030_model_comparison_test tests/m68030/model_comparison_test.cpp)
    target_link_libraries(yac68k_m68030_model_comparison_test PRIVATE yac68k::yac68k)
    add_test(NAME m68030_model_comparison_test COMMAND yac68k_m68030_model_comparison_test)
    add_executable(yac68k_m68030_model_access_test tests/m68030/model_access_test.cpp)
    target_link_libraries(yac68k_m68030_model_access_test PRIVATE yac68k::yac68k)
    add_test(NAME m68030_model_access_test COMMAND yac68k_m68030_model_access_test)
  endif()
  # The reference model of the MC68040's MMU against the manual. It has no code of the library
  # The reference model of the MMU of the MC68040 and the MC68060 against the manuals. It has no code of the library
  add_executable(yac68k_m68040_mmu_model_test tests/m68040/mmu_model_test.cpp)
  target_compile_features(yac68k_m68040_mmu_model_test PRIVATE cxx_std_11)
  add_test(NAME m68040_mmu_model_test COMMAND yac68k_m68040_mmu_model_test)
  add_executable(yac68k_m68060_mmu_model_test tests/m68040/mmu060_model_test.cpp)
  target_compile_features(yac68k_m68060_mmu_model_test PRIVATE cxx_std_11)
  add_test(NAME m68060_mmu_model_test COMMAND yac68k_m68060_mmu_model_test)
  if(YAC68K_WITH_68020)
    # The coprocessor interface of the MC68020 with a scripted coprocessor (tests/m68020/coprocessor_bus.h): the first
    # access of all line F words, and the dialogs of each primitive, frames, RTE, trace, interrupts and the saved state
    foreach(t coprocessor_test coprocessor_dialog_test coprocessor_model_change_test)
      add_executable(yac68k_m68020_${t} tests/m68020/${t}.cpp)
      target_link_libraries(yac68k_m68020_${t} PRIVATE yac68k::yac68k)
      add_test(NAME m68020_${t} COMMAND yac68k_m68020_${t})
    endforeach()
    # The MC68020 with the library's own MC68881 / MC68882
    add_executable(yac68k_m68020_fpu_test tests/m68020/fpu_test.cpp)
    target_link_libraries(yac68k_m68020_fpu_test PRIVATE yac68k::yac68k yac68k::mc68881)
    add_test(NAME m68020_fpu_test COMMAND yac68k_m68020_fpu_test)
  endif()
  add_executable(yac68k_run_control_test tests/run_control_test.cpp)
  target_link_libraries(yac68k_run_control_test PRIVATE yac68k::yac68k)
  add_test(NAME run_control_test COMMAND yac68k_run_control_test)
  add_executable(yac68k_address_error_test tests/address_error_test.cpp)
  target_link_libraries(yac68k_address_error_test PRIVATE yac68k::yac68k)
  add_test(NAME address_error_test COMMAND yac68k_address_error_test)
  add_executable(yac68k_address_boundary_test tests/address_boundary_test.cpp)
  target_link_libraries(yac68k_address_boundary_test PRIVATE yac68k::yac68k)
  add_test(NAME address_boundary_test COMMAND yac68k_address_boundary_test)
  if(YAC68K_WITH_68010)
    add_executable(yac68k_m68010_push_fault_test tests/m68010_push_fault_test.cpp)
    target_link_libraries(yac68k_m68010_push_fault_test PRIVATE yac68k::yac68k)
    add_test(NAME m68010_push_fault_test COMMAND yac68k_m68010_push_fault_test)
  endif()
  add_executable(yac68k_trace_test tests/trace_test.cpp)
  target_link_libraries(yac68k_trace_test PRIVATE yac68k::yac68k)
  add_test(NAME trace_test COMMAND yac68k_trace_test)
  add_executable(yac68k_bus_order_test tests/bus_order_test.cpp)
  target_link_libraries(yac68k_bus_order_test PRIVATE yac68k::yac68k)
  add_test(NAME bus_order_test COMMAND yac68k_bus_order_test)
  add_executable(yac68k_fpu_arith_test tests/fpu_arith_test.cpp)
  target_link_libraries(yac68k_fpu_arith_test PRIVATE yac68k::mc68881)
  add_test(NAME fpu_arith_test COMMAND yac68k_fpu_arith_test)
  add_executable(yac68k_fpu_test tests/fpu_test.cpp)
  target_link_libraries(yac68k_fpu_test PRIVATE yac68k::mc68881)
  add_test(NAME fpu_test COMMAND yac68k_fpu_test)
  add_executable(yac68k_fpu_clocks_test tests/fpu_clocks_test.cpp)
  target_link_libraries(yac68k_fpu_clocks_test PRIVATE yac68k::mc68881)
  add_test(NAME fpu_clocks_test COMMAND yac68k_fpu_clocks_test)
  # The FPU of the MC68040, internal and in no library yet: with the arithmetic and the registers from the library
  add_executable(yac68k_fpu_040_test tests/fpu_040_test.cpp src/fpu_040.cpp src/fpu_040_frame.cpp)
  target_link_libraries(yac68k_fpu_040_test PRIVATE yac68k::mc68881)
  add_test(NAME fpu_040_test COMMAND yac68k_fpu_040_test)
  # The same for the MC68060
  add_executable(yac68k_fpu_060_test tests/fpu_060_test.cpp src/fpu_060.cpp)
  target_link_libraries(yac68k_fpu_060_test PRIVATE yac68k::mc68881)
  add_test(NAME fpu_060_test COMMAND yac68k_fpu_060_test)
  add_executable(yac68k_mc68881_test tests/mc68881_test.cpp)
  target_link_libraries(yac68k_mc68881_test PRIVATE yac68k::mc68881)
  add_test(NAME mc68881_test COMMAND yac68k_mc68881_test)
  option(YAC68K_FPU_ORACLE "Build the comparison of the FPU arithmetic with GNU MPFR (needs MPFR and GMP)" OFF)
  if(YAC68K_FPU_ORACLE)
    find_path(YAC68K_MPFR_INCLUDE_DIR mpfr.h)
    find_library(YAC68K_MPFR_LIBRARY mpfr)
    find_library(YAC68K_GMP_LIBRARY gmp)
    if(NOT YAC68K_MPFR_INCLUDE_DIR OR NOT YAC68K_MPFR_LIBRARY OR NOT YAC68K_GMP_LIBRARY)
      message(FATAL_ERROR "YAC68K_FPU_ORACLE needs GNU MPFR 4.1 or later and GMP")
    endif()
    add_executable(yac68k_fpu_oracle_test tests/fpu_oracle_test.cpp src/fpu_040.cpp)
    target_include_directories(yac68k_fpu_oracle_test PRIVATE ${YAC68K_MPFR_INCLUDE_DIR})
    target_link_libraries(yac68k_fpu_oracle_test PRIVATE yac68k::mc68881 ${YAC68K_MPFR_LIBRARY} ${YAC68K_GMP_LIBRARY})
    add_test(NAME fpu_oracle_test COMMAND yac68k_fpu_oracle_test)
    # Includes src/fpu_functions.cpp itself, so not with the library
    add_executable(yac68k_fpu_accuracy_test tests/fpu_accuracy_test.cpp src/fpu_arith.cpp src/fpu_decimal.cpp)
    target_compile_features(yac68k_fpu_accuracy_test PRIVATE cxx_std_11)
    target_include_directories(yac68k_fpu_accuracy_test PRIVATE ${YAC68K_INCLUDE_DIRS} ${YAC68K_MPFR_INCLUDE_DIR})
    target_link_libraries(yac68k_fpu_accuracy_test PRIVATE ${YAC68K_MPFR_LIBRARY} ${YAC68K_GMP_LIBRARY})
    add_test(NAME fpu_accuracy_test COMMAND yac68k_fpu_accuracy_test)
    # Prints src/fpu_constants.inc and src/fpu_tables.inc
    add_executable(yac68k_fpu_constants_gen tests/fpu_constants_gen.cpp)
    target_compile_features(yac68k_fpu_constants_gen PRIVATE cxx_std_11)
    target_include_directories(yac68k_fpu_constants_gen PRIVATE ${YAC68K_MPFR_INCLUDE_DIR})
    target_link_libraries(yac68k_fpu_constants_gen PRIVATE ${YAC68K_MPFR_LIBRARY} ${YAC68K_GMP_LIBRARY})
  endif()
  # Speed and bus error cost (docs/platforms.md, Compilers); not a test
  add_executable(yac68k_bench tests/bench/bench.cpp)
  target_link_libraries(yac68k_bench PRIVATE yac68k::yac68k)
  add_executable(yac68k_fpu_bench tests/bench/fpu_bench.cpp)
  target_link_libraries(yac68k_fpu_bench PRIVATE yac68k::mc68881)

  # SingleStepTests/m68000 (docs/testing.md). The runner (POSIX <dirent.h>) is built where that header exists; the test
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
  # itest of Motorola's M68060 Software Package on the 68020 (tests/itest/fetch.sh): added only when the file is given
  set(YAC68K_ITEST_SA "" CACHE FILEPATH "itest.sa (tests/itest/fetch.sh); empty: no itest test")
  if(YAC68K_ITEST_SA AND NOT YAC68K_WITH_68020)
    message(FATAL_ERROR "YAC68K_ITEST_SA is set, but itest needs YAC68K_WITH_68020")
  endif()
  if(YAC68K_ITEST_SA)
    add_executable(yac68k_itest_runner tests/itest/itest_runner.cpp)
    target_link_libraries(yac68k_itest_runner PRIVATE yac68k::yac68k)
    add_test(NAME itest COMMAND yac68k_itest_runner ${YAC68K_ITEST_SA})
  endif()
  if(YAC68K_SST_DIR)
    add_test(NAME sst COMMAND yac68k_sst_runner --baseline ${CMAKE_CURRENT_SOURCE_DIR}/tests/sst/baseline.txt
                              --order-baseline ${CMAKE_CURRENT_SOURCE_DIR}/tests/sst/bus_order_baseline.txt
                              --timing-baseline ${CMAKE_CURRENT_SOURCE_DIR}/tests/sst/bus_timing_baseline.txt
                              ${YAC68K_SST_DIR}/v1)
  endif()

  if(YAC68K_BUILD_EXAMPLES)
    add_test(NAME hello COMMAND yac68k_hello)
    add_test(NAME board COMMAND yac68k_board)
    add_test(NAME mc68881 COMMAND yac68k_mc68881_example)
    set_tests_properties(mc68881 PROPERTIES PASS_REGULAR_EXPRESSION "1\\.4142135623730950")
    add_test(NAME fastpages_savestate COMMAND yac68k_fastpages_savestate)
    add_test(NAME m68020_example COMMAND yac68k_m68020_example)
    if(YAC68K_WITH_68020)
      set_tests_properties(m68020_example PROPERTIES PASS_REGULAR_EXPRESSION "cache on : d0=36")
    endif()
    if(YAC68K_WITH_68010)
      add_test(NAME m68010_paging COMMAND yac68k_m68010_paging)
    endif()
  endif()

  if(YAC68K_COVERAGE)
    # Every test that executes instructions. Not opcode_test: it looks at the opcode table that the recorder replaces
    # and executes invalid opcodes only. Not table_thread_test: the recorder constructs a Cpu before main(), and the
    # test needs the first construction to happen in its threads.
    # The tests of the 68010 and 68020 record those models' opcodes (opcode_recorder.cpp writes one file per model).
    foreach(test yac68k_cpu_test yac68k_cpu_api_test yac68k_cpu_divbcd_test yac68k_instruction_test
                 yac68k_address_error_test yac68k_trace_test yac68k_bus_order_test yac68k_run_control_test
                 yac68k_sst_runner
                 yac68k_m68010_test yac68k_m68010_continuation_test yac68k_m68010_random_frame_test
                 yac68k_m68010_push_fault_test yac68k_m68010_exception_test yac68k_m68010_fault_test
                 yac68k_m68010_loop_test yac68k_m68010_timing_test
                 yac68k_m68020_registers_test yac68k_m68020_bus_test yac68k_m68020_cache_test yac68k_m68020_ea_test
                 yac68k_m68020_instruction_test yac68k_m68020_cpu_space_test yac68k_m68020_bitfield_test
                 yac68k_m68020_module_test yac68k_m68020_timing_test yac68k_m68020_exception_test
                 yac68k_m68020_ext_test yac68k_m68020_ext_limits_test yac68k_m68020_cas_test yac68k_m68020_fpu_test
                 yac68k_m68020_coprocessor_test yac68k_m68020_coprocessor_dialog_test
                 yac68k_m68020_coprocessor_model_change_test yac68k_itest_runner)
      if(TARGET ${test})
        target_sources(${test} PRIVATE tests/coverage/opcode_recorder.cpp)
        target_include_directories(${test} PRIVATE src) # the opcode table (src/m68k_core.h)
      endif()
    endforeach()
  endif()
endif()
