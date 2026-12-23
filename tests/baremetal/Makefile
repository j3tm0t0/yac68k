# Freestanding build of the core for ARM Cortex-M3 (no libc, no libstdc++), run on QEMU with semihosting.
# Used by CI (.github/workflows/baremetal.yml).
#   make -C tests/baremetal run                 # GCC (arm-none-eabi-g++)
#   make -C tests/baremetal check-without-fpu   # a program without the FPU must not link any of it
#   make -C tests/baremetal run COMPILER=clang  # Clang (links with arm-none-eabi-g++ for libgcc)
#   make -C tests/baremetal run MODELS=-DYAC68K_WITH_68020   # with other CPU models in the core
#   make -C tests/baremetal sizes               # sizeof(m68k::Cpu) and the sizes of the core's objects
YAC68K_DIR := ../..
include $(YAC68K_DIR)/yac68k.mk

CROSS ?= arm-none-eabi-
COMPILER ?= gcc
CXXSTD ?= -std=c++11
QEMU ?= qemu-system-arm
# CPU models besides the 68000, as -D flags (e.g. -DYAC68K_WITH_68020); each set gets its own build directory
MODELS ?=
BUILD := build-$(COMPILER)$(subst -std=,-,$(CXXSTD))$(subst -DYAC68K_WITH_,-,$(MODELS))

ARCH := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft
ifeq ($(COMPILER),clang)
CLANGXX ?= clang++
CXX := $(CLANGXX) --target=thumbv7m-none-eabi
# Same enum size as arm-none-eabi GCC and its libgcc
TARGET_FLAGS := -fshort-enums
FREESTANDING_INCLUDE := $(shell $(CLANGXX) -print-resource-dir)/include
else
CXX := $(CROSS)g++
TARGET_FLAGS := -nostdinc++
FREESTANDING_INCLUDE := $(shell $(CXX) -print-file-name=include)
endif
LD := $(CROSS)g++
AR := $(CROSS)ar

# -nostdinc keeps the C library's headers out: only the compiler's own freestanding headers (stdint.h, stddef.h)
# can be included.
CXXFLAGS := $(ARCH) $(TARGET_FLAGS) $(CXXSTD) -O2 -Wall -Wextra -Werror -ffreestanding -fno-exceptions -fno-rtti \
	-nostdinc -isystem $(FREESTANDING_INCLUDE) \
	$(YAC68K_INCLUDES) -I . -DYAC68K_SETJMP_HEADER='"baremetal_setjmp.h"' $(MODELS)
# Only libgcc (the compiler's helper routines, here 64-bit division) is linked: no libc, no libstdc++.
# No --gc-sections: every function of the core is linked, also those the test does not call, so each symbol they
# refer to must be defined.
LDFLAGS := $(ARCH) -nostdlib -nostartfiles -T link.ld
LDLIBS := -lgcc

# The FPU is not in YAC68K_SRCS yet
CORE_SRCS := $(YAC68K_SRCS) $(YAC68K_DIR)/src/fpu_arith.cpp $(YAC68K_DIR)/src/fpu_functions.cpp \
             $(YAC68K_DIR)/src/fpu.cpp $(YAC68K_DIR)/src/mc68881.cpp
SRCS := $(CORE_SRCS) main.cpp startup.cpp runtime.cpp setjmp.S
OBJS := $(addprefix $(BUILD)/,$(addsuffix .o,$(notdir $(SRCS))))
HDRS := baremetal_setjmp.h semihost.h $(YAC68K_DEPS) $(YAC68K_DIR)/src/fpu.h $(YAC68K_DIR)/src/fpu_arith.h \
        $(YAC68K_DIR)/src/fpu_internal.h $(YAC68K_DIR)/src/fpu_tables.inc \
        $(YAC68K_DIR)/src/fpu_constants.inc $(YAC68K_DIR)/src/fpu_powers.inc \
        $(YAC68K_DIR)/tests/fpu_arith_cases.h $(YAC68K_DIR)/tests/fpu_sequence.h \
        $(YAC68K_DIR)/src/mc68881.h $(YAC68K_DIR)/tests/mc68881_sequence.h

vpath %.cpp $(YAC68K_DIR)/src .

$(BUILD)/baremetal.elf: $(OBJS) link.ld
	$(LD) $(LDFLAGS) -o $@ $(OBJS) $(LDLIBS)

$(BUILD)/%.cpp.o: %.cpp $(HDRS) | $(BUILD)
	$(CXX) $(CXXFLAGS) -c -o $@ $<

$(BUILD)/setjmp.S.o: setjmp.S | $(BUILD)
	$(CXX) $(ARCH) $(TARGET_FLAGS) -c -o $@ $<

$(BUILD):
	mkdir -p $@

# The core's objects, for the symbol check in CI
core-objs:
	@echo $(addprefix $(BUILD)/,$(addsuffix .o,$(notdir $(CORE_SRCS))))

run: $(BUILD)/baremetal.elf
	$(QEMU) -M mps2-an385 -cpu cortex-m3 -nographic -monitor none -serial none \
		-semihosting-config enable=on,target=native -kernel $<

# The core as a library, as most build systems link it: the linker takes only the objects that the program refers to.
# The same program is linked without and with the test of the FPU. The map file of the first one must not have any FPU
# object or symbol; the second one shows that the search would find them.
$(BUILD)/libyac68k.a: $(addprefix $(BUILD)/,$(addsuffix .o,$(notdir $(CORE_SRCS))))
	rm -f $@
	$(AR) rcs $@ $^

$(BUILD)/main_cpu_only.o: main.cpp $(HDRS) | $(BUILD)
	$(CXX) $(CXXFLAGS) -DWITHOUT_FPU -c -o $@ $<

TEST_OBJS := $(addprefix $(BUILD)/,startup.cpp.o runtime.cpp.o setjmp.S.o)
$(BUILD)/cpu_only.elf: $(BUILD)/main_cpu_only.o $(TEST_OBJS) $(BUILD)/libyac68k.a link.ld
	$(LD) $(LDFLAGS) -Wl,-Map=$(@:.elf=.map) -o $@ $(filter-out link.ld,$^) $(LDLIBS)
$(BUILD)/with_fpu.elf: $(BUILD)/main.cpp.o $(TEST_OBJS) $(BUILD)/libyac68k.a link.ld
	$(LD) $(LDFLAGS) -Wl,-Map=$(@:.elf=.map) -o $@ $(filter-out link.ld,$^) $(LDLIBS)

# grep must end with status 1 (nothing found), not with an error
check-without-fpu: $(BUILD)/cpu_only.elf $(BUILD)/with_fpu.elf
	$(CROSS)size $^
	grep -Eqi 'fpu|mc68881' $(BUILD)/with_fpu.map
	$(CROSS)nm $(BUILD)/cpu_only.elf > $(BUILD)/cpu_only.nm
	grep -Ei 'fpu|mc68881' $(BUILD)/cpu_only.map $(BUILD)/cpu_only.nm; test $$? -eq 1
	@echo "no FPU code or data in the program without the FPU"

clean:
	rm -rf build-*
.PHONY: run clean core-objs check-without-fpu sizes

# sizeof(m68k::Cpu), as the size of an array in a small object; then text, data and bss of the core's objects
$(BUILD)/cpu_size.o: $(YAC68K_DIR)/include/yac68k/m68k.h | $(BUILD)
	echo '#include "yac68k/m68k.h"' > $(BUILD)/cpu_size.cpp
	echo 'char cpuSize[sizeof(m68k::Cpu)];' >> $(BUILD)/cpu_size.cpp
	$(CXX) $(CXXFLAGS) -c -o $@ $(BUILD)/cpu_size.cpp
sizes: $(BUILD)/cpu_size.o $(addprefix $(BUILD)/,$(addsuffix .o,$(notdir $(YAC68K_SRCS))))
	@echo "sizeof(m68k::Cpu) = $$(( 0x$$($(CROSS)nm -S $< | awk '$$4 == "cpuSize" {print $$2}') ))"
	$(CROSS)size -t $(filter-out $<,$^)
