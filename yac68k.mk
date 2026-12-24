# Source list for Make-based builds.
#   YAC68K_DIR := path/to/yac68k
#   include $(YAC68K_DIR)/yac68k.mk
#   CXXFLAGS += $(YAC68K_INCLUDES)
#   OBJS += $(YAC68K_SRCS:.cpp=.o)   (or your own object rules)
# YAC68K_DEPS lists the headers and included sources, for dependency rules.
ifeq ($(origin YAC68K_DIR),undefined)
YAC68K_DIR := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))
endif
YAC68K_SRCS := $(YAC68K_DIR)/src/m68k.cpp $(YAC68K_DIR)/src/m68k_state.cpp
# The MC68881 as a peripheral (yac68k/mc68881.h), only if you use it. It does not need YAC68K_SRCS.
YAC68K_MC68881_SRCS := $(addprefix $(YAC68K_DIR)/src/,fpu_arith.cpp fpu_registers.cpp fpu_decimal.cpp \
	fpu_functions.cpp fpu_clocks.cpp fpu.cpp mc68881.cpp)
# The FPU of the MC68040 (yac68k/m68040_fpu.h), only if you use Model::M68040. The first two files are in the list above
# too: with both lists, remove the duplicates ($(sort ...)).
YAC68K_FPU_040_SRCS := $(addprefix $(YAC68K_DIR)/src/,fpu_arith.cpp fpu_registers.cpp fpu_040.cpp \
	fpu_040_frame.cpp m68040_fpu.cpp)
# The same for the MC68060
YAC68K_FPU_060_SRCS := $(addprefix $(YAC68K_DIR)/src/,fpu_arith.cpp fpu_registers.cpp fpu_060.cpp m68060_fpu.cpp)
YAC68K_INCLUDES := -I $(YAC68K_DIR)/include
YAC68K_DEPS := $(wildcard $(addprefix $(YAC68K_DIR)/,include/yac68k/*.h include/yac68k/detail/*.h src/*.h src/*.inc))
