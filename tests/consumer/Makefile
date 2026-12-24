# Builds the example with Make and yac68k.mk only (no CMake). Used by CI.
#   make -C tests/consumer [CONSUMER=path/of/the/executable]
YAC68K_DIR := ../..
include $(YAC68K_DIR)/yac68k.mk
CXXFLAGS ?= -O2
CXXFLAGS += -Wall -Wextra -fno-exceptions -fno-rtti $(YAC68K_INCLUDES)
CONSUMER ?= consumer

all: $(CONSUMER) $(CONSUMER)_fpu $(CONSUMER)_fpu_040

$(CONSUMER): $(YAC68K_SRCS) ../../examples/hello.cpp $(YAC68K_DEPS)
	mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -o $@ $(YAC68K_SRCS) ../../examples/hello.cpp

$(CONSUMER)_fpu: $(YAC68K_SRCS) $(YAC68K_MC68881_SRCS) ../../examples/mc68881.cpp $(YAC68K_DEPS)
	mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -o $@ $(YAC68K_SRCS) $(YAC68K_MC68881_SRCS) ../../examples/mc68881.cpp

$(CONSUMER)_fpu_040: $(YAC68K_SRCS) $(YAC68K_FPU_040_SRCS) fpu_040.cpp $(YAC68K_DEPS)
	mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -o $@ $(YAC68K_SRCS) $(YAC68K_FPU_040_SRCS) fpu_040.cpp

clean:
	rm -f $(CONSUMER) $(CONSUMER)_fpu $(CONSUMER)_fpu_040
.PHONY: all clean
