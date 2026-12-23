# Builds the example with Make and yac68k.mk only (no CMake). Used by CI.
#   make -C tests/consumer [CONSUMER=path/of/the/executable]
YAC68K_DIR := ../..
include $(YAC68K_DIR)/yac68k.mk
CXXFLAGS ?= -O2
CXXFLAGS += -Wall -Wextra -fno-exceptions -fno-rtti $(YAC68K_INCLUDES)
CONSUMER ?= consumer

$(CONSUMER): $(YAC68K_SRCS) ../../examples/hello.cpp $(YAC68K_DEPS)
	mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -o $@ $(YAC68K_SRCS) ../../examples/hello.cpp

clean:
	rm -f $(CONSUMER)
.PHONY: clean
