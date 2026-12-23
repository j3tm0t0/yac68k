# Builds the example with Make and yac68k.mk only (no CMake). Used by CI.
#   make -C tests/consumer
YAC68K_DIR := ../..
include $(YAC68K_DIR)/yac68k.mk
CXXFLAGS ?= -O2
CXXFLAGS += -Wall -Wextra -fno-exceptions -fno-rtti $(YAC68K_INCLUDES)

consumer: $(YAC68K_SRCS) ../../examples/hello.cpp $(YAC68K_DEPS)
	$(CXX) $(CXXFLAGS) -o $@ $(YAC68K_SRCS) ../../examples/hello.cpp

clean:
	rm -f consumer
.PHONY: clean
