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
YAC68K_INCLUDES := -I $(YAC68K_DIR)/include
YAC68K_DEPS := $(wildcard $(YAC68K_DIR)/include/yac68k/*.h $(YAC68K_DIR)/src/*.h $(YAC68K_DIR)/src/*.inc)
