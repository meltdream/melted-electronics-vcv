# Path to the Rack SDK (or a Rack source tree)
RACK_DIR ?= ../..

FLAGS +=
CFLAGS +=
CXXFLAGS +=
LDFLAGS +=

SOURCES += $(wildcard src/*.cpp)

DISTRIBUTABLES += res
DISTRIBUTABLES += README.md
DISTRIBUTABLES += $(wildcard LICENSE*)

include $(RACK_DIR)/arch.mk
ifdef ARCH_WIN
	LDFLAGS += -lws2_32
endif

include $(RACK_DIR)/plugin.mk
