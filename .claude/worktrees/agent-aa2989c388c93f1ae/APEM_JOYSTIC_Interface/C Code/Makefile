TARGET := joystick_interface
BUILD_DIR := build
SRC_DIR := src
INC_DIR := include

C_SOURCES := \
	$(SRC_DIR)/app.c \
	$(SRC_DIR)/can_backend.c \
	$(SRC_DIR)/decoder.c \
	$(SRC_DIR)/joystick_state.c \
	$(SRC_DIR)/multicast.c \
	$(SRC_DIR)/platform.c

CPP_SOURCES := \
	$(SRC_DIR)/main.cpp \
	$(SRC_DIR)/gui_app.cpp

C_OBJECTS := $(patsubst $(SRC_DIR)/%.c,$(BUILD_DIR)/%.o,$(C_SOURCES))
CPP_OBJECTS := $(patsubst $(SRC_DIR)/%.cpp,$(BUILD_DIR)/%.o,$(CPP_SOURCES))
OBJECTS := $(C_OBJECTS) $(CPP_OBJECTS)

CC ?= gcc
CXX ?= g++
CFLAGS ?= -std=c11 -O2 -Wall -Wextra -pedantic -I$(INC_DIR)
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -pedantic -I$(INC_DIR)
LDFLAGS ?=
LDLIBS ?=

# MISRA C 2012 Analysis
MISRA_CHECKER ?= cppcheck
MISRA_FLAGS := --enable=all --addon=misra --std=c11 -I$(INC_DIR) $(SRC_DIR)
MISRA_REPORT_DIR := $(BUILD_DIR)/misra_reports

QT_CFLAGS := $(shell pkg-config --cflags Qt6Widgets 2>/dev/null)
QT_LIBS := $(shell pkg-config --libs Qt6Widgets 2>/dev/null)

ifeq ($(OS),Windows_NT)
TARGET_EXT := .exe
CFLAGS += -D_CRT_SECURE_NO_WARNINGS
CXXFLAGS += -D_CRT_SECURE_NO_WARNINGS
LDLIBS += -lws2_32 -liphlpapi
else
TARGET_EXT :=
endif

ifneq ($(strip $(QT_LIBS)),)
CXXFLAGS += -DHAVE_QT_GUI $(QT_CFLAGS)
LDLIBS += $(QT_LIBS)
endif

.PHONY: all clean misra misra-report misra-check

all: $(BUILD_DIR)/$(TARGET)$(TARGET_EXT)

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET)$(TARGET_EXT): $(OBJECTS)
	$(CXX) $(OBJECTS) $(LDFLAGS) $(LDLIBS) -o $@

clean:
	rm -rf $(BUILD_DIR)

# MISRA C 2012 Analysis Targets
misra: misra-check

misra-check:
	@echo "Running MISRA C 2012 compliance check..."
	@if command -v $(MISRA_CHECKER) >/dev/null 2>&1; then \
		$(MISRA_CHECKER) $(MISRA_FLAGS) --output-file=$(BUILD_DIR)/misra_results.txt; \
		echo "MISRA check results saved to $(BUILD_DIR)/misra_results.txt"; \
		echo "Summary:"; \
		grep -E "^\[" $(BUILD_DIR)/misra_results.txt | tail -20 || echo "No MISRA violations found (or report format differs)"; \
	else \
		echo "Error: $(MISRA_CHECKER) not found. Please install it:"; \
		echo "  Ubuntu/Debian: sudo apt-get install cppcheck"; \
		echo "  macOS: brew install cppcheck"; \
		echo "  Or download from: https://github.com/danmar/cppcheck"; \
		exit 1; \
	fi

misra-report: $(MISRA_REPORT_DIR)
	@echo "Generating MISRA C 2012 HTML report..."
	@if command -v $(MISRA_CHECKER) >/dev/null 2>&1; then \
		$(MISRA_CHECKER) $(MISRA_FLAGS) \
			--output-file=$(MISRA_REPORT_DIR)/misra_report.html \
			--template='<div class="error"><span class="level">{severity}</span> {id}: {message} at {file}:{line}</div>' \
			--html-report=$(MISRA_REPORT_DIR); \
		echo "MISRA HTML report generated in $(MISRA_REPORT_DIR)/"; \
	else \
		echo "Error: $(MISRA_CHECKER) not found"; \
		exit 1; \
	fi

$(MISRA_REPORT_DIR):
	mkdir -p $(MISRA_REPORT_DIR)
