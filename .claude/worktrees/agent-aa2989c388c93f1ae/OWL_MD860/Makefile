CC ?= gcc

CPPFLAGS += -I. -I.. -I../UART\ API
CFLAGS += -std=c11 -O2 -Wall -Wextra -Wpedantic -D_DEFAULT_SOURCE -D_POSIX_C_SOURCE=200809L -pthread
LDFLAGS ?=
LDLIBS ?=

ifneq ($(shell pkg-config --exists libcjson && echo yes),)
CPPFLAGS += $(shell pkg-config --cflags libcjson)
LDLIBS += $(shell pkg-config --libs libcjson)
else ifneq ($(wildcard /usr/include/cjson/cJSON.h),)
CPPFLAGS += -I/usr/include/cjson
LDLIBS += -lcjson
endif

TARGET := ./owl_md860_mcast
OBJS := \
	build/main.o \
	build/app_log.o \
	build/api2_mcast_win.o \
	build/button_led_rx.o \
	build/camera_iface.o \
	build/camera_params.o \
	build/command_event_log.o \
	build/external_track_rx.o \
	build/ini_parser.o \
	build/joystick_rx.o \
	build/tracker.o \
	build/platform_compat.o

.PHONY: all clean

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(OBJS) -o "$@" $(LDFLAGS) $(LDLIBS)

build/main.o: main.c app_log.h button_led_rx.h camera_iface.h command_event_log.h external_track_rx.h joystick_rx.h ini_parser.h camera_params.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/app_log.o: app_log.c app_log.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/api2_mcast_win.o: api2_mcast_win.c api2_mcast_win.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/button_led_rx.o: button_led_rx.c button_led_rx.h api2_mcast_win.h camera_iface.h command_event_log.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/camera_iface.o: camera_iface.c camera_iface.h camera_params.h tracker.h api2_mcast_win.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/camera_params.o: camera_params.c camera_params.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/command_event_log.o: command_event_log.c command_event_log.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/external_track_rx.o: external_track_rx.c external_track_rx.h api2_mcast_win.h camera_iface.h command_event_log.h tracker.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/ini_parser.o: ini_parser.c ini_parser.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/joystick_rx.o: joystick_rx.c joystick_rx.h api2_mcast_win.h command_event_log.h tracker.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/tracker.o: tracker.c tracker.h camera_iface.h api2_mcast_win.h app_log.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build/platform_compat.o: platform_compat.c platform_compat.h | build
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

build:
	mkdir -p build

clean:
	rm -rf build "$(TARGET)"
