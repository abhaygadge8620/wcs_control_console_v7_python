# C Joystick Interface

This directory contains a pure C refactor of `joystick_interface.py` focused on the deployable runtime:

- decode `BJM1`, `EJM1`, and `EJM2` J1939 CAN frames
- maintain joystick state
- send JSON state over UDP multicast
- build with a Makefile on Linux and Windows
- optional Qt6 GUI frontend

The runtime core remains C. The GUI layer is Qt6 Widgets in C++ because Qt does not provide a pure C GUI API.

## Project layout

- `src/app.c`: headless runtime loop
- `src/can_backend.c`: CAN backend implementations
- `src/decoder.c`: joystick CAN frame decoding
- `src/multicast.c`: UDP multicast JSON sender
- `src/platform.c`: platform timing and networking helpers
- `src/main.cpp`: CLI entry point
- `src/gui_app.cpp`: Qt6 GUI frontend
- `include/`: shared public headers
- `Makefile`: build definition

## Libraries and dependencies

The codebase is split into a C runtime core plus an optional Qt6 GUI layer.

### Core runtime dependencies

Required for normal headless builds:

- C compiler with C11 support
- C++ compiler with C++17 support
- `make`
- standard C runtime library
- socket/networking APIs provided by the OS

Used by the core code:

- Linux:
  `socket`, `bind`, `select`, `sendto`, `getifaddrs`, `if_nametoindex`, SocketCAN headers from the Linux kernel ABI
- Windows:
  Winsock2 and IP Helper API

No third-party JSON library is used. The JSON payload is built directly with `snprintf`.

### GUI dependencies

Required only if you want `--gui`:

- Qt6 Widgets development package
- `pkg-config` able to resolve `Qt6Widgets`

The Makefile checks for Qt6 automatically. If Qt6 is not available, the binary still builds, but `--gui` will report that GUI support is not included.

### Linux packages

Typical Linux build dependencies:

- `build-essential`
- `make`
- `pkg-config`
- `qt6-base-dev` for GUI builds

Typical Ubuntu/Debian example:

```sh
sudo apt install build-essential make pkg-config qt6-base-dev
```

### Windows toolchain

Typical Windows build dependencies:

- MSYS2 or MinGW-w64 environment
- `make`
- `gcc`
- `g++`
- Qt6 development files if GUI mode is required
- `pkg-config` configured to find Qt6

The Windows runtime also links against:

- `ws2_32`
- `iphlpapi`

## Backends

- Linux default: `socketcan`
- Windows default: `mock`
- Test backend on both OSes: `mock`

Real CAN on Windows needs a vendor-specific backend for the CAN adapter you plan to use. Generic raw SocketCAN-style access is Linux-specific.

## Build

```sh
cd "C Code"
make
```

If Qt6 development packages are installed and visible to `pkg-config`, the same build also enables `--gui`.

The output binary is:

- Linux: `build/joystick_interface`
- Windows: `build/joystick_interface.exe`

## Command-line options

```text
--multicast <addr>
--port <port>
--backend <socketcan|mock>
--channel <name>
--bitrate <bps>
--poll-timeout-ms <ms>
--heartbeat-ms <ms>
--disconnect-ms <ms>
--loop-sleep-ms <ms>
--gui-refresh-ms <ms>
--use-redundant-axes
--invert-x
--invert-y
--invert-a
--invert-b
--invert-c
--deadband <value>
--gui
--help
```

### Parameter explanation

- `--multicast <addr>`
  UDP multicast destination address for the joystick state packets.
  Default: `239.255.2.2`

- `--port <port>`
  UDP destination port used for multicast transmission.
  Default: `50100`

- `--backend <socketcan|mock>`
  Selects the CAN input backend.
  `socketcan` reads real CAN frames on Linux.
  `mock` generates synthetic joystick traffic for testing without hardware.
  Default: Linux uses `socketcan`, Windows uses `mock`

- `--channel <name>`
  CAN interface/channel name used by the selected backend.
  Example: `can0`
  Default: `can0`

- `--bitrate <bps>`
  CAN bitrate value reserved for backends that need it.
  It is currently stored in the config and available to future vendor-specific backends.
  Default: `250000`

- `--poll-timeout-ms <ms>`
  Maximum time the runtime waits for a CAN frame in one polling cycle.
  Lower values reduce input latency but increase loop wakeups.
  Default: `20`

- `--heartbeat-ms <ms>`
  Maximum interval between outbound multicast updates even if joystick state does not change.
  Default: `1000`

- `--disconnect-ms <ms>`
  Time without valid CAN updates before the joystick is marked disconnected.
  Default: `5000`

- `--loop-sleep-ms <ms>`
  Extra sleep inserted at the end of each headless loop iteration.
  Higher values reduce CPU usage but may increase response latency.
  Default: `10`

- `--gui-refresh-ms <ms>`
  Qt GUI refresh timer interval.
  Used only in `--gui` mode.
  Lower values make the display update more often.
  Default: `50`

- `--use-redundant-axes`
  Uses the redundant XY values from `EJM1` instead of the primary XY values from `BJM1`.
  Disabled by default.

- `--invert-x`
  Inverts the sign of the X axis.
  Disabled by default.

- `--invert-y`
  Inverts the sign of the Y axis.
  Disabled by default.

- `--invert-a`
  Inverts the sign of thumbwheel axis A.
  Disabled by default.

- `--invert-b`
  Inverts the sign of thumbwheel axis B.
  Disabled by default.

- `--invert-c`
  Inverts the sign of thumbwheel axis C.
  Disabled by default.

- `--deadband <value>`
  Applies a centered deadband to normalized axis output.
  Values with magnitude below this threshold are forced to zero.
  Expected range: `0.0` to `1.0`
  Default: `0.0`

- `--gui`
  Starts the Qt6 GUI frontend instead of headless mode.
  Requires a Qt6-enabled build.

- `--help`
  Prints the CLI help text and exits.

## Run

Linux:

```sh
./build/joystick_interface --backend socketcan --channel can0
```

GUI mode:

```sh
./build/joystick_interface --gui --backend socketcan --channel can0
```

Windows or dry-run test:

```sh
./build/joystick_interface --backend mock
```

If the CAN interface does not exist or is down, the application exits with a clear error message instead of retrying forever.

## Runtime tuning

Defaults are embedded, but you can override them from the command line:

```sh
./build/joystick_interface \
  --backend socketcan \
  --channel can0 \
  --poll-timeout-ms 20 \
  --heartbeat-ms 1000 \
  --disconnect-ms 5000 \
  --loop-sleep-ms 10 \
  --gui-refresh-ms 50
```

## Notes

- Headless mode works without Qt6.
- GUI mode requires a Qt6-enabled build.
- On Linux, real CAN support uses SocketCAN.
- On Windows, the current code defaults to the `mock` backend unless you add a vendor-specific CAN backend.
- If the requested CAN interface does not exist or is down, the application exits with a clear error message.
