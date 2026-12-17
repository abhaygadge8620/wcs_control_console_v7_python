# UART API

Linux UART transport component for the OWL WCS button-panel interface.

## Purpose

This folder provides the reusable UART pieces used by the main application:

- `config_ini.c/.h`: panel ID and UART config parsing
- `uart_protocol.c/.h`: 5-byte frame build/decode/parser helpers
- `uart_win.c/.h`: Linux `termios` serial transport retained under the existing filename to avoid breaking includes
- `config.ini`: sample Linux serial configuration
- `sim_uart_mcu_rx.py`, `sim_uart_mcu_tx.py`: Python helpers with Linux serial device defaults

## UART Frame Format

Frames remain unchanged:

1. `START = 0xAA`
2. `ID`
3. `VALUE`
4. `CRC = ID ^ VALUE`
5. `END = 0x55`

## Linux Transport Details

The transport layer now uses:

- `open()` / `close()`
- `termios` for 8N1 serial configuration
- `poll()` for read timeout handling
- `/dev/ttyUSB*`, `/dev/ttyACM*`, `/dev/ttyS*` device paths

Supported baud rates include at least:

- `9600`
- `19200`
- `38400`
- `57600`
- `115200`
- `230400` where supported by the platform headers

## Build

This directory does not contain a standalone `main()` program, so the Makefile builds a static archive instead of an executable:

```bash
cd "UART API"
make clean
make
```

Output:

- `libuart_bridge.a`

## Config Example

```ini
[UART]
device=/dev/ttyUSB0
baud=115200
read_timeout_ms=20
log_enabled=0
log_path=uart_io.log
```

Set `log_enabled=1` to append timestamped UART RX/TX frames to `log_path`.

## Syslog

Runtime diagnostics are sent to syslog with `INFO`, `WARN`, and `ERROR` tags.
On most Linux systems they can be viewed with:

```bash
journalctl -t uart_panel_bridge
journalctl -t owl_md860_mcast
```

If rsyslog/syslogd is configured for file logs, the same entries are managed
under `/var/log` according to the system facility rules, typically
`/var/log/syslog` or `/var/log/messages`.

## Simulator Examples

Transmit-side simulator example:

```bash
python3 sim_uart_mcu_tx.py --port /dev/ttyUSB0
```

Receive-side simulator example:

```bash
python3 sim_uart_mcu_rx.py --port /dev/ttyUSB0
```

## PyQt6 Debug Dashboard

`telemetry_dashboard.py` is a single-page PyQt6 monitor for panel debugging. It subscribes to the existing `mcast_button_led` channel and shows:

- all buttons with their paired button LEDs
- switch and knob inputs
- standalone / status LED clusters
- the sender IP responsible for the last observed change on each signal

Example:

```bash
python3 telemetry_dashboard.py --config config.ini
```

Dependency:

```bash
pip install PyQt6
```

## Notes

- The filename `uart_win.c` / `uart_win.h` was kept to avoid breaking the existing include graph.
- The implementation is now Linux/POSIX, not Win32.
- The root application Makefile compiles these sources directly when building `bin/wcsbtncam`.
