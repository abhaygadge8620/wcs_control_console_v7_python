"""
can_pygame_joystick.py

Drop-in style CAN joystick adapter for APEM XD series J1939 joysticks.

======================================================================
PURPOSE
======================================================================
This module is intended to replace an existing HID / pygame joystick
object with a CAN-based joystick while keeping higher-level application
code changes to a minimum.

The target use case is:
- existing application already uses pygame joystick polling
- application logic is built around:
    joystick.get_axis(i)
    joystick.get_button(i)
    joystick.get_hat(i)
- application expects normalized axis values in the range -1.0 .. +1.0
- application expects button states as 0 / 1
- application expects hat state as (x, y)

This module provides a class:
    CanPygameJoystick

which mimics the small subset of the pygame joystick API commonly used
in control applications.

======================================================================
SUPPORTED HARDWARE / PROTOCOL
======================================================================
Designed for:
- APEM XD series joystick
- SAE J1939-71 over CAN 2.0B
- 250 kbps
- Linux SocketCAN interface through python-can

Relevant J1939 messages from the joystick:
- BJM1 (Base PGN 0xFDD6): Primary X/Y axis + buttons
- EJM1 (Base PGN 0xFDD7): Redundant X/Y axis
- EJM2 (Base PGN 0xFDD9): Additional thumbwheels / mini-joystick axes

The APEM XD datasheet defines:
- primary X/Y in BJM1
- redundant X/Y in EJM1
- extra axes A/B/C in EJM2
- button fields in BJM1
- 10-bit packed axis values with separate 2-bit directional status fields

======================================================================
API PROVIDED
======================================================================
This module exposes a class with pygame-like methods:

    init()
    quit()
    get_init()
    get_id()
    get_instance_id()
    get_name()
    get_guid()
    get_numaxes()
    get_numbuttons()
    get_numhats()
    get_axis(i)
    get_button(i)
    get_hat(i)
    update()

These are sufficient for many existing applications that poll joystick
state directly.

======================================================================
AXIS / BUTTON / HAT MAPPING USED
======================================================================
Axes:
    axis 0 -> Main stick X
    axis 1 -> Main stick Y
    axis 2 -> Additional axis A (thumbwheel / throttle 1)
    axis 3 -> Additional axis B (thumbwheel / throttle 2)
    axis 4 -> Additional axis C (optional, often unused)

Buttons:
    button 0 -> Button 1
    button 1 -> Button 2
    button 2 -> Button 3
    button 3 -> Button 4
    button 4 -> Button 5
    button 5 -> Trigger Up
    button 6 -> Trigger Down
    button 7 -> Button 6
    button 8 -> reserved / unmapped
    button 9 -> reserved / unmapped
    button 10 -> reserved / unmapped

Hat:
    hat 0 -> 4-way hat switch as pygame-style tuple (x, y)

Hat encoding:
    left  -> (-1, 0)
    right -> ( 1, 0)
    up    -> ( 0, 1)
    down  -> ( 0,-1)

======================================================================
NORMALIZATION
======================================================================
All exposed axes are normalized to:
    -1.0 .. +1.0

This is done by:
1. extracting the 10-bit magnitude (0..1023)
2. using the associated direction status bits
3. constructing a signed value
4. dividing by 1023.0

This makes the values behave like typical gaming joystick axes.

======================================================================
USAGE - BASIC DROP-IN STYLE
======================================================================
Existing pygame-style code often looks like:

    import pygame
    pygame.init()
    pygame.joystick.init()
    joystick = pygame.joystick.Joystick(0)
    joystick.init()

    x = joystick.get_axis(0)
    y = joystick.get_axis(1)
    b0 = joystick.get_button(0)
    hat = joystick.get_hat(0)

Replace only the joystick creation line(s) with:

    from can_pygame_joystick import CanPygameJoystick

    joystick = CanPygameJoystick(
        interface="socketcan",
        channel="can0",
        bitrate=250000,
        deadband=0.02,
    )

Then continue using:
    joystick.get_axis(...)
    joystick.get_button(...)
    joystick.get_hat(...)

======================================================================
STANDALONE MODE
======================================================================
This file can also be run directly:

    python can_pygame_joystick.py

It will print live joystick state for testing.

======================================================================
THREADING MODEL
======================================================================
This module starts a background reader thread.
The thread:
- opens the CAN bus
- reads frames continuously
- decodes joystick state
- updates an internal state object

Your application can simply poll:
    get_axis()
    get_button()
    get_hat()

without worrying about CAN frame timing.

======================================================================
LIMITATIONS / IMPORTANT NOTES
======================================================================
1. This is NOT a full pygame replacement.
   It only mimics the subset of the pygame joystick API commonly used
   in polling-based control applications.

2. This module does NOT emulate:
   - pygame.event.get()
   - joystick hotplug events
   - rumble / force feedback
   - full device enumeration
   - all pygame internals
   - GUID/device matching behaviour beyond a fixed synthetic GUID

3. If the existing application depends heavily on:
   - pygame event queue joystick events
   - dynamic joystick connect/disconnect notifications
   - multiple joystick enumeration via pygame subsystem
   then additional adaptation may be required.

4. The 2-bit status fields from the datasheet are interpreted
   conservatively:
       any non-zero status -> active
   This worked with observed live data, but if future hardware variants
   encode these fields differently, decoding logic may need refinement.

5. Button mapping here is based on the specific observed hardware
   behaviour in this setup. If the faceplate configuration changes,
   the button assignments may need updating.

6. Additional axis C may remain at zero or unused depending on handle
   configuration.

7. Redundant X/Y from EJM1 are decoded and stored. By default the class
   exposes primary X/Y from BJM1. Set:
       use_redundant_axes=True
   if you want axis 0 and axis 1 to come from EJM1 instead.

8. This module assumes:
   - J1939 output
   - bitrate = 250000
   - SocketCAN backend available in python-can
   - Linux CAN interface already configured, for example:
     `sudo ip link set can0 up type can bitrate 250000`

9. Existing application code usually needs only small changes, but not
   literally zero changes, unless you also wrap higher-level
   pygame.joystick module calls.

======================================================================
FUTURE ENHANCEMENTS THAT CAN BE ADDED LATER
======================================================================
- centre calibration
- configurable per-axis inversion from config file
- optional CSV logging
- optional event callback interface
- virtual pygame.joystick compatibility wrapper module
- watchdog / stale-frame detection
- explicit truth-table handling for 2-bit status fields
- per-axis scaling curves / expo / response shaping

======================================================================
DEPENDENCIES
======================================================================
- python-can
- SocketCAN support available through python-can
- threading, dataclasses, typing (standard library)

======================================================================
AUTHORING NOTE
======================================================================
This module was created specifically to help migrate an application from
an HID joystick accessed through pygame to a CAN-based APEM XD joystick
while minimizing invasive changes in the existing codebase.
"""

import threading
import time
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Tuple, Optional

import can


# ============================================================
# Configuration
# ============================================================

ID_BJM1 = 0x0CFDD610   # Primary X/Y + buttons
ID_EJM1 = 0x0CFDD710   # Redundant X/Y
ID_EJM2 = 0x0CFDD910   # Additional axes A/B/C

DEFAULT_BITRATE = 250000
DEFAULT_INTERFACE = "socketcan"
DEFAULT_CHANNEL = "can0"

# Exposed axis ordering
AXIS_X = 0
AXIS_Y = 1
AXIS_A = 2
AXIS_B = 3
AXIS_C = 4


# ============================================================
# Helpers
# ============================================================

def axis10(byte_lo: int, byte_hi: int) -> int:
    """
    Extract a packed 10-bit axis value.

    According to the joystick message structure, the 10-bit position is
    packed using:
    - bits 7..8 of the first byte
    - all 8 bits of the second byte
    """
    return ((byte_lo >> 6) & 0x03) | (byte_hi << 2)


def status2(byte_val: int, shift: int) -> int:
    """
    Extract a 2-bit status field from byte_val.
    shift should be one of: 0, 2, 4, 6
    """
    return (byte_val >> shift) & 0x03


def is_active_2bit(value: int) -> bool:
    """
    Conservative interpretation for 2-bit status fields.

    Any non-zero status is treated as active/asserted.
    """
    return value != 0


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def signed_from_magnitude(mag: int, neg_active: bool, pos_active: bool) -> int:
    """
    Combine magnitude + directional status bits into a signed value.
    """
    if neg_active and not pos_active:
        return -mag
    if pos_active and not neg_active:
        return mag
    return 0


def norm10_signed(value: int) -> float:
    """
    Normalize signed 10-bit magnitude to -1.0 .. +1.0
    """
    return clamp(value / 1023.0, -1.0, 1.0)


# ============================================================
# Internal state
# ============================================================

@dataclass
class AxisState:
    raw_mag: int = 0
    signed_value: int = 0
    normalized: float = 0.0


@dataclass
class JoystickState:
    axes: List[AxisState] = field(default_factory=lambda: [AxisState() for _ in range(5)])
    buttons: List[int] = field(default_factory=lambda: [0] * 11)
    hats: List[Tuple[int, int]] = field(default_factory=lambda: [(0, 0)])
    redundant_xy: Dict[str, AxisState] = field(default_factory=lambda: {
        "x": AxisState(),
        "y": AxisState(),
    })
    last_update_time: float = 0.0


# ============================================================
# Main class
# ============================================================

class CanPygameJoystick:
    """
    Pygame-style joystick adapter for an APEM XD CAN joystick.

    This class is intended as a low-intrusion replacement for a pygame
    HID joystick object in polling-based applications.
    """

    def __init__(
        self,
        interface: str = DEFAULT_INTERFACE,
        channel=DEFAULT_CHANNEL,
        bitrate: int = DEFAULT_BITRATE,
        use_redundant_axes: bool = False,
        invert_x: bool = False,
        invert_y: bool = False,
        invert_a: bool = False,
        invert_b: bool = False,
        invert_c: bool = False,
        deadband: float = 0.0,
        poll_timeout: float = 0.02,
        autostart: bool = True,
        name: str = "APEM XD CAN Joystick",
    ):
        self.interface = interface
        self.channel = channel
        self.bitrate = bitrate
        self.use_redundant_axes = use_redundant_axes

        self.invert_x = invert_x
        self.invert_y = invert_y
        self.invert_a = invert_a
        self.invert_b = invert_b
        self.invert_c = invert_c

        self.deadband = deadband
        self.poll_timeout = poll_timeout
        self.name = name

        self._bus: Optional[can.Bus] = None
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._initialized = False
        self._lock = threading.Lock()

        self.state = JoystickState()

        if autostart:
            self.init()

    def _build_bus_kwargs(self) -> Dict[str, object]:
        kwargs: Dict[str, object] = {
            "interface": self.interface,
            "channel": self.channel,
        }

        if self.interface != "socketcan":
            kwargs["bitrate"] = self.bitrate

        return kwargs

    # --------------------------------------------------------
    # pygame-like API
    # --------------------------------------------------------

    def init(self):
        if self._initialized:
            return

        self._bus = can.Bus(**self._build_bus_kwargs())

        self._running = True
        self._thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()
        self._initialized = True

    def quit(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._bus is not None:
            self._bus.shutdown()
            self._bus = None
        self._initialized = False

    def get_init(self) -> bool:
        return self._initialized

    def get_id(self) -> int:
        return 0

    def get_instance_id(self) -> int:
        return 0

    def get_name(self) -> str:
        return self.name

    def get_guid(self) -> str:
        return "CAN-APEM-XD-J1939"

    def get_numaxes(self) -> int:
        return 5

    def get_numbuttons(self) -> int:
        return 11

    def get_numhats(self) -> int:
        return 1

    def get_axis(self, axis_index: int) -> float:
        with self._lock:
            if 0 <= axis_index < len(self.state.axes):
                return self.state.axes[axis_index].normalized
            return 0.0

    def get_button(self, button_index: int) -> int:
        with self._lock:
            if 0 <= button_index < len(self.state.buttons):
                return self.state.buttons[button_index]
            return 0

    def get_hat(self, hat_index: int) -> Tuple[int, int]:
        with self._lock:
            if 0 <= hat_index < len(self.state.hats):
                return self.state.hats[hat_index]
            return (0, 0)

    def update(self):
        """
        Included for API compatibility.
        Reader thread already keeps the state current.
        """
        return

    # --------------------------------------------------------
    # Decoding
    # --------------------------------------------------------

    def _apply_deadband(self, value: float) -> float:
        if abs(value) < self.deadband:
            return 0.0
        return value

    def _set_axis(self, idx: int, signed_value: int, raw_mag: int, invert: bool):
        norm = norm10_signed(signed_value)
        if invert:
            norm = -norm
            signed_value = -signed_value

        norm = self._apply_deadband(norm)

        self.state.axes[idx].raw_mag = raw_mag
        self.state.axes[idx].signed_value = signed_value
        self.state.axes[idx].normalized = norm

    def _decode_bjm1(self, data: bytes):
        # Primary X
        x_left = status2(data[0], 2)
        x_right = status2(data[0], 4)
        x_mag = axis10(data[0], data[1])

        # Primary Y
        y_down = status2(data[2], 2)
        y_up = status2(data[2], 4)
        y_mag = axis10(data[2], data[3])

        x_signed = signed_from_magnitude(
            x_mag,
            neg_active=is_active_2bit(x_left),
            pos_active=is_active_2bit(x_right),
        )
        y_signed = signed_from_magnitude(
            y_mag,
            neg_active=is_active_2bit(y_down),
            pos_active=is_active_2bit(y_up),
        )

        # Buttons from observed mapping for this hardware
        self.state.buttons[0] = 1 if bool(data[5] & 0x04) else 0
        self.state.buttons[1] = 1 if bool(data[5] & 0x01) else 0
        self.state.buttons[2] = 1 if bool(data[6] & 0x40) else 0
        self.state.buttons[3] = 1 if bool(data[5] & 0x40) else 0
        self.state.buttons[4] = 1 if bool(data[5] & 0x10) else 0

        self.state.buttons[5] = 1 if bool(data[7] & 0x10) else 0   # trigger up
        self.state.buttons[6] = 1 if bool(data[7] & 0x04) else 0   # trigger down
        self.state.buttons[7] = 1 if bool(data[7] & 0x01) else 0   # button 6
        self.state.buttons[8] = 0
        self.state.buttons[9] = 0
        self.state.buttons[10] = 0

        # Hat
        hat_up = bool(data[6] & 0x04)
        hat_down = bool(data[7] & 0x40)
        hat_left = bool(data[6] & 0x01)
        hat_right = bool(data[6] & 0x10)

        hat_x = (-1 if hat_left else 0) + (1 if hat_right else 0)
        hat_y = (-1 if hat_down else 0) + (1 if hat_up else 0)
        self.state.hats[0] = (hat_x, hat_y)

        if not self.use_redundant_axes:
            self._set_axis(AXIS_X, x_signed, x_mag, self.invert_x)
            self._set_axis(AXIS_Y, y_signed, y_mag, self.invert_y)

    def _decode_ejm1(self, data: bytes):
        x_left = status2(data[0], 2)
        x_right = status2(data[0], 4)
        x_mag = axis10(data[0], data[1])

        y_down = status2(data[2], 2)
        y_up = status2(data[2], 4)
        y_mag = axis10(data[2], data[3])

        x_signed = signed_from_magnitude(
            x_mag,
            neg_active=is_active_2bit(x_left),
            pos_active=is_active_2bit(x_right),
        )
        y_signed = signed_from_magnitude(
            y_mag,
            neg_active=is_active_2bit(y_down),
            pos_active=is_active_2bit(y_up),
        )

        rx_norm = norm10_signed(x_signed)
        ry_norm = norm10_signed(y_signed)

        if self.invert_x:
            rx_norm = -rx_norm
            x_signed = -x_signed
        if self.invert_y:
            ry_norm = -ry_norm
            y_signed = -y_signed

        rx_norm = self._apply_deadband(rx_norm)
        ry_norm = self._apply_deadband(ry_norm)

        rx = AxisState(raw_mag=x_mag, signed_value=x_signed, normalized=rx_norm)
        ry = AxisState(raw_mag=y_mag, signed_value=y_signed, normalized=ry_norm)

        self.state.redundant_xy["x"] = rx
        self.state.redundant_xy["y"] = ry

        if self.use_redundant_axes:
            self.state.axes[AXIS_X] = rx
            self.state.axes[AXIS_Y] = ry

    def _decode_ejm2(self, data: bytes):
        # A
        a_left = status2(data[0], 2)
        a_right = status2(data[0], 4)
        a_mag = axis10(data[0], data[1])

        # B
        b_left = status2(data[2], 2)
        b_right = status2(data[2], 4)
        b_mag = axis10(data[2], data[3])

        # C
        c_left = status2(data[4], 2)
        c_right = status2(data[4], 4)
        c_mag = axis10(data[4], data[5])

        a_signed = signed_from_magnitude(
            a_mag,
            neg_active=is_active_2bit(a_left),
            pos_active=is_active_2bit(a_right),
        )
        b_signed = signed_from_magnitude(
            b_mag,
            neg_active=is_active_2bit(b_left),
            pos_active=is_active_2bit(b_right),
        )
        c_signed = signed_from_magnitude(
            c_mag,
            neg_active=is_active_2bit(c_left),
            pos_active=is_active_2bit(c_right),
        )

        self._set_axis(AXIS_A, a_signed, a_mag, self.invert_a)
        self._set_axis(AXIS_B, b_signed, b_mag, self.invert_b)
        self._set_axis(AXIS_C, c_signed, c_mag, self.invert_c)

    # --------------------------------------------------------
    # Reader loop
    # --------------------------------------------------------

    def _reader_loop(self):
        while self._running and self._bus is not None:
            try:
                msg = self._bus.recv(timeout=self.poll_timeout)
                if msg is None:
                    continue
                if not msg.is_extended_id:
                    continue

                with self._lock:
                    if msg.arbitration_id == ID_BJM1 and len(msg.data) >= 8:
                        self._decode_bjm1(msg.data)
                        self.state.last_update_time = time.time()

                    elif msg.arbitration_id == ID_EJM1 and len(msg.data) >= 4:
                        self._decode_ejm1(msg.data)
                        self.state.last_update_time = time.time()

                    elif msg.arbitration_id == ID_EJM2 and len(msg.data) >= 6:
                        self._decode_ejm2(msg.data)
                        self.state.last_update_time = time.time()

            except Exception:
                # For production, replace with logging if desired.
                time.sleep(0.05)

    # --------------------------------------------------------
    # Extra helper methods
    # --------------------------------------------------------

    def get_redundant_axes(self) -> Dict[str, Tuple[int, float]]:
        with self._lock:
            return {
                "x": (
                    self.state.redundant_xy["x"].signed_value,
                    self.state.redundant_xy["x"].normalized,
                ),
                "y": (
                    self.state.redundant_xy["y"].signed_value,
                    self.state.redundant_xy["y"].normalized,
                ),
            }

    def get_state_snapshot(self) -> dict:
        with self._lock:
            return {
                "axes_raw": [a.raw_mag for a in self.state.axes],
                "axes_signed": [a.signed_value for a in self.state.axes],
                "axes_norm": [a.normalized for a in self.state.axes],
                "buttons": self.state.buttons[:],
                "hat": self.state.hats[0],
                "redundant_xy": {
                    "x_raw": self.state.redundant_xy["x"].raw_mag,
                    "x_norm": self.state.redundant_xy["x"].normalized,
                    "y_raw": self.state.redundant_xy["y"].raw_mag,
                    "y_norm": self.state.redundant_xy["y"].normalized,
                },
                "last_update_time": self.state.last_update_time,
            }


# ============================================================
# Standalone runner
# ============================================================

def _format_buttons(buttons: List[int]) -> str:
    pressed = [str(i) for i, v in enumerate(buttons) if v]
    return ", ".join(pressed) if pressed else "None"


def run_standalone() -> int:
    """
    Standalone live monitor.
    Useful for testing the joystick without integrating into another app.
    """
    js = CanPygameJoystick(
        interface=DEFAULT_INTERFACE,
        channel=DEFAULT_CHANNEL,
        bitrate=DEFAULT_BITRATE,
        use_redundant_axes=False,
        deadband=0.02,
        autostart=False,
    )

    try:
        js.init()
    except Exception as exc:
        print(f"CAN initialization failed: {exc}", file=sys.stderr)
        js.quit()
        return 1

    last = None
    print("Standalone CAN joystick monitor started. Ctrl+C to stop.\n")

    try:
        while True:
            snap = js.get_state_snapshot()
            current = (
                tuple(round(v, 3) for v in snap["axes_norm"]),
                tuple(snap["buttons"]),
                snap["hat"],
            )

            if current != last:
                print("-" * 80)
                print(f"Name: {js.get_name()}")
                print(
                    "Axes  : "
                    f"X={snap['axes_norm'][0]:+.3f}  "
                    f"Y={snap['axes_norm'][1]:+.3f}  "
                    f"A={snap['axes_norm'][2]:+.3f}  "
                    f"B={snap['axes_norm'][3]:+.3f}  "
                    f"C={snap['axes_norm'][4]:+.3f}"
                )
                print(f"Hat   : {snap['hat']}")
                print(f"Buttons pressed: {_format_buttons(snap['buttons'])}")
                print(
                    "Redundant XY: "
                    f"X={snap['redundant_xy']['x_norm']:+.3f}  "
                    f"Y={snap['redundant_xy']['y_norm']:+.3f}"
                )
                last = current

            time.sleep(0.02)

    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        js.quit()

    return 0


if __name__ == "__main__":
    raise SystemExit(run_standalone())
