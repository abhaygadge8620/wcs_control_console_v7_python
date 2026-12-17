import can
import time

# --------------------------------------------------
# CAN IDs from APEM XD J1939 mapping
# --------------------------------------------------
ID_BJM1 = 0x0CFDD610   # Primary X/Y + buttons
ID_EJM1 = 0x0CFDD710   # Redundant X/Y
ID_EJM2 = 0x0CFDD910   # Additional axes A/B/C

# --------------------------------------------------
# Tuning
# --------------------------------------------------
MAG_THRESHOLD = 4          # 10-bit magnitude threshold (0..1023)
NORM_THRESHOLD = 0.01      # normalized threshold
PRINT_INTERVAL = 0.0       # set >0 if you want periodic heartbeat output

# --------------------------------------------------
# Helpers
# --------------------------------------------------
def axis10(byte_lo, byte_hi):
    """
    10-bit packed axis data:
    position starts at bit 7 of first byte and continues through second byte.
    """
    return ((byte_lo >> 6) & 0x03) | (byte_hi << 2)

def status2(byte_val, shift):
    """
    Extract 2-bit status field from byte.
    shift should be 0, 2, 4, 6
    """
    return (byte_val >> shift) & 0x03

def is_active_2bit(v):
    """
    Conservative interpretation:
    any non-zero status is treated as active/asserted.
    """
    return v != 0

def clamp(value, low, high):
    return max(low, min(high, value))

def signed_from_magnitude(mag, neg_active, pos_active):
    """
    Convert 0..1023 magnitude + direction bits into signed magnitude.
    neg_active and pos_active are booleans.
    """
    if neg_active and not pos_active:
        return -mag
    if pos_active and not neg_active:
        return mag
    return 0

def normalize_10bit_signed(value):
    """
    Normalize signed 10-bit style magnitude to -1.0 .. +1.0
    using 1023 as full scale.
    """
    return clamp(value / 1023.0, -1.0, 1.0)

def changed(prev, curr, threshold):
    if prev is None:
        return True
    return abs(curr - prev) >= threshold

# --------------------------------------------------
# Decoders
# --------------------------------------------------
def decode_bjm1(data):
    # Primary X
    x_neutral = status2(data[0], 0)
    x_left    = status2(data[0], 2)
    x_right   = status2(data[0], 4)
    x_mag     = axis10(data[0], data[1])

    # Primary Y
    y_neutral = status2(data[2], 0)
    y_down    = status2(data[2], 2)
    y_up      = status2(data[2], 4)
    y_mag     = axis10(data[2], data[3])

    # Signed values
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

    # Buttons as previously mapped from your testing
    buttons = {
        "button_1": bool(data[5] & 0x04),
        "button_2": bool(data[5] & 0x01),
        "button_3": bool(data[6] & 0x40),
        "button_4": bool(data[5] & 0x40),
        "button_5": bool(data[5] & 0x10),
        "button_6": bool(data[7] & 0x01),
        "hat_up": bool(data[6] & 0x04),
        "hat_down": bool(data[7] & 0x40),
        "hat_left": bool(data[6] & 0x01),
        "hat_right": bool(data[6] & 0x10),
        "trigger_up": bool(data[7] & 0x10),
        "trigger_down": bool(data[7] & 0x04),
    }

    return {
        "x_mag": x_mag,
        "y_mag": y_mag,
        "x_signed": x_signed,
        "y_signed": y_signed,
        "x_norm": normalize_10bit_signed(x_signed),
        "y_norm": normalize_10bit_signed(y_signed),
        "x_status": {
            "neutral": x_neutral,
            "left": x_left,
            "right": x_right,
        },
        "y_status": {
            "neutral": y_neutral,
            "down": y_down,
            "up": y_up,
        },
        "buttons": buttons,
    }

def decode_ejm1(data):
    # Redundant X
    x_neutral = status2(data[0], 0)
    x_left    = status2(data[0], 2)
    x_right   = status2(data[0], 4)
    x_mag     = axis10(data[0], data[1])

    # Redundant Y
    y_neutral = status2(data[2], 0)
    y_down    = status2(data[2], 2)
    y_up      = status2(data[2], 4)
    y_mag     = axis10(data[2], data[3])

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

    return {
        "x_mag": x_mag,
        "y_mag": y_mag,
        "x_signed": x_signed,
        "y_signed": y_signed,
        "x_norm": normalize_10bit_signed(x_signed),
        "y_norm": normalize_10bit_signed(y_signed),
    }

def decode_ejm2(data):
    # Additional axis A
    a_neutral = status2(data[0], 0)
    a_left    = status2(data[0], 2)
    a_right   = status2(data[0], 4)
    a_mag     = axis10(data[0], data[1])

    # Additional axis B
    b_neutral = status2(data[2], 0)
    b_left    = status2(data[2], 2)
    b_right   = status2(data[2], 4)
    b_mag     = axis10(data[2], data[3])

    # Additional axis C
    c_neutral = status2(data[4], 0)
    c_left    = status2(data[4], 2)
    c_right   = status2(data[4], 4)
    c_mag     = axis10(data[4], data[5])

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

    return {
        "a_mag": a_mag,
        "b_mag": b_mag,
        "c_mag": c_mag,
        "a_signed": a_signed,
        "b_signed": b_signed,
        "c_signed": c_signed,
        "a_norm": normalize_10bit_signed(a_signed),
        "b_norm": normalize_10bit_signed(b_signed),
        "c_norm": normalize_10bit_signed(c_signed),
        "a_status": {"neutral": a_neutral, "left": a_left, "right": a_right},
        "b_status": {"neutral": b_neutral, "left": b_left, "right": b_right},
        "c_status": {"neutral": c_neutral, "left": c_left, "right": c_right},
    }

# --------------------------------------------------
# Pretty printing
# --------------------------------------------------
def pressed_controls(buttons):
    return [name for name, state in buttons.items() if state]

# --------------------------------------------------
# Main
# --------------------------------------------------
def main():
    bus = can.Bus(
        interface="socketcan",
        channel="can0"
    )

    last = {
        "x_mag": None,
        "y_mag": None,
        "x_norm": None,
        "y_norm": None,

        "rx_mag": None,
        "ry_mag": None,
        "rx_norm": None,
        "ry_norm": None,

        "a_mag": None,
        "b_mag": None,
        "c_mag": None,
        "a_norm": None,
        "b_norm": None,
        "c_norm": None,

        "buttons": None,
        "last_print_time": 0.0,
    }

    print("APEM XD joystick test started. Press Ctrl+C to stop.\n")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            now = time.time()

            if msg is None or not msg.is_extended_id:
                continue

            # ------------------------------------------
            # BJM1: Primary X/Y + buttons
            # ------------------------------------------
            if msg.arbitration_id == ID_BJM1:
                d = decode_bjm1(msg.data)

                x_changed = changed(last["x_mag"], d["x_mag"], MAG_THRESHOLD) or \
                            changed(last["x_norm"], d["x_norm"], NORM_THRESHOLD)

                y_changed = changed(last["y_mag"], d["y_mag"], MAG_THRESHOLD) or \
                            changed(last["y_norm"], d["y_norm"], NORM_THRESHOLD)

                buttons_changed = (last["buttons"] != d["buttons"])

                if x_changed or y_changed or buttons_changed or (
                    PRINT_INTERVAL > 0 and (now - last["last_print_time"]) >= PRINT_INTERVAL
                ):
                    print("-" * 80)
                    print("PRIMARY AXES (BJM1)")
                    print(
                        f"X raw={d['x_mag']:4d}  signed={d['x_signed']:5d}  norm={d['x_norm']:+.3f}   "
                        f"status={d['x_status']}"
                    )
                    print(
                        f"Y raw={d['y_mag']:4d}  signed={d['y_signed']:5d}  norm={d['y_norm']:+.3f}   "
                        f"status={d['y_status']}"
                    )

                    active = pressed_controls(d["buttons"])
                    print("Buttons/Hat/Trigger:", active if active else "None")

                    last["x_mag"] = d["x_mag"]
                    last["y_mag"] = d["y_mag"]
                    last["x_norm"] = d["x_norm"]
                    last["y_norm"] = d["y_norm"]
                    last["buttons"] = d["buttons"].copy()
                    last["last_print_time"] = now

            # ------------------------------------------
            # EJM1: Redundant X/Y
            # ------------------------------------------
            elif msg.arbitration_id == ID_EJM1:
                d = decode_ejm1(msg.data)

                rx_changed = changed(last["rx_mag"], d["x_mag"], MAG_THRESHOLD) or \
                             changed(last["rx_norm"], d["x_norm"], NORM_THRESHOLD)

                ry_changed = changed(last["ry_mag"], d["y_mag"], MAG_THRESHOLD) or \
                             changed(last["ry_norm"], d["y_norm"], NORM_THRESHOLD)

                if rx_changed or ry_changed:
                    print("REDUNDANT AXES (EJM1)")
                    print(
                        f"RX raw={d['x_mag']:4d}  signed={d['x_signed']:5d}  norm={d['x_norm']:+.3f}"
                    )
                    print(
                        f"RY raw={d['y_mag']:4d}  signed={d['y_signed']:5d}  norm={d['y_norm']:+.3f}"
                    )

                    last["rx_mag"] = d["x_mag"]
                    last["ry_mag"] = d["y_mag"]
                    last["rx_norm"] = d["x_norm"]
                    last["ry_norm"] = d["y_norm"]

            # ------------------------------------------
            # EJM2: Additional axes A/B/C
            # ------------------------------------------
            elif msg.arbitration_id == ID_EJM2:
                d = decode_ejm2(msg.data)

                a_changed = changed(last["a_mag"], d["a_mag"], MAG_THRESHOLD) or \
                            changed(last["a_norm"], d["a_norm"], NORM_THRESHOLD)

                b_changed = changed(last["b_mag"], d["b_mag"], MAG_THRESHOLD) or \
                            changed(last["b_norm"], d["b_norm"], NORM_THRESHOLD)

                c_changed = changed(last["c_mag"], d["c_mag"], MAG_THRESHOLD) or \
                            changed(last["c_norm"], d["c_norm"], NORM_THRESHOLD)

                if a_changed or b_changed or c_changed:
                    print("ADDITIONAL AXES / THUMBWHEELS (EJM2)")
                    print(
                        f"A raw={d['a_mag']:4d}  signed={d['a_signed']:5d}  norm={d['a_norm']:+.3f}   "
                        f"status={d['a_status']}"
                    )
                    print(
                        f"B raw={d['b_mag']:4d}  signed={d['b_signed']:5d}  norm={d['b_norm']:+.3f}   "
                        f"status={d['b_status']}"
                    )
                    print(
                        f"C raw={d['c_mag']:4d}  signed={d['c_signed']:5d}  norm={d['c_norm']:+.3f}   "
                        f"status={d['c_status']}"
                    )

                    last["a_mag"] = d["a_mag"]
                    last["b_mag"] = d["b_mag"]
                    last["c_mag"] = d["c_mag"]
                    last["a_norm"] = d["a_norm"]
                    last["b_norm"] = d["b_norm"]
                    last["c_norm"] = d["c_norm"]

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
