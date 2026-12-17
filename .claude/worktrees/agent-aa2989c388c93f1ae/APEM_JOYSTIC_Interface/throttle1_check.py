import can

ANALOG_ID = 0x0CFDD910

# 16-bit bipolar control assumptions
RAW_MIN = 0
RAW_CENTER = 32768
RAW_MAX = 65535

def clamp(value, low, high):
    return max(low, min(high, value))

def normalize_bipolar(raw_value):
    """
    Convert 0..65535 with center near 32768
    to a float in range -1.0 .. +1.0
    """
    if raw_value >= RAW_CENTER:
        norm = (raw_value - RAW_CENTER) / (RAW_MAX - RAW_CENTER)
    else:
        norm = (raw_value - RAW_CENTER) / (RAW_CENTER - RAW_MIN)

    return clamp(norm, -1.0, 1.0)

def decode_bipolar_control(data):
    """
    data[0:2] = little-endian 16-bit analog value
    """
    raw = int.from_bytes(data[0:2], byteorder="little", signed=False)
    signed_offset = raw - RAW_CENTER
    normalized = normalize_bipolar(raw)
    return raw, signed_offset, normalized

def main():
    bus = can.Bus(
        interface="socketcan",
        channel="can0"
    )

    last_raw = None

    print("Reading centered bipolar control from CAN...\n")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg is None:
                continue

            if not msg.is_extended_id:
                continue

            if msg.arbitration_id != ANALOG_ID:
                continue

            if len(msg.data) < 2:
                continue

            raw, signed_offset, normalized = decode_bipolar_control(msg.data)

            if raw != last_raw:
                print(
                    f"RAW={raw:5d}   "
                    f"OFFSET={signed_offset:6d}   "
                    f"NORM={normalized:+0.3f}   "
                    f"DATA={' '.join(f'{b:02X}' for b in msg.data)}"
                )
                last_raw = raw

    except KeyboardInterrupt:
        print("\nStopped by user.")

    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
