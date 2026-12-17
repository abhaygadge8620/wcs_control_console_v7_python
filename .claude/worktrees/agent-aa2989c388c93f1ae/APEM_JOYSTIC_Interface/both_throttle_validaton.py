import can

DIGITAL_ID = 0x0CFDD610
ANALOG_ID = 0x0CFDD910

CENTER = 32768  # provisional center

def decode_buttons(data):
    return {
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

def decode_analog(data):
    throttle_1_raw = int.from_bytes(data[0:2], byteorder="little", signed=False)
    throttle_2_raw = int.from_bytes(data[2:4], byteorder="little", signed=False)

    throttle_1_offset = throttle_1_raw - CENTER
    throttle_2_offset = throttle_2_raw - CENTER

    return {
        "throttle_1_raw": throttle_1_raw,
        "throttle_1_offset": throttle_1_offset,
        "throttle_2_raw": throttle_2_raw,
        "throttle_2_offset": throttle_2_offset,
    }

def main():
    bus = can.Bus(
        interface="socketcan",
        channel="can0"
    )

    last_digital = None
    last_analog = None

    print("Reading joystick data...\n")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg is None:
                continue

            if not msg.is_extended_id:
                continue

            if msg.arbitration_id == DIGITAL_ID:
                if len(msg.data) < 8:
                    continue

                digital = decode_buttons(msg.data)
                if digital != last_digital:
                    print("-" * 70)
                    print("DIGITAL :", " ".join(f"{b:02X}" for b in msg.data))
                    for k, v in digital.items():
                        print(f"{k:15s}: {'PRESSED' if v else 'released'}")
                    last_digital = digital.copy()

            elif msg.arbitration_id == ANALOG_ID:
                if len(msg.data) < 4:
                    continue

                analog = decode_analog(msg.data)
                if analog != last_analog:
                    print("-" * 70)
                    print("ANALOG  :", " ".join(f"{b:02X}" for b in msg.data))
                    print(f"Throttle 1 RAW    : {analog['throttle_1_raw']:5d}")
                    print(f"Throttle 1 OFFSET : {analog['throttle_1_offset']:6d}")
                    print(f"Throttle 2 RAW    : {analog['throttle_2_raw']:5d}")
                    print(f"Throttle 2 OFFSET : {analog['throttle_2_offset']:6d}")
                    last_analog = analog.copy()

    except KeyboardInterrupt:
        print("\nStopped.")

    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
