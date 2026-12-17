import can

JOY_ID = 0x0CFDD610

def decode_controls(data):
    return {
        "Button 1": bool(data[5] & 0x04),
        "Button 2": bool(data[5] & 0x01),
        "Button 3": bool(data[6] & 0x40),
        "Button 4": bool(data[5] & 0x40),
        "Button 5": bool(data[5] & 0x10),
        "Hat Up": bool(data[6] & 0x04),
        "Hat Down": bool(data[7] & 0x40),
        "Hat Left": bool(data[6] & 0x01),
        "Hat Right": bool(data[6] & 0x10),
        "Trigger Up": bool(data[7] & 0x10),
        "Trigger Down": bool(data[7] & 0x04),
    }

def main():
    bus = can.Bus(
        interface="socketcan",
        channel="can0"
    )

    last_pressed = None

    print("Monitoring joystick events...\n")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg is None:
                continue

            if msg.arbitration_id != JOY_ID or not msg.is_extended_id:
                continue

            if len(msg.data) < 8:
                continue

            state = decode_controls(msg.data)
            pressed = [name for name, active in state.items() if active]

            if pressed != last_pressed:
                print("Pressed:", pressed if pressed else "None")
                last_pressed = pressed.copy()

    except KeyboardInterrupt:
        print("\nStopped.")

    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
