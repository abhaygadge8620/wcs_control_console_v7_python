import can
import time

JOY_ID = 0x0CFDD610

def decode_controls(data):
    return {
        "button_1": bool(data[5] & 0x04),
        "button_2": bool(data[5] & 0x01),
        "button_3": bool(data[6] & 0x40),
        "button_4": bool(data[5] & 0x40),
        "button_5": bool(data[5] & 0x10),
        "button_6": bool(data[7] & 0x01),

        "hat_up":    bool(data[6] & 0x04),
        "hat_down":  bool(data[7] & 0x40),
        "hat_left":  bool(data[6] & 0x01),
        "hat_right": bool(data[6] & 0x10),

        "trigger_up":   bool(data[7] & 0x10),
        "trigger_down": bool(data[7] & 0x04),
    }

def main():
    bus = can.Bus(
        interface="socketcan",
        channel="can0"
    )

    last_state = None

    print("Listening for joystick button/hat/trigger states...\n")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg is None:
                continue

            if not msg.is_extended_id:
                continue

            if msg.arbitration_id != JOY_ID:
                continue

            if len(msg.data) < 8:
                continue

            state = decode_controls(msg.data)

            if state != last_state:
                print("-" * 60)
                print("Raw Data:", " ".join(f"{b:02X}" for b in msg.data))
                for name, value in state.items():
                    print(f"{name:15s}: {'PRESSED' if value else 'released'}")
                last_state = state.copy()

    except KeyboardInterrupt:
        print("\nStopped by user.")

    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
