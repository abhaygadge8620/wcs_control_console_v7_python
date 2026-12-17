import can
import time

def main():
    bus = can.Bus(
        interface="socketcan",
        channel="can0"
    )

    print("Listening on CAN bus... Press Ctrl+C to stop.\n")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg is None:
                continue

            print(
                f"Timestamp: {msg.timestamp:.6f} | "
                f"ID: 0x{msg.arbitration_id:X} | "
                f"Extended: {msg.is_extended_id} | "
                f"DLC: {msg.dlc} | "
                f"Data: {' '.join(f'{b:02X}' for b in msg.data)}"
            )

    except KeyboardInterrupt:
        print("\nStopped by user.")

    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
