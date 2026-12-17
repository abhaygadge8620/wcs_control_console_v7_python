import can

def main():
    bus = can.Bus(
        interface="socketcan",
        channel="can0"
    )

    last_data = {}

    print("Monitoring CAN frames with change detection... Press Ctrl+C to stop.\n")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg is None:
                continue

            key = (msg.arbitration_id, msg.is_extended_id)
            current = bytes(msg.data)

            if key not in last_data or last_data[key] != current:
                last_data[key] = current
                print(
                    f"ID=0x{msg.arbitration_id:X} "
                    f"{'(EXT)' if msg.is_extended_id else '(STD)'} "
                    f"DATA={' '.join(f'{b:02X}' for b in msg.data)}"
                )

    except KeyboardInterrupt:
        print("\nStopped.")

    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
