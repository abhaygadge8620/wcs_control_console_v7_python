import can

ID_BJM1 = 0x0CFDD610

AXIS_THRESHOLD = 5

def axis10(byte_lo, byte_hi):
    return ((byte_lo >> 6) & 0x03) | (byte_hi << 2)

def status2(byte_val, shift):
    return (byte_val >> shift) & 0x03

def is_active_2bit(v):
    # Conservative interpretation:
    # treat any non-zero status as asserted/present
    return v != 0

def decode_bjm1(data):
    x_neutral = status2(data[0], 0)
    x_left    = status2(data[0], 2)
    x_right   = status2(data[0], 4)
    x_pos     = axis10(data[0], data[1])

    y_neutral = status2(data[2], 0)
    y_down    = status2(data[2], 2)
    y_up      = status2(data[2], 4)
    y_pos     = axis10(data[2], data[3])

    return {
        "x_pos": x_pos,
        "y_pos": y_pos,
        "x_neutral": x_neutral,
        "x_left": x_left,
        "x_right": x_right,
        "y_neutral": y_neutral,
        "y_down": y_down,
        "y_up": y_up,
    }

def x_direction(d):
    if is_active_2bit(d["x_left"]) and not is_active_2bit(d["x_right"]):
        return "LEFT"
    if is_active_2bit(d["x_right"]) and not is_active_2bit(d["x_left"]):
        return "RIGHT"
    if is_active_2bit(d["x_neutral"]):
        return "CENTER"
    return "UNKNOWN"

def y_direction(d):
    if is_active_2bit(d["y_up"]) and not is_active_2bit(d["y_down"]):
        return "UP"
    if is_active_2bit(d["y_down"]) and not is_active_2bit(d["y_up"]):
        return "DOWN"
    if is_active_2bit(d["y_neutral"]):
        return "CENTER"
    return "UNKNOWN"

last_x = None
last_y = None
last_x_dir = None
last_y_dir = None

def main():
    global last_x, last_y, last_x_dir, last_y_dir

    bus = can.Bus(interface="socketcan", channel="can0")

    print("Reading X/Y with direction... Ctrl+C to stop")

    try:
        while True:
            msg = bus.recv(timeout=1.0)
            if msg is None or not msg.is_extended_id:
                continue
            if msg.arbitration_id != ID_BJM1:
                continue

            d = decode_bjm1(msg.data)

            x = d["x_pos"]
            y = d["y_pos"]
            xd = x_direction(d)
            yd = y_direction(d)

            if last_x is None or abs(x - last_x) >= AXIS_THRESHOLD or xd != last_x_dir:
                print(f"X = {x:4d}  DIR = {xd}")
                last_x = x
                last_x_dir = xd

            if last_y is None or abs(y - last_y) >= AXIS_THRESHOLD or yd != last_y_dir:
                print(f"Y = {y:4d}  DIR = {yd}")
                last_y = y
                last_y_dir = yd

    except KeyboardInterrupt:
        pass
    finally:
        bus.shutdown()

if __name__ == "__main__":
    main()
