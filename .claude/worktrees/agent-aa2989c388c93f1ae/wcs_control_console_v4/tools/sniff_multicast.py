from __future__ import annotations

import argparse
import socket
import struct
import time


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Simple UDP multicast sniffer (counts packets).")
    p.add_argument("--group", default="239.255.0.1", help="Multicast group IP (default: 239.255.0.1)")
    p.add_argument("--port", type=int, default=50100, help="UDP port (default: 50100)")
    p.add_argument("--iface", default="", help="Local interface IPv4 to join on (default: auto)")
    p.add_argument("--timeout", type=float, default=0.5, help="Socket timeout seconds (default: 0.5)")
    p.add_argument("--seconds", type=float, default=10.0, help="How long to run (default: 10)")
    return p.parse_args()


def main() -> int:
    args = _parse_args()

    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    except OSError:
        pass
    try:
        s.bind(("", int(args.port)))
    except OSError:
        # Some Windows setups require binding the group addr.
        s.bind((str(args.group), int(args.port)))

    group = socket.inet_aton(str(args.group))
    if args.iface:
        mreq = group + socket.inet_aton(str(args.iface))
    else:
        mreq = group + struct.pack("=I", socket.INADDR_ANY)

    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
    s.settimeout(max(0.05, float(args.timeout)))

    print(f"Listening: group={args.group} port={args.port} iface={args.iface or 'auto'} local={s.getsockname()}")
    deadline = time.time() + max(0.1, float(args.seconds))
    count = 0
    last_src = None
    while time.time() < deadline:
        try:
            data, src = s.recvfrom(65535)
        except socket.timeout:
            continue
        count += 1
        last_src = src
        if count == 1 or (count % 50) == 0:
            print(f"rx={count} last_src={src} last_len={len(data)}")

    print(f"Done. rx={count} last_src={last_src}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

