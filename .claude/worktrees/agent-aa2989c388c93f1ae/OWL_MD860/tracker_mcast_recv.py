#!/usr/bin/env python3
import argparse
import configparser
import json
import os
import socket
import struct


DEFAULT_GROUP = "239.255.2.6"
DEFAULT_PORT = 50106
DEFAULT_IFACE = "0.0.0.0"


def load_defaults() -> tuple[str, int, str]:
    group = DEFAULT_GROUP
    port = DEFAULT_PORT
    iface = DEFAULT_IFACE

    cfg_path = os.path.join(os.path.dirname(__file__), "config.ini")
    parser = configparser.ConfigParser()
    if not parser.read(cfg_path):
        return group, port, iface

    if parser.has_option("mcast_tracker_telemetry", "group_ip"):
        group = parser.get("mcast_tracker_telemetry", "group_ip")
    if parser.has_option("mcast_tracker_telemetry", "port"):
        port = parser.getint("mcast_tracker_telemetry", "port")
    if parser.has_option("mcast_common", "iface_ip"):
        iface = parser.get("mcast_common", "iface_ip")

    return group, port, iface


def main() -> int:
    default_group, default_port, default_iface = load_defaults()
    parser = argparse.ArgumentParser(
        description="Receive and print OWL_MD860 tracker_telemetry multicast packets.",
    )
    parser.add_argument("--group", default=default_group)
    parser.add_argument("--port", type=int, default=default_port)
    parser.add_argument("--iface", default=default_iface)
    args = parser.parse_args()

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("", args.port))

    join_iface = args.iface
    try:
        sock.setsockopt(
            socket.IPPROTO_IP,
            socket.IP_ADD_MEMBERSHIP,
            struct.pack("4s4s", socket.inet_aton(args.group), socket.inet_aton(join_iface)),
        )
    except OSError as exc:
        if join_iface == "0.0.0.0":
            raise

        join_iface = "0.0.0.0"
        print(
            f"join on iface={args.iface} failed ({exc}); retrying with iface={join_iface}",
        )
        sock.setsockopt(
            socket.IPPROTO_IP,
            socket.IP_ADD_MEMBERSHIP,
            struct.pack("4s4s", socket.inet_aton(args.group), socket.inet_aton(join_iface)),
        )

    print(f"listening {args.group} {args.port} iface={join_iface}")

    try:
        while True:
            data, addr = sock.recvfrom(65535)
            text = data.decode(errors="replace")
            try:
                obj = json.loads(text)
            except json.JSONDecodeError:
                continue

            if obj.get("type") != "tracker_telemetry":
                continue

            print(addr, json.dumps(obj, separators=(",", ":")))
    except KeyboardInterrupt:
        print("\nstopped")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
