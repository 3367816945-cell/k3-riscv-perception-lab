#!/usr/bin/env python3
"""Listen for Mid-360 UDP discovery/data without changing network settings."""

from __future__ import annotations

import argparse
import select
import socket
import time
from collections import defaultdict


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seconds", type=float, default=8.0)
    parser.add_argument("--ports", default="56100-56501")
    args = parser.parse_args()

    first, last = (int(part) for part in args.ports.split("-", 1))
    sockets: list[socket.socket] = []
    owners: dict[socket.socket, int] = {}
    for port in range(first, last + 1):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(("0.0.0.0", port))
        except OSError:
            sock.close()
            continue
        sock.setblocking(False)
        sockets.append(sock)
        owners[sock] = port

    if not sockets:
        raise SystemExit("no UDP ports could be bound")

    print(f"listening_on={list(owners.values())}")
    deadline = time.monotonic() + args.seconds
    counts: dict[tuple[str, int, int], int] = defaultdict(int)
    sizes: dict[tuple[str, int, int], int] = {}
    while time.monotonic() < deadline:
        readable, _, _ = select.select(sockets, [], [], 0.5)
        for sock in readable:
            try:
                payload, address = sock.recvfrom(65535)
            except OSError:
                continue
            key = (address[0], address[1], owners[sock])
            counts[key] += 1
            sizes[key] = len(payload)

    if not counts:
        print("NO_UDP_RECEIVED")
        return 1
    for (address, source_port, local_port), count in sorted(counts.items()):
        print(
            f"remote={address}:{source_port} local_port={local_port} "
            f"packets={count} last_size={sizes[(address, source_port, local_port)]}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

