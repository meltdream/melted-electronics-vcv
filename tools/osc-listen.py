#!/usr/bin/env python3
"""Prints the OSC messages arriving on a UDP port, one per line. Standard library only.

    python3 osc-listen.py            # port 9000 (quit Raster Weaver first, or it holds the port)
    python3 osc-listen.py 9001       # or set the module to 9001: right-click › Send to

Bundles are unpacked; every message shows its address, type tags and values.
"""
import socket
import struct
import sys
import time


def read_string(b, at):
    end = b.index(b"\0", at)
    return b[at:end].decode("utf-8", "replace"), (end + 4) & ~3


def parse_message(b):
    address, at = read_string(b, 0)
    if at >= len(b):
        return address, "", []
    tags, at = read_string(b, at)
    args = []
    for t in tags[1:]:
        if t == "f":
            args.append(round(struct.unpack(">f", b[at:at + 4])[0], 4)); at += 4
        elif t == "i":
            args.append(struct.unpack(">i", b[at:at + 4])[0]); at += 4
        elif t == "d":
            args.append(struct.unpack(">d", b[at:at + 8])[0]); at += 8
        elif t == "s":
            s, at = read_string(b, at); args.append(s)
        elif t in "TF":
            args.append(t == "T")
        else:
            args.append("?" + t)
    return address, tags, args


def parse_packet(b, out):
    if b.startswith(b"#bundle\0"):
        at = 16
        while at + 4 <= len(b):
            n = struct.unpack(">i", b[at:at + 4])[0]; at += 4
            parse_packet(b[at:at + n], out); at += n
    else:
        out.append(parse_message(b))
    return out


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 9000
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    print(f"listening on UDP port {port} (Ctrl+C to stop)")
    t0 = time.monotonic()
    packets = 0
    try:
        while True:
            data, (host, _) = sock.recvfrom(65536)
            packets += 1
            try:
                msgs = parse_packet(data, [])
            except Exception as e:  # not OSC
                print(f"{time.monotonic() - t0:8.3f}  {host}  unreadable packet ({e})")
                continue
            kind = f"bundle of {len(msgs)}" if data.startswith(b"#bundle") else "message"
            for i, (address, tags, args) in enumerate(msgs):
                head = f"{time.monotonic() - t0:8.3f}  {host}" if i == 0 else " " * (10 + len(host))
                print(f"{head}  {address:<28} {tags or ',':<4} {' '.join(map(str, args))}" + (f"   [{kind}]" if i == 0 and len(msgs) > 1 else ""))
    except KeyboardInterrupt:
        print(f"\n{packets} packets")


if __name__ == "__main__":
    main()
