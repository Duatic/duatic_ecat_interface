#!/usr/bin/env python3
# Copyright 2026 Duatic AG
#
# Redistribution and use in source and binary forms, with or without modification, are permitted provided that the
# following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this list of conditions and the following
# disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice, this list of conditions and the
# following disclaimer in the documentation and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its contributors may be used to endorse or promote
# products derived from this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES,
# INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
# SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
# WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#
# The EtherCAT Technology, and the trade name "EtherCAT" are the intellectual property of, and protected by Beckhoff
# Automation GmbH. You may review, edit, compile, link, debug the EtherCAT Master Code, provided that before
# implementing into a product, using, selling or otherwise distributing an EtherCAT Master License is obtained from
# Beckhoff Automation GmbH & Co.KG.
#
# To receive a copy of the EtherCAT Master License contact Beckhoff Automation GmbH & Co.KG, Huelshorstweg 20,
# D-33415 Verl, Germany (www.beckhoff.com).

"""Read-only EtherCAT port survey: link and loop state of every port of every device."""

import socket
import struct
import sys
import time

SRC = b"\x01\x01\x01\x01\x01\x01"
APRD, BRD = 1, 7
LOOP_CFG = {0: "auto", 1: "auto-close", 2: "open", 3: "closed"}
ETHERCAT_PROTOCOL = 0x88A4


def describe_ports(status: int, control: int | None) -> list[str]:
    """Give p<n>:<link>/<loop>/<comm>,<config> for each of the four ports."""
    ports = []
    for p in range(4):
        link = "L" if status >> (4 + p) & 1 else "-"
        loop = "closed" if status >> (8 + 2 * p) & 1 else "open"
        comm = "C" if status >> (9 + 2 * p) & 1 else "-"
        cfg = LOOP_CFG[control >> (8 + 2 * p) & 3] if control is not None else "?"
        ports.append(f"p{p}:{link}/{loop}/{comm},{cfg}")
    return ports


def ethercat_socket_open(packet_sockets: str, interface_index: int) -> bool:
    """Tell whether /proc/net/packet lists an EtherCAT socket on the interface or on any; ValueError without a header."""
    lines = packet_sockets.splitlines()
    if not lines:
        raise ValueError("no header line")
    for line in lines[1:]:
        fields = line.split()
        try:
            protocol = int(fields[3], 16)
            interface = int(fields[4])
        except (IndexError, ValueError):
            continue
        if protocol == ETHERCAT_PROTOCOL and interface in (interface_index, 0):
            return True
    return False


def make_datagram_round_trip(sock: socket.socket):
    """Give a function that sends one datagram and returns (data, working counter, circulating)."""
    index = 0

    def txrx(cmd, adp, ado, length):
        nonlocal index
        index = (index + 1) & 0xFF
        dgram = struct.pack("<BBHHHH", cmd, index, adp, ado, length, 0) + bytes(length) + b"\0\0"
        frame = b"\xff" * 6 + SRC + b"\x88\xa4" + struct.pack("<H", len(dgram) | 0x1000) + dgram
        sock.send(frame.ljust(60, b"\0"))
        deadline = time.time() + 0.05
        while time.time() < deadline:
            try:
                raw, addr = sock.recvfrom(1514)
            except socket.timeout:
                break
            if addr[2] == socket.PACKET_OUTGOING or raw[17] != index:
                continue
            dlen = struct.unpack_from("<H", raw, 22)[0]
            n = dlen & 0x7FF
            end = 26 + n
            wkc = struct.unpack_from("<H", raw, end)[0]
            return raw[26:end], wkc, bool(dlen & 0x4000)
        return None, 0, False

    return txrx


def refuse(message: str) -> int:
    """Print one line to stderr and give the exit code for a survey that cannot run."""
    print(message, file=sys.stderr)
    return 2


def survey(sock: socket.socket, iface: str) -> None:
    """Print the port state of every device on the bus."""
    txrx = make_datagram_round_trip(sock)
    _, count, circ = txrx(BRD, 0, 0x0000, 2)
    answer = "1 device answers" if count == 1 else f"{count} devices answer"
    print(f"{iface}: {answer}, circulating bit {'SET' if circ else 'clear'}")
    print("pos  type  port: link/loop(state)/comm, loop config")
    for pos in range(1, count + 1):
        adp = (-(pos - 1)) & 0xFFFF
        typ, wkc, _ = txrx(APRD, adp, 0x0000, 1)
        st, wkc_st, _ = txrx(APRD, adp, 0x0110, 2)
        ctl, wkc_ctl, _ = txrx(APRD, adp, 0x0100, 4)
        if not wkc_st:
            print(f"{pos:3d}  no reply")
            continue
        status = struct.unpack("<H", st)[0]
        control = struct.unpack("<I", ctl)[0] if wkc_ctl else None
        device_type = f"0x{typ[0]:02x}" if wkc else "?"
        flag = "   <-- port 0 closed" if status >> 8 & 1 else ""
        print(f"{pos:3d}  {device_type:<4}  " + "  ".join(describe_ports(status, control)) + flag)


def main() -> int:
    """Check the interface, open the raw socket and run the survey."""
    if len(sys.argv) == 2 and sys.argv[1] in ("-h", "--help"):
        print("usage: ecat_ports <interface>")
        return 0
    if len(sys.argv) != 2:
        print("usage: ecat_ports <interface>", file=sys.stderr)
        return 2
    iface = sys.argv[1]
    try:
        index = socket.if_nametoindex(iface)
    except OSError:
        return refuse(f"{iface}: no such interface")
    try:
        with open("/proc/net/packet") as table:
            packet_sockets = table.read()
    except OSError:
        return refuse(f"{iface}: /proc/net/packet cannot be read")
    try:
        in_use = ethercat_socket_open(packet_sockets, index)
    except ValueError:
        return refuse(f"{iface}: /proc/net/packet cannot be read")
    if in_use:
        return refuse(f"{iface}: in use by another EtherCAT master")
    try:
        sock = socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(ETHERCAT_PROTOCOL))
    except PermissionError:
        return refuse(f"{iface}: cannot open a raw socket, run as root or with CAP_NET_RAW")
    except OSError as error:
        return refuse(f"{iface}: {error.strerror or error}")
    try:
        with sock:
            sock.bind((iface, 0))
            sock.settimeout(0.05)
            survey(sock, iface)
    except OSError as error:
        return refuse(f"{iface}: {error.strerror or error}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
