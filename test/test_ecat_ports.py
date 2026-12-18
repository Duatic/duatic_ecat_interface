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

"""Tests for the port survey without a bus: no socket is opened."""

import errno
import io
import os
import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src" / "tools"))

import ecat_ports  # noqa: E402
from ecat_ports import describe_ports, ethercat_socket_open  # noqa: E402

HEADER = "sk               RefCnt Type Proto  Iface R Rmem   User   Inode\n"


class SocketOnADownInterface:
    """Stands in for the raw socket; binding fails as on an interface that is down."""

    def __init__(self, *arguments):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *arguments):
        return False

    def bind(self, address):
        raise OSError(errno.ENETDOWN, os.strerror(errno.ENETDOWN))


@pytest.fixture
def machine(monkeypatch):
    """Give main an interface with index 4, a packet table and a fake socket."""
    tables = {"text": HEADER}
    monkeypatch.setattr(ecat_ports.socket, "if_nametoindex", lambda name: 4)
    monkeypatch.setattr(ecat_ports, "open", lambda path: io.StringIO(tables["text"]), raising=False)
    monkeypatch.setattr(ecat_ports.socket, "socket", SocketOnADownInterface)
    return tables


def run_main(monkeypatch, *arguments):
    monkeypatch.setattr(sys, "argv", ["ecat_ports", *arguments])
    return ecat_ports.main()


def test_describes_a_linked_open_port():
    assert describe_ports(0x0010 | 0x0200, 0)[0] == "p0:L/open/C,auto"


def test_marks_a_closed_port():
    assert describe_ports(0x0100, 0)[0] == "p0:-/closed/-,auto"


def test_unknown_configuration_reads_as_question_mark():
    assert describe_ports(0x0010, None)[0] == "p0:L/open/-,?"


def test_finds_an_ethercat_socket_on_the_interface():
    table = HEADER + "000000005f2a3a4d 3      2    88a4   4     1 0      0      599105\n"
    assert ethercat_socket_open(table, 4)


def test_finds_one_bound_to_no_interface():
    table = HEADER + "000000005f2a3a4d 3      2    88a4   0     1 0      0      599105\n"
    assert ethercat_socket_open(table, 4)


def test_ignores_other_protocols_and_interfaces():
    other_protocol = HEADER + "00000000fefbef6c 3      2    0003   4     1 0      0      1893  \n"
    other_interface = HEADER + "000000005f2a3a4d 3      2    88a4   7     1 0      0      599105\n"
    assert not ethercat_socket_open(other_protocol, 4)
    assert not ethercat_socket_open(other_interface, 4)


def test_reads_an_empty_table():
    assert not ethercat_socket_open(HEADER, 4)


def test_describes_all_four_ports_and_their_configurations():
    status = 0x0010 | 0x0020 | 0x0200 | 0x1000 | 0x4000
    control = 1 << 8 | 2 << 10 | 3 << 12
    assert describe_ports(status, control) == [
        "p0:L/open/C,auto-close",
        "p1:L/open/-,open",
        "p2:-/closed/-,closed",
        "p3:-/closed/-,auto",
    ]


def test_reads_an_upper_case_protocol():
    table = HEADER + "000000005f2a3a4d 3      2    88A4   4     1 0      0      599105\n"
    assert ethercat_socket_open(table, 4)


def test_reads_past_a_line_that_does_not_parse():
    table = (
        HEADER
        + "not a socket\n"
        + "000000005f2a3a4d 3      2    88a4   4     1 0      0      599105\n"
    )
    assert ethercat_socket_open(table, 4)


def test_refuses_a_table_without_a_header():
    with pytest.raises(ValueError):
        ethercat_socket_open("", 4)


def test_main_refuses_a_table_without_a_header(machine, monkeypatch, capsys):
    machine["text"] = ""
    assert run_main(monkeypatch, "ecat0") == 2
    assert capsys.readouterr().err == "ecat0: /proc/net/packet cannot be read\n"


def test_main_ends_with_one_line_when_the_socket_fails(machine, monkeypatch, capsys):
    assert run_main(monkeypatch, "ecat0") == 2
    assert capsys.readouterr().err == f"ecat0: {os.strerror(errno.ENETDOWN)}\n"


@pytest.mark.parametrize("option", ["-h", "--help"])
def test_main_prints_the_usage_when_asked(monkeypatch, capsys, option):
    assert run_main(monkeypatch, option) == 0
    assert capsys.readouterr().out == "usage: ecat_ports <interface>\n"


def test_survey_gives_a_question_mark_for_a_type_without_answer(monkeypatch, capsys):
    def round_trip(command, address, offset, length):
        if command == ecat_ports.BRD:
            return b"\0\0", 1, False
        if offset == 0x0110:
            return struct.pack("<H", 0x0010), 1, False
        if offset == 0x0100:
            return struct.pack("<I", 0), 1, False
        return None, 0, False

    monkeypatch.setattr(ecat_ports, "make_datagram_round_trip", lambda sock: round_trip)
    ecat_ports.survey(None, "ecat0")
    lines = capsys.readouterr().out.splitlines()
    assert lines[2] == (
        "  1  ?     p0:L/open/-,auto  p1:-/open/-,auto  p2:-/open/-,auto  p3:-/open/-,auto"
    )
