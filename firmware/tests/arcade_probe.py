"""Run the Windows probe against RF2040's firmware and synthetic air models."""
import subprocess
import sys
from tools.arcade.probe import probe_acio, probe_taiko, probe_aime, acio, aime


class Port:
    def __init__(self, program, baud, card):
        self.data = b""
        self.proc = subprocess.Popen([program, "--probe", str(baud), card],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE)

    def write(self, data):
        self.proc.stdin.write(len(data).to_bytes(2, "little") + data)
        self.proc.stdin.flush()
        size = self.proc.stdout.read(2)
        if len(size) != 2:
            raise OSError("simulator closed the port")
        self.data += self.proc.stdout.read(int.from_bytes(size, "little"))

    def read(self, count):
        out, self.data = self.data[:count], self.data[count:]
        return out

    def close(self):
        self.proc.stdin.close()
        assert self.proc.wait(timeout=10) == 0
        assert not self.data, "unsolicited reply"


def check_acio_chain(port):
    # SpiceTools sends 525 zero bytes and 40 markers. Split at the bridge limit.
    port.write(bytes(500))
    port.write(bytes(25) + b"\xaa" * 40)
    assert port.read(39) == b"\xaa" * 39
    # Three preceding devices have already claimed addresses 1 through 3.
    assert acio(port, 0, 1, 1, b"\x03") == b"\x05"
    for addr in (4, 5):
        assert acio(port, addr, 2, 0xaa)[8:12] == b"ICCA"
        assert acio(port, addr, 3, 0xff) == b"\0"
        assert acio(port, addr, 0x13a, 3) == b"\1"
        assert acio(port, addr, 0x13a, 4) == b"\0"
        assert acio(port, addr, 0x130, 5, b"\0") == b"\0"
        assert acio(port, addr, 0x161, 6, b"\0\3\xff\xff") == b""
        assert acio(port, addr, 0x134, 7)[0] == (2 if addr == 4 else 0)


def run(program):
    for speed in (38400, 115200):
        for card, expected in (("none", "no card"), ("f", "FeliCa"), ("a", "NFC-A")):
            port = Port(program, speed, card)
            try:
                assert probe_aime(port, speed) == expected
                assert not aime(port, 0xe0, 0x41, addr=0xd0)
            finally:
                port.close()
            if speed == 38400:
                port = Port(program, speed, card)
                try:
                    assert probe_taiko(port) == expected
                finally:
                    port.close()
    for card, expected in (("none", "no card"), ("f", "FeliCa"), ("v", "ISO 15693")):
        port = Port(program, 57600, card)
        try:
            assert probe_acio(port, 1) == expected
        finally:
            port.close()
    port = Port(program, 57600, "f")
    try:
        check_acio_chain(port)
    finally:
        port.close()
    print(program, "passed all 13 serial-probe scenarios")


if len(sys.argv) < 2:
    raise SystemExit("pass one or more fwtest_arcade_c2 or fwtest_arcade_v1_0_0 executables")
for exe in sys.argv[1:]:
    run(exe)
