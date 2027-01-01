"""Read-only RF bench probe for the DIY firmware. Close the game first."""
import argparse
import time


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read(port, n):
    data = port.read(n)
    if len(data) != n:
        raise TimeoutError(f"expected {n} bytes, got {len(data)}")
    return data


def acio(port, addr, cmd, seq, args=b""):
    body = bytes([addr, cmd >> 8, cmd & 255, seq, len(args)]) + args
    body += bytes([sum(body) & 255])
    port.write(b"\xaa" + body.replace(b"\xff", b"\xff\0").replace(b"\xaa", b"\xffU"))
    frame = bytearray()
    started = False
    for _ in range(1024):
        b = read(port, 1)[0]
        if b == 0xAA:
            started = True
            frame.clear()
            continue
        if not started:
            continue
        if b == 255:
            b = read(port, 1)[0] ^ 255
            require(b in (0xAA, 255), "bad ACIO escape")
        frame.append(b)
        if len(frame) >= 6 and len(frame) == frame[4] + 6:
            require(sum(frame[:-1]) & 255 == frame[-1], "bad ACIO checksum")
            require(frame[0] == (addr | 128 if addr else 0) and frame[1:4] == body[1:4],
                    "unexpected ACIO response")
            return frame[5:-1]
    raise ValueError("no ACIO frame")


def probe_acio(port, player):
    port.write(b"\xaa" * 40)
    require(read(port, 1) == b"\xaa", "no ACIO sync")
    count = acio(port, 0, 1, 1, b"\0")
    require(len(count) == 1 and count[0] >= player, "requested reader missing")
    print(f"{count[0]} ACIO node(s)")
    v = acio(port, player, 2, 2)
    require(len(v) == 44 and v[8:12] == b"ICCA", "expected a 44-byte ICCA version")
    print(f"ICCA {v[5]}.{v[6]}.{v[7]}")
    acio(port, player, 3, 3)
    acio(port, player, 0x130, 4, b"\0")
    result = acio(port, player, 0x161, 5, bytes.fromhex("01 03 ff ff"))
    require(result in (b"", b"\1"), "unexpected read acknowledgement")
    time.sleep(0.2)
    status = acio(port, player, 0x134, 6)
    require(len(status) == 16, "unexpected status length")
    if status[0] == 2:
        return "FeliCa" if status[1] == 1 else "ISO 15693"
    require(status[0] in (0, 4), "unexpected card state")
    return "no card"


ACK = bytes.fromhex("00 00 ff 00 ff 00")


def sony(port, command, args=b""):
    data = bytes([0xD4, command]) + args
    port.write(bytes([0, 0, 255, len(data), -len(data) & 255]) + data +
               bytes([-sum(data) & 255, 0]))
    require(read(port, 6) == ACK, "missing reader ACK")
    header = read(port, 5)
    require(header[:3] == ACK[:3] and sum(header[3:]) % 256 == 0, "bad response header")
    data = read(port, header[3] + 2)
    require(data[-1] == 0 and sum(data) % 256 == 0, "bad response checksum")
    require(data[:2] == bytes([0xD5, command + 1]), f"unexpected reply to {command:02X}")
    return data[2:-2]


def probe_taiko(port):
    require(sony(port, 0x18, b"\1") == b"", "unexpected reset result")
    port.write(ACK)
    time.sleep(0.02)
    require(sony(port, 0x0C) == b"\x20\x06\x00", "unexpected GPIO")
    print("Reset and board GPIO passed")
    for tech, args in [("FeliCa", "01 01 00 ff ff 00 00"), ("NFC-A", "01 00")]:
        targets = sony(port, 0x4A, bytes.fromhex(args))
        if targets == b"\0":
            continue
        require(targets[:2] == b"\1\1" and len(targets) >= 7, "unexpected target record")
        require(sony(port, 0x52, b"\1") == b"\1\0", "release failed")
        return tech
    sony(port, 0x32, b"\1\0")
    return "no card"


def aime(port, seq, cmd, args=b"", addr=0):
    """One request and response. The LED colour command has no reply."""
    body = bytes([5 + len(args), addr, seq, cmd, len(args)]) + args
    body += bytes([sum(body) & 255])
    port.write(b"\xe0" + body.replace(b"\xd0", b"\xd0\xcf").replace(b"\xe0", b"\xd0\xdf"))
    require(read(port, 1) == b"\xe0", "missing Aime sync")
    reply = bytearray()
    while not reply or len(reply) <= reply[0]:
        b = read(port, 1)[0]
        require(b != 0xe0, "unexpected sync in Aime response")
        if b == 0xd0:
            b = read(port, 1)[0] + 1
            require(b in (0xd0, 0xe0), "bad Aime escape")
        reply.append(b)
    require(reply[0] >= 6 and reply[0] == 6 + reply[5], "bad Aime length")
    require(sum(reply[:-1]) & 255 == reply[-1], "bad Aime checksum")
    require(reply[1:4] == body[1:4], "unexpected Aime address, sequence or command")
    require(reply[4] == 0, f"Aime {cmd:02X} returned status {reply[4]:02X}")
    return bytes(reply[6:-1])


def probe_aime(port, baud):
    classic = baud == 38400
    fw = aime(port, 1, 0x30)
    hw = aime(port, 2, 0x32)
    require(fw == (b"TN32MSEC003S F/W Ver1.2" if classic else b"\x94"), "unexpected Aime firmware")
    require(hw == (b"TN32MSEC003S H/W Ver3.0" if classic else b"837-15396"), "unexpected Aime hardware")
    led = aime(port, 3, 0xf0, addr=8)
    require(led == (b"15084\xff\x10\0\x12" if classic else b"000-00000\xff\x11\x40"),
            "unexpected Aime LED board")
    print(f"Aime {hw.decode('ascii')} at {baud}, LED identification passed")
    require(not aime(port, 4, 0x40, b"\3"), "unexpected Aime radio-on payload")
    try:
        result = aime(port, 5, 0x42)
        if result == b"\0":
            return "no card"
        require(len(result) >= 3 and result[0] == 1 and len(result) == result[2] + 3,
                "bad Aime poll record")
        if result[1:3] == b"\x20\x10":
            return "FeliCa"
        require(result[1] == 0x10 and result[2] in (4, 7), "unknown Aime card format")
        return "NFC-A"
    finally:
        require(not aime(port, 6, 0x41), "unexpected Aime radio-off payload")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["acio", "taiko", "aime"])
    parser.add_argument("port", help="e.g. COM1")
    parser.add_argument("--player", type=int, choices=[1, 2], default=1)
    parser.add_argument("--baud", type=int, choices=[38400, 115200],
                        help="Aime only, defaults to 115200")
    opts = parser.parse_args()
    if opts.baud and opts.mode != "aime":
        parser.error("--baud applies to Aime only")
    baud = {"acio": 57600, "taiko": 38400, "aime": opts.baud or 115200}[opts.mode]
    try:
        import serial
    except ImportError:
        parser.error("install pyserial in the probe environment")
    try:
        with serial.Serial(opts.port, baud, timeout=1, write_timeout=1) as connection:
            connection.reset_input_buffer()
            if opts.mode == "acio":
                result = probe_acio(connection, opts.player)
            elif opts.mode == "aime":
                result = probe_aime(connection, baud)
            else:
                result = probe_taiko(connection)
            print(f"Reader replied, {result}")
    except (ValueError, OSError, serial.SerialException) as error:
        parser.error(str(error))
