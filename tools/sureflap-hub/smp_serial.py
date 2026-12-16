"""SMP version 1 over a serial line, for MCUboot serial recovery.

Usage: smp_serial.py PORT echo TEXT
       smp_serial.py PORT list
       smp_serial.py PORT upload IMAGE
       smp_serial.py PORT reset

MCUboot's recovery does not answer SMP version 2 requests, which smpmgr always sends.
"""

import base64
import hashlib
import struct
import sys
import time

import cbor2
import serial

LINE = 127
CHUNK = 512


def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = (
                ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
            )
    return crc


class Smp:
    def __init__(self, port):
        self.port = serial.Serial(port, 115200, timeout=0.2)
        self.port.reset_input_buffer()
        self.seq = 0

    def request(self, op, group, cmd, body, timeout=5.0):
        payload = cbor2.dumps(body)
        packet = (
            struct.pack(">BBHHBB", op, 0, len(payload), group, self.seq, cmd) + payload
        )
        frame = base64.b64encode(
            struct.pack(">H", len(packet) + 2)
            + packet
            + struct.pack(">H", crc16(packet))
        )
        first = True
        while frame:
            prefix = b"\x06\x09" if first else b"\x04\x14"
            room = LINE - len(prefix) - 1
            self.port.write(prefix + frame[:room] + b"\n")
            frame = frame[room:]
            first = False
        self.seq = (self.seq + 1) & 0xFF
        return self._response(timeout)

    def _response(self, timeout):
        end = time.time() + timeout
        data = b""
        buf = b""
        while time.time() < end:
            buf += self.port.read(512)
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                start = max(line.rfind(b"\x06\x09"), line.rfind(b"\x04\x14"))
                if start < 0:
                    continue
                data += line[start + 2 :]
                raw = base64.b64decode(data + b"=" * (-len(data) % 4))
                if len(raw) >= 2 and len(raw) >= struct.unpack(">H", raw[:2])[0] + 2:
                    packet = raw[2:-2]
                    if crc16(packet) != struct.unpack(">H", raw[-2:])[0]:
                        raise RuntimeError("bad crc in response")
                    return cbor2.loads(packet[8:])
        raise TimeoutError("no response")


def upload(smp, path):
    image = open(path, "rb").read()
    sha = hashlib.sha256(image).digest()
    off = 0
    while off < len(image):
        body = {"off": off, "data": image[off : off + CHUNK]}
        if off == 0:
            body.update({"len": len(image), "sha": sha, "image": 0})
        rsp = smp.request(2, 1, 1, body, timeout=20.0)
        if rsp.get("rc", 0) != 0:
            sys.exit(f"upload failed at {off}: {rsp}")
        off = rsp["off"]
        print(f"\r{off}/{len(image)}", end="", flush=True)
    print()


def main():
    smp = Smp(sys.argv[1])
    cmd = sys.argv[2]
    if cmd == "echo":
        print(smp.request(2, 0, 0, {"d": sys.argv[3]}))
    elif cmd == "list":
        print(smp.request(0, 1, 0, {}))
    elif cmd == "upload":
        upload(smp, sys.argv[3])
    elif cmd == "reset":
        print(smp.request(2, 0, 5, {}))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
