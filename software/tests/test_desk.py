"""tools/desk.py against the C codec and the real bootloader code."""
import ctypes
import os
import random
import struct
import sys
import tempfile
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
import desk  # noqa: E402

lib = ctypes.CDLL(sys.argv[1])
lib.shim_encode.restype = ctypes.c_size_t
lib.shim_feed.restype = ctypes.c_size_t
lib.shim_feed.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_char_p]
lib.shim_app.restype = ctypes.POINTER(ctypes.c_uint8)

rng = random.Random(1)
for length in list(range(0, 8)) + list(range(244, 273)):
    payload = bytes(rng.choice((0, 0, 5, 255)) for _ in range(length))
    wire = ctypes.create_string_buffer(400)
    n = lib.shim_encode(1, 0, 0x11, length & 255, payload, length, wire)
    mine = desk.encode(1, 0, 0x11, length & 255, payload)
    assert wire.raw[:n] == mine, f"encoders differ at length {length}"
    assert desk.decode(mine[1:-1]) == (1, 0, 0x11, length & 255, payload)
print("codec: C and Python agree")


class FakeSerial:
    """The wire, with one board in bootloader mode that loses some frames."""

    def __init__(self):
        self.rx = bytearray()
        self.count = 0

    def write(self, data):
        self.count += 1
        if self.count % 17 == 0:
            return  # lost on the bus: desk.py has to repeat
        out = ctypes.create_string_buffer(2000)
        n = lib.shim_feed(data, len(data), out)
        self.rx += out.raw[:n]

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n):
        data, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return data


lib.shim_board()
bus = desk.Bus.__new__(desk.Bus)
bus.ser, bus.buf, bus.seq = FakeSerial(), bytearray(), 0

image = bytearray(rng.randrange(256) for _ in range(30001))
image[0x100:0x108] = struct.pack("<II", 0x20040000, 0x10011201)
with tempfile.NamedTemporaryFile(delete=False, suffix=".bin") as f:
    f.write(image)
desk.flash(bus, f.name, wait=False)
os.unlink(f.name)
assert bytes(lib.shim_app()[:len(image)]) == bytes(image)
assert lib.shim_app_valid()
print("flash: image transferred and verified despite lost frames")

lib.shim_node_run.restype = ctypes.c_size_t
lib.shim_node_run.argtypes = [ctypes.c_char_p, ctypes.c_size_t, ctypes.c_uint, ctypes.c_char_p]


class FakeBoard(FakeSerial):
    """The application code; its clock follows the real one."""

    def __init__(self):
        super().__init__()
        self.last = time.monotonic()

    def step(self, data=b""):
        ms = int((time.monotonic() - self.last) * 1000)
        self.last += ms / 1000
        out = ctypes.create_string_buffer(8192)
        n = lib.shim_node_run(data, len(data), ms, out)
        self.rx += out.raw[:n]

    def write(self, data):
        self.step(data)

    def read(self, n):
        time.sleep(0.002)
        self.step()
        return super().read(n)


def cli(*argv):
    return desk.run(bus, desk.build_parser().parse_args(["-p", "x", *argv]))


lib.shim_node()
bus.ser, bus.buf = FakeBoard(), bytearray()
time.sleep(0.05)
assert len(desk.discover(bus, 2)) == 1
assert not desk.status(bus)["homed"]
assert "counts_per_mm" in desk.read_params(bus, 1)
cli("param", "--addr", "1", "set", "vmax_mm_s", "20")
cli("param", "--addr", "1", "save")
assert desk.read_params(bus, 1)["vmax_mm_s"][1] == 20
assert cli("home"), "homing failed"
log = os.path.join(tempfile.gettempdir(), "desk-test-log.csv")
assert cli("move", "15", "--log", log), "move failed"
assert abs(desk.status(bus)["pos_mm"] - 15) < 0.5
with open(log) as f:
    assert len(f.readlines()) > 10
os.unlink(log)
print("cli: discover, status, param, home and move work against the node code")
