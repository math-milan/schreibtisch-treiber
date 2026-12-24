#!/usr/bin/env python3
"""Control the desk over a USB-RS485 adapter.  `python desk.py -h` lists commands.

Needs pyserial (pip install pyserial).  Protocol: see ../PROTOCOL.md.
"""
import argparse
import struct
import sys
import time
import zlib

BAUD = 460800
HOST, LEADER, FOLLOWER, BROADCAST = 0, 1, 2, 0xFF

PING, DISCOVER, SET_ADDR, GET_STATUS = 0x01, 0x02, 0x03, 0x04
PARAM_GET, PARAM_SET, PARAM_SAVE = 0x05, 0x06, 0x07
HOME, MOVE, JOG, STOP, KEEPALIVE, CLEAR_FAULT = 0x10, 0x11, 0x12, 0x13, 0x14, 0x15
TELEMETRY_CFG, ENTER_BOOTLOADER = 0x20, 0x30
BL_INFO, BL_ERASE, BL_WRITE, BL_VERIFY, BL_BOOT = 0x50, 0x51, 0x52, 0x53, 0x54
DISCOVER_RSP, STATUS, PARAM, TELEMETRY, BL_INFO_RSP, ACK = 0x82, 0x84, 0x85, 0xA0, 0xD0, 0x7F

STATES = ["idle", "move", "track", "home-down", "home-back", "home-wait", "reverse", "FAULT"]
FAULTS = ["-", "encoder/magnet", "undervoltage", "overtemperature", "stall", "collision",
          "direction", "skew", "peer lost", "peer fault", "homing"]
ACKS = ["ok", "busy", "not homed", "fault active (clear-fault)", "out of range",
        "unsupported", "not the leader", "other leg not responding", "failed"]


def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def cobs_encode(data):
    out, block = bytearray(), bytearray()
    for byte in data:
        if byte:
            block.append(byte)
        if not byte or len(block) == 254:
            out.append(len(block) + 1)
            out += block
            block.clear()
    out.append(len(block) + 1)
    return bytes(out + block)


def cobs_decode(data):
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            return None
        out += data[i + 1:i + code]
        i += code
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def encode(dst, src, mtype, seq, payload=b""):
    raw = bytes([dst, src, mtype, seq]) + payload
    return b"\0" + cobs_encode(raw + struct.pack("<H", crc16(raw))) + b"\0"


def decode(chunk):
    """chunk: bytes between two delimiters -> (dst, src, type, seq, payload) or None."""
    raw = cobs_decode(chunk)
    if raw is None or len(raw) < 6 or crc16(raw[:-2]) != struct.unpack("<H", raw[-2:])[0]:
        return None
    return raw[0], raw[1], raw[2], raw[3], raw[4:-2]


class DeskError(Exception):
    pass


class Bus:
    def __init__(self, port):
        import serial
        self.ser = serial.Serial(port, BAUD, timeout=0.005)
        self.buf = bytearray()
        self.seq = 0

    def send(self, dst, mtype, payload=b""):
        self.seq = (self.seq + 1) & 0xFF
        self.ser.write(encode(dst, HOST, mtype, self.seq, payload))
        return self.seq

    def frames(self, duration):
        """Yield frames addressed to the host for `duration` seconds."""
        end = time.monotonic() + duration
        while True:
            while b"\0" in self.buf:
                chunk, _, rest = self.buf.partition(b"\0")
                self.buf = bytearray(rest)
                frame = decode(bytes(chunk)) if chunk else None
                if frame and frame[0] == HOST:
                    yield frame
            if time.monotonic() >= end:
                return
            self.buf += self.ser.read(self.ser.in_waiting or 1)

    def request(self, dst, mtype, payload=b"", expect=ACK, timeout=0.15, tries=5):
        """Send and wait for the answer; repeat after a lost frame or collision."""
        for _ in range(tries):
            seq = self.send(dst, mtype, payload)
            for _, _, rtype, rseq, data in self.frames(timeout):
                if rseq == seq and rtype in (expect, ACK):
                    if rtype == ACK:
                        if data[1] != 0:
                            raise DeskError(ACKS[data[1]] if data[1] < len(ACKS) else data[1])
                        if expect != ACK:
                            continue
                    return data
        raise DeskError(f"no answer from address {dst}")


def parse_status(d):
    state, fault, flags, pstate, pfault, pos, peer, ma, mv, temp, ver = \
        struct.unpack("<BBBBBiihHhI", d[:23])
    return dict(state=STATES[state], fault=FAULTS[fault], homed=bool(flags & 1),
                peer_ok=bool(flags & 2), peer_homed=bool(flags & 4), peer_state=STATES[pstate],
                peer_fault=FAULTS[pfault], pos_mm=pos / 1000, peer_mm=peer / 1000,
                current_a=ma / 1000, vbus_v=mv / 1000, temp_c=temp / 10,
                version=f"{ver >> 16}.{(ver >> 8) & 255}.{ver & 255}")


def status(bus, addr=LEADER):
    return parse_status(bus.request(addr, GET_STATUS, expect=STATUS))


def discover(bus, rounds=4):
    found = {}
    for _ in range(rounds):
        seq = bus.send(BROADCAST, DISCOVER)
        for _, _, mtype, rseq, d in bus.frames(0.15):
            if mtype == DISCOVER_RSP and rseq == seq:
                addr, mode, ver = struct.unpack("<BBI", d[8:14])
                found[d[:8]] = (addr, "bootloader" if mode else "app", ver)
    return found


def read_params(bus, addr):
    params, idx, count = {}, 0, 1
    while idx < count:
        d = bus.request(addr, PARAM_GET, bytes([idx]), expect=PARAM)
        _, count, value = struct.unpack("<BBf", d[:6])
        params[d[6:22].split(b"\0")[0].decode()] = (idx, value)
        idx += 1
    return params


def stop_all(bus):
    try:
        bus.request(LEADER, STOP, tries=10, timeout=0.05)
    except DeskError:
        for _ in range(5):  # hard stop of everything that can hear us
            bus.send(BROADCAST, STOP)
            time.sleep(0.01)


CSV_HEADER = "t_ms,pos_mm,ref_mm,vel_mm_s,i_ref_a,i_meas_a,duty,vbus_v,state,fault"


def csv_line(d):
    t, pos, ref, vel, ir, im, duty, mv, st, flt = struct.unpack("<IiiihhhHBB", d[:26])
    return (f"{t},{pos / 1000},{ref / 1000},{vel / 1000},{ir / 1000},{im / 1000},"
            f"{duty / 1000},{mv / 1000},{STATES[st]},{FAULTS[flt]}")


def supervise(bus, hold=None, log=None):
    """Keep the motion alive until it ends. Ctrl+C (or releasing) stops."""
    next_status = 0.0
    try:
        while True:
            bus.send(LEADER, KEEPALIVE)
            for _, src, mtype, _, d in bus.frames(0.1):
                if log and mtype == TELEMETRY and src == LEADER:
                    print(csv_line(d), file=log)
            if hold and not hold():
                stop_all(bus)
                hold = None
            if time.monotonic() >= next_status:
                next_status = time.monotonic() + 0.3
                s = status(bus)
                print(f"\r{s['state']:10} {s['pos_mm']:8.1f} mm  other {s['peer_mm']:8.1f} mm  "
                      f"{s['current_a']:5.2f} A  fault: {s['fault']}    ", end="", flush=True)
                if s["state"] in ("idle", "FAULT"):
                    print()
                    return s["fault"] == "-"
    except KeyboardInterrupt:
        stop_all(bus)
        print("\nstopped")
        return False


def key_is_held():
    """Returns a function telling whether the user still holds a key (Windows)."""
    try:
        import msvcrt
    except ImportError:
        return None
    print("press and hold any key; releasing it stops the desk")
    msvcrt.getch()  # do not move before the key is down
    last = [time.monotonic() + 0.6]  # key repeat starts after about 0.5 s

    def held():
        while msvcrt.kbhit():
            msvcrt.getch()
            last[0] = time.monotonic() + 0.15
        return time.monotonic() < last[0]
    return held


def flash(bus, image, wait, only=None):
    data = open(image, "rb").read()
    crc = zlib.crc32(data)
    boards = {}
    if wait:
        print("switch the desk power on now ...")
        end = time.monotonic() + 30
        while time.monotonic() < end and not boards:
            for _ in range(20):
                bus.send(BROADCAST, BL_INFO)
                time.sleep(0.02)
            boards = discover(bus, 2)
    else:
        # send every board into its bootloader first, so that the bus is quiet
        for _ in range(2):
            for addr in (LEADER, FOLLOWER):
                try:
                    bus.request(addr, ENTER_BOOTLOADER, tries=3)
                except DeskError as e:
                    print(f"address {addr}: {e}")
            time.sleep(0.5)
    boards = discover(bus)
    targets = [uid for uid, (addr, mode, _) in boards.items()
               if mode == "bootloader" and only in (None, addr)]
    if not targets:
        raise DeskError("no board in bootloader mode (try --wait and power cycle)")
    for uid in targets:
        addr = boards[uid][0]
        print(f"board {uid.hex()} (address {addr}): erasing")
        bus.request(BROADCAST, BL_ERASE, uid + struct.pack("<I", len(data)), timeout=15, tries=2)
        for off in range(0, len(data), 256):
            bus.request(BROADCAST, BL_WRITE, uid + struct.pack("<I", off) + data[off:off + 256])
            print(f"\r  {min(off + 256, len(data))}/{len(data)} bytes", end="", flush=True)
        print()
        bus.request(BROADCAST, BL_VERIFY, uid + struct.pack("<III", len(data), crc, 0x10000),
                    timeout=3)
        print("  verified")
    for uid in targets:
        bus.request(BROADCAST, BL_BOOT, uid, timeout=1)
    print(f"{len(targets)} board(s) updated")


def build_parser():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("-p", "--port", required=True, help="e.g. COM5")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("discover", help="list boards on the bus")
    s = sub.add_parser("set-addr", help="1 = leading leg, 2 = following leg")
    s.add_argument("uid", help="hex id from discover")
    s.add_argument("addr", type=int, choices=(1, 2))
    sub.add_parser("status", help="state of both legs")
    s = sub.add_parser("param", help="read or change settings")
    s.add_argument("action", choices=("list", "get", "set", "save"))
    s.add_argument("name", nargs="?")
    s.add_argument("value", nargs="?", type=float)
    s.add_argument("--addr", type=int, help="only this board (default: both)")
    motion = argparse.ArgumentParser(add_help=False)
    motion.add_argument("--log", metavar="FILE", help="record live values as CSV")
    sub.add_parser("home", parents=[motion], help="find the lower end stop")
    s = sub.add_parser("move", parents=[motion], help="go to a height in mm above the home point")
    s.add_argument("mm", type=float)
    sub.add_parser("up", parents=[motion], help="move up while a key is held")
    sub.add_parser("down", parents=[motion], help="move down while a key is held")
    sub.add_parser("stop")
    sub.add_parser("clear-fault")
    s = sub.add_parser("log", help="live values as CSV (Ctrl+C ends)")
    s.add_argument("--addr", type=int, default=LEADER)
    s.add_argument("--hz", type=int, default=20)
    s = sub.add_parser("flash", help="update the firmware of both boards")
    s.add_argument("image", help="build/app.bin")
    s.add_argument("--addr", type=int, help="only this board")
    s.add_argument("--wait", action="store_true", help="catch the board at power-on")
    return ap


def run(bus, a):
    if a.cmd == "discover":
        for uid, (addr, mode, ver) in discover(bus).items():
            print(f"{uid.hex()}  address {addr}  {mode}  version {ver >> 16}.{(ver >> 8) & 255}")
    elif a.cmd == "set-addr":
        bus.request(BROADCAST, SET_ADDR, bytes.fromhex(a.uid) + bytes([a.addr]))
        print("ok")
    elif a.cmd == "status":
        for addr in (LEADER, FOLLOWER):
            try:
                print(f"address {addr}: {status(bus, addr)}")
            except DeskError as e:
                print(f"address {addr}: {e}")
    elif a.cmd == "param":
        addrs = [a.addr] if a.addr else [LEADER, FOLLOWER]
        for addr in addrs:
            if a.action == "save":
                bus.request(addr, PARAM_SAVE, timeout=1)
                print(f"address {addr}: saved")
                continue
            params = read_params(bus, addr)
            if a.action == "list":
                for name, (_, value) in params.items():
                    print(f"{addr}  {name:16} {value:g}")
                continue
            if a.name not in params:
                raise DeskError(f"unknown parameter {a.name!r}; see 'param list'")
            idx, value = params[a.name]
            if a.action == "set":
                if a.value is None:
                    raise DeskError("value missing")
                bus.request(addr, PARAM_SET, bytes([idx]) + struct.pack("<f", a.value))
                value = a.value
            print(f"address {addr}: {a.name} = {value:g}")
        if a.action == "set":
            print("not stored yet: run 'param save'")
    elif a.cmd in ("home", "move", "up", "down"):
        log = None
        if a.log:
            log = open(a.log, "w")
            print(CSV_HEADER, file=log)
            bus.request(LEADER, TELEMETRY_CFG, bytes([50]))
        held = None
        if a.cmd == "home":
            bus.request(LEADER, HOME)
        elif a.cmd == "move":
            bus.request(LEADER, MOVE, struct.pack("<i", round(a.mm * 1000)))
        else:
            held = key_is_held()
            if held is None:
                print("moving, Ctrl+C stops")
            bus.request(LEADER, JOG, struct.pack("<b", 1 if a.cmd == "up" else -1))
        try:
            return supervise(bus, held, log)
        finally:
            if log:
                log.close()
                bus.request(LEADER, TELEMETRY_CFG, bytes([0]))
    elif a.cmd == "stop":
        stop_all(bus)
    elif a.cmd == "clear-fault":
        for addr in (FOLLOWER, LEADER):
            try:
                bus.request(addr, CLEAR_FAULT)
            except DeskError as e:
                print(f"address {addr}: {e}")
    elif a.cmd == "log":
        bus.request(a.addr, TELEMETRY_CFG, bytes([a.hz]))
        print(CSV_HEADER)
        try:
            while True:
                for _, src, mtype, _, d in bus.frames(1.0):
                    if mtype == TELEMETRY and src == a.addr:
                        print(csv_line(d))
        except KeyboardInterrupt:
            bus.request(a.addr, TELEMETRY_CFG, bytes([0]))
    elif a.cmd == "flash":
        flash(bus, a.image, a.wait, a.addr)
    return True


def main():
    args = build_parser().parse_args()
    try:
        ok = run(Bus(args.port), args)
    except DeskError as e:
        sys.exit(f"error: {e}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
